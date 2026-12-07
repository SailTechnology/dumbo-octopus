#include "board_i2c.h"
#include "board_config.h"
#include "ads122c04_protocol.h"
#include "eye_clock_bus.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#ifdef CONFIG_IDF_TARGET_ESP32S3
#include "esp_clk_tree.h"
#include "hal/i2c_ll.h"
#include "esp_attr.h"

static i2c_hal_clk_config_t s_optical_timing;
static bool s_optical_direct_available;
/* Protected by s_transfer_mutex; the IDF path can change clock timing. */
static bool s_direct_timing_selected;
static bool s_direct_irq_wait;
static bool s_clock_reserved; /* Atomic: also read from the driver ISR. */
static DRAM_ATTR StaticSemaphore_t s_irq_done_storage;
static SemaphoreHandle_t s_irq_done;
static DRAM_ATTR portMUX_TYPE s_irq_lock = portMUX_INITIALIZER_UNLOCKED;
static DRAM_ATTR bool s_irq_active;
static DRAM_ATTR uint32_t s_irq_flags;
static DRAM_ATTR int64_t s_irq_completed_us;
typedef struct {
    uint8_t previous_counter, next_mux;
    board_i2c_eye_visit_t *out;
} visit_request_t;
/* ISR touches only internal RAM. The task copies the result before giving
 * the bus back, so a late wake cannot mix two different eye visits. */
static DRAM_ATTR struct {
    bool active;
    uint8_t address, previous_counter, next_mux;
    board_i2c_eye_visit_t result;
} s_visit;
static const DRAM_ATTR i2c_ll_hw_cmd_t s_start_commands[] = {
    {.op_code=I2C_LL_CMD_RESTART},
    {.op_code=I2C_LL_CMD_WRITE, .byte_num=3, .ack_en=1},
    {.op_code=I2C_LL_CMD_RESTART},
    {.op_code=I2C_LL_CMD_WRITE, .byte_num=2, .ack_en=1},
    {.op_code=I2C_LL_CMD_STOP},
};
extern bool dumbo_i2c_irq_hook_available(void);
#define DIRECT_EVENTS (I2C_LL_MASTER_EVENT_INTR | I2C_LL_INTR_ST_TO)
#define DIRECT_FAULTS (I2C_LL_INTR_NACK | I2C_LL_INTR_TIMEOUT | I2C_LL_INTR_ARBITRATION | I2C_LL_INTR_ST_TO)
#define DIRECT_TIMEOUT_US 900
/* ESP32-S3 has 16 raw status bits, including byte and START diagnostics. */
#define DIRECT_RAW_STATUS_MASK UINT16_MAX
#endif

static i2c_master_bus_handle_t s_bus;
static SemaphoreHandle_t s_transfer_mutex;
static portMUX_TYPE s_stats_lock = portMUX_INITIALIZER_UNLOCKED;
static board_i2c_snapshot_t s_stats;

#ifdef CONFIG_IDF_TARGET_ESP32S3
static inline __attribute__((always_inline)) void clock_launch(i2c_dev_t *hw, const uint8_t *tx,
    unsigned length,const i2c_ll_hw_cmd_t *commands,unsigned count)
{
    i2c_ll_clear_intr_mask(hw,DIRECT_RAW_STATUS_MASK);
    i2c_ll_txfifo_rst(hw);
    i2c_ll_rxfifo_rst(hw);
    i2c_ll_write_txfifo(hw,tx,length);
    for (unsigned i=0;i<count;++i) i2c_ll_master_write_cmd_reg(hw,commands[i],i);
    i2c_ll_update(hw);
    i2c_ll_enable_intr_mask(hw,DIRECT_EVENTS);
    i2c_ll_start_trans(hw);
}

void IRAM_ATTR eye_clock_bus_start(uint8_t address,uint8_t mux)
{
    const uint8_t wa=address<<1;
    const uint8_t tx[]={wa,ADS122_WREG(0),mux,wa,ADS122_START};
    clock_launch(I2C_LL_GET_HW(0),tx,sizeof(tx),s_start_commands,5);
}

void IRAM_ATTR eye_clock_bus_read(uint8_t address,uint8_t command,uint8_t size)
{
    i2c_dev_t *hw=I2C_LL_GET_HW(0);
    const uint8_t tx[]={address<<1,command,(address<<1)|1};
    i2c_ll_hw_cmd_t ops[7];
    ops[0]=(i2c_ll_hw_cmd_t){.op_code=I2C_LL_CMD_RESTART};
    ops[1]=(i2c_ll_hw_cmd_t){.op_code=I2C_LL_CMD_WRITE,.byte_num=2,.ack_en=1};
    ops[2]=ops[0];
    ops[3]=(i2c_ll_hw_cmd_t){.op_code=I2C_LL_CMD_WRITE,.byte_num=1,.ack_en=1};
    unsigned n=4;
    if (size>1) ops[n++]=(i2c_ll_hw_cmd_t){.op_code=I2C_LL_CMD_READ,.byte_num=size-1};
    ops[n++]=(i2c_ll_hw_cmd_t){.op_code=I2C_LL_CMD_READ,.byte_num=1,.ack_val=1};
    ops[n++]=(i2c_ll_hw_cmd_t){.op_code=I2C_LL_CMD_STOP};
    clock_launch(hw,tx,sizeof(tx),ops,n);
}

static bool IRAM_ATTR start_after_valid_read(i2c_dev_t *hw, int64_t read_us)
{
    uint32_t count;
    i2c_ll_get_rxfifo_cnt(hw, &count);
    if (count != sizeof(s_visit.result.data)) return false;
    i2c_ll_read_rxfifo(hw, s_visit.result.data, sizeof(s_visit.result.data));
    s_visit.result.read_us = read_us;
    if ((uint8_t)(s_visit.result.data[0] - s_visit.previous_counter) != 1) return false;

    s_visit.result.start_submitted = true;
    eye_clock_bus_start(s_visit.address,s_visit.next_mux);
    return true;
}

/* Called first by the stock IDF ISR. It owns the vector in both modes, so
 * ordering of shared interrupt registrations cannot consume our completion. */
bool IRAM_ATTR dumbo_i2c_irq_dispatch(i2c_master_bus_handle_t bus)
{
    if (bus != s_bus) return false;
    if (__atomic_load_n(&s_clock_reserved,__ATOMIC_ACQUIRE)) {
        i2c_dev_t *dev=I2C_LL_GET_HW(0);
        uint32_t flags;
        i2c_ll_get_intr_mask(dev,&flags);
        if (!(flags&DIRECT_EVENTS)) return true;
        const int64_t observed=esp_timer_get_time();
        i2c_ll_disable_intr_mask(dev,DIRECT_EVENTS);
        i2c_ll_clear_intr_mask(dev,flags);
        uint32_t n=0;
        uint8_t raw[4];
        esp_err_t err=ESP_OK;
        if ((flags&DIRECT_FAULTS) || !(flags&I2C_LL_INTR_MST_COMPLETE) || i2c_ll_is_bus_busy(dev))
            err=ESP_ERR_INVALID_RESPONSE;
        else {
            i2c_ll_get_rxfifo_cnt(dev,&n);
            if (n>sizeof(raw)) err=ESP_ERR_INVALID_RESPONSE;
            else if (n) i2c_ll_read_rxfifo(dev,raw,n);
        }
        eye_clock_bus_done(err,raw,n,observed,flags);
        return true;
    }
    BaseType_t woken = pdFALSE;
    portENTER_CRITICAL_ISR(&s_irq_lock);
    if (!s_irq_active) { portEXIT_CRITICAL_ISR(&s_irq_lock); return false; }
    i2c_dev_t *hw = I2C_LL_GET_HW(0);
    uint32_t pending;
    i2c_ll_get_intr_mask(hw, &pending);
    pending &= DIRECT_EVENTS;
    if (pending) {
        s_irq_completed_us = esp_timer_get_time();
        if (s_visit.active && !s_visit.result.start_submitted && !(pending & DIRECT_FAULTS)
            && (pending & I2C_LL_INTR_MST_COMPLETE) && !i2c_ll_is_bus_busy(hw)
            && start_after_valid_read(hw,s_irq_completed_us)) {
            portEXIT_CRITICAL_ISR(&s_irq_lock);
            return true; /* Wake once, after the addressed MUX and START writes. */
        }
        s_irq_flags |= pending;
        i2c_ll_disable_intr_mask(hw, DIRECT_EVENTS);
        i2c_ll_clear_intr_mask(hw, pending);
        xSemaphoreGiveFromISR(s_irq_done, &woken);
    }
    portEXIT_CRITICAL_ISR(&s_irq_lock);
    if (woken) portYIELD_FROM_ISR();
    return true;
}
#endif

esp_err_t board_i2c_init(void)
{
    if (s_bus) return ESP_OK;
    const i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_0, .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO, .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7, .intr_priority = 2,
        .flags.enable_internal_pullup = false,
    };
    s_transfer_mutex=xSemaphoreCreateMutex();
    if(!s_transfer_mutex)return ESP_ERR_NO_MEM;
    esp_err_t err=i2c_new_master_bus(&config, &s_bus);
    if(err!=ESP_OK){vSemaphoreDelete(s_transfer_mutex);s_transfer_mutex=NULL;}
#ifdef CONFIG_IDF_TARGET_ESP32S3
    uint32_t source_hz = 0;
    esp_err_t direct_error = err;
    if (direct_error == ESP_OK)
        direct_error = esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_XTAL,
            ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &source_hz);
    if (direct_error == ESP_OK && !source_hz) direct_error = ESP_ERR_INVALID_STATE;
    if (direct_error == ESP_OK) {
        i2c_ll_master_cal_bus_clk(source_hz, 400000, &s_optical_timing);
        /* The ADS122C04 requires at least 1.3 us of SCL low in Fast-mode.
         * The generic symmetric 400 kHz timing can start at 1.25 us. */
        uint32_t scl_low_min = (uint32_t)((13ULL * source_hz + 9999999) / 10000000);
        if (s_optical_timing.scl_low < scl_low_min) s_optical_timing.scl_low = scl_low_min;
        s_optical_timing.tout = i2c_ll_calculate_timeout_us_to_reg_val(
            source_hz, I2C_LL_SCL_WAIT_US_VAL_DEFAULT);
    }
    s_optical_direct_available = direct_error == ESP_OK;
    if (err == ESP_OK && dumbo_i2c_irq_hook_available())
        s_irq_done = xSemaphoreCreateBinaryStatic(&s_irq_done_storage);
#else
    esp_err_t direct_error = ESP_ERR_NOT_SUPPORTED;
#endif
    portENTER_CRITICAL(&s_stats_lock);
    s_stats.optical_direct_init_error = direct_error;
    portEXIT_CRITICAL(&s_stats_lock);
    return err;
}

i2c_master_bus_handle_t board_i2c_bus(void) { return s_bus; }

void board_i2c_get(board_i2c_snapshot_t *out)
{
    portENTER_CRITICAL(&s_stats_lock); *out=s_stats; portEXIT_CRITICAL(&s_stats_lock);
}

/* IDF 5.5 uses a binary bus semaphore without priority inheritance. Take a
 * FreeRTOS mutex before entering that driver so the current sensing task can
 * boost a preempted optical owner instead of timing out behind it. Each call
 * releases ownership; ADC conversion waits never hold this mutex. */
static esp_err_t take_bus(uint8_t address, int timeout_ms)
{
    if(!s_transfer_mutex || timeout_ms<0)return ESP_ERR_INVALID_STATE;
    int64_t start=esp_timer_get_time();
    int acquired=xSemaphoreTake(s_transfer_mutex,pdMS_TO_TICKS(timeout_ms));
#ifdef CONFIG_IDF_TARGET_ESP32S3
    if (acquired==pdTRUE && __atomic_load_n(&s_clock_reserved,__ATOMIC_ACQUIRE)) {
        xSemaphoreGive(s_transfer_mutex);
        acquired=pdFALSE;
    }
#endif
    uint32_t waited=(uint32_t)(esp_timer_get_time()-start);
    portENTER_CRITICAL(&s_stats_lock);
    ++s_stats.calls;
    if(waited>s_stats.max_wait_us)s_stats.max_wait_us=waited;
    if(acquired!=pdTRUE){
        ++s_stats.lock_timeouts;
        s_stats.last_fault_address=address;s_stats.last_fault_us=esp_timer_get_time();
        s_stats.last_error=BOARD_I2C_ERR_BUSY;s_stats.fault_sda=s_stats.fault_scl=-1;
    }
    portEXIT_CRITICAL(&s_stats_lock);
    return acquired==pdTRUE?ESP_OK:BOARD_I2C_ERR_BUSY;
}

static esp_err_t begin(uint8_t address, int timeout_ms)
{
    esp_err_t err = take_bus(address, timeout_ms);
#ifdef CONFIG_IDF_TARGET_ESP32S3
    if (err == ESP_OK) s_direct_timing_selected = false;
#endif
    return err;
}

static esp_err_t finish(uint8_t address, int64_t start, esp_err_t err)
{
    uint32_t duration=(uint32_t)(esp_timer_get_time()-start);
    int sda=err==ESP_OK?-1:gpio_get_level(BOARD_I2C_SDA_GPIO);
    int scl=err==ESP_OK?-1:gpio_get_level(BOARD_I2C_SCL_GPIO);
    portENTER_CRITICAL(&s_stats_lock);
    if(duration>s_stats.max_transfer_us)s_stats.max_transfer_us=duration;
    if(err!=ESP_OK){
        if(err==ESP_ERR_TIMEOUT)++s_stats.transfer_timeouts;
        ++s_stats.transfer_errors;
        s_stats.last_fault_address=address;s_stats.last_fault_us=esp_timer_get_time();
        s_stats.last_error=err;s_stats.fault_sda=sda;s_stats.fault_scl=scl;
    }
    portEXIT_CRITICAL(&s_stats_lock);
    xSemaphoreGive(s_transfer_mutex);
    return err;
}

esp_err_t board_i2c_transmit(i2c_master_dev_handle_t device, uint8_t address,
    const uint8_t *data, size_t length, int timeout_ms)
{
    esp_err_t err=begin(address,timeout_ms);if(err!=ESP_OK)return err;
    int64_t start=esp_timer_get_time();
    err=i2c_master_transmit(device,data,length,timeout_ms);
    return finish(address,start,err);
}

esp_err_t board_i2c_add_device(const i2c_device_config_t *config, i2c_master_dev_handle_t *out)
{
    esp_err_t err=begin(config->device_address,50);if(err!=ESP_OK)return err;
    int64_t start=esp_timer_get_time();
    err=i2c_master_bus_add_device(s_bus,config,out);
    return finish(config->device_address,start,err);
}

esp_err_t board_i2c_transmit_pair(i2c_master_dev_handle_t device, uint8_t address,
    const uint8_t *first, size_t first_length, const uint8_t *second, size_t second_length,
    int timeout_ms)
{
    /* Five operations fit the S3's eight-entry defined-operation limit. Each
     * command gets its own addressed frame; do not assume the ADC accepts a
     * START opcode appended to WREG data in a single I2C write frame. */
    i2c_operation_job_t ops[] = {
        {.command=I2C_MASTER_CMD_START},
        {.command=I2C_MASTER_CMD_WRITE, .write={.ack_check=true,
            .data=(uint8_t *)first, .total_bytes=first_length}},
        {.command=I2C_MASTER_CMD_START},
        {.command=I2C_MASTER_CMD_WRITE, .write={.ack_check=true,
            .data=(uint8_t *)second, .total_bytes=second_length}},
        {.command=I2C_MASTER_CMD_STOP},
    };
    esp_err_t err=begin(address,timeout_ms);if(err!=ESP_OK)return err;
    int64_t start=esp_timer_get_time();
    err=i2c_master_execute_defined_operations(device,ops,sizeof(ops)/sizeof(ops[0]),timeout_ms);
    return finish(address,start,err);
}

esp_err_t board_i2c_remove_device(i2c_master_dev_handle_t device, uint8_t address)
{
    esp_err_t err=begin(address,50);if(err!=ESP_OK)return err;
    int64_t start=esp_timer_get_time();
    err=i2c_master_bus_rm_device(device);
    return finish(address,start,err);
}

esp_err_t board_i2c_probe(uint8_t address, int timeout_ms)
{
    esp_err_t err=begin(address,timeout_ms);if(err!=ESP_OK)return err;
    int64_t start=esp_timer_get_time();
    err=i2c_master_probe(s_bus,address,timeout_ms);
    return finish(address,start,err);
}

esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t device, uint8_t address,
    const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length, int timeout_ms)
{
    esp_err_t err=begin(address,timeout_ms);if(err!=ESP_OK)return err;
    int64_t start=esp_timer_get_time();
    err=i2c_master_transmit_receive(device,tx,tx_length,rx,rx_length,timeout_ms);
    return finish(address,start,err);
}

#ifdef CONFIG_IDF_TARGET_ESP32S3
esp_err_t eye_clock_bus_claim(void)
{
    if (!s_optical_direct_available || !s_irq_done) return ESP_ERR_INVALID_STATE;
    esp_err_t err=take_bus(0x44,50);
    if (err!=ESP_OK) return err;
    i2c_dev_t *dev=I2C_LL_GET_HW(0);
    if (i2c_ll_is_bus_busy(dev)) err=BOARD_I2C_ERR_BUSY;
    else {
        i2c_ll_disable_intr_mask(dev,DIRECT_EVENTS);
        i2c_ll_clear_intr_mask(dev,DIRECT_RAW_STATUS_MASK);
        i2c_ll_master_set_bus_timing(dev,&s_optical_timing);
        i2c_ll_master_set_fractional_divider(dev,0,0);
        i2c_ll_update(dev);
        s_direct_timing_selected=false;
        __atomic_store_n(&s_clock_reserved,true,__ATOMIC_RELEASE);
    }
    xSemaphoreGive(s_transfer_mutex);
    return err;
}

void IRAM_ATTR eye_clock_bus_release(bool reset)
{
    i2c_dev_t *dev=I2C_LL_GET_HW(0);
    i2c_ll_disable_intr_mask(dev,DIRECT_EVENTS);
    if (reset || i2c_ll_is_bus_busy(dev)) {
        i2c_ll_master_fsm_rst(dev);
        i2c_ll_txfifo_rst(dev);
        i2c_ll_rxfifo_rst(dev);
        i2c_ll_update(dev);
    }
    i2c_ll_clear_intr_mask(dev,DIRECT_RAW_STATUS_MASK);
    __atomic_store_n(&s_clock_reserved,false,__ATOMIC_RELEASE);
}

static esp_err_t optical_direct_transfer(uint8_t address,
    const uint8_t *tx, uint8_t tx_len, const i2c_ll_hw_cmd_t *commands, unsigned count,
    uint8_t *rx, uint8_t rx_len, int64_t *completed_us, const visit_request_t *visit)
{
    if (completed_us) *completed_us = 0;
    if (!s_optical_direct_available) return ESP_ERR_INVALID_STATE;
    esp_err_t err = take_bus(address, 0);
    if (err != ESP_OK) return err;

    i2c_dev_t *hw = I2C_LL_GET_HW(0);
    const int64_t start = esp_timer_get_time();
    if (visit && !s_direct_irq_wait) return finish(address,start,ESP_ERR_INVALID_STATE);
    /* All clients of the permanent I2C0 bus use s_transfer_mutex. IDF
     * reinstalls its device timing and event mask on the next stock call. */
    if (i2c_ll_is_bus_busy(hw)) return finish(address, start, BOARD_I2C_ERR_BUSY);
    if (!s_direct_timing_selected) {
        i2c_ll_disable_intr_mask(hw, DIRECT_EVENTS);
        i2c_ll_master_set_bus_timing(hw, &s_optical_timing);
        i2c_ll_master_set_fractional_divider(hw, 0, 0);
        s_direct_timing_selected = true;
    }
    i2c_ll_clear_intr_mask(hw, DIRECT_RAW_STATUS_MASK);
    i2c_ll_txfifo_rst(hw);
    i2c_ll_rxfifo_rst(hw);
    i2c_ll_write_txfifo(hw, tx, tx_len);
    for (unsigned i = 0; i < count; ++i)
        i2c_ll_master_write_cmd_reg(hw, commands[i], i);
    i2c_ll_update(hw);
    const int64_t launched = esp_timer_get_time();
    uint32_t pending;
    uint32_t blocked_us = 0;
    bool irq_received = false;
    int64_t observed_us = 0;
    if (s_direct_irq_wait) {
        (void)xSemaphoreTake(s_irq_done, 0);
        portENTER_CRITICAL(&s_irq_lock);
        s_irq_flags = 0;
        s_irq_completed_us = 0;
        if (visit) {
            s_visit.address = address;
            s_visit.previous_counter = visit->previous_counter;
            s_visit.next_mux = visit->next_mux;
            s_visit.result = (board_i2c_eye_visit_t){0};
            s_visit.active = true;
        }
        s_irq_active = true;
        i2c_ll_enable_intr_mask(hw, DIRECT_EVENTS);
        i2c_ll_start_trans(hw);
        portEXIT_CRITICAL(&s_irq_lock);
        const int64_t blocked_start = esp_timer_get_time();
        /* Completion wakes the task immediately; the tick timeout is only a
         * bounded escape for a lost interrupt, not the normal sample cadence. */
        (void)xSemaphoreTake(s_irq_done, pdMS_TO_TICKS(2));
        blocked_us = (uint32_t)(esp_timer_get_time() - blocked_start);
        portENTER_CRITICAL(&s_irq_lock);
        i2c_ll_disable_intr_mask(hw, DIRECT_EVENTS);
        irq_received = s_irq_flags != 0;
        pending = s_irq_flags | hw->int_raw.val;
        observed_us = s_irq_completed_us;
        if (visit) {
            *visit->out = s_visit.result;
            s_visit.active = false;
        }
        s_irq_active = false;
        portEXIT_CRITICAL(&s_irq_lock);
    } else {
    i2c_ll_start_trans(hw);
    /* Observe the peripheral before declaring a timeout after a preemption.
     * The hardware owns SCL and each bus wait is bounded independently. */
    while (true) {
        const bool elapsed = esp_timer_get_time() - launched >= DIRECT_TIMEOUT_US;
        pending = hw->int_raw.val;
        if (pending & DIRECT_FAULTS) break;
        if ((pending & I2C_LL_INTR_MST_COMPLETE) && !i2c_ll_is_bus_busy(hw)) break;
        if (elapsed) break;
    }
    }
    if (!observed_us) observed_us = esp_timer_get_time();

    err = ESP_ERR_TIMEOUT;
    if (pending & DIRECT_FAULTS) {
        if (pending & (I2C_LL_INTR_NACK | I2C_LL_INTR_ARBITRATION)) err = ESP_ERR_INVALID_RESPONSE;
    } else if ((pending & I2C_LL_INTR_MST_COMPLETE) && !i2c_ll_is_bus_busy(hw)) {
        uint32_t available = 0;
        i2c_ll_get_rxfifo_cnt(hw, &available);
        if (visit) {
            /* The ISR consumed RDATA before issuing the next START. A lost
             * interrupt cannot establish which stage completed on time. */
            if (irq_received) {
                err = visit->out->read_us && !available ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
                if (err == ESP_OK && visit->out->start_submitted)
                    visit->out->started_us = observed_us;
            }
        } else if (available == rx_len) {
            if (rx_len) i2c_ll_read_rxfifo(hw, rx, rx_len);
            err = ESP_OK;
            if (completed_us) *completed_us = observed_us;
        } else {
            err = ESP_ERR_INVALID_RESPONSE;
        }
    }

    const uint32_t elapsed = (uint32_t)(esp_timer_get_time() - launched);
    uint32_t completed_commands = 0;
    if (err != ESP_OK) {
        for (unsigned i = 0; i < count; ++i) {
            if (i2c_ll_master_is_cmd_done(hw, i)) completed_commands |= 1U << i;
        }
        s_direct_timing_selected = false;
        i2c_ll_master_fsm_rst(hw);
        i2c_ll_txfifo_rst(hw);
        i2c_ll_rxfifo_rst(hw);
        i2c_ll_update(hw);
    }
    i2c_ll_clear_intr_mask(hw, DIRECT_RAW_STATUS_MASK);
    portENTER_CRITICAL(&s_stats_lock);
    unsigned transactions = 1 + (visit && visit->out->start_submitted);
    s_stats.optical_direct_calls += transactions;
    if (visit && visit->out->read_us) ++s_stats.optical_chained_reads;
    if (transactions == 2) ++s_stats.optical_chained_starts;
    if (s_direct_irq_wait) {
        s_stats.optical_direct_irq_calls += transactions;
        s_stats.optical_direct_blocked_us += blocked_us;
        s_stats.optical_direct_irq_events += transactions - 1 + irq_received;
        if (!irq_received) ++s_stats.optical_direct_missed_irqs;
    }
    if (err != ESP_OK) {
        ++s_stats.optical_direct_errors;
        s_stats.optical_direct_last_fault_flags = pending;
        s_stats.optical_direct_last_command_done_mask = completed_commands;
        if (pending & (I2C_LL_INTR_TIMEOUT | I2C_LL_INTR_ST_TO))
            ++s_stats.optical_direct_hardware_timeouts;
        else if (err == ESP_ERR_TIMEOUT)
            ++s_stats.optical_direct_deadlines;
    }
    s_stats.optical_direct_total_us += elapsed;
    if (elapsed > s_stats.optical_direct_max_us) s_stats.optical_direct_max_us = elapsed;
    portEXIT_CRITICAL(&s_stats_lock);
    return finish(address, start, err);
}

bool board_i2c_optical_direct_available(void)
{
    return s_optical_direct_available;
}

esp_err_t board_i2c_optical_irq_wait(bool enabled)
{
    if (enabled && !s_irq_done) return ESP_ERR_INVALID_STATE;
    esp_err_t err = take_bus(0x44, 50);
    if (err != ESP_OK) return err;
    s_direct_irq_wait = enabled;
    xSemaphoreGive(s_transfer_mutex);
    return ESP_OK;
}

static bool recover_optical_read(uint8_t address)
{
    if (begin(address, 0) != ESP_OK) return false;
    const int64_t start = esp_timer_get_time();
    esp_err_t err = ESP_OK;
    if (!gpio_get_level(BOARD_I2C_SDA_GPIO) || !gpio_get_level(BOARD_I2C_SCL_GPIO) ||
        i2c_ll_is_bus_busy(I2C_LL_GET_HW(0))) err = i2c_master_bus_reset(s_bus);
    /* A reset may succeed while a sensor still holds a wire low. Do not
     * attempt another transaction until both lines and the controller are idle. */
    if (err == ESP_OK && (!gpio_get_level(BOARD_I2C_SDA_GPIO) ||
        !gpio_get_level(BOARD_I2C_SCL_GPIO) || i2c_ll_is_bus_busy(I2C_LL_GET_HW(0))))
        err = ESP_ERR_TIMEOUT;
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_stats_lock);
        ++s_stats.optical_direct_read_retries;
        portEXIT_CRITICAL(&s_stats_lock);
    }
    return finish(address, start, err) == ESP_OK;
}

static esp_err_t direct_read(uint8_t address, uint8_t command, uint8_t *data,
    uint8_t size, int64_t *completed_us, const visit_request_t *visit)
{
    if (completed_us) *completed_us = 0;
    if ((address != 0x40 && address != 0x41 && address != 0x44 && address != 0x45) ||
        !data || size < 1 || size > ADS122_RDATA_BYTES) return ESP_ERR_INVALID_ARG;
    const uint8_t tx[] = {address << 1, command, (address << 1) | 1};
    i2c_ll_hw_cmd_t commands[7] = {
        {.op_code = I2C_LL_CMD_RESTART},
        {.op_code = I2C_LL_CMD_WRITE, .byte_num = 2, .ack_en = 1},
        {.op_code = I2C_LL_CMD_RESTART},
        {.op_code = I2C_LL_CMD_WRITE, .byte_num = 1, .ack_en = 1},
    };
    unsigned count = 4;
    if (size > 1) commands[count++] = (i2c_ll_hw_cmd_t){.op_code = I2C_LL_CMD_READ, .byte_num = size - 1};
    commands[count++] = (i2c_ll_hw_cmd_t){.op_code = I2C_LL_CMD_READ, .byte_num = 1, .ack_val = 1};
    commands[count++] = (i2c_ll_hw_cmd_t){.op_code = I2C_LL_CMD_STOP};
    esp_err_t err = optical_direct_transfer(address, tx, sizeof(tx), commands, count, data, size, completed_us, visit);
    /* Reissuing RDATA reloads the same single-shot result. START and MUX
     * writes have side effects and cannot use this recovery. The caller
     * still checks the ADC counter and uses the real read completion time. */
    if (err == ESP_ERR_TIMEOUT && address >= 0x44 && command == ADS122_RDATA
        && !(visit && visit->out->start_submitted) && recover_optical_read(address))
        err = optical_direct_transfer(address, tx, sizeof(tx), commands, count, data, size, completed_us, visit);
    return err;
}

esp_err_t board_i2c_direct_read_timed(uint8_t address, uint8_t command,
    uint8_t *data, uint8_t size, int64_t *completed_us)
{ return direct_read(address,command,data,size,completed_us,NULL); }

esp_err_t board_i2c_optical_visit(uint8_t address, uint8_t previous_counter,
    uint8_t next_mux, board_i2c_eye_visit_t *result)
{
    if (!result) return ESP_ERR_INVALID_ARG;
    *result = (board_i2c_eye_visit_t){0};
    if ((address != 0x44 && address != 0x45) || (next_mux & 0xcf) != ADS122_REG0(0)
        || ADS122_RDATA_BYTES != sizeof(result->data)) return ESP_ERR_INVALID_ARG;
    const visit_request_t visit = {previous_counter,next_mux,result};
    return direct_read(address,ADS122_RDATA,result->data,sizeof(result->data),NULL,&visit);
}

esp_err_t board_i2c_optical_direct_start_timed(uint8_t address, uint8_t mux, int64_t *completed_us)
{
    if (completed_us) *completed_us = 0;
    if (address != 0x44 && address != 0x45) return ESP_ERR_INVALID_ARG;
    const uint8_t tx[] = {address << 1, ADS122_WREG(0), mux, address << 1, ADS122_START};
    return optical_direct_transfer(address, tx, sizeof(tx), s_start_commands,
        sizeof(s_start_commands) / sizeof(s_start_commands[0]), NULL, 0, completed_us,NULL);
}
esp_err_t board_i2c_direct_read(uint8_t address, uint8_t command, uint8_t *data, uint8_t size)
{
    if (__atomic_load_n(&s_clock_reserved,__ATOMIC_ACQUIRE) && (address==0x40 || address==0x41))
        return eye_clock_aux_read(address,command,data,size,-1);
    return board_i2c_direct_read_timed(address,command,data,size,NULL);
}
esp_err_t board_i2c_optical_direct_start(uint8_t address, uint8_t mux)
{ return board_i2c_optical_direct_start_timed(address,mux,NULL); }
#else
esp_err_t board_i2c_optical_visit(uint8_t address, uint8_t previous_counter,
    uint8_t next_mux, board_i2c_eye_visit_t *result)
{
    (void)address; (void)previous_counter; (void)next_mux;
    if (result) *result = (board_i2c_eye_visit_t){0};
    return ESP_ERR_INVALID_STATE;
}
bool board_i2c_optical_direct_available(void) { return false; }
esp_err_t board_i2c_optical_irq_wait(bool enabled)
{ return enabled ? ESP_ERR_INVALID_STATE : ESP_OK; }
esp_err_t board_i2c_direct_read(uint8_t address, uint8_t command, uint8_t *data, uint8_t size)
{
    (void)address; (void)command; (void)data; (void)size; return ESP_ERR_INVALID_STATE;
}
esp_err_t board_i2c_optical_direct_start(uint8_t address, uint8_t mux)
{
    (void)address; (void)mux; return ESP_ERR_INVALID_STATE;
}
esp_err_t board_i2c_direct_read_timed(uint8_t address, uint8_t command,
    uint8_t *data, uint8_t size, int64_t *completed_us)
{
    if (completed_us) *completed_us = 0;
    return board_i2c_direct_read(address,command,data,size);
}
esp_err_t board_i2c_optical_direct_start_timed(uint8_t address, uint8_t mux, int64_t *completed_us)
{
    if (completed_us) *completed_us = 0;
    return board_i2c_optical_direct_start(address,mux);
}
#endif
