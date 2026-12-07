/* Production arbitration with host doubles; live contention is checked separately. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t, gpio_num_t, portMUX_TYPE, BaseType_t, StaticSemaphore_t;
typedef void *i2c_master_bus_handle_t, *i2c_master_dev_handle_t, *SemaphoreHandle_t;
enum {ESP_OK,ESP_FAIL,ESP_ERR_INVALID_STATE,ESP_ERR_NO_MEM,ESP_ERR_TIMEOUT,ESP_ERR_INVALID_RESPONSE,
      ESP_ERR_INVALID_ARG,ESP_ERR_NOT_SUPPORTED};
#define CONFIG_IDF_TARGET_ESP32S3 1
#define GPIO_NUM_17 17
#define GPIO_NUM_18 18
#define I2C_NUM_0 0
#define I2C_CLK_SRC_DEFAULT 0
#define pdTRUE 1
#define pdFALSE 0
#define IRAM_ATTR
#define DRAM_ATTR
#define pdMS_TO_TICKS(x) (x)
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portENTER_CRITICAL_ISR(x) ((void)(x))
#define portEXIT_CRITICAL_ISR(x) ((void)(x))
#define portYIELD_FROM_ISR() (++irq_yields)
typedef struct {int i2c_port,sda_io_num,scl_io_num,clk_source,glitch_ignore_cnt,intr_priority;
    struct {bool enable_internal_pullup;} flags;} i2c_master_bus_config_t;
typedef struct {unsigned device_address;} i2c_device_config_t;
typedef struct {int command;struct{bool ack_check;uint8_t *data;size_t total_bytes;}write;} i2c_operation_job_t;
enum {I2C_MASTER_CMD_START,I2C_MASTER_CMD_WRITE,I2C_MASTER_CMD_STOP};
esp_err_t i2c_master_execute_defined_operations(i2c_master_dev_handle_t d,i2c_operation_job_t *o,size_t n,int t);
static int64_t clock_us;
static unsigned wait_us, transfer_us=400, driver_calls, releases;
static bool allow_lock=true, held;
static bool s_clock_reserved;
static unsigned paced_completions;
static uint8_t paced_data;
static esp_err_t driver_error=ESP_OK;
typedef struct { uint32_t frequency, tout, scl_low; } i2c_hal_clk_config_t;
typedef struct { unsigned op_code, byte_num, ack_en, ack_val; } i2c_ll_hw_cmd_t;
typedef struct {
    struct { uint32_t val; } int_raw;
    bool busy, interrupt_disabled;
    uint32_t interrupt_mask;
    uint8_t tx[8], tx_count, rx_count;
    i2c_ll_hw_cmd_t commands[8];
} i2c_dev_t;
enum {
    SOC_MOD_CLK_XTAL, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED,
    I2C_LL_CMD_RESTART, I2C_LL_CMD_WRITE, I2C_LL_CMD_READ, I2C_LL_CMD_STOP,
};
#define I2C_LL_INTR_NACK (1U << 10)
#define I2C_LL_INTR_TIMEOUT (1U << 8)
#define I2C_LL_INTR_MST_COMPLETE (1U << 7)
#define I2C_LL_INTR_ARBITRATION (1U << 5)
#define I2C_LL_INTR_ST_TO (1U << 13)
#define I2C_LL_SCL_WAIT_US_VAL_DEFAULT 2000
#define I2C_LL_MASTER_EVENT_INTR (I2C_LL_INTR_NACK | I2C_LL_INTR_TIMEOUT | I2C_LL_INTR_MST_COMPLETE | I2C_LL_INTR_ARBITRATION)
static i2c_dev_t hardware;
#define I2C_LL_GET_HW(port) (&hardware)
static uint32_t next_event, reset_count, timing_writes;
static unsigned recovery_calls;
static bool allow_bus_recovery;
static bool release_recovered_lines = true;
static int line_sda, line_scl = 1;
static uint8_t reply_size;
static int64_t completes_at;
static unsigned preempt_in_polls;
static bool irq_token, lose_irq, early_irq, event_delivered;
static unsigned irq_yields, irq_blocked_us, polled_us;
static unsigned resume_delay_us;
static struct { uint32_t event; uint8_t rx_size, first_byte; } script[2];
static unsigned script_length, script_index;
static uint8_t fifo_first_byte=0xa5;
bool dumbo_i2c_irq_dispatch(i2c_master_bus_handle_t bus);
bool dumbo_i2c_irq_hook_available(void) { return true; }
static void service_hardware(void)
{
    if (hardware.busy && next_event && !event_delivered && clock_us >= completes_at) {
        event_delivered = true;
        hardware.int_raw.val = next_event;
        hardware.rx_count = reply_size;
        if (next_event == I2C_LL_INTR_MST_COMPLETE) hardware.busy = false;
        if (!lose_irq && (hardware.int_raw.val & hardware.interrupt_mask))
            assert(dumbo_i2c_irq_dispatch((void *)2));
    }
}
int64_t esp_timer_get_time(void)
{
    if (hardware.busy) {
        ++clock_us; ++polled_us;
        if (preempt_in_polls && !--preempt_in_polls) clock_us += 1200;
    }
    service_hardware();
    return clock_us;
}
esp_err_t esp_clk_tree_src_get_freq_hz(int source, int precision, uint32_t *hz)
{
    assert(source == SOC_MOD_CLK_XTAL && precision == ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED);
    *hz = 40000000;
    return ESP_OK;
}
void i2c_ll_master_cal_bus_clk(uint32_t source, uint32_t speed, i2c_hal_clk_config_t *t)
{
    assert(source == 40000000 && speed == 400000);
    t->frequency = speed;
    t->scl_low = 50;
}
uint32_t i2c_ll_calculate_timeout_us_to_reg_val(uint32_t source, uint32_t wait)
{
    assert(source == 40000000 && wait == 2000);
    return 17;
}
bool i2c_ll_is_bus_busy(i2c_dev_t *hw) { return hw->busy; }
void i2c_ll_disable_intr_mask(i2c_dev_t *hw, uint32_t mask)
{
    assert((held || s_clock_reserved) && (mask & I2C_LL_INTR_MST_COMPLETE));
    hw->interrupt_disabled = true;
    hw->interrupt_mask &= ~mask;
}
void i2c_ll_enable_intr_mask(i2c_dev_t *hw, uint32_t mask)
{ assert(held || s_clock_reserved); hw->interrupt_mask |= mask; hw->interrupt_disabled = false; }
void i2c_ll_get_intr_mask(i2c_dev_t *hw, uint32_t *mask)
{ *mask = hw->int_raw.val & hw->interrupt_mask; }
void i2c_ll_clear_intr_mask(i2c_dev_t *hw, uint32_t mask) { hw->int_raw.val &= ~mask; }
void i2c_ll_master_set_bus_timing(i2c_dev_t *hw, const i2c_hal_clk_config_t *t)
{
    assert(hw == &hardware && held && t->frequency == 400000 && t->tout == 17 && t->scl_low == 52);
    ++timing_writes;
}
void i2c_ll_master_set_fractional_divider(i2c_dev_t *hw, int a, int b)
{ assert(hw == &hardware && !a && !b); }
void i2c_ll_txfifo_rst(i2c_dev_t *hw) { hw->tx_count = 0; }
void i2c_ll_rxfifo_rst(i2c_dev_t *hw) { hw->rx_count = 0; }
void i2c_ll_write_txfifo(i2c_dev_t *hw, const uint8_t *bytes, uint8_t count)
{
    assert(count <= sizeof(hw->tx));
    memcpy(hw->tx, bytes, count);
    hw->tx_count = count;
}
void i2c_ll_master_write_cmd_reg(i2c_dev_t *hw, i2c_ll_hw_cmd_t command, int index)
{ assert(index < 8); hw->commands[index] = command; }
bool i2c_ll_master_is_cmd_done(i2c_dev_t *hw, int index)
{ assert(hw == &hardware && index < 8); return next_event != 0 && index < 3; }
void i2c_ll_update(i2c_dev_t *hw) { assert(hw == &hardware && (held || s_clock_reserved)); }
void i2c_ll_start_trans(i2c_dev_t *hw)
{
    assert((held || s_clock_reserved) && !hw->busy && !hw->int_raw.val);
    hw->busy = true;
    event_delivered = false;
    if (script_index<script_length) {
        next_event=script[script_index].event;
        reply_size=script[script_index].rx_size;
        fifo_first_byte=script[script_index++].first_byte;
    }
    completes_at = clock_us + (early_irq ? 0 : 160);
    if (early_irq) service_hardware();
}
void i2c_ll_get_rxfifo_cnt(i2c_dev_t *hw, uint32_t *count) { *count = hw->rx_count; }
void i2c_ll_read_rxfifo(i2c_dev_t *hw, uint8_t *bytes, uint8_t count)
{
    assert(count == hw->rx_count);
    memset(bytes, 0xa5, count);
    bytes[0]=fifo_first_byte;
    hw->rx_count=0;
}
void i2c_ll_master_fsm_rst(i2c_dev_t *hw) { hw->busy = false; ++reset_count; }
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)1;}
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *s)
{ assert(s); irq_token=false; return (void *)4; }
void vSemaphoreDelete(SemaphoreHandle_t s){assert(s==(void *)1);}
int xSemaphoreTake(SemaphoreHandle_t s,unsigned ticks)
{
    if (s == (void *)4) {
        assert(held && (ticks == 0 || ticks == 2));
        if (!irq_token && ticks) {
            int64_t start=clock_us;
            while (!irq_token && next_event && !lose_irq && !event_delivered) {
                clock_us=completes_at; service_hardware();
            }
            if (!irq_token) { clock_us=start+ticks*1000; service_hardware(); }
            irq_blocked_us+=(unsigned)(clock_us-start);
        }
        bool token=irq_token; irq_token=false;
        if (token) clock_us+=resume_delay_us;
        return token;
    }
    assert(s==(void *)1 && (ticks==50 || ticks==0) && !held);
    clock_us+=wait_us;held=allow_lock;return allow_lock;
}
int xSemaphoreGive(SemaphoreHandle_t s){assert(s && held);held=false;++releases;return 1;}
int xSemaphoreGiveFromISR(SemaphoreHandle_t s,BaseType_t *woken)
{ assert(s==(void *)4 && held && !irq_token); irq_token=true; *woken=pdTRUE; return pdTRUE; }
int gpio_get_level(int pin){assert(pin==17 || pin==18);return pin==17?line_sda:line_scl;}
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *c,i2c_master_bus_handle_t *out)
{assert(c->sda_io_num==17 && c->scl_io_num==18 && c->intr_priority==2 && !c->flags.enable_internal_pullup);*out=(void *)2;return ESP_OK;}
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t bus)
{
    assert(bus==(void *)2 && held && !hardware.busy);
    ++recovery_calls;
    if (!allow_bus_recovery) return ESP_FAIL;
    if (release_recovered_lines) line_sda = line_scl = 1;
    next_event=I2C_LL_INTR_MST_COMPLETE;
    return ESP_OK;
}
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t d,const uint8_t *data,size_t n,int timeout)
{assert(held && d && data && n && timeout==50);clock_us+=transfer_us;++driver_calls;return driver_error;}
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t d,const uint8_t *tx,size_t n,uint8_t *rx,size_t m,int timeout)
{assert(rx && m);return i2c_master_transmit(d,tx,n,timeout);}
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus,const i2c_device_config_t *c,i2c_master_dev_handle_t *out)
{assert(held && bus && c->device_address==0x44);*out=(void *)3;return ESP_OK;}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t d){assert(held && d);return ESP_OK;}
esp_err_t i2c_master_probe(i2c_master_bus_handle_t bus,uint16_t address,int timeout)
{assert(held && bus && address==0x44 && timeout==50);return ESP_OK;}
esp_err_t i2c_master_execute_defined_operations(i2c_master_dev_handle_t d,i2c_operation_job_t *o,size_t n,int t)
{
    assert(n==5 && o[0].command==I2C_MASTER_CMD_START && o[1].command==I2C_MASTER_CMD_WRITE);
    assert(o[2].command==I2C_MASTER_CMD_START && o[3].command==I2C_MASTER_CMD_WRITE && o[4].command==I2C_MASTER_CMD_STOP);
    assert(o[1].write.ack_check && o[3].write.ack_check && o[1].write.total_bytes==2 && o[3].write.total_bytes==1);
    assert(o[1].write.data[0]==0x40 && o[1].write.data[1]==0x81 && o[3].write.data[0]==8);
    return i2c_master_transmit(d,o[1].write.data,2,t);
}
#include "../main/board_i2c.c"
void eye_clock_bus_done(esp_err_t error,const uint8_t data[4],unsigned size,int64_t when,uint32_t flags)
{
    assert(error==ESP_OK && size==4 && when==completes_at && flags==I2C_LL_INTR_MST_COMPLETE);
    ++paced_completions; paced_data=data[0];
}
esp_err_t eye_clock_aux_read(uint8_t address,uint8_t cmd,uint8_t *data,uint8_t size,int required)
{
    assert(address==0x40 && cmd==2 && size==2 && required==-1);
    data[0]=0x12; data[1]=0x34; return ESP_OK;
}

int main(void)
{
    uint8_t byte=0,rx=0;board_i2c_snapshot_t status;
    assert(board_i2c_transmit((void *)3,0x44,&byte,1,50)==ESP_ERR_INVALID_STATE);
    assert(board_i2c_init()==ESP_OK && board_i2c_init()==ESP_OK);
    wait_us=1200;
    assert(board_i2c_transmit((void *)3,0x44,&byte,1,50)==ESP_OK && !held);
    allow_lock=false;wait_us=50000;
    assert(board_i2c_transmit((void *)3,0x44,&byte,1,50)==BOARD_I2C_ERR_BUSY && driver_calls==1);
    board_i2c_get(&status);
    assert(status.last_error==BOARD_I2C_ERR_BUSY && status.transfer_errors==0);
    allow_lock=true;wait_us=200;driver_error=ESP_ERR_TIMEOUT;transfer_us=50000;
    assert(board_i2c_transmit_receive((void *)3,0x45,&byte,1,&rx,1,50)==ESP_ERR_TIMEOUT && !held);
    board_i2c_get(&status);
    assert(status.calls==3 && status.lock_timeouts==1 && status.transfer_timeouts==1 && status.transfer_errors==1);
    assert(status.max_wait_us==50000 && status.max_transfer_us==50000 && status.last_fault_address==0x45);
    assert(status.fault_sda==0 && status.fault_scl==1 && releases==2);
    driver_error=ESP_OK;transfer_us=400;
    assert(board_i2c_transmit_receive((void *)3,0x40,&byte,1,&rx,1,50)==ESP_OK && !held);
    assert(driver_calls==3 && releases==3);
    i2c_master_dev_handle_t device;
    i2c_device_config_t config={.device_address=0x44};
    assert(board_i2c_add_device(&config,&device)==ESP_OK && !held);
    assert(board_i2c_probe(0x44,50)==ESP_OK && !held);
    assert(board_i2c_remove_device(device,0x44)==ESP_OK && !held);
    const uint8_t mux[]={0x40,0x81},start=8;
    unsigned calls=driver_calls;
    assert(board_i2c_transmit_pair(device,0x44,mux,2,&start,1,50)==ESP_OK && driver_calls==calls+1 && !held);
    driver_error=ESP_FAIL;
    assert(board_i2c_transmit_pair(device,0x44,mux,2,&start,1,50)==ESP_FAIL && !held);
    allow_lock=false;calls=driver_calls;
    assert(board_i2c_transmit_pair(device,0x44,mux,2,&start,1,50)==BOARD_I2C_ERR_BUSY && calls==driver_calls);
    allow_lock=true;
    wait_us=0;
    assert(board_i2c_optical_direct_available());
    next_event=I2C_LL_INTR_MST_COMPLETE;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_OK && !held);
    const uint8_t expected_start[]={0x88,0x40,0x91,0x88,0x08};
    assert(hardware.tx_count==sizeof(expected_start) && !memcmp(hardware.tx,expected_start,sizeof(expected_start)));
    assert(hardware.commands[1].ack_en && hardware.commands[3].ack_en && hardware.commands[4].op_code==I2C_LL_CMD_STOP);
    uint8_t raw[ADS122_RDATA_BYTES]={0};
    reply_size=sizeof(raw);
    assert(board_i2c_direct_read(0x45,ADS122_RDATA,raw,sizeof(raw))==ESP_OK && raw[0]==0xa5 && !held);
    assert(timing_writes==1);
    const uint8_t expected_read[]={0x8a,0x10,0x8b};
    assert(hardware.tx_count==sizeof(expected_read) && !memcmp(hardware.tx,expected_read,sizeof(expected_read)));
    assert(hardware.commands[4].byte_num==sizeof(raw)-1 && !hardware.commands[4].ack_val);
    assert(hardware.commands[5].byte_num==1 && hardware.commands[5].ack_val && hardware.commands[6].op_code==I2C_LL_CMD_STOP);
    preempt_in_polls=2;
    assert(board_i2c_direct_read(0x45,ADS122_RDATA,raw,sizeof(raw))==ESP_OK && !held);
    --reply_size;
    assert(board_i2c_direct_read(0x45,ADS122_RDATA,raw,sizeof(raw))==ESP_ERR_INVALID_RESPONSE && !held);
    next_event=I2C_LL_INTR_NACK;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_ERR_INVALID_RESPONSE && !held);
    next_event=I2C_LL_INTR_TIMEOUT;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_ERR_TIMEOUT && !held);
    next_event=0;
    assert(board_i2c_direct_read(0x44,ADS122_RDATA,raw,sizeof(raw))==ESP_ERR_TIMEOUT && !held && !hardware.busy);
    assert(reset_count==4 && !hardware.int_raw.val);
    board_i2c_get(&status);
    assert(status.optical_direct_calls==7 && status.optical_direct_errors==4);
    assert(status.optical_direct_hardware_timeouts==1 && status.optical_direct_deadlines==1);
    assert(status.optical_direct_init_error==ESP_OK);
    assert(status.optical_direct_last_fault_flags==0 && status.optical_direct_max_us>=1200);
    next_event=I2C_LL_INTR_MST_COMPLETE; reply_size=1;
    assert(board_i2c_direct_read(0x44,ADS122_RREG(0),raw,1)==ESP_OK && !held);
    assert(hardware.commands[4].byte_num==1 && hardware.commands[4].ack_val && hardware.commands[5].op_code==I2C_LL_CMD_STOP);
    reply_size=2;
    assert(board_i2c_direct_read(0x40,2,raw,2)==ESP_OK && !held);
    assert(hardware.tx[0]==0x80 && hardware.tx[1]==2 && hardware.tx[2]==0x81);
    assert(board_i2c_direct_read(0x42,0,raw,2)==ESP_ERR_INVALID_ARG && !held);
    driver_error=ESP_OK;
    assert(board_i2c_transmit(device,0x44,&byte,1,50)==ESP_OK && !held);
    const uint32_t prior_timing_writes=timing_writes;
    assert(board_i2c_direct_read(0x40,2,raw,2)==ESP_OK && !held && timing_writes==prior_timing_writes+1);
    allow_bus_recovery=true;
    unsigned recoveries_before=recovery_calls;
    next_event=0;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_ERR_TIMEOUT && recovery_calls==recoveries_before);
    reply_size=sizeof(raw);
    assert(board_i2c_direct_read(0x44,ADS122_RDATA,raw,sizeof(raw))==ESP_OK && !held);
    board_i2c_get(&status);
    assert(status.optical_direct_read_retries==1 && recovery_calls==recoveries_before+1);
    /* A successful controller reset does not prove a slave released SDA/SCL. */
    release_recovered_lines=false;
    for (unsigned pin=0;pin<2;++pin) {
        line_sda=pin!=0; line_scl=pin!=1;
        unsigned before_calls=status.optical_direct_calls;
        unsigned before_retries=status.optical_direct_read_retries;
        next_event=0;
        assert(board_i2c_direct_read(0x44,ADS122_RDATA,raw,sizeof(raw))==ESP_ERR_TIMEOUT && !held);
        board_i2c_get(&status);
        assert(status.optical_direct_calls==before_calls+1 && status.optical_direct_read_retries==before_retries);
    }
    /* Real completion path, including completion before the task blocks. */
    line_sda=line_scl=1; release_recovered_lines=true;
    next_event=I2C_LL_INTR_MST_COMPLETE; reply_size=sizeof(raw);
    assert(!dumbo_i2c_irq_dispatch((void *)2));
    assert(board_i2c_optical_irq_wait(true)==ESP_OK);
    unsigned before_poll=polled_us, before_block=irq_blocked_us;
    assert(board_i2c_direct_read(0x44,ADS122_RDATA,raw,sizeof(raw))==ESP_OK && !held);
    assert(irq_blocked_us-before_block>=150 && polled_us-before_poll<5 && irq_yields==1);
    assert(!s_irq_active && hardware.interrupt_disabled && !hardware.int_raw.val);
    assert(!dumbo_i2c_irq_dispatch((void *)2) && !dumbo_i2c_irq_dispatch((void *)9));
    resume_delay_us=250;
    int64_t actual_completion;
    assert(board_i2c_direct_read_timed(0x44,ADS122_RDATA,raw,sizeof(raw),&actual_completion)==ESP_OK);
    assert(actual_completion==completes_at && clock_us-actual_completion==250);
    resume_delay_us=0;
    early_irq=true; reply_size=0; before_block=irq_blocked_us;
    assert(board_i2c_optical_direct_start(0x45,0x91)==ESP_OK && !held);
    assert(irq_blocked_us==before_block && irq_yields==3 && !irq_token);
    early_irq=false;
    next_event=I2C_LL_INTR_NACK;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_ERR_INVALID_RESPONSE && !held);
    next_event=I2C_LL_INTR_TIMEOUT;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_ERR_TIMEOUT && !held);
    next_event=0;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_ERR_TIMEOUT && !held);
    lose_irq=true; next_event=I2C_LL_INTR_MST_COMPLETE;
    assert(board_i2c_optical_direct_start(0x44,0x91)==ESP_OK && !held);
    board_i2c_get(&status);
    assert(status.optical_direct_irq_calls==7 && status.optical_direct_irq_events==5);
    assert(status.optical_direct_missed_irqs==2 && status.optical_direct_blocked_us>=4000);
    lose_irq=false;
    assert(board_i2c_optical_irq_wait(false)==ESP_OK);
    assert(board_i2c_transmit(device,0x44,&byte,1,50)==ESP_OK && !held);
    reply_size=sizeof(raw);
    assert(board_i2c_direct_read(0x44,ADS122_RDATA,raw,sizeof(raw))==ESP_OK && !held);
    board_i2c_get(&status); assert(status.optical_direct_irq_calls==7 && !irq_token);
    next_event=I2C_LL_INTR_NACK; actual_completion=123;
    assert(board_i2c_optical_direct_start_timed(0x44,0x91,&actual_completion)==ESP_ERR_INVALID_RESPONSE);
    assert(actual_completion==0);
    assert(board_i2c_optical_irq_wait(true)==ESP_OK);
    board_i2c_eye_visit_t visit;
    for (unsigned i=0;i<5;++i) {
        /* Includes valid counter wrap, stale and skipped counters, short
         * FIFO and a NACK after the next START has already been submitted. */
        uint8_t c=i==1?255:i==2?3:0;
        script[0].event=I2C_LL_INTR_MST_COMPLETE;
        script[0].rx_size=i==3?3:4; script[0].first_byte=c;
        script[1].event=i==4?I2C_LL_INTR_NACK:I2C_LL_INTR_MST_COMPLETE;
        script[1].rx_size=0; script_length=2; script_index=0;
        unsigned yields=irq_yields;resume_delay_us=250;
        esp_err_t err=board_i2c_optical_visit(0x45,255,ADS122_REG0(2),&visit);
        assert(err==(i>=3?ESP_ERR_INVALID_RESPONSE:ESP_OK));
        assert(irq_yields==yields+1 && !held && !s_irq_active && !s_visit.active);
        assert(visit.start_submitted==(i==0 || i==4));
        assert(script_index==(visit.start_submitted?2:1));
        assert((visit.read_us!=0)==(i!=3) && (visit.started_us!=0)==(i==0));
        if (i!=3) assert(visit.data[0]==c && visit.data[3]==0xa5);
        if (i==0) {
            assert(visit.started_us-visit.read_us==160 && clock_us-visit.started_us==250);
            assert(hardware.tx_count==5 && hardware.tx[0]==0x8a && hardware.tx[2]==ADS122_REG0(2));
        }
    }
    /* Once the second transfer starts, a missing completion must never replay it. */
    script[0].event=I2C_LL_INTR_MST_COMPLETE; script[0].rx_size=4;script[0].first_byte=0;
    script[1].event=0;script_index=0;resume_delay_us=0;
    unsigned recovery_before=recovery_calls;
    assert(board_i2c_optical_visit(0x44,255,ADS122_REG0(1),&visit)==ESP_ERR_TIMEOUT);
    assert(visit.start_submitted && visit.read_us && !visit.started_us && recovery_before==recovery_calls);
    assert(board_i2c_optical_irq_wait(false)==ESP_OK);
    assert(board_i2c_optical_visit(0x44,1,ADS122_REG0(1),&visit)==ESP_ERR_INVALID_STATE);
    puts("PASS chained IRQ: validate actual counter (including wrap) before MUX/START; stale/skip/short FIFO never advance; no replay after side effects");
    script_length=script_index=0;
    assert(eye_clock_bus_claim()==ESP_OK && !held && s_clock_reserved);
    assert(board_i2c_probe(0x44,50)==BOARD_I2C_ERR_BUSY && !held);
    assert(board_i2c_direct_read(0x40,2,raw,2)==ESP_OK && raw[0]==0x12 && raw[1]==0x34);
    next_event=I2C_LL_INTR_MST_COMPLETE;reply_size=4;fifo_first_byte=0x62;
    eye_clock_bus_read(0x44,ADS122_RDATA,4);clock_us=completes_at;service_hardware();
    assert(paced_completions==1 && paced_data==0x62);
    eye_clock_bus_release(false);
    assert(!s_clock_reserved && board_i2c_probe(0x44,50)==ESP_OK);
    puts("PASS hardware-clock ownership: stock transactions excluded, INA reads serviced, normal driver regains bus");
    puts("PASS observed completion timestamp survives 250 us wake delay; failures publish no valid completion");
    puts("PASS IRQ completion: task blocks, early completion retained, NACK/timeout/missing IRQ bounded, normal driver restored");
    puts("PASS direct I2C0 FIFO sequence, completed transfer after preemption, bounded timeout and driver recovery");
    puts("PASS paired writes: five operations, ACK checked, repeated START, one driver submission, mutex and error propagation");
    puts("PASS shared-bus mutex: separate lock/driver timeout, no transfer on failed lock, release on errors, recovery and diagnostics");
    return 0;
}
