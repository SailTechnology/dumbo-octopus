#include "board_i2c.h"
#include "board_config.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static i2c_master_bus_handle_t s_bus;
static SemaphoreHandle_t s_transfer_mutex;
static portMUX_TYPE s_stats_lock = portMUX_INITIALIZER_UNLOCKED;
static board_i2c_snapshot_t s_stats;

esp_err_t board_i2c_init(void)
{
    if (s_bus) return ESP_OK;
    const i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_0, .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO, .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = false,
    };
    s_transfer_mutex=xSemaphoreCreateMutex();
    if(!s_transfer_mutex)return ESP_ERR_NO_MEM;
    esp_err_t err=i2c_new_master_bus(&config, &s_bus);
    if(err!=ESP_OK){vSemaphoreDelete(s_transfer_mutex);s_transfer_mutex=NULL;}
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
static esp_err_t begin(uint8_t address, int timeout_ms)
{
    if(!s_transfer_mutex || timeout_ms<0)return ESP_ERR_INVALID_STATE;
    int64_t start=esp_timer_get_time();
    int acquired=xSemaphoreTake(s_transfer_mutex,pdMS_TO_TICKS(timeout_ms));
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
