/* Production arbitration with host doubles; live contention is checked separately. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
typedef int esp_err_t, gpio_num_t, portMUX_TYPE;
typedef void *i2c_master_bus_handle_t, *i2c_master_dev_handle_t, *SemaphoreHandle_t;
enum {ESP_OK,ESP_FAIL,ESP_ERR_INVALID_STATE,ESP_ERR_NO_MEM,ESP_ERR_TIMEOUT};
#define GPIO_NUM_17 17
#define GPIO_NUM_18 18
#define I2C_NUM_0 0
#define I2C_CLK_SRC_DEFAULT 0
#define pdTRUE 1
#define pdMS_TO_TICKS(x) (x)
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
typedef struct {int i2c_port,sda_io_num,scl_io_num,clk_source,glitch_ignore_cnt;
    struct {bool enable_internal_pullup;} flags;} i2c_master_bus_config_t;
typedef struct {unsigned device_address;} i2c_device_config_t;
typedef struct {int command;struct{bool ack_check;uint8_t *data;size_t total_bytes;}write;} i2c_operation_job_t;
enum {I2C_MASTER_CMD_START,I2C_MASTER_CMD_WRITE,I2C_MASTER_CMD_STOP};
esp_err_t i2c_master_execute_defined_operations(i2c_master_dev_handle_t d,i2c_operation_job_t *o,size_t n,int t);
static int64_t clock_us;
static unsigned wait_us, transfer_us=400, driver_calls, releases;
static bool allow_lock=true, held;
static esp_err_t driver_error=ESP_OK;
int64_t esp_timer_get_time(void){return clock_us;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)1;}
void vSemaphoreDelete(SemaphoreHandle_t s){assert(s==(void *)1);}
int xSemaphoreTake(SemaphoreHandle_t s,unsigned ticks){assert(s && ticks==50 && !held);
    clock_us+=wait_us;held=allow_lock;return allow_lock;}
int xSemaphoreGive(SemaphoreHandle_t s){assert(s && held);held=false;++releases;return 1;}
int gpio_get_level(int pin){assert(pin==17 || pin==18);return pin==18;}
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *c,i2c_master_bus_handle_t *out)
{assert(c->sda_io_num==17 && c->scl_io_num==18 && !c->flags.enable_internal_pullup);*out=(void *)2;return ESP_OK;}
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
    puts("PASS paired writes: five operations, ACK checked, repeated START, one driver submission, mutex and error propagation");
    puts("PASS shared-bus mutex: separate lock/driver timeout, no transfer on failed lock, release on errors, recovery and diagnostics");
    return 0;
}
