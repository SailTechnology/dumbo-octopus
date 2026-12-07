/* Production power task with host doubles: no ADC, I2C or actuator access. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE, ESP_ERR_INVALID_RESPONSE, ESP_ERR_NO_MEM, ESP_ERR_TIMEOUT };
typedef int portMUX_TYPE;
typedef unsigned TickType_t;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define pdMS_TO_TICKS(x) (x)
#define pdPASS 1
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
typedef void *i2c_master_bus_handle_t;
typedef void *i2c_master_dev_handle_t;
typedef void *adc_oneshot_unit_handle_t;
typedef void *adc_cali_handle_t;
typedef int adc_channel_t;
enum { I2C_ADDR_BIT_LEN_7, ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_UNIT_1,
       ADC_ATTEN_DB_12, ADC_BITWIDTH_12 };
typedef struct { int dev_addr_length; unsigned device_address, scl_speed_hz; } i2c_device_config_t;
typedef struct { int unit_id; } adc_oneshot_unit_init_cfg_t;
typedef struct { int atten, bitwidth; } adc_oneshot_chan_cfg_t;
typedef struct { int unit_id, chan, atten, bitwidth; } adc_cali_curve_fitting_config_t;
int64_t esp_timer_get_time(void);
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *, unsigned);
void vTaskDelay(unsigned);
int xTaskCreate(void (*)(void *), const char *, unsigned, void *, unsigned, void *);
const char *esp_err_to_name(esp_err_t);
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t *, i2c_master_dev_handle_t *);
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t *, size_t, int);
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t *, size_t, uint8_t *, size_t, int);
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *, adc_oneshot_unit_handle_t *);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t, int, const adc_oneshot_chan_cfg_t *);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, int, int *);
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t, int, int *);
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *, adc_cali_handle_t *);
#include "../main/power_monitor.c"

static int64_t clock_us = 1000000;
static unsigned reads, adc_reads, step;
static bool servo_enabled;
static bool timeout_once;
static bool busy_once;
static void (*owner_task)(void *);
static jmp_buf finished;
int64_t esp_timer_get_time(void) { return clock_us; }
TickType_t xTaskGetTickCount(void) { return clock_us / 1000; }
esp_err_t board_i2c_init(void) { return ESP_OK; }
i2c_master_bus_handle_t board_i2c_bus(void) { return (void *)1; }
void servo_test_get(servo_test_snapshot_t *value) { memset(value, 0, sizeof(*value)); value->enabled = servo_enabled; }
const char *esp_err_to_name(esp_err_t value) { (void)value; return "fake"; }
int xTaskCreate(void (*fn)(void *), const char *name, unsigned stack, void *a, unsigned p, void *h)
{ (void)name; (void)stack; (void)a; (void)p; (void)h; owner_task = fn; return pdPASS; }
esp_err_t board_i2c_add_device(const i2c_device_config_t *cfg, i2c_master_dev_handle_t *out)
{ assert(cfg->scl_speed_hz == 100000); *out = (void *)(uintptr_t)(cfg->device_address - 0x40 + 1); return ESP_OK; }
esp_err_t board_i2c_transmit(i2c_master_dev_handle_t d, uint8_t address, const uint8_t *tx, size_t n, int wait)
{ assert((uintptr_t)d==address-0x40U+1); (void)tx; (void)wait; assert(n == 3); return ESP_OK; }
esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t d, uint8_t address, const uint8_t *tx, size_t n, uint8_t *rx, size_t m, int wait)
{
    assert((uintptr_t)d==address-0x40U+1);
    (void)wait; assert(n == 1 && m == 2); ++reads;
    if(timeout_once){timeout_once=false;return ESP_ERR_TIMEOUT;}
    if(busy_once){busy_once=false;return BOARD_I2C_ERR_BUSY;}
    uint16_t value = !tx[0] ? ((uintptr_t)d == 1 ? 0x7327 : 0x6327) : (tx[0] % 2 ? 0 : 6000);
    rx[0] = value >> 8; rx[1] = value; return ESP_OK;
}
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *cfg, adc_oneshot_unit_handle_t *out)
{ (void)cfg; *out = (void *)1; return ESP_OK; }
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t d, int ch, const adc_oneshot_chan_cfg_t *cfg)
{ (void)d; (void)ch; (void)cfg; return ESP_OK; }
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t d, int ch, int *raw)
{ (void)d; (void)ch; ++adc_reads; *raw = 2000; return ESP_OK; }
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t c, int raw, int *mv)
{ (void)c; (void)raw; *mv = 2000; return ESP_OK; }
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *cfg, adc_cali_handle_t *out)
{ (void)cfg; *out = (void *)1; return ESP_OK; }

void vTaskDelay(unsigned ticks){clock_us+=(int64_t)ticks*1000;}
void vTaskDelayUntil(TickType_t *wake, unsigned period)
{
    power_snapshot_t state; power_monitor_get(&state);
    bool full = step == 0 || step == 5 || step == 6 || step == 7 || step == 12;
    assert(period == 100 && reads == (full ? 12u : 3u));
    assert(adc_reads == 128 && state.updated_ms == (uint64_t)(clock_us / 1000));
    assert(state.pack_v > 12.11f && state.pack_v < 12.13f);
    assert(state.midpoint_v > 5.99f && state.midpoint_v < 6.01f);
    assert(state.channels[SERVO_TEST_INDEX].updated_ms == state.updated_ms);
    assert(state.channels[SERVO_TEST_INDEX].bus_v > 5.99f && state.channels[SERVO_TEST_INDEX].bus_v < 6.01f);
    assert(state.ina_poll_ms == (servo_enabled ? 100u : 500u));
    if (full) assert(state.channels[0].updated_ms == state.updated_ms && state.ina_updated_ms == state.updated_ms);
    else assert(state.channels[0].updated_ms < state.updated_ms && state.ina_updated_ms < state.updated_ms);
    if (step == 5) servo_enabled = true;
    if (step == 7) servo_enabled = false;
    if (step++ == 12) longjmp(finished, 1);
    reads = adc_reads = 0;
    *wake += period; clock_us = (int64_t)*wake * 1000;
}

int main(void)
{
    assert(power_monitor_start() == ESP_OK && owner_task);
    uint16_t recovered=0;timeout_once=true;
    assert(read_word(s_ina[0],0,&recovered)==ESP_OK && recovered==0x7327 && s_i2c_read_retries==1);
    busy_once=true;
    assert(read_word(s_ina[0],0,&recovered)==ESP_OK && recovered==0x7327 && s_i2c_read_retries==2);
    reads = adc_reads = 0;
    if (!setjmp(finished)) owner_task(NULL);
    puts("Power schedule, per-channel freshness, calibrated pack and unchanged midpoint conversion passed");
    return 0;
}
