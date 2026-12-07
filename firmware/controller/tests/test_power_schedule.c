/* Production power task with host doubles: no ADC, I2C or actuator access. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t;
typedef void *httpd_handle_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE, ESP_ERR_INVALID_RESPONSE, ESP_ERR_NO_MEM, ESP_ERR_TIMEOUT };
typedef int portMUX_TYPE;
typedef unsigned TickType_t;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define pdMS_TO_TICKS(x) (x)
#define pdPASS 1
#define pdTRUE 1
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
typedef void *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t,unsigned);
int xSemaphoreGive(SemaphoreHandle_t);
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
int xTaskCreatePinnedToCore(void (*)(void *), const char *, unsigned, void *, unsigned, void *, unsigned);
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
static unsigned reads, adc_reads;
static bool ina_held;
static unsigned speeds[2],removals;
static bool fail_once;
static bool servo_enabled;
static bool servo_probe;
static bool timeout_once;
static bool busy_once;
static void (*owner_task)(void *);

int64_t esp_timer_get_time(void) { return clock_us; }
TickType_t xTaskGetTickCount(void) { return clock_us / 1000; }
esp_err_t board_i2c_init(void) { return ESP_OK; }
i2c_master_bus_handle_t board_i2c_bus(void) { return (void *)1; }
void servo_test_get(servo_test_snapshot_t *value) {
    memset(value, 0, sizeof(*value)); value->enabled = servo_enabled;
    value->deadline_ms = servo_probe ? (uint64_t)(clock_us/1000+1000) : 0;
}
const char *esp_err_to_name(esp_err_t value) { (void)value; return "fake"; }
int xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, unsigned stack, void *a, unsigned p, void *h,unsigned core)
{ (void)name; (void)stack; (void)a; (void)h; assert(p==4 && core==0); owner_task = fn; return pdPASS; }
esp_err_t board_i2c_add_device(const i2c_device_config_t *cfg, i2c_master_dev_handle_t *out)
{ speeds[cfg->device_address-0x40]=cfg->scl_speed_hz; *out = (void *)(uintptr_t)(cfg->device_address - 0x40 + 1); return ESP_OK; }
esp_err_t board_i2c_transmit(i2c_master_dev_handle_t d, uint8_t address, const uint8_t *tx, size_t n, int wait)
{ assert((uintptr_t)d==address-0x40U+1); (void)tx; (void)wait; assert(n == 3); return ESP_OK; }
esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t d, uint8_t address, const uint8_t *tx, size_t n, uint8_t *rx, size_t m, int wait)
{
    assert((uintptr_t)d==address-0x40U+1);
    (void)wait; assert(n == 1 && m == 2); ++reads;
    if(timeout_once){timeout_once=false;return ESP_ERR_TIMEOUT;}
    if(busy_once){busy_once=false;return BOARD_I2C_ERR_BUSY;}
    clock_us+=speeds[address-0x40]==400000 ? 140 : 480;
    if(fail_once){fail_once=false;return ESP_ERR_TIMEOUT;}
    uint16_t value = !tx[0] ? ((uintptr_t)d == 1 ? 0x7327 : 0x6327) : (tx[0] % 2 ? 0 : 6000);
    rx[0] = value >> 8; rx[1] = value; return ESP_OK;
}
esp_err_t board_i2c_direct_read(uint8_t address, uint8_t command, uint8_t *data, uint8_t size)
{
    return board_i2c_transmit_receive((void *)(uintptr_t)(address-0x40+1), address, &command, 1, data, size, 3);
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
void vTaskDelayUntil(TickType_t *wake,unsigned period){*wake+=period;clock_us=(int64_t)*wake*1000;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)8;}
int xSemaphoreTake(SemaphoreHandle_t h,unsigned wait){assert(h==(void *)8 && wait==0);if(ina_held)return 0;ina_held=true;return pdTRUE;}
int xSemaphoreGive(SemaphoreHandle_t h){assert(h==(void *)8 && ina_held);ina_held=false;return pdTRUE;}
esp_err_t board_i2c_remove_device(i2c_master_dev_handle_t h,uint8_t addr){assert((uintptr_t)h==addr-0x40U+1);++removals;return ESP_OK;}

int main(void)
{
    assert(power_monitor_start()==ESP_OK && owner_task && speeds[0]==400000 && speeds[1]==400000);
    uint16_t recovered=0;timeout_once=true;
    assert(read_word(s_ina[0],0,&recovered)==ESP_OK && recovered==0x7327 && s_i2c_read_retries==1);
    busy_once=true;
    assert(read_word(s_ina[0],0,&recovered)==ESP_OK && recovered==0x7327 && s_i2c_read_retries==2);
    reads=adc_reads=0;
    int64_t start=clock_us;
    unsigned cycles=0;
    for(unsigned ms=0;ms<3600;++ms) {
        clock_us=start+(int64_t)ms*1000;
        if(ms==1100)servo_enabled=true;
        if(ms==1600)servo_enabled=false;
        if(ms==2200)servo_enabled=servo_probe=true;
        if(ms==2500)servo_enabled=servo_probe=false;
        (void)power_monitor_bus_step(clock_us, false); /* zero room: only heartbeat */
        if(ms%100==0) {
            unsigned adc_before=adc_reads;
            power_battery_step();assert(adc_reads-adc_before==128);
        }
        unsigned before=reads;
        (void)power_monitor_bus_step(clock_us+300, false);
        assert(reads-before<=1); /* No unbounded I2C burst in an optical slot. */
        power_snapshot_t state;power_monitor_get(&state);
        if(state.ina_samples!=cycles) {
            cycles=state.ina_samples;
            assert(state.ina_last_scan_us<15000 && state.ina_poll_ms==(!servo_enabled?1000u:servo_probe?100u:200u));
            for(unsigned i=0;i<5;++i)assert(state.channels[i].updated_ms && state.channels[i].error==ESP_OK);
            assert(state.channels[0].updated_ms<state.channels[4].updated_ms);
        }
        if(ms==1120 || ms==2220)assert(state.channels[0].updated_ms>=(uint64_t)(start/1000+ms-20));
    }
    assert(cycles==10 && reads==cycles*12 && adc_reads==36*128);
    power_snapshot_t state;power_monitor_get(&state);
    assert(state.pack_v>12.11f && state.pack_v<12.13f && state.errors==0);
    assert(state.ina_forced_reads==0 && state.ina_max_read_us==140);
    /* A saturated sampler cannot indefinitely starve overcurrent protection. */
    clock_us+=1000000;
    unsigned before=reads;power_monitor_bus_step(clock_us, false);
    assert(reads==before);
    clock_us+=INA_FORCE_AFTER_US+1000;assert(power_monitor_bus_step(clock_us, false) && reads==before+1);
    power_monitor_get(&state);assert(state.ina_forced_reads==1);
    /* Failed shunt cannot turn an old current into a fresh valid sample. */
    uint64_t old=state.channels[0].updated_ms;
    fail_once=true;assert(power_monitor_bus_step(clock_us+300, false));
    power_monitor_get(&state);assert(state.channels[0].error==ESP_ERR_TIMEOUT && state.channels[0].updated_ms==old);
    assert(speeds[0]==100000 && speeds[1]==400000 && removals==1 && state.ina_i2c_fallbacks[0]==1);
    power_monitor_bus_step(clock_us+1000, false);power_monitor_get(&state);
    assert(state.channels[0].error==ESP_ERR_TIMEOUT && state.channels[0].updated_ms==old);
    unsigned errors=state.errors;
    power_battery_step();power_monitor_get(&state);assert(state.errors==errors);
    ina_held=true;before=reads;assert(!power_monitor_bus_step(clock_us+1000, false) && reads==before);ina_held=false;
    /* Missing sampler heartbeat falls back to a bounded local scan. */
    clock_us+=2000000;before=reads;power_battery_step();assert(reads==before);
    assert(power_recover_bus_step() && reads==before+1);
    uint64_t now=10000;state.updated_ms=now;
    for(unsigned i=0;i<5;++i){state.channels[i].updated_ms=now-1300;state.channels[i].error=ESP_OK;}
    state.ina_poll_ms=1000;assert(power_monitor_currently_healthy(&state,now));
    --state.channels[0].updated_ms;assert(!power_monitor_currently_healthy(&state,now));
    for(unsigned i=0;i<5;++i)state.channels[i].updated_ms=now-800;
    state.ina_poll_ms=200;assert(power_monitor_currently_healthy(&state,now));
    --state.channels[0].updated_ms;assert(!power_monitor_currently_healthy(&state,now));
    puts("PASS: production INA 1/5/10 Hz sliced scan, immediate enable request, 400k + sticky isolated fallback");
    puts("PASS: 10 Hz battery ADC, actual shunt freshness, failed-pair invalidation, non-starvation, sampler-failure takeover, lock exclusion");
    return 0;
}
