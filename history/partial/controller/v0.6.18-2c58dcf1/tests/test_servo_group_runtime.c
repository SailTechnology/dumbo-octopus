/* Fault injection into the production controller; no hardware access. */
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE, ESP_ERR_INVALID_ARG, ESP_ERR_NO_MEM };
typedef int gpio_num_t, ledc_channel_t, portMUX_TYPE, TickType_t;
typedef void *SemaphoreHandle_t;
typedef void *httpd_handle_t;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portMAX_DELAY 0xffffffffU
#define pdMS_TO_TICKS(x) (x)
#define pdPASS 1
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
enum { GPIO_NUM_1=1,GPIO_NUM_2=2,GPIO_NUM_4=4,GPIO_NUM_5=5,GPIO_NUM_6=6,GPIO_NUM_7=7,
       GPIO_NUM_8=8,GPIO_NUM_9=9,GPIO_NUM_10=10,GPIO_NUM_11=11,GPIO_NUM_12=12,
       GPIO_NUM_13=13,GPIO_NUM_17=17,GPIO_NUM_18=18,GPIO_NUM_21=21,GPIO_NUM_38=38,
       GPIO_NUM_43=43,GPIO_NUM_44=44 };
enum { LEDC_CHANNEL_0,LEDC_CHANNEL_1,LEDC_CHANNEL_2,LEDC_CHANNEL_3,LEDC_CHANNEL_4,
       LEDC_LOW_SPEED_MODE,LEDC_TIMER_0,LEDC_TIMER_14_BIT,LEDC_USE_APB_CLK,
       LEDC_INTR_DISABLE,GPIO_MODE_OUTPUT,ESP_SLEEP_WAKEUP_ALL };
typedef struct {int speed_mode,duty_resolution,timer_num,freq_hz,clk_cfg;} ledc_timer_config_t;
typedef struct {int gpio_num,speed_mode,channel,timer_sel,intr_type,duty,hpoint;} ledc_channel_config_t;
#include "servo_test.h"
#include "power_monitor.h"
#include "navigation.h"
#include "boot_health.h"
static uint64_t test_now=1000;
static power_snapshot_t test_power;
static navigation_snapshot_t test_nav;
static unsigned duties[5], held_mask;
static int failed_channel=-1;
static bool sleep_called, wake_disabled;
static jmp_buf task_end;
int64_t esp_timer_get_time(void) { return test_now*1000; }
TickType_t xTaskGetTickCount(void) { return test_now; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
void xSemaphoreTake(SemaphoreHandle_t s,unsigned n) {(void)s;(void)n;}
void xSemaphoreGive(SemaphoreHandle_t s) {(void)s;}
void navigation_get(navigation_snapshot_t *s) {*s=test_nav;}
void power_monitor_get(power_snapshot_t *s) {*s=test_power;}
esp_err_t ledc_set_duty(int mode,int channel,unsigned duty)
{ (void)mode; if(channel==failed_channel)return ESP_FAIL;duties[channel]=duty;return ESP_OK; }
esp_err_t ledc_update_duty(int mode,int channel) {(void)mode;(void)channel;return ESP_OK;}
esp_err_t ledc_stop(int mode,int channel,int idle) {(void)mode;(void)idle;duties[channel]=0;return ESP_OK;}
esp_err_t ledc_timer_config(const ledc_timer_config_t *c) {assert(c->freq_hz==50);return ESP_OK;}
esp_err_t ledc_channel_config(const ledc_channel_config_t *c) {assert(c->gpio_num>=4&&c->gpio_num<=8);duties[c->channel]=0;return ESP_OK;}
esp_err_t gpio_set_level(int pin,int value) {(void)pin;assert(!value);return ESP_OK;}
esp_err_t gpio_set_direction(int pin,int mode) {(void)pin;(void)mode;return ESP_OK;}
esp_err_t gpio_reset_pin(int pin) {(void)pin;return ESP_OK;}
esp_err_t gpio_hold_en(int pin) {held_mask|=1u<<(pin-4);return ESP_OK;}
void gpio_deep_sleep_hold_en(void) {}
esp_err_t esp_sleep_disable_wakeup_source(int source) {(void)source;wake_disabled=true;return ESP_OK;}
void esp_deep_sleep_start(void) {sleep_called=true;longjmp(task_end,1);}
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,int core)
{(void)fn;(void)name;(void)stack;(void)arg;(void)priority;(void)handle;(void)core;return pdPASS;}
void vTaskDelayUntil(TickType_t *wake,unsigned period) {(void)wake;assert(period==10);longjmp(task_end,1);}
#include "../main/servo_test.c"

static void fresh(unsigned delta)
{
    test_now+=delta;test_power.samples++;test_power.updated_ms=test_now;
    test_power.adc_valid[0]=test_power.adc_valid[1]=true;
    test_power.battery_input_present=test_power.midpoint_connected=true;
    test_power.pack_v=8;test_power.midpoint_v=test_power.upper_cell_v=4;
    for(unsigned i=0;i<5;i++)test_power.channels[i]=(power_channel_t){
        .error=ESP_OK,.updated_ms=test_now,.current_a=.024f,.bus_v=8};
}
static void tick(void) {if(!setjmp(task_end))servo_task(NULL);}
static void all_stopped(void) {for(unsigned i=0;i<5;i++)assert(!duties[i]);assert(!s_state.enabled);}
static void reset(void) {fresh(1);assert(servo_group_reset_fault()==ESP_OK);all_stopped();}
static const uint16_t center[5]={1500,1500,1500,1500,1500};
static void start(void) {fresh(1);assert(servo_group_command(true,center,1500)==ESP_OK);}

int main(void)
{
    fresh(0);assert(servo_test_start()==ESP_OK);all_stopped();
    for(unsigned index=0;index<5;++index) {
        assert(servo_test_claim_channel(index)==ESP_OK);
        assert(servo_test_claim_channel((index+1)%5)==ESP_ERR_INVALID_STATE);
        assert(servo_test_release_channel((index+1)%5)==ESP_ERR_INVALID_STATE);
        assert(servo_test_release_channel(index)==ESP_OK);all_stopped();
    }
    boot_health_t health={0};
    assert(!boot_health_ready(&health,1000,true));
    assert(!boot_health_ready(&health,5000,true));
    assert(!boot_health_ready(&health,5500,false));
    assert(!boot_health_ready(&health,6000,true));
    assert(boot_health_ready(&health,11000,true));
    test_power.adc_ready=test_power.adc_efuse_calibrated=true;
    test_power.errors=10;assert(power_monitor_currently_healthy(&test_power,test_now));
    test_power.channels[0].error=ESP_FAIL;assert(!power_monitor_currently_healthy(&test_power,test_now));
    fresh(0);assert(power_monitor_currently_healthy(&test_power,test_now));
    assert(!power_monitor_currently_healthy(&test_power,test_now+900));
    assert(servo_battery_level(3.81f,3.9f)==0);
    assert(servo_battery_level(3.8f,4.1f)==1);
    assert(servo_battery_level(4.1f,3.6f)==2);
    assert(servo_battery_level(NAN,3.5f)==0);
    start();for(unsigned i=0;i<5;i++)assert(duties[i]>0);
    assert(servo_test_command(false,1500,500)==ESP_ERR_INVALID_STATE);
    assert(servo_test_claim_gpio8()==ESP_ERR_INVALID_STATE);
    const uint16_t outside[5]={1500,1500,1601,1500,1500};
    assert(servo_group_command(false,outside,500)==ESP_ERR_INVALID_ARG);
    fresh(100);test_power.midpoint_v=3.79f;test_power.upper_cell_v=4;
    tick();assert(s_group.low_battery&&s_state.enabled&&!s_group.protection.latched);
    fresh(1501);tick();all_stopped();assert(!strcmp(s_state.reason,"connection_timeout"));
    start();fresh(100);test_power.channels[2].current_a=.7f;tick();assert(s_state.enabled);
    fresh(100);tick();assert(s_state.enabled); /* brief current spike clears */
    for(unsigned i=0;i<3;i++){fresh(100);test_power.channels[2].current_a=.7f;tick();}
    all_stopped();assert(s_group.protection.latched&&s_group.protection.fault_channel==2);
    assert(!strcmp(s_group.protection.reason,"sustained_overcurrent"));
    assert(servo_group_command(true,center,500)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual");assert(s_group.protection.latched);reset();
    start();fresh(10);test_power.channels[1].current_a=1.3f;tick();all_stopped();
    assert(!strcmp(s_group.protection.reason,"hard_overcurrent"));reset();
    start();fresh(10);test_power.channels[4].error=ESP_FAIL;tick();all_stopped();
    assert(servo_group_reset_fault()==ESP_ERR_INVALID_STATE);reset();
    start();fresh(400);test_power.channels[3].updated_ms=test_now-351;tick();all_stopped();
    assert(!strcmp(s_group.protection.reason,"current_sensor_stale"));reset();
    failed_channel=LEDC_CHANNEL_2;
    assert(servo_group_command(true,center,500)==ESP_FAIL);all_stopped();failed_channel=-1;
    fresh(1);assert(servo_test_command(true,1500,500)==ESP_OK);
    fresh(10);test_power.channels[4].current_a=1.3f;tick();all_stopped();reset();
    float limits[5]={.5f,.5f,.5f,.5f,.5f};assert(servo_group_configure(limits,150)==ESP_OK);
    assert(s_group.protection.hold_ms==150);start();
    assert(servo_group_configure(limits,200)==ESP_ERR_INVALID_STATE);
    servo_test_lock_out(true);all_stopped();assert(s_state.locked_out);
    servo_test_lock_out(false);start();fresh(10);
    test_power.midpoint_v=3.59f;test_power.upper_cell_v=4.11f; /* total is healthy; one cell is not */
    tick();all_stopped();assert(sleep_called&&wake_disabled&&held_mask==31);
    assert(s_group.shutdown_requested&&s_group.protection.latched);
    puts("PASS production five-channel PWM, watchdog, ownership, overload debounce/latch/reset, hard trip, sensor failure/staleness, partial driver failure, S4 protection, per-cell warning and critical deep sleep");
    return 0;
}
