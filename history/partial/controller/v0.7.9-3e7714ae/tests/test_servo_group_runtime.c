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
    for(unsigned i=0;i<5;i++)assert(s_group.protection.limit_a[i]==3 && servo_current_guard_hard_limit(&s_group.protection,i)==3);
    for(unsigned i=0;i<5;i++){assert(servo_test_claim_channel(i)==ESP_OK);assert(servo_test_claim_channel((i+1)%5)==ESP_ERR_INVALID_STATE);assert(servo_test_release_channel(i)==ESP_OK);}
    test_power.adc_ready=test_power.adc_efuse_calibrated=true;
    test_power.errors=10;assert(power_monitor_currently_healthy(&test_power,test_now));
    start();fresh(65000);tick();assert(s_state.enabled && !s_state.deadline_ms);
    const uint16_t expanded[5]={500,1000,2500,3000,4096},bad[5]={1500,1500,4097,1500,1500};
    assert(servo_group_command(false,expanded,0)==ESP_OK);
    assert(servo_group_command(false,bad,0)==ESP_ERR_INVALID_ARG);
    assert(servo_test_command(false,1500,0)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    for(unsigned i=0;i<5;i++){
        start();fresh(10);test_power.channels[i].current_a=2.99f;tick();assert(s_state.enabled);
        fresh(10);test_power.channels[i].current_a=3.0f;tick();all_stopped();
        assert(s_group.protection.latched && s_group.protection.fault_channel==i);
        assert(!strcmp(s_group.protection.reason,"hard_overcurrent"));reset();
    }
    start();fresh(10);test_power.channels[4].error=ESP_FAIL;tick();all_stopped();
    assert(servo_group_reset_fault()==ESP_ERR_INVALID_STATE);reset();
    start();fresh(400);test_power.channels[3].updated_ms=test_now-351;tick();all_stopped();reset();
    failed_channel=LEDC_CHANNEL_2;assert(servo_group_command(true,center,0)==ESP_FAIL);all_stopped();failed_channel=-1;
    fresh(1);assert(servo_test_command(true,1500,0)==ESP_OK);
    fresh(5000);test_power.channels[0].error=ESP_FAIL;tick();assert(s_state.enabled);
    fresh(10);test_power.channels[4].current_a=3;tick();all_stopped();reset();
    for(unsigned i=0;i<5;i++){
        fresh(1);assert(servo_test_command_channel(i,true,1500,0)==ESP_OK);
        assert(s_state.servo==i && s_group.protection.active_mask==(1u<<i));
        for(unsigned j=0;j<5;j++)assert((duties[s_channels[j]]!=0)==(i==j));
        assert(servo_test_command_channel((i+1)%5,false,1510,0)==ESP_ERR_INVALID_STATE);
        assert(servo_test_claim_channel(i)==ESP_ERR_INVALID_STATE);
        assert(servo_test_command_channel(i,false,1510,0)==ESP_OK);
        fresh(10);test_power.channels[i].current_a=3;tick();all_stopped();
        assert(s_group.protection.fault_channel==i);reset();
    }
    assert(servo_test_command_channel(5,true,1500,0)==ESP_ERR_INVALID_ARG);
    assert(!s_group.external_supply_mode);
    fresh(1);test_power.adc_valid[1]=false;test_power.midpoint_connected=false;
    assert(servo_group_set_external_supply(true)==ESP_OK);
    assert(servo_test_command_channel(0,true,1500,0)==ESP_OK);
    assert(servo_group_set_external_supply(false)==ESP_ERR_INVALID_STATE);
    test_power.pack_v=7.2f;tick();all_stopped();
    assert(s_group.protection.latched && !strcmp(s_group.protection.reason,"supply_undervoltage"));
    assert(s_group.supply_fault.captured && s_group.supply_fault.output_active && s_group.supply_fault.servo==0);
    assert(s_group.supply_fault.pack_v==7.2f && s_group.supply_fault.sample_ms==test_power.updated_ms);
    assert(!sleep_called);fresh(1);assert(servo_group_reset_fault()==ESP_OK);
    test_power.adc_valid[1]=false;test_power.midpoint_connected=false;
    assert(servo_test_command_channel(1,true,1500,0)==ESP_OK);
    test_power.adc_valid[0]=false;tick();all_stopped();
    assert(!strcmp(s_group.protection.reason,"supply_sensor_error"));
    fresh(1);assert(servo_group_reset_fault()==ESP_OK);
    assert(servo_group_set_external_supply(false)==ESP_OK);
    float limits[5]={3,3,3,3,3};assert(servo_group_configure(limits,200)==ESP_OK);
    limits[2]=3.1f;assert(servo_group_configure(limits,200)==ESP_ERR_INVALID_ARG);
    motion_config_t c=motion_defaults();c.channel[0]=1;assert(servo_motion_start(&c)==ESP_ERR_INVALID_ARG);
    c=motion_defaults();c.amplitude_us=NAN;assert(servo_motion_start(&c)==ESP_ERR_INVALID_ARG);
    c=motion_defaults();c.amplitude_us=300;c.twist_us=200;c.frequency_hz=5;c.target_roll_deg=60;c.kp_roll=10;c.center_us[0]=1000;
    assert(motion_config_valid(&c));c=motion_defaults();c.duration_s=1;
    fresh(1);assert(servo_motion_start(&c)==ESP_OK);uint32_t session=s_motion.session_id;
    assert(!s_motion.end_ms && !s_motion.deadline_ms && !s_state.deadline_ms);
    fresh(65000);tick();assert(s_motion.active && s_state.enabled);
    assert(servo_motion_refresh(session+1)==ESP_ERR_INVALID_STATE);
    unsigned previous[5];memcpy(previous,duties,sizeof(previous));float phase=s_motion.phase_rad;
    assert(servo_motion_set_frequency(session,4.5f)==ESP_OK);
    assert(s_motion.phase_rad==phase && !memcmp(previous,duties,sizeof(previous)));
    fresh(20);tick();assert(s_motion.active && s_motion.current_frequency_hz==4.5f);
    fresh(1000);tick();assert(s_motion.active);
    servo_test_stop("manual_stop");all_stopped();
    assert(servo_motion_refresh(session)==ESP_ERR_INVALID_STATE);
    assert(servo_motion_set_frequency(session,.5f)==ESP_ERR_INVALID_STATE);
    c.stabilize=true;test_nav.sensor_ready=true;test_nav.samples=10;test_nav.updated_ms=test_now;
    test_nav.attitude_quaternion[0]=cos(25*MOTION_PI/180);test_nav.attitude_quaternion[1]=sin(25*MOTION_PI/180);
    fresh(1);assert(servo_motion_start(&c)==ESP_OK);
    fresh(20);test_nav.updated_ms=test_now;tick();assert(s_motion.active && fabsf(s_motion.correction_us[0])>20);
    float held=s_motion.correction_us[0];fresh(2000);tick();assert(s_motion.active && !s_motion.imu_valid && s_motion.correction_us[0]==held);
    servo_test_lock_out(true);all_stopped();assert(!s_motion.active);servo_test_lock_out(false);
    test_nav.attitude_quaternion[0]=1;test_nav.attitude_quaternion[1]=0;
    fresh(1);test_nav.updated_ms=test_now;assert(servo_motion_start(&c)==ESP_OK);
    fresh(10);test_power.channels[0].current_a=3;tick();all_stopped();reset();
    fresh(1);test_nav.updated_ms=test_now;assert(servo_motion_start(&c)==ESP_OK);fresh(10);
    test_power.midpoint_v=3.59f;test_power.upper_cell_v=4.11f;tick();all_stopped();
    assert(sleep_called && wake_disabled && held_mask==31 && s_group.shutdown_requested);
    puts("PASS manual control: no lease/duration/tilt/timing or commissioning waveform limits; stop/session ownership, each-channel 3 A, sensor validity, OTA and low-voltage shutdown verified");
    return 0;
}
