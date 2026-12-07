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
static esp_err_t test_store_error=ESP_OK;
esp_err_t parameter_store_load(motion_config_t *c) {(void)c;return ESP_FAIL;}
esp_err_t parameter_store_save(const motion_config_t *c) {(void)c;return test_store_error;}
static uint64_t test_now=1000;
static power_snapshot_t test_power;
static navigation_snapshot_t test_nav;
static unsigned duties[5], held_mask;
static unsigned timer_frequency=50;
static bool frequency_readback_mismatch;
static int failed_channel=-1;
static bool sleep_called, wake_disabled;
static jmp_buf task_end;
int64_t esp_timer_get_time(void) { return test_now*1000; }
TickType_t xTaskGetTickCount(void) { return test_now; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
void xSemaphoreTake(SemaphoreHandle_t s,unsigned n) {(void)s;(void)n;}
void xSemaphoreGive(SemaphoreHandle_t s) {(void)s;}
void navigation_get(navigation_snapshot_t *s) {*s=test_nav;}
uint32_t navigation_motion_reset(void) { return 123; }
void navigation_motion_stop(void) {}
void power_monitor_get(power_snapshot_t *s) {*s=test_power;}
esp_err_t ledc_set_duty(int mode,int channel,unsigned duty)
{ (void)mode; if(channel==failed_channel)return ESP_FAIL;duties[channel]=duty;return ESP_OK; }
esp_err_t ledc_update_duty(int mode,int channel) {(void)mode;(void)channel;return ESP_OK;}
esp_err_t ledc_stop(int mode,int channel,int idle) {(void)mode;(void)idle;duties[channel]=0;return ESP_OK;}
esp_err_t ledc_timer_config(const ledc_timer_config_t *c) {assert(c->freq_hz==50);return ESP_OK;}
esp_err_t ledc_set_freq(int mode,int timer,unsigned hz) {(void)mode;(void)timer;assert(hz==50||hz==200);timer_frequency=hz;return ESP_OK;}
unsigned ledc_get_freq(int mode,int timer) {(void)mode;(void)timer;return frequency_readback_mismatch&&timer_frequency==200?199:timer_frequency;}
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
void vTaskDelayUntil(TickType_t *wake,unsigned period) {(void)wake;assert(period==5);longjmp(task_end,1);}
void imu_mount_get(float angles[3], bool *saved) {memset(angles,0,3*sizeof(float));if(saved)*saved=false;}
esp_err_t imu_mount_save(const float angles[3]) {(void)angles;return ESP_OK;}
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

static void test_onboard_program(void)
{
    servo_program_config_t c={1000,1800,3000,1480,1520,false};
    assert(servo_group_set_pwm_frequency(50)==ESP_OK);
    for(unsigned channel=0;channel<5;channel++){
        fresh(1);uint32_t before=s_program.revision;
        assert(servo_program_start(channel,&c,1,before)==ESP_OK);
        assert(s_program.active && s_program.pulse_us==1500 && !s_state.deadline_ms);
        assert(servo_program_start(channel,&c,1,before)==ESP_ERR_INVALID_STATE);
        assert(servo_group_command(true,center,0)==ESP_ERR_INVALID_STATE);
        assert(servo_test_command_channel(channel,false,1501,0)==ESP_ERR_INVALID_STATE);
        assert(servo_test_claim_channel(channel)==ESP_ERR_INVALID_STATE);
        motion_config_t motion=motion_defaults();
        assert(servo_motion_start(&motion)==ESP_ERR_INVALID_STATE);
        double low=3000,high=1000;unsigned min_pwm=9999,max_pwm=0;
        /* Sixty seconds of real task execution, with NO network/lease calls. */
        for(unsigned j=0;j<3000;j++){
            fresh(20);tick();assert(s_program.active && s_state.enabled);
            if(s_program.position<low)low=s_program.position;
            if(s_program.position>high)high=s_program.position;
            if(s_program.pulse_us<min_pwm)min_pwm=s_program.pulse_us;
            if(s_program.pulse_us>max_pwm)max_pwm=s_program.pulse_us;
            for(unsigned k=0;k<5;k++)assert((duties[s_channels[k]]!=0)==(k==channel));
        }
        assert(low==1000 && high==3000 && min_pwm==1480 && max_pwm==1520);
        assert(s_program.ticks==3000 && s_program.interval_min_ms==20 && s_program.interval_max_ms==20);
        assert(s_program.missed_deadlines==0);
        uint32_t id=s_program.session_id,revision=s_program.revision;
        double position=s_program.position;unsigned pulse=s_program.pulse_us;
        assert(servo_program_set_speed(id+1,revision,.5)==ESP_ERR_INVALID_STATE);
        assert(servo_program_set_speed(id,revision+1,.5)==ESP_ERR_INVALID_STATE);
        assert(servo_program_set_speed(id,revision,.5)==ESP_OK);
        assert(s_program.position==position && s_program.pulse_us==pulse);
        int direction=s_program.direction;fresh(20);tick();
        assert(fabs(s_program.position-(position+direction*80))<1e-6);
        servo_test_stop("manual");all_stopped();assert(!s_program.active);
        assert(servo_program_start(channel,&c,1,before)==ESP_ERR_INVALID_STATE);
        assert(servo_program_set_speed(id,s_program.revision,1)==ESP_ERR_INVALID_STATE);
        fresh(20);tick();all_stopped();
    }
    servo_program_snapshot_t mapped={.config=c,.position=1000};
    assert(servo_program_pulse(&mapped)==1480);
    mapped.config.inversion=true;assert(servo_program_pulse(&mapped)==1520);
    mapped.position=3000;assert(servo_program_pulse(&mapped)==1480);
    mapped.position=1800;assert(servo_program_pulse(&mapped)==1500);
    assert(servo_group_set_pwm_frequency(200)==ESP_OK);
    fresh(1);assert(servo_program_start(0,&c,1,s_program.revision)==ESP_OK);
    for(unsigned j=0;j<20;j++){fresh(5);tick();}
    assert(s_program.ticks==20 && s_program.interval_min_ms==5 && s_program.interval_max_ms==5);
    servo_test_lock_out(true);all_stopped();assert(!s_program.active);
    assert(servo_program_start(0,&c,1,s_program.revision)==ESP_ERR_INVALID_STATE);
    servo_test_lock_out(false);
    fresh(1);assert(servo_program_start(0,&c,1,s_program.revision)==ESP_OK);
    fresh(101);tick();all_stopped();assert(!strcmp(s_state.reason,"servo_program_timing_fault"));
    fresh(1);assert(servo_program_start(1,&c,1,s_program.revision)==ESP_OK);
    fresh(5);test_power.channels[1].current_a=5;tick();all_stopped();
    assert(!s_program.active && s_state.locked_out);reset();
    fresh(1);assert(servo_program_start(2,&c,1,s_program.revision)==ESP_OK);
    fresh(5);test_power.upper_cell_v=3.6;tick();all_stopped();
    assert(!s_program.active && battery_fault_latched() && !sleep_called);reset();
    fresh(1);test_power.midpoint_v=3.59;
    assert(servo_program_start(0,&c,1,s_program.revision)==ESP_ERR_INVALID_STATE);all_stopped();reset();
    fresh(1);assert(servo_test_claim_channel(0)==ESP_OK);
    assert(servo_program_start(0,&c,1,s_program.revision)==ESP_ERR_INVALID_STATE);
    assert(servo_test_release_channel(0)==ESP_OK);
    assert(servo_program_start(5,&c,1,s_program.revision)==ESP_ERR_INVALID_ARG);
    assert(servo_program_start(0,&c,NAN,s_program.revision)==ESP_ERR_INVALID_ARG);
    assert(servo_program_set_speed(1,1,INFINITY)==ESP_ERR_INVALID_ARG);
    c.max_angle=c.min_angle;assert(servo_program_start(0,&c,1,s_program.revision)==ESP_ERR_INVALID_ARG);
    all_stopped();assert(servo_group_set_pwm_frequency(50)==ESP_OK);
    puts("PASS onboard sweep: five isolated channels, 60s without network each, endpoints/inversion, phase-continuous speed, 50/200Hz, stale command rejection, stop/OTA/overcurrent/low-voltage/task-delay/PTK interlocks");
}

int main(void)
{
    fresh(0);assert(servo_test_start()==ESP_OK);all_stopped();
    assert(s_group.protection.enabled);
    assert(servo_group_set_current_protection(false)==ESP_OK);
    start();fresh(10);test_power.channels[0].current_a=12;tick();
    assert(s_state.enabled && !s_group.protection.latched);
    assert(servo_group_set_current_protection(true)==ESP_ERR_INVALID_STATE);
    servo_test_stop("test");all_stopped();
    assert(servo_group_set_current_protection(true)==ESP_OK);
    start();fresh(10);test_power.channels[0].current_a=9;tick();all_stopped();
    assert(s_group.protection.latched);
    assert(servo_group_set_current_protection(false)==ESP_OK);
    assert(!s_group.protection.latched && !s_state.locked_out);all_stopped();
    assert(servo_group_set_current_protection(true)==ESP_OK);
    assert(servo_group_set_pwm_frequency(100)==ESP_ERR_INVALID_ARG);
    frequency_readback_mismatch=true;
    assert(servo_group_set_pwm_frequency(200)==ESP_FAIL);
    assert(timer_frequency==50 && s_state.pwm_frequency_hz==50 && s_state.ready);
    frequency_readback_mismatch=false;
    assert(servo_group_set_pwm_frequency(200)==ESP_OK);
    fresh(1);assert(servo_test_command_channel(0,true,1500,0)==ESP_OK);
    assert(duties[s_channels[0]]==(1500U*16384U+2500U)/5000U);
    assert(servo_group_set_pwm_frequency(50)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    motion_config_t fast=motion_defaults();fresh(1);assert(servo_motion_start(&fast)==ESP_OK);
    fresh(5);tick();assert(s_motion.ticks==1 && s_motion.interval_min_ms==5);
    fresh(5);tick();assert(s_motion.ticks==2 && s_motion.missed_deadlines==0);
    fresh(11);tick();assert(s_motion.ticks==3 && s_motion.missed_deadlines==1 && s_motion.late_intervals==1);
    servo_test_stop("manual_stop");all_stopped();
    assert(servo_group_set_pwm_frequency(50)==ESP_OK);
    fresh(1);assert(servo_test_command_channel(0,true,1500,0)==ESP_OK);
    assert(duties[s_channels[0]]==(1500U*16384U+10000U)/20000U);
    servo_test_stop("manual_stop");all_stopped();
    for(unsigned i=0;i<5;i++)assert(s_group.protection.limit_a[i]==5 && servo_current_guard_hard_limit(&s_group.protection,i)==5);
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
        start();fresh(10);test_power.channels[i].current_a=4.99f;tick();assert(s_state.enabled);
        fresh(10);test_power.channels[i].current_a=5.0f;tick();all_stopped();
        assert(s_group.protection.latched && s_group.protection.fault_channel==i);
        assert(!strcmp(s_group.protection.reason,"hard_overcurrent"));reset();
    }
    start();fresh(10);test_power.channels[4].error=ESP_FAIL;tick();assert(s_state.enabled);
    fresh(400);test_power.channels[3].updated_ms=test_now-351;tick();assert(s_state.enabled);
    servo_test_stop("manual_stop");all_stopped();
    failed_channel=LEDC_CHANNEL_2;assert(servo_group_command(true,center,0)==ESP_FAIL);all_stopped();failed_channel=-1;
    fresh(1);assert(servo_test_command(true,1500,0)==ESP_OK);
    fresh(5000);test_power.channels[0].error=ESP_FAIL;tick();assert(s_state.enabled);
    fresh(10);test_power.channels[4].current_a=8;tick();all_stopped();reset();
    for(unsigned i=0;i<5;i++){
        fresh(1);assert(servo_test_command_channel(i,true,1500,0)==ESP_OK);
        assert(s_state.servo==i && s_group.protection.active_mask==(1u<<i));
        for(unsigned j=0;j<5;j++)assert((duties[s_channels[j]]!=0)==(i==j));
        assert(servo_test_command_channel((i+1)%5,false,1510,0)==ESP_ERR_INVALID_STATE);
        assert(servo_test_claim_channel(i)==ESP_ERR_INVALID_STATE);
        assert(servo_test_command_channel(i,false,1510,0)==ESP_OK);
        fresh(10);test_power.channels[i].current_a=8;tick();all_stopped();
        assert(s_group.protection.fault_channel==i);reset();
    }
    assert(servo_test_command_channel(5,true,1500,0)==ESP_ERR_INVALID_ARG);
    assert(!s_group.external_supply_mode);
    fresh(1);test_power.adc_valid[1]=false;test_power.midpoint_connected=false;
    assert(servo_group_set_external_supply(true)==ESP_OK);
    assert(servo_test_command_channel(0,true,1500,0)==ESP_OK);
    assert(servo_group_set_external_supply(false)==ESP_ERR_INVALID_STATE);
    test_power.pack_v=6.0f;tick();assert(s_state.enabled && !s_group.protection.latched);
    assert(!sleep_called);servo_test_stop("manual_stop");fresh(1);
    test_power.adc_valid[1]=false;test_power.midpoint_connected=false;
    assert(servo_test_command_channel(1,true,1500,0)==ESP_OK);
    test_power.adc_valid[0]=false;tick();assert(s_state.enabled && !s_group.protection.latched);
    servo_test_stop("manual_stop");fresh(1);
    assert(servo_group_set_external_supply(false)==ESP_OK);
    float limits[5]={5,5,5,5,5};assert(servo_group_configure(limits,200)==ESP_OK);
    limits[2]=9.1f;assert(servo_group_configure(limits,200)==ESP_OK);
    limits[2]=NAN;assert(servo_group_configure(limits,200)==ESP_ERR_INVALID_ARG);
    limits[2]=0;assert(servo_group_configure(limits,200)==ESP_ERR_INVALID_ARG);
    limits[2]=5;assert(servo_group_configure(limits,200)==ESP_OK);
    start();fresh(10);test_power.channels[0].current_a=8;tick();all_stopped();
    limits[0]=9;assert(servo_group_configure(limits,200)==ESP_OK);
    assert(s_group.protection.latched && s_state.locked_out);all_stopped();reset();
    limits[0]=5;assert(servo_group_configure(limits,200)==ESP_OK);
    motion_config_t c=motion_defaults();c.channel[0]=1;assert(servo_motion_start(&c)==ESP_ERR_INVALID_ARG);
    c=motion_defaults();c.amplitude_us=NAN;assert(servo_motion_start(&c)==ESP_ERR_INVALID_ARG);
    c=motion_defaults();c.amplitude_us=300;c.twist_us=200;c.frequency_hz=5;c.target_roll_deg=60;c.kp_roll=10;c.center_us[0]=1000;
    assert(motion_config_valid(&c));c=motion_defaults();c.duration_s=1;
    fresh(1);assert(servo_motion_start(&c)==ESP_OK);uint32_t session=s_motion.session_id;
    assert(!s_motion.end_ms && !s_motion.deadline_ms && !s_state.deadline_ms);
    fresh(21);tick();assert(s_motion.ticks==1 && s_motion.interval_min_ms==21);
    fresh(19);tick();assert(s_motion.ticks==2 && s_motion.interval_min_ms==19 && s_motion.interval_max_ms==21);
    fresh(70);tick();assert(s_motion.ticks==3 && s_motion.missed_deadlines==2 && s_motion.late_intervals==1);
    assert(s_motion_next_ms>test_now);tick();assert(s_motion.ticks==3);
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
    fresh(10);test_power.channels[0].current_a=8;tick();all_stopped();reset();
    fresh(1);test_nav.updated_ms=test_now;assert(servo_motion_start(&c)==ESP_OK);fresh(10);
    test_power.midpoint_v=3.6f;test_power.upper_cell_v=4.11f;tick();all_stopped();
    assert(s_state.locked_out && battery_fault_latched() && !sleep_called && !wake_disabled && !held_mask);
    assert(!s_group.shutdown_requested); /* Wi-Fi/CPU stay available. */
    assert(servo_group_reset_fault()==ESP_ERR_INVALID_STATE);
    assert(servo_group_set_current_protection(false)==ESP_OK);
    assert(battery_fault_latched() && s_state.locked_out); /* Current toggle cannot bypass low cell. */
    assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);
    fresh(1);test_power.adc_valid[1]=false;assert(servo_group_reset_fault()==ESP_ERR_INVALID_STATE);
    fresh(1);tick();all_stopped();assert(s_state.locked_out); /* Voltage recovery does not restart. */
    assert(servo_group_reset_fault()==ESP_OK);all_stopped();
    assert(servo_group_set_current_protection(true)==ESP_OK);
    /* Check the other cell and all entry points BEFORE any PWM is emitted. */
    fresh(1);test_power.upper_cell_v=3.59f;
    assert(servo_group_command(true,center,0)==ESP_ERR_INVALID_STATE);all_stopped();reset();
    fresh(1);test_power.midpoint_v=3.59f;
    assert(servo_test_command_channel(0,true,1500,0)==ESP_ERR_INVALID_STATE);all_stopped();reset();
    fresh(1);test_power.upper_cell_v=3.6f;
    assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);all_stopped();reset();
    fresh(1);test_power.midpoint_v=3.8f;
    assert(servo_motion_start(&c)==ESP_OK);tick();assert(s_state.enabled && s_group.low_battery);
    servo_test_stop("manual_stop");all_stopped();
    fresh(1);test_nav.updated_ms=test_now;c=motion_defaults();c.stabilize=true;c.inertial_assist=true;
    assert(servo_motion_start(&c)==ESP_OK);assert(s_motion.navigation_epoch==123);
    test_nav.motion_ins_valid=true;test_nav.motion_window_ready=true;
    test_nav.motion_mean_az=1;test_nav.motion_vz=.5;test_nav.motion_z=.2;
    test_nav.motion_epoch=122;fresh(20);test_nav.updated_ms=test_now;tick();
    assert(!s_motion.inertial_valid && s_motion.vertical_correction_us==0);
    test_nav.motion_epoch=123;fresh(20);test_nav.updated_ms=test_now;tick();
    assert(s_motion.inertial_valid && s_motion.vertical_correction_us<0);
    fresh(200);tick();assert(!s_motion.inertial_valid && s_motion.vertical_correction_us==0);
    servo_test_stop("manual_stop");all_stopped();
    /* Dedicated endstop probe alone has a lease and lower current stop. */
    fresh(1);assert(servo_probe_command(0,true,1500,900,.35f)==ESP_OK);
    test_now+=300;tick();assert(s_state.enabled); /* Idle sample may be stale during startup. */
    fresh(100);tick();assert(s_state.enabled);
    test_now+=400;tick();all_stopped();assert(!strcmp(s_state.reason,"servo_probe_sensor_fault"));
    servo_test_stop("manual_stop");
    fresh(1);assert(servo_probe_command(0,true,1500,900,.35f)==ESP_OK);
    fresh(910);tick();all_stopped();assert(!strcmp(s_state.reason,"connection_timeout"));
    fresh(1);assert(servo_probe_command(3,true,1500,900,.35f)==ESP_OK);
    fresh(100);test_power.channels[3].current_a=.4f;tick();assert(s_state.enabled);
    tick();assert(s_state.enabled); /* A repeated sample cannot count twice. */
    fresh(100);test_power.channels[3].current_a=.4f;tick();all_stopped();
    assert(!strcmp(s_state.reason,"servo_probe_contact"));
    fresh(1);assert(servo_probe_command(0,true,1500,900,.35f)==ESP_OK);
    fresh(10);test_power.channels[0].current_a=1;tick();all_stopped();assert(!strcmp(s_state.reason,"servo_probe_hard_limit"));
    fresh(1);assert(servo_probe_command(0,true,1500,900,.35f)==ESP_OK);
    fresh(10);test_power.channels[0].error=ESP_FAIL;tick();all_stopped();assert(!strcmp(s_state.reason,"servo_probe_sensor_fault"));
    fresh(1);assert(servo_probe_command(0,true,1500,900,.35f)==ESP_OK);
    assert(servo_test_command_channel(0,false,1520,0)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    assert(servo_probe_command(0,true,1500,0,.35f)==ESP_ERR_INVALID_ARG);
    assert(servo_probe_command(0,true,1500,900,2)==ESP_ERR_INVALID_ARG);
    /* Parameter transactions never start output and reject stale/cross-mode writes. */
    c=motion_defaults();uint32_t rev=s_motion.parameter_revision;
    assert(servo_parameters_apply(&c,rev+1)==ESP_ERR_INVALID_STATE);all_stopped();
    assert(servo_parameters_apply(&c,rev)==ESP_OK);all_stopped();
    rev=s_motion.parameter_revision;test_store_error=ESP_FAIL;
    assert(servo_parameters_save(rev)==ESP_FAIL);assert(!s_motion.parameters_saved);all_stopped();
    test_store_error=ESP_OK;assert(servo_parameters_save(rev)==ESP_OK);assert(s_motion.parameters_saved);all_stopped();
    fresh(1);assert(servo_motion_start(&c)==ESP_OK);assert(s_motion.parameters_saved);
    rev=s_motion.parameter_revision;phase=s_motion.phase_rad;memcpy(previous,duties,sizeof(previous));
    c.amplitude_us=70;assert(servo_parameters_apply(&c,rev)==ESP_OK);
    assert(s_motion.phase_rad==phase && !memcmp(previous,duties,sizeof(previous)) && !s_motion.parameters_saved);
    assert(servo_parameters_apply(&c,rev)==ESP_ERR_INVALID_STATE);
    assert(servo_parameters_save(s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    c.controller_id=1;assert(servo_parameters_apply(&c,s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    assert(servo_parameters_apply(&c,s_motion.parameter_revision)==ESP_OK);all_stopped();
    test_onboard_program();
    puts("PASS parameter CAS/persistence/no-auto-start/live phase; default-enabled 5 A on all channels; low-cell prestart/runtime PWM stop, latched reset and no sleep; OTA lock and inertial gating");
    return 0;
}
