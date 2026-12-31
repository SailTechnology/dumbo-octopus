/* Fault injection into the production controller; no hardware access. */
#include <assert.h>
#include <stdlib.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE, ESP_ERR_INVALID_ARG, ESP_ERR_NO_MEM };
typedef int gpio_num_t, ledc_channel_t, portMUX_TYPE, TickType_t;
typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
void control_service_step(void);
static void xTaskNotifyGive(TaskHandle_t t) {(void)t;}
static unsigned ulTaskNotifyTake(int clear,unsigned wait) {(void)clear;(void)wait;return 0;}
void vTaskDelay(unsigned n) {(void)n; control_service_step();}
typedef void *httpd_handle_t;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portMAX_DELAY 0xffffffffU
#define pdMS_TO_TICKS(x) (x)
#define pdPASS 1
#define pdTRUE 1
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
#include "depth_sensor.h"
static esp_err_t test_store_error=ESP_OK;
esp_err_t parameter_store_load(motion_config_t *c) {(void)c;return ESP_FAIL;}
esp_err_t parameter_store_save(const motion_config_t *c) {(void)c;return test_store_error;}
static uint64_t test_now=1000;
static power_snapshot_t test_power;
static navigation_snapshot_t test_nav;
static depth_snapshot_t test_depth;
static bool test_depth_override;
static unsigned duties[5], held_mask;
static unsigned timer_frequency=200;
static bool frequency_readback_mismatch;
static int failed_channel=-1,failed_stop_channel=-1;
static bool sleep_called, wake_disabled;
static jmp_buf task_end;
int64_t esp_timer_get_time(void) { return test_now*1000; }
TickType_t xTaskGetTickCount(void) { return test_now; }
static unsigned lock_depth;
SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void) { return (void *)1; }
int xSemaphoreTakeRecursive(SemaphoreHandle_t s,unsigned n) {(void)s;(void)n;++lock_depth;return pdTRUE;}
void xSemaphoreGiveRecursive(SemaphoreHandle_t s) {(void)s;assert(lock_depth);--lock_depth;}
void navigation_get(navigation_snapshot_t *s) {*s=test_nav;}
uint32_t navigation_motion_reset(void) { return 123; }
void navigation_motion_stop(void) {}
void power_monitor_get(power_snapshot_t *s) {*s=test_power;}
#ifndef TEST_EXTERNAL_DEPTH_SNAPSHOT
void depth_snapshot(depth_snapshot_t *s) {
    if(test_depth_override){*s=test_depth;return;}
    memset(s,0,sizeof(*s));s->valid=true;s->zeroed=true;s->age_ms=0;s->depth_m=0;
}
#endif
esp_err_t depth_zero(void) {return ESP_OK;}
esp_err_t ledc_set_duty(int mode,int channel,unsigned duty)
{ (void)mode; if(channel==failed_channel)return ESP_FAIL;duties[channel]=duty;return ESP_OK; }
esp_err_t ledc_update_duty(int mode,int channel) {(void)mode;(void)channel;return ESP_OK;}
esp_err_t ledc_stop(int mode,int channel,int idle) {
    (void)mode;(void)idle;
    if(channel==failed_stop_channel)return ESP_FAIL;
    duties[channel]=0;return ESP_OK;
}
esp_err_t ledc_timer_config(const ledc_timer_config_t *c) {assert(c->freq_hz==200);timer_frequency=c->freq_hz;return ESP_OK;}
esp_err_t ledc_set_freq(int mode,int timer,unsigned hz) {(void)mode;(void)timer;assert(hz==200);timer_frequency=hz;return ESP_OK;}
unsigned ledc_get_freq(int mode,int timer) {(void)mode;(void)timer;if(frequency_readback_mismatch){frequency_readback_mismatch=false;return 199;}return timer_frequency;}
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
#include "../main/control_command.c"
#include "../main/control_service.c"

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
static void test_pool_center(void)
{
    motion_config_t c=motion_defaults();
    c.controller_id=3;c.stabilize=c.depth_hold=c.autonomous=true;
    test_nav.sensor_ready=true;test_nav.samples=1;test_nav.driver_error=ESP_OK;
    test_nav.attitude_quaternion[0]=1;
    test_depth_override=true;test_depth.valid=test_depth.zeroed=true;
    for(unsigned mode=0;mode<5;mode++){
        fresh(1);assert(servo_pool_trial_start(1,&c,NULL)==ESP_OK);
        fresh(20000);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
        assert(s_motion.active&&s_pool_trial.sequence.state==POOL_TRIAL_RUNNING);
        unsigned hold_ticks=(unsigned)lroundf(POOL_TRIAL_DEFAULT_HOLD_S*200.0f);
        for(unsigned i=1;i<hold_ticks;i++) {
            fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
            assert(s_motion.active&&s_state.enabled);
        }
        if(mode==4)failed_channel=s_channels[3];
        fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
        if(mode==4){
            failed_channel=-1;all_stopped();assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED);
            assert(!strcmp(s_state.reason,"center_driver_error"));continue;
        }
        assert(s_state.enabled&&!s_motion.active&&s_pool_trial.sequence.state==POOL_TRIAL_CENTERING);
        assert(servo_group_command(false,center,0)==ESP_ERR_INVALID_STATE);
        assert(servo_pool_trial_start(1,&c,NULL)==ESP_ERR_INVALID_STATE);
        for(unsigned i=0;i<5;i++){
            unsigned pulse=lroundf(s_motion.config.center_us[i]+s_motion.config.trim_us[i]);
            assert(s_group.pulse_us[i]==pulse&&duties[s_channels[i]]==(pulse*16384u+2500u)/5000u);
        }
        if(mode==0){
            fresh(1999);tick();assert(s_state.enabled);
            fresh(1);tick();all_stopped();assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE);
            assert(!strcmp(s_state.reason,"motion_complete"));
        }else{
            fresh(5);
            if(mode==1)servo_test_stop("manual_stop");
            if(mode==2)test_power.channels[0].current_a=6;
            if(mode==3)test_power.midpoint_v=3.5f;
            tick();all_stopped();assert(s_pool_trial.sequence.state==POOL_TRIAL_CANCELLED);
            fresh(2001);tick();all_stopped();reset();
        }
    }
    test_depth_override=false;memset(&test_nav,0,sizeof(test_nav));
    puts("PASS pool neutral 2 s, blocked takeover, stop/overcurrent/low-cell/write failure");
}
static void start(void) {fresh(1);assert(servo_group_command(true,center,1500)==ESP_OK);}

static motion_config_t probe_fixture(motion_config_t c)
{
    c.unified_yaw_recheck=c.unified_yaw_recovery=c.unified_heading_gate=false;
    c.unified_adaptation=c.inertial_assist=false;
    c.unified_yaw_response_dps=0;c.unified_frequency_max_hz=1.5f;
    c.unified_identification_mode=U_IDENTIFICATION_DEPTH;
    unified_seed(1,c.unified_identification_gait);c.unified_identification_gait[U_F]=1;
    assert(yaw_probe_config(&c));return c;
}

static void probe_tick(unsigned dt)
{
    fresh(dt);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
}

static void test_short_water(motion_config_t c)
{
    const motion_config_t backup=s_motion.config;
    c.unified_yaw_disable_eq=true;c.unified_yaw_disable_dw=false;
    yaw_probe_result_t *r=&s_pool_trial.yaw_probe;
    for(unsigned k=0;k<8;k++){
        unsigned id=(k==0 || k==4 || k==7)?7:6;
        fresh(10001);assert(servo_pool_trial_start(id,&c,NULL)==ESP_OK);
        assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);
        assert(servo_group_command(true,center,500)==ESP_ERR_INVALID_STATE);
        assert(servo_parameters_save(s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
        assert(r->profile==(id==6?YP_SHORT:YP_NEUTRAL));
        assert((r->previous_session!=0)==(k==2 || k==3));
        test_nav.attitude_quaternion[0]=1;test_nav.attitude_quaternion[3]=0;
        test_nav.gyro_rps[2]=0;probe_tick(20000);
        assert(s_motion.active && !s_motion.config.forward_force_n);
        float angle=0,omega=0,peak=0;
        for(unsigned n=0;n<2400 && s_motion.active;n++){
            const float cmd=s_motion.unified.q[U_DW]/.02f;
            assert(s_motion.unified.q[U_EQ]==0 && fabsf(cmd)<=1.001f);
            assert(s_motion.unified.target[4]==0);
            if(r->step<2 || id==7)assert(cmd==0);
            peak=fmaxf(peak,fabsf(cmd));
            if(k==6 && n==800){servo_test_stop("manual_stop");break;}
            float target=k==5?9:(k==3?-10:10)*cmd;
            omega+=(target-omega)*.005f/.28f;angle+=omega*.005f;
            test_nav.attitude_quaternion[0]=cos(angle*MOTION_PI/360);
            test_nav.attitude_quaternion[3]=sin(angle*MOTION_PI/360);
            test_nav.gyro_rps[2]=omega*MOTION_PI/180;
            if(k==7 && n==400)test_nav.raw_gyro_rps[1]=5;
            probe_tick(5);
        }
        test_nav.raw_gyro_rps[1]=0;
        if(k<6){
            assert(s_pool_trial.sequence.state==POOL_TRIAL_CENTERING && !r->paired_response);
            for(unsigned n=0;n<400;n++)probe_tick(5);
            assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE);
            assert(r->stop_revision==s_motion.parameter_revision);
            if(id==7)assert(!peak && r->state==YP_STABLE && r->step==6 && !r->response);
            else if(k==5)assert(!peak && r->state==YP_REJECT && r->reason==YP_BASELINE && r->step==2);
            else if(k==3)assert(r->state==YP_REJECT && r->reason==YP_PREDICTION);
            else assert(peak>.99f && r->state==YP_ESTIMATE && r->step==8 && fabsf(r->response-10)<.4f);
            assert((k==2)==(r->paired_response>0));
        }else assert(r->state==YP_ABORT && !r->stop_revision && !r->paired_response);
        all_stopped();assert(!s_yaw_probe_owner && parameter_equal(&backup,&s_motion.config));
        assert(servo_pool_trial_start(6,&c,NULL)==ESP_ERR_INVALID_STATE);
    }
    puts("PASS trial 6/7: neutral, short DW pair, reversal, early rejection, abort and restore");
}

static void test_water_pair(motion_config_t c)
{
    const motion_config_t backup=s_motion.config;
    const bool saved=s_motion.parameters_saved;
    const float zero[3]={0};
    yaw_probe_result_t *r=&s_pool_trial.yaw_probe;
    assert(servo_pool_trial_start(5,&c,NULL)==ESP_OK);
    assert(!servo_installation_idle() && s_yaw_probe_owner);
    assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);
    assert(servo_pool_trial_start(1,&backup,NULL)==ESP_ERR_INVALID_STATE);
    assert(servo_test_claim_channel(0)==ESP_ERR_INVALID_STATE);
    assert(servo_group_command(true,center,500)==ESP_ERR_INVALID_STATE);
    assert(servo_test_command(true,1500,500)==ESP_ERR_INVALID_STATE);
    assert(servo_group_set_current_protection(false)==ESP_ERR_INVALID_STATE);
    assert(servo_imu_mount_save(zero)==ESP_ERR_INVALID_STATE);
    assert(servo_parameters_apply(&backup,s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    assert(servo_parameters_save(s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    assert(servo_parameters_apply_save(&backup,s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    assert(r->state==YP_ABORT && !r->stop_revision && parameter_equal(&s_motion.config,&backup));
    for(unsigned k=0;k<7;k++){
        fresh(10001);
        if(k==2)c.unified_depth_kp+=.05f;
        assert(servo_pool_trial_start(5,&c,NULL)==ESP_OK);
        if(k==1)assert(r->previous_session && r->previous_response<0);
        else if(k==2 || k>=4)assert(!r->previous_session);
        test_nav.attitude_quaternion[0]=1;test_nav.attitude_quaternion[3]=0;
        test_nav.gyro_rps[2]=0;
        probe_tick(19995);all_stopped();probe_tick(5);
        assert(s_motion.active && r->session==s_motion.session_id && !motion_set_frequency(&s_motion,1.2f));
        assert(!motion_pool_request(&s_motion,r->session,r->revision,test_now,test_now,1.1f));
        float angle=0,omega=0;
        for(unsigned n=0;n<6001 && s_motion.active;n++){
            float cmd=s_motion.unified.q[U_EQ]/4;
            assert(fabsf(cmd)<=1.001f && !s_motion.unified.forward_request_n);
            omega+=(-10*cmd-omega)*.005f/.28f;angle+=omega*.005f;
            test_nav.attitude_quaternion[0]=cos(angle*MOTION_PI/360);
            test_nav.attitude_quaternion[3]=sin(angle*MOTION_PI/360);
            test_nav.gyro_rps[2]=omega*MOTION_PI/180;
            if(k==4 && n==700){servo_test_stop("manual_stop");break;}
            if(k==5 && n==700)test_nav.raw_gyro_rps[1]=5;
            if(k==6 && n==700)s_pool_trial.sequence.stage_start_us=test_now*1000-30000000;
            probe_tick(5);
        }
        test_nav.raw_gyro_rps[1]=0;
        if(k<=3){
            assert(!s_motion.active && s_state.enabled && s_pool_trial.sequence.state==POOL_TRIAL_CENTERING);
            assert(r->state==YP_ESTIMATE && fabsf(r->response+10)<.6f && !r->paired_response);
            for(unsigned n=0;n<399;n++)probe_tick(5);
            assert(s_state.enabled && !r->stop_revision);
            if(k==3){fresh(5);test_power.adc_valid[0]=false;tick();}
            else probe_tick(5);
        }
        all_stopped();
        assert(!s_yaw_probe_owner && parameter_equal(&backup,&s_motion.config) && saved==s_motion.parameters_saved);
        if(k<=2){
            assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE && r->stop_revision==s_motion.parameter_revision);
            assert((k==1)==(r->paired_response<0));
        }else{
            assert(r->state==YP_ABORT && !r->stop_revision && !r->paired_response);
            if(k==6)assert(r->reason==YP_TIMEOUT);
        }
        fresh(9999);assert(servo_pool_trial_start(5,&c,NULL)==ESP_ERR_INVALID_STATE);
    }
    puts("PASS trial 5: paired polarity, interlocks, restoration, power, IMU, stop and timeout");
}

static esp_err_t water_start(unsigned id,unsigned wrist)
{
    return servo_water_start(id,wrist,70,wrist==WATER_OPEN?520:0,s_motion.parameter_revision,s_motion.session_id);
}

static void test_direct_hold(void)
{
    const motion_config_t backup=s_motion.config;
    test_depth.valid=true;test_depth.depth_m=1;test_depth.config.rate_hz=10;
    test_depth.measured_rate_hz=10;test_nav.gyro_rps[2]=0;
    test_nav.attitude_quaternion[0]=1;test_nav.attitude_quaternion[3]=0;
    probe_tick(10002);
    assert(water_start(WATER_DIRECT,WATER_OPEN)==ESP_ERR_INVALID_ARG);
    assert(water_start(WATER_DIRECT,WATER_FOLDED)==ESP_ERR_INVALID_ARG);
    uint32_t rev=s_motion.parameter_revision,session=s_motion.session_id;
    assert(servo_water_start(WATER_DIRECT,2,70,680,rev+1,session)==ESP_OK);
    assert(!s_yaw_probe_owner && !s_pool_trial.water.source_session);
    probe_tick(19995);all_stopped();
    test_depth.depth_m=1.2f;
    float yaw=25,rate=0,peak=0,top=0;
    test_nav.attitude_quaternion[0]=cos(yaw*MOTION_PI/360);
    test_nav.attitude_quaternion[3]=sin(yaw*MOTION_PI/360);
    probe_tick(5);
    assert(s_motion.active && fabsf(s_motion.target_yaw_deg-25)<.01f);
    assert(fabsf(s_motion.depth_target_m-1.2f)<.001f);
    for(unsigned n=0;n<12000;n++){
        float u=s_motion.unified.wrench[5]/.012f;
        if(n){
            assert(s_pool_trial.water.network && s_water_work.locked && !s_pool_trial.water.anchor);
            assert(s_motion.unified.allocation_evaluations==1 && s_pool_trial.water.effective>0);
            assert(water_pulses_allowed(WATER_OPEN,false,&s_motion.config,s_group.pulse_us));
            pilot9_gait_t g=pilot9_unpack(s_motion.unified.q);
            assert(pilot9_valid_gait(&g) && fabsf(g.a)<=33.75f && motion_range(g.b,0,40));
            assert(fabsf(g.a)+fabsf(g.c)+fabsf(g.d)<=37.5f);
            assert(motion_range(s_motion.current_frequency_hz,.8f,1.5f));
        }
        float t=.005f*n;
        test_depth.depth_m=1.2f+.03f*fmaxf(0,1-fabsf(t-6));
        rate+=(10*u-rate)*.005f/.28f;
        float sensed=rate+(n>=200 && n<400?12:0);
        yaw+=.005f*sensed;
        test_nav.attitude_quaternion[0]=cos(yaw*MOTION_PI/360);
        test_nav.attitude_quaternion[3]=sin(yaw*MOTION_PI/360);
        test_nav.gyro_rps[2]=sensed*MOTION_PI/180;
        peak=fmaxf(peak,-u);top=fmaxf(top,s_motion.current_frequency_hz);
        probe_tick(5);
    }
    assert(s_pool_trial.sequence.state==POOL_TRIAL_RUNNING);
    fprintf(stderr,"Pilot9 yaw: peak %.3f, final %.3f deg, max %.3f Hz, updates %u\n",
        peak,yaw,top,(unsigned)s_pool_trial.water.updates);
    assert(peak>.25f && fabsf(yaw-25)<1 && top>1 && top<=1.5f);
    assert(s_motion.unified.allocations>=2900 && s_pool_trial.water.beats>=45);
    for(unsigned i=0;i<460;i++)probe_tick(5);
    assert(s_pool_trial.sequence.state==POOL_TRIAL_RUNNING && s_motion.active);
    servo_test_stop("manual_stop");
    assert(s_pool_trial.sequence.state==POOL_TRIAL_CANCELLED);
    all_stopped();assert(parameter_equal(&backup,&s_motion.config));
    assert(servo_water_start(WATER_DIRECT,2,70,680,s_motion.parameter_revision,s_motion.session_id)==ESP_OK);
    servo_test_stop("manual_stop");probe_tick(20005);all_stopped();
    assert(s_pool_trial.sequence.state==POOL_TRIAL_CANCELLED);
    puts("PASS direct open-wrist yaw and depth hold without prior pair, disturbance, stop and rearm");
}

static void test_pool_tasks(void)
{
    const motion_config_t original=s_motion.config;
    const unsigned ids[]={WATER_DIRECT,WATER_FORWARD,WATER_HOLD,WATER_DIRECT,WATER_DIRECT,
                          WATER_DIRECT,WATER_DIRECT,WATER_DIRECT,WATER_DIRECT,WATER_DIRECT,
                          WATER_COORD,WATER_COORD,WATER_COORD,
                          WATER_COORD,WATER_HOLD,WATER_FORWARD,WATER_DIRECT};
    const bool saved=s_motion.parameters_saved;
    for(unsigned n=0;n<sizeof ids/sizeof *ids;n++){
        unsigned wrist=n==1 || n==11?WATER_FOLDED:WATER_OPEN;
        water_task_t t={.enabled=true,.wait_s=n==0?60:1,.run_s=n==0?60:8,
            .min_hz=.85f,.start_hz=1,.max_hz=n?1.25f:1.5f,
            .a_deg=n==1?44:45,.b_deg=n==1?34:40,
            .depth_kp=.68f,.depth_ki=.13f,.depth_kd=.95f,
            .yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=80,.forward_pct=65};
        unsigned id=ids[n],extra=wrist==WATER_OPEN?680:0;
        if(id==WATER_COORD){
            if(n==11)t.forward_pct=0;
            assert(servo_water_task_start(id,wrist,80,extra,s_motion.parameter_revision,s_motion.session_id,&t)==ESP_ERR_INVALID_ARG);
        }
        test_nav.gyro_rps[2]=0;test_depth.valid=test_depth.zeroed=true;
        test_depth.depth_m=1;test_depth.measured_rate_hz=7.8f;
        test_nav.attitude_quaternion[0]=1;
        for(unsigned i=1;i<4;i++)test_nav.attitude_quaternion[i]=0;
        probe_tick(5);
        t.log_enabled=n!=0;t.ballast_g=45;
        if(n==12){t.fast_stroke=t.maneuver=true;t.stroke_ratio=2;t.lift_ratio=1.8f;}
        if(n>=13){
            t.c5=true;t.c5_beta_pct=(n-13)*33;
            t.a_deg=t.b_deg=54.9f;t.max_hz=1.5f;t.min_hz=.2f;
            assert(!water_task_allowed(&t,id,WATER_FOLDED,80,0));
            assert(servo_water_task_start(id,wrist,80,extra,s_motion.parameter_revision,
                                          s_motion.session_id,&t)==ESP_ERR_INVALID_ARG);
        }
        water_plan_t plan={.id=id,.wrist=wrist,.weight_mn=80,.w4_extra_um=extra,.task=t,
            .revision=s_motion.parameter_revision,.session=s_motion.session_id};
        assert(servo_water_upload(&plan)==ESP_OK);
        uint32_t stale=s_pool_trial.pending.plan_id;
        assert(stale && !s_water_owner && !s_state.enabled && s_motion.parameter_revision==plan.revision);
        if(n==0){
            servo_test_stop("manual_stop");
            assert(!s_pool_trial.pending.plan_id && servo_water_launch(stale,plan.revision,plan.session)==ESP_ERR_INVALID_STATE);
            all_stopped();
        }
        ++plan.revision;++plan.session;
        if(t.c5){
            assert(servo_water_upload(&plan)==ESP_ERR_INVALID_STATE);
            assert(servo_water_launch(stale,plan.revision,plan.session)==ESP_ERR_INVALID_STATE);
            --plan.revision;--plan.session;
        }
        assert(servo_water_upload(&plan)==ESP_OK);
        assert(s_pool_trial.pending.revision==s_motion.parameter_revision &&
               s_pool_trial.pending.session==s_motion.session_id);
        uint32_t token=s_pool_trial.pending.plan_id;
        assert(token!=stale && servo_water_launch(stale,plan.revision,plan.session)==ESP_ERR_INVALID_STATE);
        assert(servo_water_launch(token,plan.revision,plan.session)==ESP_OK);
        assert(!s_pool_trial.pending.plan_id && s_pool_trial.water.plan_id==token);
        assert(servo_water_launch(token,plan.revision,plan.session)==ESP_ERR_INVALID_STATE);
        assert(servo_water_upload(&plan)==ESP_ERR_INVALID_STATE);
        assert(s_pool_trial.water.task.ballast_g==45 && s_pool_trial.water.weight_mn==80);
        uint32_t wait=s_pool_trial.sequence.placement_ms;
        assert(wait==(unsigned)t.wait_s*1000);
        assert(!s_yaw_probe_owner && !s_pool_trial.water.source_session);
        test_depth.valid=false;probe_tick(wait-5);all_stopped();
        test_nav.attitude_quaternion[0]=cos(75*MOTION_PI/360);
        test_nav.attitude_quaternion[1]=sin(75*MOTION_PI/360);
        if(n==6)failed_channel=s_channels[3];
        test_depth.valid=true;probe_tick(5);
        if(n==6){
            failed_channel=-1;
            all_stopped();
            assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED && s_state.last_error==ESP_FAIL);
            assert(!strcmp(s_pool_trial.sequence.reason,"motion_driver_error"));
            assert(!s_water_owner && parameter_equal(&original,&s_motion.config));
            probe_tick(50);all_stopped();continue;
        }
        assert(s_motion.active && s_state.enabled && s_pool_trial.water.session==s_motion.session_id);
        assert(fabsf(s_motion.body_rpy_deg[0]-75)<.01f);
        assert(water_log_samples(&s_pool_trial.water.task,s_pool_trial.water.session,s_motion.session_id)==t.log_enabled);
        assert(water_log_samples(&s_pool_trial.water.task,s_pool_trial.water.session,s_motion.session_id+1));
        if(n==12){
            assert(s_pool_trial.water.task.fast_stroke);
            for(unsigned i=0;i<300;i++)probe_tick(5);
            assert(s_motion.active && (s_motion.unified.flags&WATER_M_ACTIVE));
            fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;
            test_power.adc_valid[1]=test_power.midpoint_connected=false;
            test_power.adc_raw[1]=71;
            tick();assert(s_motion.active && s_state.enabled);
            servo_water_power_fault_t fault=s_pool_trial.power_fault;
            assert(fault.warning_only && fault.ms==test_now && fault.sample_ms==test_power.updated_ms &&
                   fault.valid[0] && !fault.valid[1] && !fault.midpoint && fault.raw[1]==71);
            probe_tick(5);
            for(unsigned j=0;j<120;j++){
                fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;
                test_power.updated_ms=test_now-502-5*j;
                tick();
                assert(s_state.enabled && s_motion.active && !s_group.battery_valid);
                if(!j)fault=s_pool_trial.power_fault;
                assert(fault.warning_only && fault.ms-fault.sample_ms==502 &&
                       s_pool_trial.power_fault.ms==fault.ms);
            }
            fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;
            test_power.upper_cell_v=3.5f;
            tick();all_stopped();
            assert(s_state.locked_out && !strcmp(s_group.protection.reason,"battery_low_pwm_stop"));
            assert(parameter_equal(&s_motion.config,&original));
            reset();
            fresh(5);continue;
        }
        unsigned changed=0;
        bool beyond_40=false;
        float peak_z=0,peak_v=0,peak_yaw=0;
        for(unsigned i=0;i<(unsigned)t.run_s*200;i++){
            if(n==9 && i==300){
                fresh(5);test_depth.sample_time_ms=test_now;
                test_nav.updated_ms=test_now-MOTION_IMU_MAX_MS-1;tick();
                assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED);
                assert(!strcmp(s_pool_trial.sequence.reason,"imu_invalid"));all_stopped();
                break;
            }
            if(n==5 && i==100){
                test_depth.valid=false;
                for(unsigned miss=0;miss<50;miss++){probe_tick(5);assert(s_motion.active);}
                probe_tick(5);all_stopped();
                assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED);
                test_depth.valid=true;break;
            }
            if(n==3 && i==300){servo_test_stop("manual_stop");break;}
            if(n==7 && i==300){
                failed_channel=s_channels[4];probe_tick(5);failed_channel=-1;
                assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED && s_state.last_error==ESP_FAIL);
                assert(!strcmp(s_pool_trial.sequence.reason,"motion_driver_error"));break;
            }
            if(n==8 && i==300){
                test_nav.raw_gyro_rps[1]=4.36;
                for(unsigned j=0;j<=MOTION_IMU_MAX_MS/5;j++){probe_tick(5);assert(s_motion.active);}
                probe_tick(5);test_nav.raw_gyro_rps[1]=0;
                assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED);
                assert(!strcmp(s_pool_trial.sequence.reason,"water_imu"));break;
            }
            if(n==4 && i==300){
                fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;
                test_power.channels[1].current_a=5.1f;tick();
                assert(s_state.locked_out);all_stopped();reset();break;
            }
            /* 20 cm at 20 cm/s, then hold 50 degrees off heading with
             * 120 degrees of roll for several beats, release and continue. */
            float dz=.2f*fminf(1,fmaxf(0,2-fabsf(.005f*i-3)));
            test_depth.depth_m=1+dz;
            bool push=i>=200 && i<1200;
            double z=push?50*MOTION_PI/360:0,x=push?120*MOTION_PI/360:0;
            test_nav.attitude_quaternion[0]=cos(z)*cos(x);
            test_nav.attitude_quaternion[1]=cos(z)*sin(x);
            test_nav.attitude_quaternion[2]=sin(z)*sin(x);
            test_nav.attitude_quaternion[3]=sin(z)*cos(x);
            test_depth.valid=!(i>=1250 && i<1270);
            if(i>=1250 && i<1270)test_depth.depth_m=NAN;
            test_nav.raw_gyro_rps[1]=i>=500 && i<510?4.36:0;
            if(i==150){
                fresh(5);test_depth.sample_time_ms=test_now;
                test_nav.updated_ms=test_now-13;tick();
                assert(s_motion.active && !s_motion.unified.yaw_cycle.sensor_rejected);
            }else if(t.c5){
                uint16_t prev[5];
                memcpy(prev,s_group.pulse_us,sizeof prev);
                probe_tick(5);
                for(unsigned ch=0;ch<5;ch++){
                    int delta=(int)s_group.pulse_us[ch]-prev[ch];
                    int cap=ch==2?0:ch==0 || ch==3?75:50;
                    assert(delta<=cap && delta>=-cap);
                }
            }else probe_tick(5);
            if(i==506)assert(s_motion.unified.flags&U_IMU_HELD);
            if(i==510)assert(!(s_motion.unified.flags&U_IMU_HELD));
            if(i==1260)assert(s_motion.depth_rejected && isfinite(s_motion.depth_m));
            if(i+1==(unsigned)t.run_s*200)break;
            assert(s_motion.active && s_state.enabled);
            assert(!(s_motion.unified.flags&(127u<<18)) && !s_water_work.support_low);
            peak_z=fmaxf(peak_z,fabsf(s_motion.depth_error_m));
            peak_v=fmaxf(peak_v,fabsf(s_motion.depth_rate_mps));
            peak_yaw=fmaxf(peak_yaw,fabsf(s_motion.yaw_error_deg));
            if(push){
                assert(fabsf(s_motion.body_rpy_deg[0]-120)<.01f);
                assert(fabsf(s_motion.body_rpy_deg[1])<.01f);
            }
            if(s_group.pulse_us[1]!=1500)++changed;
            if(t.c5){
                assert(water_c5_pulses(&s_motion.config,s_group.pulse_us));
                beyond_40|=fabsf((float)s_group.pulse_us[0]-1500)*.06f>40;
            }else assert(water_pulses_allowed(wrist,true,&s_motion.config,s_group.pulse_us));
            assert(s_pool_trial.water.network && s_motion.unified.allocation_evaluations==1);
            assert(s_motion.unified.flags&U_MODEL_EXTRAPOLATED);
            pilot9_gait_t g=pilot9_unpack(s_motion.unified.q);
            assert(pilot9_valid_gait(&g) && motion_range(g.b,0,t.b_deg) && fabsf(g.a)<=t.a_deg);
            assert(fabsf(g.a)+fabsf(g.c)+fabsf(g.d)<=(t.c5?C5_MAX_DEG:water_a_limit(wrist,id!=WATER_FORWARD)));
            assert(s_water_work.adaptive.last_ms==s_motion.updated_ms);
            if(i==900)assert(s_pool_trial.water.beats>0 && s_motion.unified.allocations>180);
            assert(motion_range(s_motion.current_frequency_hz,t.min_hz,t.max_hz));
            if(id==WATER_FORWARD)assert(fabsf(s_motion.unified.target[4]-.13f)<.0001f);
            if(id==WATER_FORWARD && i==900)assert(s_motion.unified.wrench[0]>0);
            if(id==WATER_DIRECT && i==900)assert(s_motion.unified.target[3]<0 && s_motion.unified.wrench[5]<0);
        }
        if(t.c5)assert(beyond_40);
        if(n<3 || id==WATER_COORD || t.c5){
            assert(s_pool_trial.sequence.state==POOL_TRIAL_RUNNING && changed>1000);
            assert(peak_z>.19f && peak_v>.18f && peak_yaw>49);
            assert(!strcmp(s_pool_trial.sequence.reason,"duration_reached_manual_stop"));
            uint16_t initial=s_group.pulse_us[1];
            bool moved=false;
            for(unsigned i=0;i<460;i++){
                probe_tick(5);
                assert(s_state.enabled && s_motion.active && !s_state.deadline_ms);
                moved|=s_group.pulse_us[1]!=initial;
            }
            assert(moved && !s_water_return_ms);
            servo_test_stop("manual_stop");
            assert(s_pool_trial.sequence.state==POOL_TRIAL_CANCELLED);
        }
        all_stopped();assert(parameter_equal(&s_motion.config,&original) && s_motion.parameters_saved==saved);
    }
    test_nav.attitude_quaternion[0]=1;
    for(unsigned i=1;i<4;i++)test_nav.attitude_quaternion[i]=0;
    test_depth.measured_rate_hz=10;
    water_result_t fixed={.id=WATER_DIRECT,.network=true,.effective=WATER_DIRECT_SCALE_DPS,
        .task={.enabled=true,.yaw_kp=.054f,.yaw_pct=100}};
    motion_snapshot_t heading={.yaw_error_deg=179};
    water_work_t work={0};
    pilot9_gait_t gait;
    assert(pilot9_demand(&work,&fixed,&heading,1,&gait) && heading.unified.target[3]>0);
    heading.yaw_error_deg=-179;
    assert(pilot9_demand(&work,&fixed,&heading,1,&gait) && heading.unified.target[3]>0);
    heading.yaw_error_deg=-170;
    assert(pilot9_demand(&work,&fixed,&heading,1,&gait) && heading.unified.target[3]<0);
    heading.unified.filtered_yaw_rate_dps=NAN;
    assert(!pilot9_demand(&work,&fixed,&heading,1,&gait));
    assert(motion_wrap_deg(179-(-179))==-2 && motion_wrap_deg(-179-179)==2);
    puts("PASS Pilot9 #10/11/15/16: 12000 cycles, 20 cm heave, 50 deg yaw, roll 75/120, STOP, overcurrent, depth/gyro timeout, PWM faults");
}

static void test_wrist_launch(void)
{
    const motion_config_t original=s_motion.config;
    for(unsigned variant=0;variant<8;variant++){
        bool variable=variant>=4;
        bool reverse=variant%4==1, at_target=variant%4==2, trip=variant%4==3;
        test_depth.valid=test_depth.zeroed=true;
        test_depth.config.rate_hz=10;
        test_depth.depth_m=at_target?.20:1.05;
        probe_tick(5);
        water_plan_t plan={.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
            .revision=s_motion.parameter_revision,.session=s_motion.session_id,
            .task={.enabled=true,.wait_s=1,.run_s=3,.min_hz=.8f,.start_hz=1,.max_hz=1.5f,
                .a_deg=45,.b_deg=40,.depth_kp=.68f,.depth_ki=.13f,.depth_kd=.95f,
                .yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100,.wrist_assist=true,
                .wrist_delay_s=variable?15:1,.wrist_hz=1,.wrist_close_pct=20,.wrist_hold_pct=9,.wrist_amp_pct=85,.wrist_reverse=reverse,
                .wrist_variable=variable}};
        assert(servo_group_set_current_protection(trip)==ESP_OK);
        assert(servo_water_upload(&plan)==ESP_OK);
        all_stopped();
        assert(servo_water_launch(s_pool_trial.pending.plan_id,plan.revision,plan.session)==ESP_OK);
        probe_tick(995);all_stopped();probe_tick(5);
        assert(s_motion.active && s_group.pulse_us[2]==(reverse?2500:500));
        assert(s_pool_trial.sequence.reference_m==(float)test_depth.depth_m);
        assert(s_pool_trial.sequence.target_m==.20f && s_motion.depth_target_m==.20f);
        unsigned peak=0;
        unsigned delay=200u*plan.task.wrist_delay_s;
        for(unsigned i=1;i<=delay+(variable?1000u:820u);i++){
            fresh(5);test_nav.updated_ms=test_now;
            if(i%20==0)test_depth.sample_time_ms=test_now;
            test_depth.age_ms=(i%20)*5;
            test_depth.valid=i!=70;
            if(trip && i==60){
                test_power.channels[2].current_a=5.1f;
                tick();all_stopped();
                assert(s_state.locked_out && !s_motion.active);
                reset();break;
            }
            tick();
            assert(s_motion.active && s_motion.depth_target_m==.20f);
            assert(water_fin_pulses_within(42,s_group.pulse_us));
            assert(s_group.pulse_us[2]==s_pool_trial.water.wrist_pwm_us);
            unsigned travel=reverse?2500-s_group.pulse_us[2]:s_group.pulse_us[2]-500;
            assert(travel<=1700);
            if(travel>peak)peak=travel;
            if(i<delay){
                assert(!travel && !strcmp(s_pool_trial.water.wrist_phase,"delay"));
                if(i==150)assert(s_motion.unified.ramp>.9f);
            }
            if(i==delay+255 && !variable)assert(!travel);
            if(variable && travel){
                const water_result_t *r=&s_pool_trial.water;
                assert(r->wrist_close_ms>200 && r->wrist_close_ms<=400);
                assert(r->wrist_cycle_ms==r->wrist_close_ms+800);
                assert(r->wrist_stroke_pct>0 && r->wrist_stroke_pct<85);
                assert(travel<=20*r->wrist_stroke_pct+1);
            }
        }
        if(!trip){
            if(variable && !at_target){
                assert(peak>0 && peak<1700 && s_pool_trial.water.wrist_strokes==2);
            }else{
                assert(peak==(at_target?0:1700));
                assert(s_pool_trial.water.wrist_strokes==(at_target?0:1));
                assert(!s_pool_trial.water.wrist_cycle_ms);
            }
            assert(s_pool_trial.sequence.state==POOL_TRIAL_RUNNING);
            servo_test_stop("manual_stop");all_stopped();
        }
        test_depth.age_ms=0;
        assert(parameter_equal(&original,&s_motion.config));
    }
    assert(servo_group_set_current_protection(true)==ESP_OK);
    puts("PASS V1 S2 fixed and variable, absolute 20 cm, both directions, retained hold, manual stop and current trip");
}

static void test_grasp_launch(void)
{
    const motion_config_t original=s_motion.config;
    for(unsigned mode=0;mode<4;mode++){
        bool hybrid=mode>=2,trip=mode%2;
        test_depth.valid=test_depth.zeroed=true;
        test_depth.config.rate_hz=10;
        test_depth.depth_m=.25f;
        probe_tick(5);
        water_plan_t plan={.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
            .revision=s_motion.parameter_revision,.session=s_motion.session_id,
            .task={.enabled=true,.wait_s=1,.run_s=60,.min_hz=.2f,.start_hz=1,.max_hz=1.5f,
                .a_deg=42,.b_deg=40,.depth_kp=1,.depth_ki=.05f,.depth_kd=3.8f,
                .yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100,.wrist_grasp=true,.wrist_reverse=false,
                .grasp_release_cm=20,.grasp_close_ms=1200,.grasp_travel_cm=80}};
        grasp_contact_defaults(&plan.task);
        if(hybrid){
            plan.task.grasp_c4=plan.task.grasp_auto_release=plan.task.log_enabled=true;
            plan.task.grasp_beta_pct=50;
            plan.task.depth_kp=2;
        }
        assert(servo_water_upload(&plan)==ESP_OK);
        assert(servo_water_launch(s_pool_trial.pending.plan_id,plan.revision,plan.session)==ESP_OK);
        probe_tick(995);all_stopped();probe_tick(5);
        assert(s_motion.active && s_group.pulse_us[2]==500 && s_pool_trial.water.network);
        bool down=false,close=false,up=false,cap=false;
        unsigned cue=0,opened=0;
        for(unsigned i=1;i<=(hybrid?4200:2600);i++){
            fresh(5);test_nav.updated_ms=test_now;
            if(i%20==0){
                float t=.005f*i;
                test_depth.sample_time_ms=test_now;
                test_depth.depth_m=.25f+.05f*fminf(t,4)-.1f*unified_clip(t-8,0,2.5f);
                if(hybrid && i>=2100)test_depth.depth_m=.18916f;
            }
            test_depth.age_ms=(i%20)*5;
            if(hybrid && i>=2090 && i<2180)test_power.updated_ms=test_now-502;
            if(trip && (hybrid?cue!=0:close)){
                test_power.channels[2].current_a=5.1f;
                tick();all_stopped();assert(s_state.locked_out && !s_motion.active);
                reset();break;
            }
            tick();
            assert(s_motion.active && s_pool_trial.sequence.target_m==s_motion.depth_target_m);
            assert(s_group.pulse_us[2]==s_pool_trial.water.wrist_pwm_us);
            assert(hybrid?water_endpoint_pulses(&s_motion.config,s_group.pulse_us):
                          water_fin_pulses_within(42,s_group.pulse_us));
            grasp_stage_t stage=s_water_work.grasp.stage;
            bool loaded=hybrid && (stage==GR_LIFT || stage==GR_ARRIVED);
            bool folded=hybrid && s_group.pulse_us[2]!=500;
            assert(s_pool_trial.water.c4_folded==folded);
            assert(!!(s_motion.unified.flags&WATER_C4_FOLDED)==folded);
            if(folded && stage==GR_LIFT && s_motion.unified.target[2]>.479f)
                assert(s_motion.unified.goal[U_B]>40);
            if(loaded){
                assert(s_group.pulse_us[2]==2500);
                if(s_motion.unified.target[2]>.479f)cap=true;
            }else if(!folded)assert(s_motion.unified.target[2]<=.32f);
            if(hybrid)assert(stage!=GR_ARRIVED);
            if(s_pool_trial.water.grasp_cue && !cue){
                assert(i==2100 && stage==GR_RELEASE && s_group.pulse_us[2]==2500);
                cue=i;
            }
            if(stage==GR_RELEASE && !opened){
                assert(cue==i);
                opened=i;
            }
            down|=s_motion.unified.q[U_A]<-10 && s_motion.unified.target[2]<0 && s_group.pulse_us[2]==500;
            close|=s_group.pulse_us[2]>500 && s_group.pulse_us[2]<2400;
            up|=s_group.pulse_us[2]==2500 && s_motion.unified.wrench[2]>.1f;
        }
        assert(down && close);
        if(trip && hybrid)assert(cue && opened==cue && !s_motion.active);
        if(!trip){
            if(hybrid)assert(up && cap && opened && s_water_work.grasp.stage==GR_DONE && s_group.pulse_us[2]==500);
            else assert(up && s_water_work.grasp.stage==GR_ARRIVED && s_group.pulse_us[2]==2500);
            assert(fabsf(s_motion.depth_target_m-.20f)<.001f);
            servo_test_stop("manual_stop");all_stopped();
        }
        test_depth.age_ms=0;
        assert(parameter_equal(&original,&s_motion.config));
    }
    puts("PASS V1 Pilot9 GRASP16: active dive, changing target, S2 close, lift, hold, stop and current trip");
}

static void test_water_k(unsigned wrist)
{
    unsigned other=3-wrist;
    unsigned extra=wrist==WATER_OPEN?520:0;
    assert(servo_water_start(WATER_HOLD,WATER_OPEN,70,0,s_motion.parameter_revision,s_motion.session_id)==ESP_ERR_INVALID_ARG);
    assert(servo_water_start(WATER_HOLD,WATER_OPEN,70,681,s_motion.parameter_revision,s_motion.session_id)==ESP_ERR_INVALID_ARG);
    assert(servo_water_start(WATER_HOLD,WATER_FOLDED,70,1,s_motion.parameter_revision,s_motion.session_id)==ESP_ERR_INVALID_ARG);
    assert(water_start(WATER_HOLD,0)==ESP_ERR_INVALID_ARG);
    assert(water_start(WATER_HOLD,3)==ESP_ERR_INVALID_ARG);
    float limit=wrist==WATER_OPEN?37.5f:47.5f;
    float corner[4]={limit,40,-limit,-40};
    assert(water_angles_allowed(wrist,false,corner) && !water_angles_allowed(0,false,corner));
    uint16_t pulse[5]={1500,1500,(uint16_t)lroundf(s_motion.config.center_us[2]+s_motion.config.trim_us[2]),1500,1500};
    assert(water_pulses_allowed(wrist,false,&s_motion.config,pulse));
    ++pulse[2];assert(!water_pulses_allowed(wrist,false,&s_motion.config,pulse));--pulse[2];
    pulse[1]=1960;
    assert(water_pulses_allowed(wrist,false,&s_motion.config,pulse)==(wrist==WATER_FOLDED));
    for(unsigned i=0;i<4;++i){
        float old=corner[i];corner[i]*=1.0001f;
        assert(!water_angles_allowed(wrist,false,corner));
        corner[i]=NAN;assert(!water_angles_allowed(wrist,false,corner));corner[i]=old;
    }
    assert(water_hz(false,250,0)==1.5f && water_hz(true,250,0)==1.5f);
    for(int j=80;j<=150;++j)for(int f=0;f<=1;f++){
        float hz=.01f*j;
        assert(fabsf(water_hz(f,water_lift_mn(f,hz,.2f),.2f)-hz)<1.e-5f);
    }
    motion_config_t original=s_motion.config;
    yaw_probe_result_t *p=&s_pool_trial.yaw_probe;
    water_result_t *r=&s_pool_trial.water;
    unsigned cases[]={WATER_ZERO,WATER_HOLD,WATER_FORWARD,WATER_PAIR,WATER_PAIR,WATER_LOCK,
                     WATER_PAIR,WATER_PAIR,WATER_HOLD,WATER_FORWARD,WATER_HOLD,
                     WATER_FORWARD,WATER_HOLD,WATER_HOLD,WATER_ZERO,WATER_FORWARD,WATER_HOLD,
                     WATER_DIRECT,WATER_DIRECT,WATER_DIRECT,WATER_DIRECT,WATER_DIRECT,WATER_HOLD};
    for(unsigned k=0;k<sizeof cases/sizeof *cases;++k){
        unsigned id=cases[k];
        test_nav.attitude_quaternion[0]=1;test_nav.attitude_quaternion[3]=0;
        test_nav.gyro_rps[2]=0;test_depth.depth_m=1;probe_tick(10002);
        test_depth.config.rate_hz=5;test_depth.measured_rate_hz=10;
        assert(water_start(WATER_HOLD,wrist)==ESP_ERR_INVALID_STATE);
        test_depth.config.rate_hz=10;test_depth.measured_rate_hz=7.99;
        assert(water_start(WATER_PAIR,wrist)==ESP_ERR_INVALID_STATE);
        test_depth.measured_rate_hz=10;
        if(id!=WATER_LOCK)assert(water_start(WATER_LOCK,wrist)==ESP_ERR_INVALID_STATE);
        else {
            assert(water_pair_ready(p));
            test_depth.config.rate_hz=20;
            assert(water_start(id,wrist)==ESP_ERR_INVALID_STATE);
            test_depth.config.rate_hz=10;
            assert(water_start(id,other)==ESP_ERR_INVALID_STATE);
            assert(servo_water_start(id,wrist,71,extra,s_motion.parameter_revision,s_motion.session_id)==ESP_ERR_INVALID_STATE);
            if(extra)assert(servo_water_start(id,wrist,70,extra-1,s_motion.parameter_revision,s_motion.session_id)==ESP_ERR_INVALID_STATE);
        }
        if(!water_trial(id))
            assert(servo_water_start(id,wrist,70,extra,s_motion.parameter_revision+1,s_motion.session_id)==ESP_ERR_INVALID_STATE);
        uint32_t prior_revision=s_motion.parameter_revision;
        bool direct=id==WATER_DIRECT;
        if(direct){
            water_task_t task={.enabled=true,.log_enabled=true,.ballast_g=-1,.wait_s=20,.run_s=60,
                .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=water_amplitude(wrist,id),.b_deg=40,
                .depth_kp=.68f,.depth_ki=.13f,.depth_kd=.95f,.yaw_kp=.054f,.yaw_kd=.0233f,
                .yaw_pct=100,.forward_pct=100};
            assert(servo_water_task_start(id,wrist,70,wrist==WATER_OPEN?680:0,
                    prior_revision,s_motion.session_id,&task)==ESP_OK);
        }else assert(water_start(id,wrist)==ESP_OK);
        assert(s_water_owner);
        if(direct)assert(!s_yaw_probe_owner && !r->source_session && !r->anchor && !r->gain);
        assert(s_motion.parameter_revision==prior_revision+1);
        assert(r->wrist==wrist && r->w4_extra_um==(direct && extra?680:extra) && s_motion.config.unified_frequency_max_hz==1.5f);
        assert(servo_parameters_save(s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
        assert(servo_pool_trial_start(1,&original,NULL)==ESP_ERR_INVALID_STATE);
        assert(servo_group_set_current_protection(false)==ESP_ERR_INVALID_STATE);
        if(!direct)assert(water_start(id,other)==ESP_ERR_INVALID_STATE);
        if(k==0){
            test_nav.attitude_quaternion[0]=cos(70*MOTION_PI/360);
            test_nav.attitude_quaternion[1]=sin(70*MOTION_PI/360);
        }
        probe_tick(19995);all_stopped();probe_tick(5);
        assert(s_motion.active && s_motion.session_id==r->session);
        assert(s_motion.parameter_revision==prior_revision+2);
        assert(servo_motion_set_frequency(s_motion.session_id,1.1f)==ESP_ERR_INVALID_STATE);
        float angle=0,omega=0,peak=0,peak_hz=0;
        unsigned restrained=0,last_outside=0;
        unsigned segments=0;
        int last=0;
        unsigned n=0;
        for(;n<(direct?12000u:4000u) && s_motion.active;n++){
            const float *q=s_motion.unified.q;
            assert(r->network==water_trial(id));
            float u=r->network?s_motion.unified.wrench[5]/.012f:q[U_EQ]/YAW_K_EQ_DEG;
            if(id==WATER_PAIR){
                if(n<1400)assert(u==0 && p->step<2);
                if(fabsf(u)>.95f && (u>0?1:-1)!=last){
                    last=u>0?1:-1;
                    assert(last==((segments%2==0)!=yaw_probe_reverse(p)?1:-1));
                    segments++;
                }
                assert(n<3800);
            }
            if(n){
                if(r->network){
                    pilot9_gait_t g=pilot9_unpack(q);
                    assert(pilot9_valid_gait(&g) && fabsf(g.a)<=water_amplitude(wrist,id) && motion_range(g.b,0,40));
                    assert(s_motion.unified.allocation_evaluations==1 && isfinite(u));
                    assert((s_motion.unified.target[4]>0)==(id==WATER_FORWARD));
                }else{
                    assert(fabsf(u)<=1.001f && fabsf(q[U_DW]-YAW_K_DW*u)<.0001f);
                    assert(!q[U_W] && q[U_A]==water_amplitude(wrist,id) && q[U_B]==40);
                }
                assert(water_angles_allowed(wrist,false,s_motion.unified.angles_deg));
                assert(motion_range(q[U_F],.8f,1.5f));
                if(id!=WATER_PAIR && !water_heading(id))assert(u==0);
                if(direct)assert(!s_motion.unified.probe_active && motion_range(r->effective,12,18));
                peak_hz=fmaxf(peak_hz,q[U_F]);peak=fmaxf(peak,fabsf(u));
            }
            if(k==8 && n==300){servo_test_stop("manual_stop");break;}
            if(k==9 && n==300)test_nav.raw_gyro_rps[0]=5;
            if(k==10 && n==300)test_depth.valid=false;
            if(k==11 && n==300)s_motion.unified.q[U_A]=limit+1;
            if(k==12 && n==300)r->wrist=other;
            if(k==13 && n>=300)test_depth.depth_m=1.5;
            if(k==14 && n==300)r->w4_extra_um++;
            if(k==15 && n==300)test_depth.measured_rate_hz=6;
            if(k==16 && n==300)test_depth.config.rate_hz=50;
            if((k==17 || k==18) && n==300){
                fresh(5);
                test_depth.sample_time_ms=test_nav.updated_ms=test_now;
                if(k==17)test_power.channels[0].current_a=5.5f;
                else test_power.midpoint_v=3.5f;
                tick();
                assert(!s_motion.active && s_state.locked_out);
                break;
            }
            if(k==1 && n==230)test_depth.depth_m=1.5;
            if(k==1 && n==231){assert(s_motion.depth_rejected);test_depth.depth_m=1;}
            if(k==1 && n>=400 && n<800)test_depth.depth_m+=.00005;
            float kick=water_heading(id) && n>=600 && n<800?18:0;
            omega+=(((k==6 || k==7)?-10:10)*u-omega)*.005f/.28f;
            if(k==20){
                /* Force 20 cm down and 90 degrees off course, restrain for
                 * seven seconds, then release without changing either target. */
                if(n>=600 && n<800)test_depth.depth_m+=.001;
                if(n>=2200 && n<2400)test_depth.depth_m-=.001;
                if(n>=600 && n<2200){omega=0;kick=n<800?90:0;}
                if(n==2000){
                    assert(fabsf(s_motion.depth_target_m-1)<.001f && fabsf(s_motion.target_yaw_deg)<.01f);
                    assert(s_motion.unified.target[2]>.19f && s_motion.unified.target[3]<-.011f);
                    assert(q[U_F]>1 && u<0 && s_state.enabled);
                }
                assert(!(s_motion.unified.flags&(127u<<18)));
                if(fabsf(s_motion.yaw_error_deg)>89 && s_motion.depth_error_m>.19f)++restrained;
            }
            angle+=(omega+kick)*.005f;
            test_nav.attitude_quaternion[0]=cos((k==0?70:angle)*MOTION_PI/360);
            test_nav.attitude_quaternion[3]=sin(angle*MOTION_PI/360);
            test_nav.gyro_rps[2]=(omega+kick)*MOTION_PI/180;
            if((k==21 || k==22) && n>=300 && n<=303){
                double tilt=(n==302?0:n==301?-30:30)*MOTION_PI/360;
                test_nav.attitude_quaternion[0]=cos(tilt);
                test_nav.attitude_quaternion[n==303?2:1]=sin(tilt);
            }
            if((k==21 || k==22) && n==304)test_nav.attitude_quaternion[2]=0;
            if(direct && fabsf(angle)>2)last_outside=n;
            probe_tick(5);
            if((k==21 || k==22) && n>=300 && n<=303){
                assert(s_motion.active && s_state.enabled);
                assert((fabsf(s_motion.body_rpy_deg[0])>20)==(n==300||n==301));
                assert((fabsf(s_motion.body_rpy_deg[1])>20)==(n==303));
                assert(!(s_motion.unified.flags&(127u<<18)));
            }
        }
        test_nav.raw_gyro_rps[0]=0;test_nav.attitude_quaternion[1]=0;test_depth.valid=true;
        if(k<8 || k==15 || k>=19){
            if(water_trial(id)){
                assert(s_motion.active && s_state.enabled && !s_state.deadline_ms);
                assert(s_pool_trial.sequence.state==POOL_TRIAL_RUNNING && !s_water_return_ms);
                assert(!strcmp(s_pool_trial.sequence.reason,"duration_reached_manual_stop"));
                servo_test_stop("manual_stop");
                assert(s_pool_trial.sequence.state==POOL_TRIAL_CANCELLED);
            }else{
            assert(s_pool_trial.sequence.state==POOL_TRIAL_CENTERING);
            assert(s_water_return_ms);
            for(unsigned i=0;i<WATER_RETURN_MS/5;++i){
                uint16_t prev[5];memcpy(prev,s_group.pulse_us,sizeof prev);
                probe_tick(5);
                assert(water_pulses_allowed(wrist,false,&s_motion.config,s_group.pulse_us));
                for(unsigned j=0;j<5;j++)assert(abs((int)prev[j]-(int)s_group.pulse_us[j])<=18);
            }
            assert(!s_water_return_ms && s_state.enabled && s_state.deadline_ms==test_now+2000);
            for(unsigned j=0;j<5;++j)
                assert(s_group.pulse_us[j]==lroundf(s_motion.config.center_us[j]+s_motion.config.trim_us[j]));
            for(unsigned i=0;i<400;++i)probe_tick(5);
            assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE);
            }
            if(k==0)assert(p->state==YP_STABLE && !p->paired_response && p->peak_tilt>69 && p->peak_pitch<1);
            if(k==1)assert(peak_hz>1.02f && r->trim_n>0);
            if(id==WATER_PAIR){
                assert(p->state==YP_ESTIMATE && p->axis==YAW_AXIS_K && peak>.99f);
                assert(segments==3 && p->step==10 && yaw_probe_length(p)==10);
            }
            if(k==4)assert(fabsf(p->paired_response-10)<.5f);
            if(k==5)assert(fabsf(angle)<1 && peak>.35f && fabsf(r->anchor-10)<.5f);
            if(k==19)assert(n==12000 && fabsf(angle)<1 && peak>.35f && !r->anchor && r->beats>0);
            if(k==19 || k==20)printf("Pilot9 yaw wrist %u case %u settle +/-2 deg %u ms\n",wrist,k,last_outside*5);
            if(k==20){
                assert(restrained>=1399 && n==12000 && fabsf(angle)<1 && r->beats>0);
                puts("PASS 60s Pilot9 hold: forced 20 cm depth, 90 deg yaw, sustained restraint, release and return");
            }
            if(k==7)assert(p->paired_response< -9 && !water_pair_ready(p));
        }else assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED ||
                     s_pool_trial.sequence.state==POOL_TRIAL_CANCELLED);
        all_stopped();assert(!s_water_owner && parameter_equal(&original,&s_motion.config));
        assert(s_motion.parameter_revision==prior_revision+3);
        if(k==11 || k==14)assert(!strcmp(s_pool_trial.sequence.reason,"water_clearance"));
        if(k==12)assert(!strcmp(s_pool_trial.sequence.reason,"water_wrist"));
        if(k==13)assert(!strcmp(s_pool_trial.sequence.reason,"water_sensor"));
        if(k==8)assert(!strcmp(s_pool_trial.sequence.reason,"manual_stop"));
        if(k==16)assert(!strcmp(s_pool_trial.sequence.reason,"water_pressure"));
        if(k==17 || k==18){
            assert(!strcmp(s_pool_trial.sequence.reason,k==17?"hard_overcurrent":"battery_low_pwm_stop"));
            reset();
        }
        if(!water_trial(id))assert(water_start(id,wrist)==ESP_ERR_INVALID_STATE);
    }
    water_work_t w={0};
    water_result_t fit={.anchor=10,.gain=10};
    for(int i=0;i<10;i++)assert(water_fit(&w,&fit,.5f,6));
    assert(fit.gain==10 && !fit.updates);
    for(int i=0;i<6;i++)assert(water_fit(&w,&fit,i%2?.5f:-.5f,(i%2?6:-6)+1));
    assert(fit.gain==10.5f && fit.updates==1);
    for(int i=0;i<6;i++)assert(water_fit(&w,&fit,i%2?.5f:-.5f,i%2?-6:6)==(i<5));
    puts("PASS K4 wrist bounds, depth, cruise, measured pair, disturbance lock, reverse rejection and aborts");
}

static void test_pool_forward(bool corrected)
{
    motion_config_t c=motion_defaults();
    c.controller_id=3;c.stabilize=c.depth_hold=c.autonomous=true;
    if(corrected) {
        const int order[4]={1,0,4,3};
        for(unsigned i=0;i<4;i++){c.direction[i]=-1;c.channel[i]=order[i];}
        c.unified_bench_frame=c.unified_heading_gate=true;
        const float demands[2]={.12f,.27f};
        assert(servo_pool_trial_start(3,&c,demands)==ESP_ERR_INVALID_STATE);
        assert(s_motion.config.direction[0]!=-1 || s_motion.config.channel[0]!=1);
        assert(servo_parameters_apply(&c,s_motion.parameter_revision)==ESP_OK);
    }
    test_nav.sensor_ready=true;test_nav.samples=1;test_nav.driver_error=ESP_OK;
    test_nav.attitude_quaternion[0]=1;
    test_depth_override=true;test_depth.valid=test_depth.zeroed=true;
    test_depth.depth_m=1;test_depth.age_ms=0;
    const float forces[2]={.12f,.27f};
    fresh(1);assert(servo_pool_trial_start(3,&c,forces)==ESP_OK);
    const unsigned intervals[]={20000,29995,5,29995,5,2000};
    for(unsigned i=0;i<6;i++) {
        unsigned step=i==0?20000:5;
        for(unsigned elapsed=0;elapsed<intervals[i];elapsed+=step) {
            fresh(step);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
        }
        if(i<4) {
            assert(s_motion.active&&s_pool_trial.sequence.state==POOL_TRIAL_RUNNING);
            float target=(corrected?1:-1)*(i<2?.12f:.27f);
            assert(fabsf(s_motion.config.forward_force_n-target)<1e-6f);
            if(i==1||i==3) {
                assert(fabsf(s_motion.unified.target[4]-target)<1e-6f);
                if(corrected)assert(s_motion.unified.q[U_B]==40);
            }
            assert(s_motion.config.yaw_rate_dps==0);
        }else if(i==4) {
            assert(!s_motion.active&&s_state.enabled&&s_pool_trial.sequence.state==POOL_TRIAL_CENTERING);
        }else {
            all_stopped();assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE);
        }
    }
    if(corrected){
        c.unified_yaw_disable_dw=c.unified_yaw_recovery=c.unified_yaw_recheck=true;
        c.unified_yaw_response_dps=-12;c.unified_depth_kp=.8f;
        assert(motion_config_valid(&c));
        assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);
        assert(servo_parameters_apply(&c,s_motion.parameter_revision)==ESP_ERR_INVALID_ARG);
        assert(servo_parameters_apply_save(&c,s_motion.parameter_revision)==ESP_ERR_INVALID_ARG);
        assert(servo_pool_trial_start(2,&c,NULL)==ESP_ERR_INVALID_ARG);
        assert(servo_pool_trial_start(4,&c,NULL)==ESP_ERR_INVALID_ARG);
        for(int trial=1;trial<=3;trial+=2){
            fresh(1);assert(servo_pool_trial_start(trial,&c,forces)==ESP_OK);
            assert(s_motion.config.unified_yaw_recheck && !s_motion.active);
            assert(!servo_installation_idle());
            const servo_program_config_t shape={1000,1800,3000,1480,1520,false};
            const float limits[5]={1,1,1,1,1},mount[3]={0};
            assert(servo_test_command(true,1500,500)==ESP_ERR_INVALID_STATE);
            assert(servo_group_command(true,center,500)==ESP_ERR_INVALID_STATE);
            assert(servo_group_test_start()==ESP_ERR_INVALID_STATE);
            assert(servo_program_start(0,&shape,1,1,0,0,s_program.revision)==ESP_ERR_INVALID_STATE);
            assert(servo_group_set_external_supply(true)==ESP_ERR_INVALID_STATE);
            assert(servo_group_set_current_protection(false)==ESP_ERR_INVALID_STATE);
            assert(servo_group_configure(limits,100)==ESP_ERR_INVALID_STATE);
            assert(servo_imu_mount_save(mount)==ESP_ERR_INVALID_STATE);
            assert(servo_group_set_pwm_frequency(200)==ESP_ERR_INVALID_STATE);
            all_stopped();
            motion_config_t normal=c;normal.unified_yaw_recheck=false;
            assert(servo_parameters_apply(&normal,s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
            assert(servo_parameters_save(s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
            assert(servo_motion_start(&normal)==ESP_ERR_INVALID_STATE);
            assert(servo_pool_trial_start(1,&normal,NULL)==ESP_ERR_INVALID_STATE);
            assert(servo_pool_trial_start(1,&c,NULL)==ESP_ERR_INVALID_STATE);
            fresh(20000);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
            assert(s_motion.active && s_motion.config.unified_yaw_recheck);
            assert(!motion_set_frequency(&s_motion,1.1f));
            if(trial==3){
                s_group.protection.enabled=false;
                fresh(5);test_depth.sample_time_ms=test_nav.updated_ms=test_now;tick();
                assert(s_pool_trial.sequence.state==POOL_TRIAL_FAILED);
                s_group.protection.enabled=true;
            }else servo_test_stop("manual_stop");
            all_stopped();assert(!s_motion.config.unified_yaw_recheck);
        }
        assert(servo_pool_trial_start(1,&c,NULL)==ESP_OK);
        servo_test_stop("manual_stop");all_stopped();
        assert(!s_motion.config.unified_yaw_recheck);
        test_water_pair(probe_fixture(c));
        test_short_water(probe_fixture(c));
        test_direct_hold();
        test_pool_tasks();
        test_wrist_launch();
        test_grasp_launch();
        test_water_k(WATER_FOLDED);
        test_water_k(WATER_OPEN);
        fresh(10002);
    }
    test_depth_override=false;memset(&test_nav,0,sizeof(test_nav));
    puts("PASS forward trial 30+30 s, empirical direction, neutral 2 s, PWM stop");
}

static void test_identification_pool_entry(void)
{
    motion_config_t c=motion_defaults();
    c.controller_id=3;c.stabilize=c.depth_hold=c.autonomous=true;
    c.unified_adaptation=false;c.unified_identification_mode=U_IDENTIFICATION_DEPTH;
    const float forces[POOL_TRIAL_FORWARD_LEVELS]={.12f,.27f};
    assert(motion_config_valid(&c));
    pool_trial_sequence_t before=s_pool_trial.sequence;
    fresh(1);assert(servo_pool_trial_start(3,&c,forces)==ESP_ERR_INVALID_ARG);
    all_stopped();assert(memcmp(&s_pool_trial.sequence,&before,sizeof before)==0);
    assert(servo_pool_trial_start(1,&c,NULL)==ESP_OK);
    assert(s_motion.config.unified_identification_mode==U_IDENTIFICATION_DEPTH);
    pool_trial_cancel(&s_pool_trial.sequence);servo_test_stop("manual_stop");all_stopped();
    puts("PASS identification rejects forward trial and permits depth-only hold trial");
}

static void test_depth_outlier_runtime(void)
{
    reset();
    memset(&test_nav,0,sizeof(test_nav));test_nav.sensor_ready=true;test_nav.samples=1;
    test_nav.driver_error=ESP_OK;test_nav.updated_ms=test_now;test_nav.attitude_quaternion[0]=1;
    memset(&test_depth,0,sizeof(test_depth));test_depth.valid=test_depth.zeroed=true;
    test_depth.age_ms=0;test_depth.depth_m=1.0f;test_depth.sample_time_ms=test_now;
    test_depth_override=true;
    motion_config_t c=motion_defaults();c.stabilize=c.depth_hold=true;c.unified_adaptation=false;
    c.unified_frequency_max_hz=1.2f;c.unified_attitude_band_deg=15;
    fresh(1);test_nav.updated_ms=test_now;assert(servo_motion_start(&c)==ESP_OK);
    for(unsigned n=0;n<60;n++) {
        fresh(5);test_nav.updated_ms=test_now;
        if(n%10==0){test_depth.sample_time_ms=test_now;test_depth.depth_m=1.0f+(float)(n/10)*.001f;test_depth.age_ms=0;}
        tick();assert(s_motion.active);
    }
    float good_depth=s_motion.depth_m,integral=s_motion.unified.depth_integral_force;
    fresh(5);test_nav.updated_ms=test_now;test_depth.sample_time_ms=test_now;
    test_depth.depth_m=-4.258f;test_depth.age_ms=0;tick();
    assert(s_motion.active && s_motion.depth_rejected && s_motion.depth_rejections==1);
    assert(fabsf(s_motion.depth_m-good_depth)<.002f);
    assert(isfinite(s_motion.unified.target[2])&&fabsf(s_motion.unified.target[2])<.4f);
    assert(fabsf(s_motion.unified.depth_integral_force-integral)<.002f);
    fresh(5);test_nav.updated_ms=test_now;tick();
    assert(s_motion.depth_rejections==1);
    fresh(5);test_nav.updated_ms=test_now;test_depth.sample_time_ms=test_now;
    test_depth.depth_m=1.006f;test_depth.age_ms=0;tick();
    assert(s_motion.active && !s_motion.depth_rejected);
    assert(fabsf(s_motion.depth_m-1.006f)<.002f);
    for(unsigned n=0;n<16&&s_motion.active;n++) {
        fresh(20);test_nav.updated_ms=test_now;test_depth.sample_time_ms=test_now;
        test_depth.depth_m=-4.2f;test_depth.age_ms=0;tick();
    }
    assert(!s_motion.active&&!strcmp(s_motion.reason,"motion_depth_stale"));
    all_stopped();
    test_depth_override=false;memset(&test_nav,0,sizeof(test_nav));
}

static void test_fixed_yaw_trial(void)
{
    motion_config_t before=s_motion.config,c=motion_defaults();
    c.unified_identification_mode=U_IDENTIFICATION_FIXED;
    c.controller_id=3;c.stabilize=true;c.depth_hold=false;
    c.unified_adaptation=false;c.unified_bench_frame=true;c.unified_yaw_disable_dw=true;
    c.unified_identification_gait[U_EQ]=4;
    const unsigned ch[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){c.channel[i]=ch[i];c.direction[i]=-1;}
    assert(motion_config_valid(&c));
    fresh(5);test_nav.sensor_ready=true;test_nav.samples=1;test_nav.driver_error=ESP_OK;
    test_nav.attitude_quaternion[0]=1;test_nav.updated_ms=test_now;
    s_motion.config=c;s_motion.config.direction[0]=1;
    assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);all_stopped();
    s_motion.config=c;
    assert(servo_motion_start(&c)==ESP_OK);
    for(unsigned ms=5;ms<=8000;ms+=5){
        fresh(5);test_nav.updated_ms=test_now;tick();
        assert(s_motion.active==(ms<6000));
        if(ms>=6000 && ms<8000){
            assert(s_state.enabled && !strcmp(s_state.reason,"motion_centering"));
            for(unsigned j=0;j<5;j++)assert(s_group.pulse_us[j]==c.center_us[j]);
        }
    }
    all_stopped();assert(!strcmp(s_state.reason,"motion_complete"));
    assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);all_stopped();
    fresh(10000);test_nav.updated_ms=test_now;
    assert(servo_motion_start(&c)==ESP_OK);
    test_nav.sensor_ready=false;fresh(5);tick();all_stopped();
    assert(!strcmp(s_state.reason,"identification_imu_invalid"));
    s_motion.config=before;memset(&test_nav,0,sizeof(test_nav));
    puts("PASS fixed yaw trial gated installation, 6 s, 2 s neutral, immediate fault stop");
}

static void test_direction_check(void)
{
    fresh(5);
    uint32_t param=s_motion.parameter_revision;
    assert(servo_air_direction(5,s_program.revision,param)==ESP_ERR_INVALID_ARG);
    assert(servo_air_direction(0,s_program.revision,param+1)==ESP_ERR_INVALID_STATE);
    for(unsigned k=0;k<5;k++){
        unsigned center_us=(unsigned)lroundf(s_motion.config.center_us[k]+s_motion.config.trim_us[k]);
        uint32_t revision=s_program.revision;
        fresh(5);assert(servo_air_direction(k,revision,param)==ESP_OK);
        assert(servo_program_set_speed(s_program.session_id,s_program.revision,.2,.2,0,0)==ESP_ERR_INVALID_STATE);
        assert(servo_air_direction(k,s_program.revision,param)==ESP_ERR_INVALID_STATE);
        for(unsigned ms=5;ms<AIR_DIRECTION_MS;ms+=5){
            fresh(5);tick();
            assert(s_program.active && s_program.pulse_us>=center_us && s_program.pulse_us<=center_us+20);
            if(ms<=400 || ms>=1400)assert(s_program.pulse_us==center_us);
            if(ms>=600 && ms<=1200)assert(s_program.pulse_us==center_us+20);
            for(unsigned j=0;j<5;j++)assert((duties[s_channels[j]]!=0)==(j==k));
        }
        fresh(5);tick();all_stopped();
        assert(!strcmp(s_program.reason,"air_complete"));
        assert(servo_air_direction(k,revision,param)==ESP_ERR_INVALID_STATE);
    }
    assert(servo_air_direction(0,s_program.revision,param)==ESP_OK);
    fresh(120);tick();all_stopped();assert(!strcmp(s_program.reason,"servo_program_timing_fault"));
    assert(servo_air_direction(1,s_program.revision,param)==ESP_OK);
    servo_test_stop("manual");all_stopped();fresh(5);tick();all_stopped();
    assert(servo_group_set_current_protection(false)==ESP_OK);
    assert(servo_air_direction(0,s_program.revision,param)==ESP_ERR_INVALID_STATE);
    assert(servo_group_set_current_protection(true)==ESP_OK);
    puts("PASS air direction single channel local deadline and rejection");
}

static void test_onboard_program(void)
{
    servo_program_config_t c={1000,1800,3000,1480,1520,false};
    assert(servo_group_set_pwm_frequency(200)==ESP_OK);
    for(unsigned channel=0;channel<5;channel++){
        fresh(1);uint32_t before=s_program.revision;
        assert(servo_program_start(channel,&c,1,1,0,0,before)==ESP_OK);
        assert(s_program.active && s_program.pulse_us==1500 && !s_state.deadline_ms);
        assert(servo_program_start(channel,&c,1,1,0,0,before)==ESP_ERR_INVALID_STATE);
        assert(servo_group_command(true,center,0)==ESP_ERR_INVALID_STATE);
        assert(servo_test_command_channel(channel,false,1501,0)==ESP_ERR_INVALID_STATE);
        assert(servo_test_claim_channel(channel)==ESP_ERR_INVALID_STATE);
        motion_config_t motion=motion_defaults();
        assert(servo_motion_start(&motion)==ESP_ERR_INVALID_STATE);
        double low=3000,high=1000;unsigned min_pwm=9999,max_pwm=0;
        /* Sixty seconds of real task execution, with NO network/lease calls. */
        for(unsigned j=0;j<12000;j++){
            fresh(5);tick();assert(s_program.active && s_state.enabled);
            if(s_program.position<low)low=s_program.position;
            if(s_program.position>high)high=s_program.position;
            if(s_program.pulse_us<min_pwm)min_pwm=s_program.pulse_us;
            if(s_program.pulse_us>max_pwm)max_pwm=s_program.pulse_us;
            for(unsigned k=0;k<5;k++)assert((duties[s_channels[k]]!=0)==(k==channel));
        }
        assert(low==1000 && high==3000 && min_pwm==1480 && max_pwm==1520);
        assert(s_program.ticks==12000 && s_program.interval_min_ms==5 && s_program.interval_max_ms==5);
        assert(s_program.missed_deadlines==0);
        uint32_t id=s_program.session_id,revision=s_program.revision;
        double position=s_program.position;unsigned pulse=s_program.pulse_us;
        assert(servo_program_set_speed(id+1,revision,.5,.5,0,0)==ESP_ERR_INVALID_STATE);
        assert(servo_program_set_speed(id,revision+1,.5,.5,0,0)==ESP_ERR_INVALID_STATE);
        assert(servo_program_set_speed(id,revision,.5,.5,0,0)==ESP_OK);
        assert(s_program.position==position && s_program.pulse_us==pulse);
        int direction=s_program.direction;fresh(20);tick();
        assert(fabs(s_program.position-(position+direction*80))<1e-6);
        servo_test_stop("manual");all_stopped();assert(!s_program.active);
        assert(servo_program_start(channel,&c,1,1,0,0,before)==ESP_ERR_INVALID_STATE);
        assert(servo_program_set_speed(id,s_program.revision,1,1,0,0)==ESP_ERR_INVALID_STATE);
        fresh(20);tick();all_stopped();
    }
    servo_program_snapshot_t mapped={.config=c,.position=1000};
    assert(servo_program_pulse(&mapped)==1480);
    mapped.config.inversion=true;assert(servo_program_pulse(&mapped)==1520);
    mapped.position=3000;assert(servo_program_pulse(&mapped)==1480);
    mapped.position=1800;assert(servo_program_pulse(&mapped)==1500);
    assert(servo_group_set_pwm_frequency(100)==ESP_ERR_INVALID_ARG);
    assert(servo_group_set_pwm_frequency(50)==ESP_ERR_INVALID_ARG);
    assert(timer_frequency==200 && s_state.pwm_frequency_hz==200);
    all_stopped();
    fresh(1);assert(servo_program_start(0,&c,1,1,0,0,s_program.revision)==ESP_OK);
    assert(duties[s_channels[0]]==(1500U*16384U+2500U)/5000U);
    assert(servo_group_set_pwm_frequency(200)==ESP_ERR_INVALID_STATE);
    for(unsigned j=0;j<20;j++){fresh(5);tick();}
    assert(s_program.ticks==20 && s_program.interval_min_ms==5 && s_program.interval_max_ms==5);
    servo_test_stop("manual");all_stopped();
    servo_test_lock_out(true);all_stopped();assert(!s_program.active);
    assert(servo_program_start(0,&c,1,1,0,0,s_program.revision)==ESP_ERR_INVALID_STATE);
    servo_test_lock_out(false);
    fresh(1);assert(servo_program_start(0,&c,1,1,0,0,s_program.revision)==ESP_OK);
    fresh(101);tick();all_stopped();assert(!strcmp(s_state.reason,"servo_program_timing_fault"));
    fresh(1);assert(servo_program_start(1,&c,1,1,0,0,s_program.revision)==ESP_OK);
    fresh(5);test_power.channels[1].current_a=5;tick();all_stopped();
    assert(!s_program.active && s_state.locked_out);reset();
    fresh(1);assert(servo_program_start(2,&c,1,1,0,0,s_program.revision)==ESP_OK);
    fresh(5);test_power.upper_cell_v=3.65f;tick();all_stopped();
    assert(!s_program.active && battery_fault_latched() && !sleep_called);reset();
    fresh(1);test_power.midpoint_v=3.59;
    assert(servo_program_start(0,&c,1,1,0,0,s_program.revision)==ESP_ERR_INVALID_STATE);all_stopped();reset();
    fresh(1);assert(servo_test_claim_channel(0)==ESP_OK);
    assert(servo_program_start(0,&c,1,1,0,0,s_program.revision)==ESP_ERR_INVALID_STATE);
    assert(servo_test_release_channel(0)==ESP_OK);
    assert(servo_program_start(5,&c,1,1,0,0,s_program.revision)==ESP_ERR_INVALID_ARG);
    assert(servo_program_start(0,&c,NAN,NAN,0,0,s_program.revision)==ESP_ERR_INVALID_ARG);
    assert(servo_program_set_speed(1,1,INFINITY,INFINITY,0,0)==ESP_ERR_INVALID_ARG);
    c.max_angle=c.min_angle;assert(servo_program_start(0,&c,1,1,0,0,s_program.revision)==ESP_ERR_INVALID_ARG);
    all_stopped();assert(servo_group_set_pwm_frequency(200)==ESP_OK);
    puts("PASS onboard sweep: five isolated channels, 60s without network each, endpoints/inversion, phase-continuous speed, fixed 200Hz and rejected 50/100Hz, stale command rejection, stop/OTA/overcurrent/low-voltage/task-delay/PTK interlocks");
}

static control_command_t intent(control_op_t op)
{
    static unsigned id;control_snapshot_t current;control_get(&current);
    control_command_t c={.op=op,.expected_revision=current.revision};
    snprintf(c.id,sizeof(c.id),"%032x",++id);memcpy(c.digest,&id,sizeof(id));return c;
}
static void test_control_service(void)
{
    control_receipt_t r;control_snapshot_t current;fresh(1);all_stopped();
    control_command_t start_intent=intent(CONTROL_SERVO_ENABLE);
    start_intent.args.servo.servo=0;start_intent.args.servo.pulse_us=1500;
    assert(control_service_submit(&start_intent,&r)==ESP_OK);assert(!strcmp(r.phase,"queued"));all_stopped();
    assert(control_service_submit(&start_intent,&r)==ESP_OK && r.duplicate);
    assert(control_service_pending()==1);
    control_command_t stop_intent=intent(CONTROL_STOP);
    assert(control_service_submit(&stop_intent,&r)==ESP_OK);
    assert(control_service_lookup(start_intent.id,&r) && !strcmp(r.phase,"cancelled"));
    control_command_t late=intent(CONTROL_SERVO_ENABLE);late.args.servo=start_intent.args.servo;
    assert(control_service_submit(&late,&r)==ESP_ERR_INVALID_STATE && !strcmp(r.result,"stop_pending"));
    control_service_step();all_stopped();assert(!control_service_pending());
    assert(control_service_submit(&start_intent,&r)==ESP_ERR_INVALID_STATE && r.duplicate);
    start_intent=intent(CONTROL_SERVO_ENABLE);start_intent.args.servo.servo=2;start_intent.args.servo.pulse_us=1500;
    assert(control_service_submit(&start_intent,&r)==ESP_OK);all_stopped();control_service_step();assert(s_state.enabled);
    assert(control_service_lookup(start_intent.id,&r) && !strcmp(r.phase,"completed"));
    unsigned accepted=s_state.accepted_commands;
    assert(control_service_submit(&start_intent,&r)==ESP_OK && r.duplicate);control_service_step();
    assert(s_state.accepted_commands==accepted);
    control_command_t conflict=start_intent;conflict.digest[0]^=0xff;
    assert(control_service_submit(&conflict,&r)==ESP_ERR_INVALID_ARG && !strcmp(r.result,"command_id_conflict"));
    control_command_t move=intent(CONTROL_SERVO_MOVE);move.args.servo.servo=2;move.args.servo.pulse_us=1510;
    assert(control_service_submit(&move,&r)==ESP_OK);
    fresh(5);test_power.channels[2].current_a=5;tick();all_stopped();
    control_service_step();assert(control_service_lookup(move.id,&r) && !strcmp(r.result,"stale_control_revision"));
    all_stopped();reset();
    for(unsigned i=0;i<CONTROL_QUEUE_CAPACITY;i++){
        control_command_t command=intent(CONTROL_PWM_FREQUENCY);command.args.number=200;
        assert(control_service_submit(&command,&r)==ESP_OK);
    }
    control_command_t excess=intent(CONTROL_PWM_FREQUENCY);excess.args.number=200;
    assert(control_service_submit(&excess,&r)==ESP_ERR_INVALID_STATE && !strcmp(r.result,"queue_full"));
    stop_intent=intent(CONTROL_STOP);assert(control_service_submit(&stop_intent,&r)==ESP_OK);
    assert(control_service_pending()==1);control_service_step();all_stopped();
    /* Evicted successful requests are still fenced by the global revision. */
    for(unsigned i=0;i<CONTROL_RECEIPTS+1;i++){
        control_command_t command=intent(CONTROL_PWM_FREQUENCY);command.args.number=200;
        assert(control_execute(&command,&r)==ESP_OK);
    }
    assert(control_execute(&start_intent,&r)==ESP_ERR_INVALID_STATE);all_stopped();
    control_get(&current);assert(!strcmp(current.mode,"idle") && current.rejected);
    assert(lock_depth==0);
    puts("PASS async command mailbox: no output on admission, deduplication/conflicts, stop priority/cancellation, queue backpressure, protection revision fence, eviction-safe replay and balanced recursive core lock");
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
    assert(servo_group_set_pwm_frequency(75)==ESP_ERR_INVALID_ARG);
    frequency_readback_mismatch=true;
    assert(servo_group_set_pwm_frequency(200)==ESP_FAIL);
    assert(timer_frequency==200 && s_state.pwm_frequency_hz==200 && s_state.ready);
    frequency_readback_mismatch=false;
    assert(servo_group_set_pwm_frequency(200)==ESP_OK);
    fresh(1);assert(servo_test_command_channel(0,true,1500,0)==ESP_OK);
    assert(duties[s_channels[0]]==(1500U*16384U+2500U)/5000U);
    assert(servo_group_set_pwm_frequency(200)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    motion_config_t fast=motion_defaults();fresh(1);assert(servo_motion_start(&fast)==ESP_OK);
    fresh(5);tick();assert(s_motion.ticks==1 && s_motion.interval_min_ms==5);
    fresh(5);tick();assert(s_motion.ticks==2 && s_motion.missed_deadlines==0);
    fresh(11);tick();assert(s_motion.ticks==3 && s_motion.missed_deadlines==1 && s_motion.late_intervals==1);
    servo_test_stop("manual_stop");all_stopped();
    assert(servo_group_set_pwm_frequency(200)==ESP_OK);
    motion_config_t pool=motion_defaults();pool.stabilize=pool.depth_hold=pool.autonomous=true;
    pool.yaw_rate_dps=2.0f;const float pool_forces[POOL_TRIAL_FORWARD_LEVELS]={.12f,.27f};
    fresh(1);assert(servo_pool_trial_start(3,&pool,pool_forces)==ESP_OK);
    assert(s_motion.config.yaw_rate_dps==0.0f);
    assert(s_pool_trial.forward_force_n[0]==.12f&&s_pool_trial.forward_force_n[1]==.27f);
    pool_trial_cancel(&s_pool_trial.sequence);servo_test_stop("manual_stop");all_stopped();
    test_identification_pool_entry();
    test_depth_outlier_runtime();
    test_pool_center();
    test_pool_forward(false);test_pool_forward(true);
    fresh(1);assert(servo_test_command_channel(0,true,1500,0)==ESP_OK);
    assert(duties[s_channels[0]]==(1500U*16384U+2500U)/5000U);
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
        assert(servo_test_command_channel(i,false,1510,0)==ESP_OK);
        fresh(10);test_power.channels[i].current_a=8;tick();all_stopped();
        assert(s_group.protection.fault_channel==i);reset();
    }
    fresh(1);assert(servo_test_set_channel(0,1500)==ESP_OK);
    assert(servo_test_set_channel(1,1510)==ESP_OK);
    assert(duties[s_channels[0]]==0 && duties[s_channels[1]]!=0);
    assert(servo_test_claim_channel(2)==ESP_OK);all_stopped();
    assert(lock_depth==0 && servo_control_enter());servo_control_leave();
    servo_test_stop("concurrent_stop");assert(s_gpio8_claimed && lock_depth==0);
    assert(servo_test_release_channel(2)==ESP_OK);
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
    fresh(70);tick();assert(s_motion.ticks==3 && s_motion.missed_deadlines==19 && s_motion.late_intervals==3);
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
    c.controller_id=0;c.stabilize=true;test_nav.sensor_ready=true;test_nav.samples=10;test_nav.updated_ms=test_now;
    test_nav.attitude_quaternion[0]=cos(25*MOTION_PI/180);test_nav.attitude_quaternion[1]=sin(25*MOTION_PI/180);
    fresh(1);assert(servo_motion_start(&c)==ESP_OK);
    fresh(20);test_nav.updated_ms=test_now;tick();assert(s_motion.active && fabsf(s_motion.correction_us[0])>20);
    float held=s_motion.correction_us[0];fresh(2000);tick();assert(s_motion.active && !s_motion.imu_valid && s_motion.correction_us[0]==held);
    servo_test_lock_out(true);all_stopped();assert(!s_motion.active);servo_test_lock_out(false);
    test_nav.attitude_quaternion[0]=1;test_nav.attitude_quaternion[1]=0;
    fresh(1);test_nav.updated_ms=test_now;assert(servo_motion_start(&c)==ESP_OK);
    fresh(10);test_power.channels[0].current_a=8;tick();all_stopped();reset();
    fresh(1);test_nav.updated_ms=test_now;assert(servo_motion_start(&c)==ESP_OK);fresh(10);
    test_power.midpoint_v=3.651f;test_power.upper_cell_v=4.11f;tick();
    assert(s_state.enabled && s_group.low_battery && !battery_fault_latched());
    fresh(10);test_power.midpoint_v=3.65f;test_power.upper_cell_v=4.11f;tick();all_stopped();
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
    fresh(1);test_power.upper_cell_v=3.65f;
    assert(servo_motion_start(&c)==ESP_ERR_INVALID_STATE);all_stopped();reset();
    fresh(1);test_power.midpoint_v=3.8f;
    assert(servo_motion_start(&c)==ESP_OK);tick();assert(s_state.enabled && s_group.low_battery);
    servo_test_stop("manual_stop");all_stopped();
    fresh(1);test_nav.updated_ms=test_now;c=motion_defaults();c.controller_id=0;c.stabilize=true;c.inertial_assist=true;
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
    c.amplitude_us=60;rev=s_motion.parameter_revision;
    test_store_error=ESP_FAIL;
    assert(servo_parameters_apply_save(&c,rev)==ESP_FAIL && s_motion.parameter_revision==rev);
    test_store_error=ESP_OK;
    assert(servo_parameters_apply_save(&c,rev)==ESP_OK && s_motion.parameters_saved);all_stopped();
    fresh(1);assert(servo_test_set_channel(3,1500)==ESP_OK);
    assert(servo_parameters_apply_save(&c,s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    assert(servo_motion_start(&c)==ESP_OK && s_motion.active && s_group.group_active);
    servo_test_stop("manual_stop");all_stopped();
    fresh(1);assert(servo_motion_start(&c)==ESP_OK);assert(s_motion.parameters_saved);
    rev=s_motion.parameter_revision;phase=s_motion.phase_rad;memcpy(previous,duties,sizeof(previous));
    c.amplitude_us=70;assert(servo_parameters_apply(&c,rev)==ESP_OK);
    assert(s_motion.phase_rad==phase && !memcmp(previous,duties,sizeof(previous)) && !s_motion.parameters_saved);
    assert(servo_parameters_apply(&c,rev)==ESP_ERR_INVALID_STATE);
    assert(servo_parameters_save(s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    c.controller_id=1;assert(servo_parameters_apply(&c,s_motion.parameter_revision)==ESP_ERR_INVALID_STATE);
    servo_test_stop("manual_stop");all_stopped();
    assert(servo_parameters_apply(&c,s_motion.parameter_revision)==ESP_OK);all_stopped();
    /* One group intent runs locally at PWM cadence with no network updates. */
    fresh(1);assert(servo_group_test_start()==ESP_OK);
    assert(s_group.test_active && servo_group_command(false,center,0)==ESP_ERR_INVALID_STATE);
    for(unsigned ms=20;ms<=4000;ms+=20){
        fresh(20);tick();
        if(ms<4000){assert(s_group.test_active);for(unsigned i=0;i<5;i++)assert(s_group.pulse_us[i]>=1480&&s_group.pulse_us[i]<=1520);}
        if(ms==1000)assert(s_group.pulse_us[0]==1520);
        if(ms==3000)assert(s_group.pulse_us[4]==1480);
    }
    all_stopped();assert(!s_group.test_active&&!strcmp(s_state.reason,"group_test_complete"));
    fresh(1);assert(servo_group_test_start()==ESP_OK);fresh(120);tick();all_stopped();
    assert(!strcmp(s_state.reason,"group_test_timing_fault"));
    fresh(1);assert(servo_group_test_start()==ESP_OK);fresh(20);test_power.channels[2].current_a=6;tick();all_stopped();reset();
    test_onboard_program();
    test_direction_check();
    test_fixed_yaw_trial();
    test_control_service();
    puts("PASS parameter CAS/persistence/no-auto-start/live phase; default-enabled 5 A on all channels; low-cell prestart/runtime PWM stop, latched reset and no sleep; OTA lock and inertial gating");
    return 0;
}
