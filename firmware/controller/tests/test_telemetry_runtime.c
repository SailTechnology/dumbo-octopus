#define main servo_runtime_main
#include "test_servo_group_runtime.c"
#undef main
#include <stdlib.h>
#include "optical_eye.h"
#include "pool_sample.h"
#include "status_led.h"
#include "ptk_readonly.h"
void ptk_job_get_snapshot(ptk_job_snapshot_t *s){*s=(ptk_job_snapshot_t){.status="idle"};}
typedef struct {char response[2048]; int status;} httpd_req_t;
typedef struct {const char *uri; int method; esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum {HTTP_GET,HTTPD_500_INTERNAL_SERVER_ERROR=500};
typedef struct {char version[32];} esp_app_desc_t;
static const esp_app_desc_t app={"1.3.0-n8r8"};
static const esp_app_desc_t *esp_app_get_description(void){return &app;}
uint32_t navigation_board_boot_id(void){return 123456;}
void navigation_device_id(char out[13]){memcpy(out,"abcdef123456",13);}
void optical_eye_get(optical_snapshot_t *s){memset(s,0,sizeof(*s));s->eyes[0].online=true;s->eyes[0].frame_hz=112.4;}
void pool_sample_summary(ps_run_t *s){memset(s,0,sizeof(*s));s->phase=PS_DONE;s->id=99;s->n[0]=48000;s->n[1]=6200;s->n[2]=6200;}
void status_led_get(status_led_snapshot_t *s){memset(s,0,sizeof(*s));s->state="idle";s->battery_state="battery_ok";}
int discovery_rssi(void){return -54;}
static int httpd_resp_send_err(httpd_req_t *r,int status,const char *s){r->status=status;snprintf(r->response,sizeof(r->response),"%s",s);return ESP_OK;}
static int httpd_resp_send(httpd_req_t *r,const char *s,int n){assert(n>=0&&(size_t)n<sizeof(r->response));memcpy(r->response,s,n);r->response[n]=0;return ESP_OK;}
static int httpd_resp_set_type(httpd_req_t *r,const char *s){(void)r;(void)s;return ESP_OK;}
static int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *s){(void)r;(void)k;(void)s;return ESP_OK;}
static int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){(void)h;(void)r;return ESP_OK;}
#include "../main/telemetry.c"
int main(void)
{
    fresh(0);assert(servo_test_start()==ESP_OK);fresh(20);tick();
    test_nav.sensor_ready=true;test_nav.samples=1;test_nav.updated_ms=test_now;test_nav.attitude_quaternion[0]=1;test_nav.temperature_c=26.3;test_nav.state="ready";
    httpd_req_t r={.status=200};assert(telemetry_get(&r)==ESP_OK&&r.status==200);
    puts(r.response);
    assert(strstr(r.response,"\"z\":["));
    s_pool_trial_snapshot.water=(water_result_t){.id=WATER_DIRECT,.wrist=WATER_FOLDED};
    s_pool_trial_snapshot.sequence.state=POOL_TRIAL_WAIT_PLACEMENT;
    s_pool_trial_snapshot.sequence.armed_us=test_now*1000;
    s_pool_trial_snapshot.sequence.placement_ms=60000;
    assert(telemetry_get(&r)==ESP_OK && strstr(r.response,"\"water_progress\":[15,1,0,60000,"));
    s_pool_trial_snapshot=(servo_pool_trial_snapshot_t){0};
    assert(telemetry_get(&r)==ESP_OK);
    assert(strlen(r.response)<900); /* Includes identity and all compact1 groups. */
    assert(!strstr(r.response,"\"yaw_recovery\""));
    motion_snapshot_t idle=s_motion_snapshot;
    s_motion_snapshot.active=s_motion_snapshot.config.unified_yaw_recovery=true;
    s_motion_snapshot.config.unified_yaw_response_dps=-12;
    s_motion_snapshot.config.unified_cruise_refine=true;
    s_motion_snapshot.unified.yaw_cycle=(yaw_cycle_t){.recovery=YR_SHAPE,.lost=true,
        .losses=3,.capped=true,.limit_n=.064f,.weak_cycles=2};
    assert(telemetry_get(&r)==ESP_OK && r.status==200 && strlen(r.response)<1024);
    assert(strstr(r.response,"\"yaw_recovery\":[true,2,true,3,true,0.06400,true,false,2]"));
    assert(!strstr(r.response,"\"yaw_recheck\""));
    s_motion_snapshot.config.unified_yaw_recheck=true;
    s_motion_snapshot.unified.yaw_cycle.check=(yaw_recheck_t){.state=YQ_RUN,.step=6,.drive=-4};
    assert(telemetry_get(&r)==ESP_OK && r.status==200 && strlen(r.response)<1024);
    assert(strstr(r.response,"\"yaw_recheck\":[2,6,0,0.0000,-4.000]"));
    if(getenv("R66_RECOVERY_FIXTURE"))puts(r.response);
    s_motion_snapshot=idle;
    s_pool_trial_snapshot.sequence.trial_id=5;
    s_pool_trial_snapshot.sequence.state=POOL_TRIAL_WAIT_PLACEMENT;
    s_pool_trial_snapshot.sequence.armed_us=test_now*1000;
    s_pool_trial_snapshot.yaw_probe.axis=U_DW;
    assert(telemetry_get(&r)==ESP_OK && r.status==200 && strlen(r.response)<1024);
    assert(strstr(r.response,"\"probe_progress\":[1,\"DW\",0,20000]"));
    s_pool_trial_snapshot.sequence.state=POOL_TRIAL_RUNNING;
    s_pool_trial_snapshot.yaw_probe.step=7;
    assert(telemetry_get(&r)==ESP_OK && strstr(r.response,"\"probe_progress\":[2,\"DW\",7,0]"));
    assert(!strstr(r.response,"paired_response"));
    s_pool_trial_snapshot.sequence.trial_id=6;
    assert(telemetry_get(&r)==ESP_OK && strstr(r.response,"\"short_progress\":[2,\"DW\",7,0]"));
    s_pool_trial_snapshot.sequence.trial_id=7;s_pool_trial_snapshot.yaw_probe.step=1;
    assert(telemetry_get(&r)==ESP_OK && strstr(r.response,"\"neutral_progress\":[2,\"DW\",1,0]"));
    s_pool_trial_snapshot.water=(water_result_t){.id=WATER_LOCK,.wrist=WATER_OPEN,.session=31,
        .gain=12,.effective=13,.updates=2,.trim_n=-.004f};
    s_pool_trial_snapshot.yaw_probe=(yaw_probe_result_t){0};
    s_motion_snapshot.active=s_motion_snapshot.depth_valid=true;
    s_motion_snapshot.session_id=31;
    assert(telemetry_get(&r)==ESP_OK && r.status==200 && strlen(r.response)<1024);
    assert(strstr(r.response,"\"water_progress\":[13,2,0,0,0,12.000,13.000,2,-4.00,"));
    assert(!strstr(r.response,"\"wrist_progress\""));
    if(getenv("R66_RECOVERY_FIXTURE"))puts(r.response);
    s_pool_trial_snapshot.water=(water_result_t){.id=WATER_COORD,.wrist=WATER_OPEN,.session=31,
        .effective=16,.task={.wrist_assist=true},.wrist_phase="recover",.wrist_strokes=4,
        .wrist_pwm_us=500,.wrist_trim_mn=78.52f};
    s_motion_snapshot.depth_m=.214f;
    s_motion_snapshot.depth_target_m=WRIST_SURFACE_M;
    assert(telemetry_get(&r)==ESP_OK && r.status==200 && strlen(r.response)<1024);
    assert(strstr(r.response,"\"wrist_progress\":[\"recover\",4,500,78.52]"));
    assert(!strstr(r.response,"\"wrist_timing\""));
    if(getenv("R66_RECOVERY_FIXTURE"))puts(r.response);
    s_pool_trial_snapshot.water.task.wrist_variable=true;
    s_pool_trial_snapshot.water.wrist_close_ms=326;
    s_pool_trial_snapshot.water.wrist_cycle_ms=1126;
    s_pool_trial_snapshot.water.wrist_stroke_pct=51.8f;
    assert(telemetry_get(&r)==ESP_OK && r.status==200 && strlen(r.response)<1152);
    assert(strstr(r.response,"\"wrist_timing\":[326,1126,51.8]"));
    if(getenv("R66_RECOVERY_FIXTURE"))puts(r.response);
    s_pool_trial_snapshot.water=(water_result_t){.id=WATER_COORD,.wrist=WATER_OPEN,.session=31,
        .network=true,.effective=16,.task={.wrist_grasp=true,.wrist_reverse=true},.wrist_phase="lift",
        .wrist_strokes=1,.wrist_pwm_us=500,.wrist_trim_mn=85.5f};
    assert(telemetry_get(&r)==ESP_OK && strlen(r.response)<1152);
    assert(strstr(r.response,"\"wrist_progress\":[\"lift\",1,500,85.50]") && !strstr(r.response,"\"wrist_timing\""));
    if(getenv("R66_RECOVERY_FIXTURE"))puts(r.response);
    s_motion_snapshot=idle;
    s_pool_trial_snapshot=(servo_pool_trial_snapshot_t){0};
    assert(telemetry_get(&r)==ESP_OK && !strstr(r.response,"\"yaw_recovery\""));
    assert(!strstr(r.response,"probe_progress"));
    assert(strstr(r.response,"\"pool_sample\":[\"complete\",99,0,[48000,6200,6200]]"));
    test_power.channels[0].current_a=NAN;assert(telemetry_get(&r)==ESP_OK);
    assert(!strstr(r.response,"nan")&&!strstr(r.response,"inf"));
    test_nav.calibrating=true;assert(telemetry_get(&r)==ESP_OK);
    assert(strstr(r.response,"\"imu\":[true,false,"));
    test_nav.calibrating=false;test_nav.driver_error=ESP_FAIL;
    assert(telemetry_get(&r)==ESP_OK);
    assert(strstr(r.response,"\"imu\":[true,false,"));
    /* One-second idle INA polling must not flicker the current validity mask.
     * Active telemetry retains the previous 800 ms bound. No timestamps move. */
    fresh(3000);
    for(unsigned i=0;i<5;++i)test_power.channels[i].updated_ms=test_now-900;
    test_power.ina_poll_ms=1000;assert(telemetry_get(&r)==ESP_OK);
    const char *power_begin=strstr(r.response,"\"power\":");
    const char *valid=strstr(power_begin,",31,[");
    assert(valid && valid<strstr(r.response,"\"protection\":"));
    test_power.ina_poll_ms=200;assert(telemetry_get(&r)==ESP_OK);
    const char *invalid=strstr(strstr(r.response,"\"power\":"),",0,[");
    assert(invalid && invalid<strstr(r.response,"\"protection\":"));
    for(unsigned i=0;i<5;++i)assert(test_power.channels[i].updated_ms==test_now-900);
    return 0;
}
