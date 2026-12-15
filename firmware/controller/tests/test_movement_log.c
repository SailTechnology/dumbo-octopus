/* Exercises the production log ring and HTTP serializers without hardware. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <setjmp.h>
typedef int esp_err_t,TickType_t;typedef void *SemaphoreHandle_t,*httpd_handle_t;
typedef struct {size_t content_len;const char *body,*query;} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum{ESP_OK,ESP_FAIL,ESP_ERR_NO_MEM,ESP_ERR_INVALID_ARG,HTTP_GET,HTTP_POST,HTTPD_400_BAD_REQUEST,MALLOC_CAP_SPIRAM=1,MALLOC_CAP_8BIT=2};
#define pdPASS 1
#define portMAX_DELAY 0
#define pdMS_TO_TICKS(x) (x)
#include "movement_log.h"
#include "servo_test.h"
#include "navigation.h"
#include "power_monitor.h"
static uint64_t test_ms=100;
static char *response;
static motion_snapshot_t test_motion;
static navigation_snapshot_t test_nav;
static jmp_buf logger_exit;
static int logger_core=-1;
static unsigned logger_priority;
int64_t esp_timer_get_time(void){return test_ms*1000;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)1;}
void xSemaphoreTake(SemaphoreHandle_t h,int timeout){}
void xSemaphoreGive(SemaphoreHandle_t h){}
void *heap_caps_calloc(size_t n,size_t size,int flags){return calloc(n,size);}
TickType_t xTaskGetTickCount(void){return test_ms;}
void vTaskDelayUntil(TickType_t *t,int delay){(void)t;(void)delay;longjmp(logger_exit,1);}
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,int core){(void)fn;(void)name;(void)stack;(void)arg;(void)handle;logger_core=core;logger_priority=priority;return pdPASS;}
void servo_motion_get(motion_snapshot_t *s){*s=test_motion;}
void servo_group_get(servo_group_snapshot_t *s){memset(s,0,sizeof(*s));}
void servo_test_get(servo_test_snapshot_t *s){memset(s,0,sizeof(*s));s->enabled=test_motion.active;}
void servo_pool_trial_get(servo_pool_trial_snapshot_t *s){memset(s,0,sizeof(*s));}
void navigation_get(navigation_snapshot_t *s){*s=test_nav;}
void power_monitor_get(power_snapshot_t *s){memset(s,0,sizeof(*s));}
void navigation_device_id(char id[13]){strcpy(id,"test");}
uint32_t navigation_board_boot_id(void){return 123;}
size_t httpd_req_get_url_query_len(httpd_req_t *r){return strlen(r->query?r->query:"");}
int httpd_req_get_url_query_str(httpd_req_t *r,char *out,size_t n){snprintf(out,n,"%s",r->query?r->query:"");return ESP_OK;}
int httpd_query_key_value(const char *q,const char *key,char *out,size_t n){
    char pattern[32];snprintf(pattern,sizeof(pattern),"%s=",key);const char *p=strstr(q,pattern);if(!p)return ESP_FAIL;p+=strlen(pattern);size_t len=strcspn(p,"&");if(len>=n)return ESP_FAIL;memcpy(out,p,len);out[len]=0;return ESP_OK;
}
int httpd_req_recv(httpd_req_t *r,char *out,size_t n){memcpy(out,r->body,n);return n;}
int httpd_resp_set_type(httpd_req_t *r,const char *s){return ESP_OK;}
int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){return ESP_OK;}
int httpd_resp_set_status(httpd_req_t *r,const char *s){return ESP_OK;}
int httpd_resp_sendstr(httpd_req_t *r,const char *s){free(response);response=strdup(s);return ESP_OK;}
int httpd_resp_send_err(httpd_req_t *r,int e,const char *s){return ESP_FAIL;}
int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){return ESP_OK;}
#include "../main/movement_log.c"
static cJSON *read_page(const char *q){httpd_req_t r={.query=q};assert(log_get(&r)==ESP_OK);cJSON *o=cJSON_Parse(response);assert(o);return o;}
static bool samples_close(float a,float b){return fabsf(a-b)<1e-5f;}
int main(void){
    assert(movement_log_start()==ESP_OK);
    assert(logger_core==1 && logger_priority==3);
    test_motion.config=motion_defaults();
    test_motion.config.unified_attitude_band_deg=15;
    test_motion.config.forward_force_n=0;
    test_motion.unified.allocation_evaluations=46;
    test_motion.active=false;
    memset(&test_nav,0,sizeof(test_nav));test_nav.sensor_ready=true;test_nav.samples=1;
    test_nav.driver_error=ESP_OK;test_nav.updated_ms=test_ms;test_nav.dt_us=1250;
    test_nav.attitude_quaternion[0]=1;test_nav.raw_gyro_rps[0]=.1;
    if(!setjmp(logger_exit))logger_task(NULL);
    assert(s_sample_seq==0);
    test_motion.active=true;test_motion.session_id=1;test_motion.ticks=10;
    test_motion.config.stabilize=true;test_motion.heading_valid=true;
    test_motion.target_yaw_deg=29;test_motion.yaw_error_deg=-3;
    test_motion.saturated=false;test_motion.ramp=.5f;test_motion.depth_valid=true;
    test_motion.depth_m=1.0f;test_motion.depth_target_m=1.0f;test_motion.depth_raw_m=-4.25f;
    test_motion.depth_sample_ms=test_ms-20;test_motion.depth_rejected=true;test_motion.depth_rejections=2;
    test_motion.unified.roll_stop_deg=12.5f;test_motion.unified.roll_arm_speed_mps=.11f;
    if(!setjmp(logger_exit))logger_task(NULL);
    assert(s_sample_seq==1 && (s_samples[0].flags&(2|128)));
    assert(s_samples[0].depth_rejections==2 && s_samples[0].depth_raw_m< -4.0f);
    assert(samples_close(s_samples[0].depth_m,1.0f) && samples_close(s_samples[0].ramp,.5f));
    assert(samples_close(s_samples[0].roll_stop_deg,12.5f) && s_samples[0].control_ticks==10);
    assert(samples_close(s_samples[0].imu_age_ms,0) && samples_close(s_samples[0].imu_dt_us,1250));
    assert(s_samples[0].target_yaw_deg==29&&s_samples[0].yaw_error_deg==-3);
    bool found_envelope=false;
    for(unsigned i=0;i<EVENT_CAP;i++)if(s_events[i].seq && !strcmp(s_events[i].action,"motion_envelope")){
        assert(strstr(s_events[i].detail,"priority=z/yaw/fwd/att_soft"));found_envelope=true;
    }
    assert(found_envelope);
    for(unsigned i=0;i<EVENT_CAP+10;i++){test_ms++;movement_log_event("test","value=42",0);}
    cJSON *o=read_page("kind=events&limit=100&after=1");assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"gap")));assert(cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows"))==100);assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    const char *clock="{\"device_id\":\"test\",\"boot_id\":123,\"utc_ms\":1793923200000}";
    httpd_req_t req={.content_len=(int)strlen(clock),.body=clock};assert(clock_post(&req)==ESP_OK);
    o=read_page("kind=events&limit=1");cJSON *row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);assert(cJSON_IsNumber(cJSON_GetObjectItem(row,"utc_ms")));assert(cJSON_GetObjectItem(row,"utc_ms")->valuedouble-cJSON_GetObjectItem(row,"uptime_ms")->valuedouble==s_utc_offset);cJSON_Delete(o);
    s_samples[0]=(log_sample_t){.seq=1,.ms=test_ms,.depth_m=1.25f,.depth_target_m=1.2f,
        .depth_error_m=.05f,.depth_rate_mps=.01f,.depth_correction_us=-4.0f,
        .depth_raw_m=-4.25f,.depth_sample_age_ms=40,.imu_age_ms=3,.imu_dt_us=1250,
        .raw_rate={1,2,3},.roll_stop_deg=12.5f,.roll_arm_speed_mps=.11f,.ramp=.5f,
        .depth_rejections=2,.control_ticks=100,.missed_deadlines=3,.allocation_evaluations=46,
        .flags=128};
    s_sample_seq=1;o=read_page("kind=samples&limit=1");
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"depth_m"),0)->valuedouble-1.25)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"depth_target_m"),0)->valuedouble-1.2)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"depth_error_m"),0)->valuedouble-.05)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"depth_rate_mps"),0)->valuedouble-.01)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"depth_correction_us"),0)->valuedouble+4.0)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"depth_raw_m"),0)->valuedouble+4.25)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"raw_gyro_dps"),1)->valuedouble-2)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"roll_stop_deg"),0)->valuedouble-12.5)<1e-5);
    assert(cJSON_GetObjectItem(row,"depth_rejections")->valuedouble==2);
    assert(cJSON_GetObjectItem(row,"control_ticks")->valuedouble==100);
    assert(cJSON_GetObjectItem(row,"missed_deadlines")->valuedouble==3);
    assert(cJSON_GetObjectItem(row,"allocation_evaluations")->valuedouble==46);
    assert(cJSON_GetObjectItem(row,"flags")->valuedouble==128);
    cJSON *meta=read_page("kind=samples&limit=1");
    assert(cJSON_GetObjectItem(meta,"sample_hz")->valuedouble==50);
    assert(cJSON_GetObjectItem(meta,"window_s")->valuedouble==160);
    assert(cJSON_GetObjectItem(meta,"capacity")->valuedouble==8000);
    assert(SAMPLE_CAP >= SAMPLE_HZ * (120 + 2));
    assert(!strcmp(cJSON_GetObjectItem(meta,"sample_retention")->valuestring,"until_overwritten_or_reboot"));
    assert(strstr(cJSON_GetObjectItem(meta,"storage")->valuestring,"volatile"));
    assert(!strcmp(cJSON_GetObjectItem(meta,"attitude_mode")->valuestring,"soft_last_priority"));
    assert(!strcmp(cJSON_GetObjectItem(meta,"yaw_model_id")->valuestring,UNIFIED_YAW_MODEL_ID));
    assert(cJSON_IsFalse(cJSON_GetObjectItem(meta,"yaw_moment_measured")));
    assert(cJSON_GetObjectItem(meta,"yaw_roll_bias_limit_deg")->valuedouble==12);
    assert(!strcmp(cJSON_GetObjectItem(meta,"pwm_semantics")->valuestring,"commanded_pulse_us_not_measured_angle"));
    cJSON_Delete(meta);
    cJSON_Delete(o);
    clock="{\"device_id\":\"other\",\"boot_id\":123,\"utc_ms\":1793923200000}";req.content_len=strlen(clock);req.body=clock;assert(clock_post(&req)==ESP_FAIL);
    assert(!sample_due(false,1000,0));assert(sample_due(true,1000,0));assert(!sample_due(true,1019,1000));assert(sample_due(true,1020,1000));
    test_ms+=EVENT_WINDOW_MS+1;o=read_page("kind=events");assert(!cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows")));assert(!cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    assert(log_get(&(httpd_req_t){.query="limit=999"})==ESP_FAIL);
    /* The very first sample remains readable even after the event TTL. */
    s_samples[0].target_yaw_deg=29;s_samples[0].yaw_error_deg=-3;
    s_samples[1]=s_samples[0];s_samples[1].seq=2;s_sample_seq=2;
    o=read_page("kind=samples&limit=1");
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);assert(row);
    assert(cJSON_GetObjectItem(row,"seq")->valuedouble==1);
    assert(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"target_yaw_deg"),0)->valuedouble==29);
    assert(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"yaw_error_deg"),0)->valuedouble==-3);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    test_ms+=SAMPLE_WINDOW_MS+1;
    o=read_page("kind=samples&after=1&end=2&limit=1");
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows"))==1);
    assert(cJSON_GetObjectItem(o,"next")->valuedouble==2);cJSON_Delete(o);
    s_sample_seq=SAMPLE_CAP+2;s_samples[2]=s_samples[0];s_samples[2].seq=3;
    o=read_page("kind=samples&after=1&limit=1");
    assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"gap")));
    assert(cJSON_GetObjectItem(o,"oldest_available")->valuedouble==3);cJSON_Delete(o);
    puts("PASS motion-only 50 Hz, heading, delayed retrieval, 30 min events, depth, gyro, timing, wrap/gap/pagination, UTC and identity");
    free(response);free(s_events);free(s_samples);
}

