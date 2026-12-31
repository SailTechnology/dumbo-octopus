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
static char motion_header[160];
static size_t binary_bytes;
static motion_snapshot_t test_motion;
static navigation_snapshot_t test_nav;
static jmp_buf logger_exit;
static bool trial_pages,trial_dw;
static unsigned water_wrist;
static servo_test_snapshot_t trial_servo;
static void next_trial_frame(void);
static int logger_core=-1;
static unsigned logger_priority;
int64_t esp_timer_get_time(void){return test_ms*1000;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)1;}
void xSemaphoreTake(SemaphoreHandle_t h,int timeout){}
void xSemaphoreGive(SemaphoreHandle_t h){}
void *heap_caps_calloc(size_t n,size_t size,int flags){return calloc(n,size);}
TickType_t xTaskGetTickCount(void){return test_ms;}
void vTaskDelayUntil(TickType_t *t,int delay){
    (void)t;
    if(trial_pages && test_ms<(water_wrist?312100:180100)){test_ms+=delay;next_trial_frame();return;}
    longjmp(logger_exit,1);
}
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,int core){(void)fn;(void)name;(void)stack;(void)arg;(void)handle;logger_core=core;logger_priority=priority;return pdPASS;}
void servo_motion_get(motion_snapshot_t *s){*s=test_motion;}
void servo_group_get(servo_group_snapshot_t *s){
    memset(s,0,sizeof(*s));
    if(trial_pages){
        s->group_active=trial_servo.enabled;s->protection.enabled=true;
        for(unsigned i=0;i<5;++i)s->pulse_us[i]=lroundf(test_motion.output_us[i]);
    }
}
void servo_test_get(servo_test_snapshot_t *s){
    if(trial_pages){*s=trial_servo;return;}
    memset(s,0,sizeof(*s));s->enabled=test_motion.active;
}
static servo_pool_trial_snapshot_t test_trial;
void servo_pool_trial_get(servo_pool_trial_snapshot_t *s){*s=test_trial;}
static unsigned nav_reads,power_reads;
void navigation_get(navigation_snapshot_t *s){++nav_reads;*s=test_nav;}
void power_monitor_get(power_snapshot_t *s){++power_reads;memset(s,0,sizeof(*s));}
void navigation_device_id(char id[13]){strcpy(id,"test");}
uint32_t navigation_board_boot_id(void){return 123;}
size_t httpd_req_get_url_query_len(httpd_req_t *r){return strlen(r->query?r->query:"");}
int httpd_req_get_url_query_str(httpd_req_t *r,char *out,size_t n){snprintf(out,n,"%s",r->query?r->query:"");return ESP_OK;}
int httpd_query_key_value(const char *q,const char *key,char *out,size_t n){
    char pattern[32];snprintf(pattern,sizeof(pattern),"%s=",key);const char *p=strstr(q,pattern);if(!p)return ESP_FAIL;p+=strlen(pattern);size_t len=strcspn(p,"&");if(len>=n)return ESP_FAIL;memcpy(out,p,len);out[len]=0;return ESP_OK;
}
int httpd_req_recv(httpd_req_t *r,char *out,size_t n){memcpy(out,r->body,n);return n;}
int httpd_resp_set_type(httpd_req_t *r,const char *s){return ESP_OK;}
int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){
    if(!strcmp(k,"X-Motion-Page"))snprintf(motion_header,sizeof motion_header,"%s",v);
    return ESP_OK;
}
int httpd_resp_send(httpd_req_t *r,const char *s,size_t n){
    free(response);response=malloc(n+1);assert(response);memcpy(response,s,n);response[n]=0;
    binary_bytes=n;return ESP_OK;
}
int httpd_resp_set_status(httpd_req_t *r,const char *s){return ESP_OK;}
int httpd_resp_sendstr(httpd_req_t *r,const char *s){free(response);response=strdup(s);return ESP_OK;}
int httpd_resp_send_err(httpd_req_t *r,int e,const char *s){return ESP_FAIL;}
int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){return ESP_OK;}
#include "../main/movement_log.c"
static cJSON *read_page(const char *q){httpd_req_t r={.query=q};assert(log_get(&r)==ESP_OK);cJSON *o=cJSON_Parse(response);assert(o);return o;}
static bool samples_close(float a,float b){return fabsf(a-b)<1e-5f;}
static bool direct_hold,tuned,no_log,coord,maneuver,fast_stroke,wrist_lift,variable,grasp,pilot_fast;
/* Replay synthetic pressure and gyro through the real water controller.
 * Keep placement, return and stop visible to the production 50 Hz logger. */
static void next_water_frame(void){
    static water_work_t w;
    static yaw_probe_work_t probe;
    static float heading,rate;
    static unsigned finish;
    const unsigned ids[]={WATER_ZERO,WATER_HOLD,WATER_FORWARD,WATER_PAIR,WATER_PAIR,WATER_LOCK};
    unsigned span=direct_hold?90000:52000;
    unsigned run=(test_ms-100)/span,at=(test_ms-100)%span;
    if(run>=(direct_hold?1:6))return;
    unsigned id=coord?WATER_COORD:direct_hold?WATER_DIRECT:ids[run],session=run+1;
    bool collecting=id==WATER_PAIR || id==WATER_ZERO;
    pool_trial_sequence_t *seq=&test_trial.sequence;
    water_result_t *r=&test_trial.water;
    yaw_probe_result_t *p=&test_trial.yaw_probe;
    if(!at){
        yaw_probe_result_t prior=*p;
        *r=(water_result_t){.id=id,.wrist=water_wrist,.weight_mn=70,
                            .w4_extra_um=water_wrist==WATER_OPEN?(direct_hold?680:520):0};
        if(direct_hold){
            r->weight_mn=tuned?80:70;
            r->plan_id=17;
            r->task=(water_task_t){.enabled=true,.log_enabled=!no_log,.ballast_g=45,.wait_s=tuned?12:20,.run_s=tuned?9:60,
                .min_hz=tuned?.85f:.8f,.start_hz=tuned?.9f:1,.max_hz=tuned?1.25f:1.5f,
                .a_deg=tuned?32:45,.b_deg=40,.depth_kp=.68f,.depth_ki=.13f,.depth_kd=.95f,
                .yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=90,.forward_pct=100};
            if(coord){r->task.a_deg=45;r->task.forward_pct=water_wrist==2?85:0;}
            if(grasp){
                r->network=r->task.wrist_grasp=true;
                grasp_contact_defaults(&r->task);
                r->task.min_hz=.2f;r->task.a_deg=42;r->task.forward_pct=0;
                r->task.grasp_close_ms=1200;r->task.grasp_travel_cm=80;r->task.grasp_release_cm=20;
            }
            if(wrist_lift){
                r->task.wrist_assist=true;
                r->task.wrist_delay_s=variable?3:1;
                r->task.wrist_variable=variable;
                r->task.a_deg=42;r->task.forward_pct=0;
                r->task.wrist_hz=1;r->task.wrist_amp_pct=85;
                r->task.wrist_aggression_set=true;r->task.wrist_aggression=75;
                r->task.wrist_close_pct=20;r->task.wrist_hold_pct=9;
            }
            if(maneuver){
                r->network=pilot_fast;
                r->task.maneuver=true;
                r->task.fast_stroke=fast_stroke;
                if(fast_stroke){r->task.stroke_ratio=2;r->task.lift_ratio=1.5f;}
                r->task.a_deg=45;r->task.yaw_pct=100;
                r->task.min_hz=.8f;r->task.start_hz=1;r->task.max_hz=1.5f;
                if(!coord)r->task.yaw_kp=.085f;
                else if(water_wrist==WATER_OPEN)r->task.forward_pct=80;
            }
        }
        *p=(yaw_probe_result_t){0};
        if(collecting){
            p->axis=YAW_AXIS_K;p->profile=id==WATER_ZERO?YP_NEUTRAL:YP_SHORT;p->state=YP_ARMED;
            if(run==4)yaw_probe_previous(p,&prior);
        }
        if(id==WATER_LOCK){
            assert(water_pair_ready(&prior));
            r->source_session=prior.session;r->anchor=r->gain=prior.paired_response;
            r->reference_hz=.5f*(prior.previous_hz+prior.mean_hz);
            r->lag=.5f*(prior.previous_lag+prior.lag);
        }
        assert(pool_trial_begin(seq,water_sequence(id),test_ms*1000,tuned?r->task.run_s:water_seconds(id),.3f,.03f,.015f));
        if(tuned)seq->placement_ms=12000;
        seq->manual_stop_only=coord || maneuver;
        if(wrist_lift)seq->surface_target_m=WRIST_SURFACE_M;
        test_trial.depth_control_enabled=true;
        test_trial.water_pressure_hz=water_wrist==WATER_FOLDED?10:50;
        trial_servo.reason="pool_trial_wait_placement";
        finish=0;rate=heading=0;
    }
    if(at<seq->placement_ms)return;
    if(at==seq->placement_ms){
        float target;
        assert(pool_trial_update(seq,test_ms*1000,true,1,&target)==POOL_TRIAL_RUNNING);
        motion_config_t c=motion_defaults();
        const unsigned ch[]={1,0,4,3};
        for(unsigned i=0;i<4;++i){c.channel[i]=ch[i];c.direction[i]=-1;}
        c.center_us[2]=water_wrist==1?0:1500;c.unified_net_weight_n=.070f;
        c.autonomous=c.stabilize=c.depth_hold=c.unified_bench_frame=true;
        c.unified_frequency_max_hz=YAW_K_MAX_HZ;
        if(tuned){c.unified_frequency_max_hz=1.25f;c.frequency_hz=.9f;c.unified_net_weight_n=.080f;}
        water_gains(&c,direct_hold?&r->task:NULL);
        assert(motion_config_valid(&c) && water_config(&c));
        memset(&test_nav,0,sizeof test_nav);
        test_nav.attitude_quaternion[0]=1;test_nav.sensor_ready=true;
        motion_begin(&test_motion,&c,test_ms,session);
        /* Arm, motion start and restore each advance the revision. */
        test_motion.parameter_revision=10+run*3;
        test_motion.depth_target_m=test_motion.depth_m=target;test_motion.depth_valid=true;
        if(wrist_lift || grasp){
            test_motion.depth_m=1;
            test_motion.depth_error_m=1-target;
            test_motion.output_us[2]=wrist_pulse_us(&r->task,0);
        }
        test_motion.depth_sample_ms=test_motion.depth_raw_ms=test_ms;
        assert(motion_advance(&test_motion,test_ms,true,test_nav.attitude_quaternion,test_nav.gyro_rps));
        trial_servo.enabled=true;trial_servo.reason="pool_trial_running";
        w=(water_work_t){.session=session,.wrist=water_wrist,.w4_extra_um=r->w4_extra_um};
        r->session=session;
        if(collecting){p->session=session;p->revision=test_motion.parameter_revision;}
        memset(&probe,0,sizeof probe);
    }
    if(finish){
        if(seq->manual_stop_only)return;
        if(at==finish+WATER_RETURN_MS+POOL_TRIAL_CENTER_MS){
            trial_servo.enabled=false;trial_servo.reason="motion_complete";
            seq->state=POOL_TRIAL_COMPLETE;seq->reason="complete";
            if(collecting){p->stop_revision=++test_motion.parameter_revision;yaw_probe_pair(p);}
        }
        return;
    }
    test_nav.samples++;test_nav.updated_ms=test_ms;
    test_nav.calibrated=true;test_nav.gravity_mps2=9.81;test_nav.temperature_c=23.25f;
    test_nav.dt_us=1250;test_nav.sensor_time_us=test_ms*1000;
    test_nav.accel_mps2[2]=test_nav.raw_accel_mps2[2]=9.81;
    test_nav.accel_mps2[0]=.3*sin(test_ms*.002);
    test_nav.raw_accel_mps2[0]=test_nav.accel_mps2[0]+.02;
    test_nav.linear_accel_mps2[0]=999; /* Stale, separate navigation recording. */
    if(at==seq->placement_ms)return;
    for(uint64_t ms=test_ms-15;ms<=test_ms;ms+=5){
        float t=(ms-test_motion.started_ms)*.001f;
        float sensed;
        if(maneuver){
            /* Prescribed yaw excursion and return, not a vehicle response model.
             * Exercise both signs of the post-slew EQ and the braking interval. */
            uint64_t elapsed=ms-test_motion.started_ms;
            float sign=water_wrist==WATER_OPEN?1.f:-1.f;
            sensed=sign*(elapsed>1000 && elapsed<=1800?30.f:elapsed>4600 && elapsed<=5400?-30.f:0);
        }else{
            float u=r->network?test_motion.unified.wrench[5]/.012f:test_motion.unified.q[U_EQ]/YAW_K_EQ_DEG;
            rate+=.005f/.28f*(10*u-rate);
            sensed=rate+(water_heading(id) && t>=5 && t<6?12:0);
        }
        heading+=sensed*.005f;
        test_nav.attitude_quaternion[0]=cos(heading*MOTION_PI/360);
        test_nav.attitude_quaternion[3]=sin(heading*MOTION_PI/360);
        test_nav.gyro_rps[2]=test_nav.raw_gyro_rps[2]=sensed*MOTION_PI/180;
        unsigned period=1000/test_trial.water_pressure_hz;
        unsigned age=(ms-test_motion.started_ms)%period;
        float sampled=(ms-age-test_motion.started_ms)*.001f;
        float dz=(id==WATER_HOLD || direct_hold)?.03f*fmaxf(0,1-fabsf(sampled-6)) : 0;
        if(maneuver)dz=.04f*fmaxf(0,1-fabsf(sampled-7));
        else if(grasp)dz=.04f*fminf(sampled,1.5f);
        else if(tuned)dz=.2f*fmaxf(0,1-fabsf(sampled-3));
        motion_depth_sample(&test_motion,1+dz,ms-age,age,true);
        assert(!water_advance(&w,r,&test_motion,ms,true,test_nav.attitude_quaternion,test_nav.gyro_rps));
        if(coord)water_coord_commit(&w,r,&test_motion);
        if(collecting)assert(yaw_probe_tick(&probe,p,&test_motion,.005f,true));
        if(seq->manual_stop_only){
            float target;
            assert(pool_trial_update(seq,ms*1000,true,1+dz,&target)==POOL_TRIAL_RUNNING);
            if(t>=seq->hold_s){
                assert(!strcmp(seq->reason,"duration_reached_manual_stop"));
                pool_trial_cancel(seq);
                seq->reason=trial_servo.reason="manual_control_stop";
                finish=at;test_motion.active=false;trial_servo.enabled=false;
                break;
            }
        }else if((collecting && p->state>=YP_ESTIMATE) || t>=seq->hold_s){
            if(collecting)assert(p->state==YP_ESTIMATE || p->state==YP_STABLE);
            finish=at;test_motion.active=false;trial_servo.reason="motion_centering";
            seq->state=POOL_TRIAL_CENTERING;seq->reason="motion_centering";
            break;
        }
    }
}
/* Synthetic attitude only. Run the real 200 Hz generator, 50 Hz logger,
 * parameter audit and HTTP pagination into the station pipeline test. */
static void next_trial_frame(void){
    if(water_wrist){next_water_frame();return;}
    const int signs[]={0,1,-1,1,-1,0,-1,0,1};
    unsigned run=(test_ms-100)/20000,at=(test_ms-100)%20000;
    if(run>=9)return;
    if(at==0){
        motion_config_t c=motion_defaults();
        const unsigned ch[]={1,0,4,3};
        for(unsigned i=0;i<4;i++){c.channel[i]=ch[i];c.direction[i]=-1;}
        c.center_us[2]=0;c.controller_id=3;c.stabilize=true;c.autonomous=true;
        c.depth_hold=false;c.unified_bench_frame=true;c.unified_adaptation=false;
        c.unified_yaw_disable_dw=!trial_dw;c.unified_yaw_disable_eq=trial_dw;
        c.unified_identification_mode=U_IDENTIFICATION_FIXED;
        c.unified_identification_gait[trial_dw?U_DW:U_EQ]=signs[run]*(trial_dw?.02f:4);
        assert(motion_config_valid(&c));
        motion_begin(&test_motion,&c,test_ms,run+1);
        test_motion.parameter_revision=run+10;
        trial_servo.enabled=true;trial_servo.reason="motion_running";
        cJSON *payload=cJSON_CreateObject(),*config=cJSON_AddObjectToObject(payload,"config");
        cJSON_AddStringToObject(payload,"action","start");
#define PARAM_FIELD(field,kind,count,scalar) cJSON_AddNumberToObject(config,#field,0);
#include "parameter_fields.inc"
#undef PARAM_FIELD
        movement_log_audit("control",payload,0);cJSON_Delete(payload);
    }
    if(at==6000){test_motion.active=false;trial_servo.reason="motion_centering";}
    if(at==8000){trial_servo.enabled=false;trial_servo.reason="motion_complete";}
    if(!test_motion.active)return;
    test_nav.sensor_ready=true;test_nav.samples++;test_nav.updated_ms=test_ms;
    double rate=(1+signs[run]*(trial_dw?-11:8))*MOTION_PI/180;
    double t=at>2000?(at-2000)*.001:0,angle=179*MOTION_PI/180+t*rate;
    test_nav.attitude_quaternion[0]=cos(.5*angle);test_nav.attitude_quaternion[3]=sin(.5*angle);
    test_nav.gyro_rps[2]=test_nav.raw_gyro_rps[2]=t>0?rate:0;
    for(uint64_t ms=at?test_ms-15:test_ms;ms<=test_ms;ms+=5)
        assert(motion_advance(&test_motion,ms,true,test_nav.attitude_quaternion,test_nav.gyro_rps));
}
static void emit_pages(const char *binary_path){
    next_trial_frame();
    if(!setjmp(logger_exit))logger_task(NULL);
    assert(nav_reads==s_sample_seq && power_reads==s_sample_seq);
    assert(s_event_seq<=EVENT_CAP && (direct_hold?s_sample_seq==(no_log?0:coord?450:tuned?450:3000):
        water_wrist?s_sample_seq>4000 && s_sample_seq<SAMPLE_CAP:s_sample_seq==2700));
    cJSON_Delete(read_page("kind=events&limit=1"));puts(response);
    if(binary_path){
        FILE *f=fopen(binary_path,"wb");assert(f);
        for(unsigned after=0;after<s_sample_seq;after+=MOTION_PAGE){
            char query[96];
            snprintf(query,sizeof query,"kind=samples&format=DML1&limit=%u&after=%u&end=%u",
                     MOTION_PAGE,after,(unsigned)s_sample_seq);
            assert(log_get(&(httpd_req_t){.query=query})==ESP_OK);
            assert(binary_bytes>0 && binary_bytes<=MOTION_PAGE*MOTION_ROW_BYTES);
            assert(fprintf(f,"%zu %s\n",binary_bytes,motion_header)>0);
            assert(fwrite(response,1,binary_bytes,f)==binary_bytes);
        }
        assert(!fclose(f));
    }
    for(unsigned ring=0;ring<2;ring++){
        unsigned limit=ring?25:100,end=ring?s_sample_seq:s_event_seq;
        for(unsigned after=0;after<end;after+=limit){
            char query[96];snprintf(query,sizeof query,"kind=%s&limit=%u&after=%u&end=%u",
                ring?"samples":"events",limit,after,end);
            cJSON_Delete(read_page(query));puts(response);
        }
    }
}
int main(int argc,char **argv){
    assert(movement_log_start()==ESP_OK);
    assert(logger_core==1 && logger_priority==3);
    if(argc==2 || argc==3){
        if(!strcmp(argv[1],"W1"))water_wrist=1;
        if(!strcmp(argv[1],"W2"))water_wrist=2;
        if(!strcmp(argv[1],"DIRECT")){direct_hold=true;water_wrist=2;}
        variable=!strcmp(argv[1],"VARIABLE16");
        if(!strcmp(argv[1],"GRASP16")){direct_hold=tuned=coord=grasp=true;water_wrist=2;}
        if(!strcmp(argv[1],"WRIST16") || variable){direct_hold=tuned=coord=wrist_lift=true;water_wrist=2;}
        if(!strcmp(argv[1],"COORD1") || !strcmp(argv[1],"COORD2")){
            direct_hold=tuned=coord=true;water_wrist=argv[1][5]-'0';
        }
        if(!strcmp(argv[1],"MNV15") || !strcmp(argv[1],"MNV16") || !strcmp(argv[1],"MNV16F")){
            direct_hold=tuned=maneuver=true;
            coord=strcmp(argv[1],"MNV15")!=0;
            water_wrist=!strcmp(argv[1],"MNV16")?WATER_FOLDED:WATER_OPEN;
        }
        pilot_fast=!strcmp(argv[1],"PILOT16F");
        if(!strcmp(argv[1],"FAST15") || !strcmp(argv[1],"FAST16F") || pilot_fast){
            direct_hold=tuned=maneuver=fast_stroke=true;
            coord=pilot_fast || !strcmp(argv[1],"FAST16F");
            water_wrist=WATER_OPEN;
        }
        if(!strcmp(argv[1],"TASK") || !strcmp(argv[1],"NOLOG")){
            direct_hold=tuned=true;water_wrist=1;no_log=!strcmp(argv[1],"NOLOG");
        }
        assert(water_wrist||!strcmp(argv[1],"DW")||!strcmp(argv[1],"EQ"));
        trial_pages=true;trial_dw=!strcmp(argv[1],"DW");emit_pages(argc==3?argv[2]:NULL);
        free(response);free(s_events);free(s_samples);return 0;
    }
    test_motion.config=motion_defaults();
    test_motion.config.unified_attitude_band_deg=15;
    test_motion.config.forward_force_n=0;
    test_motion.unified.allocation_evaluations=46;
    test_motion.active=false;
    memset(&test_nav,0,sizeof(test_nav));test_nav.sensor_ready=true;test_nav.samples=1;
    test_nav.driver_error=ESP_OK;test_nav.updated_ms=test_ms;test_nav.dt_us=1250;
    test_nav.attitude_quaternion[0]=1;test_nav.raw_gyro_rps[0]=.1;
    test_nav.calibrated=true;test_nav.sensor_time_us=3456789012ULL;test_nav.gravity_mps2=9.8;
    test_nav.raw_accel_mps2[2]=9.9;test_nav.accel_mps2[2]=9.8;test_nav.linear_accel_mps2[2]=99;
    log_sample_t check={0};
    log_acceleration(&check,&test_nav,true);
    assert(!test_nav.recording && isnan(check.accel_world[2]) && check.imu_sensor_time_us==3456789012ULL);
    navigation_snapshot_t tilted=test_nav;
    tilted.attitude_quaternion[0]=tilted.attitude_quaternion[3]=sqrt(.5);
    tilted.accel_mps2[0]=1.25;
    log_acceleration(&check,&tilted,true);
    assert(isnan(check.accel_world[1]) && samples_close(check.accel[0],1.25f) && samples_close(check.sensor_q[3],sqrtf(.5f)));
    tilted.calibrated=false;
    log_acceleration(&check,&tilted,true);
    assert(isnan(check.accel_world[2]) && samples_close(check.raw_accel[2],9.9f));
    log_acceleration(&check,&test_nav,false);
    assert(!check.imu_sample && isnan(check.accel[0]) && isnan(check.accel_world[1]) && isnan(check.sensor_q[0]));
    assert(motion_crc((const uint8_t*)"123456789",9)==0xcbf43926u);
    assert(log_get(&(httpd_req_t){.query="kind=samples&format=DML1&limit=100"})==ESP_OK);
    assert(!binary_bytes && !strcmp(motion_header,"DML1,test,123,1,0,0,0,0,0,00000000"));
    assert(log_get(&(httpd_req_t){.query="kind=events&format=DML1"})==ESP_FAIL);
    assert(log_get(&(httpd_req_t){.query="kind=samples&format=DML1&limit=101"})==ESP_FAIL);
    printf("PASS DML1 CRC, bounds and fresh acceleration; row %u ring %zu bytes\n",
           MOTION_ROW_BYTES,SAMPLE_CAP*sizeof(log_sample_t)+EVENT_CAP*sizeof(log_event_t));
    if(!setjmp(logger_exit))logger_task(NULL);
    assert(s_sample_seq==0);
    test_motion.active=true;test_motion.session_id=1;test_motion.ticks=10;
    test_motion.config.stabilize=true;test_motion.heading_valid=true;
    test_motion.target_yaw_deg=29;test_motion.yaw_error_deg=-3;
    test_motion.saturated=false;test_motion.ramp=.5f;test_motion.depth_valid=true;
    test_motion.depth_m=1.0f;test_motion.depth_target_m=1.0f;test_motion.depth_raw_m=-4.25f;
    test_motion.depth_sample_ms=test_ms-20;test_motion.depth_rejected=true;test_motion.depth_rejections=2;
    test_motion.unified.roll_stop_deg=12.5f;test_motion.unified.roll_arm_speed_mps=.11f;
    test_motion.unified.filtered_yaw_rate_dps=-8.5f;test_motion.unified.yaw_feedback=.75f;
    test_motion.config.unified_bench_frame=true;test_motion.config.unified_yaw_disable_dw=true;
    test_motion.config.unified_heading_gate=true;
    test_motion.config.unified_yaw_recovery=true;test_motion.config.unified_yaw_response_dps=-12;
    test_motion.config.unified_cruise_refine=test_motion.config.unified_yaw_recheck=true;
    test_motion.unified.yaw_cycle=(yaw_cycle_t){.recovery=YR_SHAPE,.lost=true,.losses=2,
        .weak_cycles=2,.capped=true,.limit_n=.06f};
    test_motion.unified.yaw_cycle.check=(yaw_recheck_t){.state=YQ_RUN,.step=5,.drive=-3.75f};
    test_motion.unified.forward_request_n=.12f;test_motion.unified.forward_fraction=.5f;
    if(!setjmp(logger_exit))logger_task(NULL);
    assert(s_sample_seq==1 && (s_samples[0].flags&(2|128)));
    test_motion.config.unified_yaw_recovery=test_motion.config.unified_yaw_recheck=false;
    test_motion.unified.yaw_cycle=(yaw_cycle_t){0};
    cJSON *page=read_page("kind=samples&limit=1");
    cJSON *stored=cJSON_GetArrayItem(cJSON_GetObjectItem(page,"rows"),0);
    assert(cJSON_GetObjectItem(stored,"imu_sensor_time_us")->valuedouble==3456789012.);
    assert(cJSON_IsNull(cJSON_GetArrayItem(cJSON_GetObjectItem(stored,"linear_accel_world_mps2"),2)));
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(stored,"raw_accel_mps2"),2)->valuedouble-9.9)<1e-5);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(stored,"yaw_recovery_enabled")));
    assert(cJSON_IsTrue(cJSON_GetObjectItem(stored,"yaw_recheck_enabled")));
    assert(cJSON_GetObjectItem(stored,"yaw_recheck_state")->valueint==YQ_RUN);
    assert(cJSON_GetObjectItem(stored,"yaw_recheck_step")->valueint==5);
    assert(cJSON_GetObjectItem(stored,"yaw_recheck_drive_dps")->valuedouble==-3.75);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(stored,"yaw_lost")));
    assert(cJSON_IsTrue(cJSON_GetObjectItem(stored,"yaw_capped")));
    assert(cJSON_IsTrue(cJSON_GetObjectItem(stored,"cruise_refine_enabled")));
    assert(cJSON_IsFalse(cJSON_GetObjectItem(stored,"cruise_refined")));
    assert(cJSON_GetObjectItem(stored,"yaw_weak_cycles")->valueint==2);
    assert(cJSON_GetObjectItem(stored,"yaw_recovery_state")->valueint==YR_SHAPE);
    assert(cJSON_GetObjectItem(stored,"yaw_losses")->valueint==2);
    assert(fabs(cJSON_GetObjectItem(stored,"yaw_limit_n")->valuedouble-.06)<1e-6);
    cJSON_Delete(page);
    assert(s_samples[0].depth_rejections==2 && s_samples[0].depth_raw_m< -4.0f);
    assert(samples_close(s_samples[0].depth_m,1.0f) && samples_close(s_samples[0].ramp,.5f));
    assert(samples_close(s_samples[0].roll_stop_deg,12.5f) && s_samples[0].control_ticks==10);
    assert(samples_close(s_samples[0].filtered_yaw_rate_dps,-8.5f));
    assert(samples_close(s_samples[0].yaw_feedback,.75f));
    assert(s_samples[0].bench_force_frame && s_samples[0].heading_gate && s_samples[0].disable_dw);
    assert(samples_close(s_samples[0].forward_request_n,.12f)&&samples_close(s_samples[0].forward_fraction,.5f));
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
        .flags=128,.identification_mode=2,.filtered_yaw_rate_dps=-8.5f,.yaw_feedback=.75f};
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
    assert(cJSON_GetObjectItem(row,"identification_mode")->valuedouble==2);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"filtered_yaw_rate_dps"),0)->valuedouble+8.5)<1e-5);
    assert(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"yaw_feedback"),0)->valuedouble-.75)<1e-5);
    assert(cJSON_GetObjectItem(row,"flags")->valuedouble==128);
    cJSON *meta=read_page("kind=samples&limit=1");
    assert(cJSON_GetObjectItem(meta,"sample_hz")->valuedouble==50);
    assert(cJSON_GetObjectItem(meta,"window_s")->valuedouble==160);
    assert(cJSON_GetObjectItem(meta,"capacity")->valuedouble==8000);
    assert(SAMPLE_CAP >= SAMPLE_HZ * (120 + 2));
    assert(!strcmp(cJSON_GetObjectItem(meta,"sample_retention")->valuestring,"until_overwritten_or_reboot"));
    assert(strstr(cJSON_GetObjectItem(meta,"storage")->valuestring,"volatile"));
    assert(!strcmp(cJSON_GetObjectItem(meta,"attitude_mode")->valuestring,"per_sample_identification_mode"));
    assert(!strcmp(cJSON_GetObjectItem(meta,"yaw_model_id")->valuestring,UNIFIED_YAW_MODEL_ID));
    assert(!strcmp(cJSON_GetObjectItem(meta,"yaw_controller_id")->valuestring,UNIFIED_YAW_CONTROLLER_ID));
    assert(fabs(cJSON_GetObjectItem(meta,"side_warp_limit")->valuedouble-.45)<1e-6);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(meta,"yaw_moment_measured")));
    assert(cJSON_GetObjectItem(meta,"yaw_roll_bias_limit_deg")->valuedouble==12);
    assert(!strcmp(cJSON_GetObjectItem(meta,"pwm_semantics")->valuestring,"commanded_pulse_us_not_measured_angle"));
    cJSON_Delete(meta);
    cJSON_Delete(o);
    clock="{\"device_id\":\"other\",\"boot_id\":123,\"utc_ms\":1793923200000}";req.content_len=strlen(clock);req.body=clock;assert(clock_post(&req)==ESP_FAIL);
    assert(!sample_due(false,1000,0));assert(sample_due(true,1000,0));
    assert(!sample_due(true,1017,1000));assert(sample_due(true,1019,1000));assert(sample_due(true,1020,1000));
    test_ms+=EVENT_WINDOW_MS+1;o=read_page("kind=events");assert(!cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows")));assert(!cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    assert(log_get(&(httpd_req_t){.query="limit=999"})==ESP_FAIL);
    /* The very first sample remains readable even after the event TTL. */
    s_samples[0].target_yaw_deg=29;s_samples[0].yaw_error_deg=-3;
    s_samples[1]=s_samples[0];s_samples[1].seq=2;s_samples[1].identification_mode=0;s_sample_seq=2;
    s_samples[1].bench_force_frame=true;s_samples[1].heading_gate=true;s_samples[1].disable_dw=true;
    s_samples[1].forward_fraction=.5f;s_samples[1].forward_request_n=.12f;
    s_samples[1].yaw_response_dps=-12;s_samples[1].yaw_autotrim=true;
    s_samples[1].yaw_trim_updates=4;s_samples[1].yaw_cycle_state=YC_ACCEPT;
    s_samples[1].yaw_bias_dps=1.25f;s_samples[1].yaw_cycle_dps=2.5f;
    s_samples[1].yaw_target_dps=3;s_samples[1].yaw_channel_command=-1.5f;
    test_motion.config.unified_bench_frame=false;test_motion.config.unified_heading_gate=false;
    test_motion.config.unified_identification_mode=1;
    o=read_page("kind=samples&limit=1");
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);assert(row);
    assert(cJSON_GetObjectItem(row,"seq")->valuedouble==1);
    assert(cJSON_GetObjectItem(row,"identification_mode")->valuedouble==2);
    assert(!cJSON_GetObjectItem(row,"yaw_response_dps"));
    assert(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"target_yaw_deg"),0)->valuedouble==29);
    assert(cJSON_GetArrayItem(cJSON_GetObjectItem(row,"yaw_error_deg"),0)->valuedouble==-3);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    test_ms+=SAMPLE_WINDOW_MS+1;
    o=read_page("kind=samples&after=1&end=2&limit=1");
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows"))==1);
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);
    assert(cJSON_GetObjectItem(row,"identification_mode")->valuedouble==0);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(row,"bench_force_frame")));
    assert(cJSON_IsTrue(cJSON_GetObjectItem(row,"heading_gate")));
    assert(cJSON_IsFalse(cJSON_GetObjectItem(row,"yaw_dw_prior_enabled")));
    assert(cJSON_IsTrue(cJSON_GetObjectItem(row,"yaw_eq_prior_enabled")));
    assert(fabs(cJSON_GetObjectItem(row,"forward_fraction")->valuedouble-.5)<1e-6);
    assert(fabs(cJSON_GetObjectItem(row,"forward_request_n")->valuedouble-.12)<1e-6);
    assert(cJSON_GetObjectItem(row,"yaw_response_dps")->valuedouble==-12);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(row,"yaw_autotrim")));
    assert(cJSON_GetObjectItem(row,"yaw_trim_updates")->valuedouble==4);
    assert(cJSON_GetObjectItem(row,"yaw_cycle_state")->valuedouble==YC_ACCEPT);
    assert(cJSON_GetObjectItem(row,"yaw_bias_dps")->valuedouble==1.25);
    assert(cJSON_GetObjectItem(row,"yaw_cycle_dps")->valuedouble==2.5);
    assert(cJSON_GetObjectItem(row,"yaw_target_dps")->valuedouble==3);
    assert(cJSON_GetObjectItem(row,"yaw_channel_command")->valuedouble==-1.5);
    assert(cJSON_GetObjectItem(o,"next")->valuedouble==2);cJSON_Delete(o);
    s_sample_seq=SAMPLE_CAP+2;s_samples[2]=s_samples[0];s_samples[2].seq=3;
    o=read_page("kind=samples&after=1&limit=1");
    assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"gap")));
    assert(cJSON_GetObjectItem(o,"oldest_available")->valuedouble==3);cJSON_Delete(o);
    puts("PASS motion-only 50 Hz, heading, delayed retrieval, 30 min events, depth, gyro, timing, wrap/gap/pagination, UTC and identity");
    test_ms+=20;test_motion.active=true;test_motion.session_id=33;
    test_motion.config.unified_identification_mode=U_IDENTIFICATION_DEPTH;
    test_trial.sequence.trial_id=5;test_trial.sequence.state=POOL_TRIAL_RUNNING;
    test_trial.yaw_probe=(yaw_probe_result_t){.session=33,.state=YP_COLLECT,.step=7,.axis=U_EQ};
    if(!setjmp(logger_exit))logger_task(NULL);
    char probe_page[80];snprintf(probe_page,sizeof probe_page,"kind=samples&after=%u&limit=1",SAMPLE_CAP+2u);
    o=read_page(probe_page);
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);
    assert(cJSON_GetObjectItem(row,"probe_step")->valueint==7);
    assert(cJSON_GetObjectItem(row,"probe_state")->valueint==YP_COLLECT);
    cJSON_Delete(o);
    test_motion.active=false;test_trial.sequence.state=POOL_TRIAL_COMPLETE;
    test_trial.yaw_probe.state=YP_ESTIMATE;test_trial.yaw_probe.paired_response=-9;
    if(!setjmp(logger_exit))logger_task(NULL);
    unsigned found=0;
    for(unsigned i=0;i<EVENT_CAP;i++){
        if(!strcmp(s_events[i].action,"motion_envelope") && strstr(s_events[i].detail,"shape=probe"))found|=1;
        if(!strcmp(s_events[i].action,"yaw_probe") && strstr(s_events[i].detail,"pair=-9"))found|=2;
        if(!strcmp(s_events[i].action,"yaw_probe_fit") && strstr(s_events[i].detail,"reverse=1"))found|=4;
    }
    assert(found==7);
    test_ms+=20;test_motion.active=true;test_motion.session_id=34;
    test_trial.sequence.state=POOL_TRIAL_RUNNING;
    test_trial.water=(water_result_t){.id=WATER_PAIR,.session=34,.wrist=WATER_OPEN,.w4_extra_um=520};
    test_trial.yaw_probe=(yaw_probe_result_t){.session=34,.state=YP_COLLECT,.step=3,.axis=YAW_AXIS_K};
    if(!setjmp(logger_exit))logger_task(NULL);
    snprintf(probe_page,sizeof probe_page,"kind=samples&after=%llu&limit=1",(unsigned long long)s_sample_seq-1);
    o=read_page(probe_page);
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);
    assert(!strcmp(cJSON_GetObjectItem(o,"water_clearance_sha256")->valuestring,WATER_CLEARANCE_SHA256));
    assert(row && cJSON_GetObjectItem(row,"water_id")->valueint==WATER_PAIR);
    assert(cJSON_GetObjectItem(row,"water_wrist")->valueint==WATER_OPEN);
    assert(cJSON_GetObjectItem(row,"probe_step")->valueint==3 && !cJSON_GetObjectItem(row,"yaw_response_dps"));
    cJSON_Delete(o);
    /* Export a full ring which has already wrapped, including the physical
     * end-of-array crossing. A stale cursor or overwritten slot is a gap. */
    s_sample_seq=SAMPLE_CAP+2;
    for(uint64_t seq=3;seq<=s_sample_seq;seq++)s_samples[(seq-1)%SAMPLE_CAP].seq=seq;
    unsigned pages=0;
    for(unsigned after=2;after<s_sample_seq;after+=MOTION_PAGE){
        char query[96];
        snprintf(query,sizeof query,"kind=samples&format=DML1&limit=100&after=%u&end=8002",after);
        assert(log_get(&(httpd_req_t){.query=query})==ESP_OK);
        assert(binary_bytes==MOTION_PAGE*MOTION_ROW_BYTES);
        for(unsigned j=0;j<MOTION_PAGE;j++){
            uint64_t seq;
            memcpy(&seq,response+j*MOTION_ROW_BYTES,sizeof seq);
            assert(seq==after+j+1);
        }
        ++pages;
    }
    assert(pages==80);
    assert(log_get(&(httpd_req_t){.query="kind=samples&format=DML1&after=1"})==ESP_OK);
    assert(!binary_bytes && strstr(motion_header,",3,8002,2,1,1,0,"));
    s_samples[13].seq+=SAMPLE_CAP;
    assert(log_get(&(httpd_req_t){.query="kind=samples&format=DML1&after=2"})==ESP_OK);
    assert(binary_bytes==11*MOTION_ROW_BYTES && strstr(motion_header,",3,8002,13,1,1,11,"));
    puts("PASS DML1 full 8000 rows in 80 pages, wrap and concurrent overwrite");
    /* Session policy belongs to the task event even when sampling is off. */
    uint64_t samples_before=s_sample_seq;
    for(unsigned mode=0;mode<2;mode++){
        test_ms+=20;test_motion.session_id=UINT32_MAX-1+mode;
        test_trial.sequence.manual_stop_only=true;
        test_trial.water=(water_result_t){.id=WATER_DIRECT,.wrist=WATER_OPEN,.session=test_motion.session_id,
            .plan_id=UINT32_MAX,.weight_mn=150,.task={.enabled=true,.ballast_g=5000,.maneuver=mode!=0}};
        uint64_t first=s_event_seq;
        if(!setjmp(logger_exit))logger_task(NULL);
        assert(s_sample_seq==samples_before);
        unsigned setups=0;
        for(uint64_t i=first;i<s_event_seq;i++){
            const log_event_t *event=&s_events[i%EVENT_CAP];
            if(strcmp(event->action,"water_setup"))continue;
            assert(strstr(event->detail,"proof=" WATER_TASK_SHA256 " end=manual"));
            assert(strstr(event->detail,mode?"maneuver=1 strategy=" WATER_MANEUVER_ID:"maneuver=0"));
            ++setups;
        }
        assert(setups==1);
    }
    puts("PASS water_setup logs strategy without changing DML1 or enabling samples");
    test_trial.power_fault=(servo_water_power_fault_t){.ms=247844,.sample_ms=247800,.samples=2478,
        .session=2,.raw={3220,0},.valid={true,false},.input=true,.guard=true,.cell_v={4.1f,4.15f}};
    uint64_t event_start=s_event_seq;
    if(!setjmp(logger_exit))logger_task(NULL);
    unsigned faults=0;
    for(uint64_t i=event_start;i<s_event_seq;i++){
        const log_event_t *event=&s_events[i%EVENT_CAP];
        if(strcmp(event->action,"water_power_fault"))continue;
        assert(event->result==-1 && strstr(event->detail,"session=2 at=247844 sample=247800") &&
            strstr(event->detail,"guard=1 valid=10 input=1 mid=0 raw=3220/0 cells=4.1/4.15"));
        ++faults;
    }
    assert(faults==1);
    test_trial.power_fault.warning_only=true;
    test_trial.power_fault.ms=248302;
    event_start=s_event_seq;
    if(!setjmp(logger_exit))logger_task(NULL);
    unsigned warnings=0;
    for(uint64_t i=event_start;i<s_event_seq;i++){
        const log_event_t *event=&s_events[i%EVENT_CAP];
        assert(strcmp(event->action,"water_power_fault"));
        if(strcmp(event->action,"water_power_warn"))continue;
        assert(event->result==0 && strstr(event->detail,"at=248302 sample=247800"));
        ++warnings;
    }
    assert(warnings==1);
    free(response);free(s_events);free(s_samples);
}

