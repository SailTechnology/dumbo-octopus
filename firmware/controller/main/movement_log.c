#include "servo_test.h"
#include "movement_log.h"
#include "navigation.h"
#include "power_monitor.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define EVENT_WINDOW_MS 1800000ULL
#define SAMPLE_HZ 50u
#define SAMPLE_PERIOD_MS (1000u / SAMPLE_HZ)
#define SAMPLE_CAP 8000u
#define SAMPLE_WINDOW_MS ((uint64_t)SAMPLE_CAP * 1000u / SAMPLE_HZ)
#define EVENT_CAP 512u
typedef struct {
    uint64_t seq,ms;
    uint32_t session,revision;
    float rpy[3],rate[3],accel_world[3],correction[3],current[5],voltage,phase,frequency;
    float depth_m,depth_target_m,depth_error_m,depth_rate_mps,depth_correction_us;
    float depth_raw_m,depth_sample_age_ms,raw_rate[3],imu_age_ms,imu_dt_us;
    float roll_stop_deg,roll_arm_speed_mps,ramp,target_yaw_deg,yaw_error_deg;
    float gait[UQ_COUNT],target[5],predicted[6],residual[5],estimate[5],estimate_stddev[5],trim[2];
    float integral_force,yaw_integral,reference_rate,reference_accel;
    uint32_t allocation_flags,depth_rejections,control_ticks,missed_deadlines;
    uint8_t controller_id,estimator_flags;
    uint16_t pwm[5],flags,allocation_evaluations;
} log_sample_t;
typedef struct {uint64_t seq,ms;int result;char action[40],detail[192];} log_event_t;
static log_sample_t *s_samples;
static log_event_t *s_events;
static uint64_t s_sample_seq,s_event_seq;
static int64_t s_utc_offset;
static bool s_clock_valid;
static SemaphoreHandle_t s_lock;
static uint64_t millis(void){return esp_timer_get_time()/1000;}
static inline bool sample_due(bool motion_active,uint64_t now,uint64_t last_sample_ms)
{
    return motion_active && (!last_sample_ms || (now>=last_sample_ms && now-last_sample_ms>=SAMPLE_PERIOD_MS));
}
void movement_log_audit(const char *source,const cJSON *payload,int result) {
    const char *action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(payload,"action"));
    char name[40];snprintf(name,sizeof(name),"%s/%s",source,action?action:"request");
    movement_log_event(name,"command result",result);
    const char *allowed[]={"config","parameters","angles_deg","pulse_us","frequency_hz","forward_force_demands_n","trial_id","current_limit_a","enabled","mode","servo","field"};
    for(unsigned i=0;i<sizeof(allowed)/sizeof(*allowed);i++) {
        const cJSON *value=cJSON_GetObjectItemCaseSensitive(payload,allowed[i]);if(!value)continue;
        if(cJSON_IsObject(value)) {
            for(const cJSON *p=value->child;p;p=p->next){char *v=cJSON_PrintUnformatted(p);char detail[192];snprintf(detail,sizeof(detail),"%s=%s",p->string,v?v:"");movement_log_event(name,detail,result);cJSON_free(v);}
        } else {char *v=cJSON_PrintUnformatted(value);char detail[192];snprintf(detail,sizeof(detail),"%s=%s",allowed[i],v?v:"");movement_log_event(name,detail,result);cJSON_free(v);}
    }
}
void movement_log_event(const char *action,const char *detail,int result) {
    if(!s_events||!s_lock)return;
    log_event_t e={.ms=millis(),.result=result};
    snprintf(e.action,sizeof(e.action),"%s",action?action:"");
    snprintf(e.detail,sizeof(e.detail),"%s",detail?detail:"");
    xSemaphoreTake(s_lock,portMAX_DELAY);e.seq=++s_event_seq;s_events[(e.seq-1)%EVENT_CAP]=e;xSemaphoreGive(s_lock);
}
static void logger_task(void *arg) {
    (void)arg;TickType_t wake=xTaskGetTickCount();
    motion_snapshot_t m;servo_group_snapshot_t g;servo_test_snapshot_t servo;
    navigation_snapshot_t nav;power_snapshot_t power;
    uint64_t last_sample_ms=0;
    bool was_enabled=false,was_motion=false;uint32_t revision=0;const char *reason=NULL;
    pool_trial_state_t last_trial_state=POOL_TRIAL_IDLE;pool_trial_stage_t last_trial_stage=POOL_TRIAL_STAGE_NONE;
    while(true) {
        uint64_t now=millis();servo_motion_get(&m);servo_group_get(&g);servo_test_get(&servo);
        servo_pool_trial_snapshot_t trial;servo_pool_trial_get(&trial);
        navigation_get(&nav);power_monitor_get(&power);
        bool motion_active=servo.enabled&&m.active;
        if(sample_due(motion_active,now,last_sample_ms)) {
            last_sample_ms=now;
            log_sample_t row={.ms=now,.session=m.session_id,.revision=m.parameter_revision,
                .voltage=NAN,.phase=m.phase_rad,.frequency=m.current_frequency_hz,
                .depth_m=NAN,.depth_target_m=NAN,.depth_error_m=NAN,.depth_rate_mps=NAN,
                .depth_correction_us=NAN,.depth_raw_m=NAN,.depth_sample_age_ms=NAN,
                .imu_age_ms=NAN,.imu_dt_us=NAN,.roll_stop_deg=NAN,
                .roll_arm_speed_mps=NAN,.ramp=NAN};
            bool fresh=nav.sensor_ready&&nav.samples&&nav.driver_error==ESP_OK&&now>=nav.updated_ms&&now-nav.updated_ms<=150;
            memcpy(row.gait,m.unified.q,sizeof row.gait);memcpy(row.target,m.unified.target,sizeof row.target);
            memcpy(row.predicted,m.unified.wrench,sizeof row.predicted);memcpy(row.residual,m.unified.residual,sizeof row.residual);
            memcpy(row.estimate,m.unified.estimator.theta,sizeof row.estimate);memcpy(row.estimate_stddev,m.unified.estimator.sigma,sizeof row.estimate_stddev);
            memcpy(row.trim,m.unified.trim_deg,sizeof row.trim);row.integral_force=m.unified.depth_integral_force;
            row.yaw_integral=m.unified.yaw_integral_moment;row.allocation_flags=m.unified.flags;
            row.controller_id=m.config.controller_id;row.estimator_flags=m.unified.estimator.vertical_identifiable?1:0;
            row.reference_rate=m.depth_target_rate_mps;row.reference_accel=m.depth_target_accel_mps2;
            row.roll_stop_deg=m.unified.roll_stop_deg;row.roll_arm_speed_mps=m.unified.roll_arm_speed_mps;
            row.ramp=m.ramp;row.depth_rejections=m.depth_rejections;
            row.control_ticks=m.ticks;row.missed_deadlines=m.missed_deadlines;
            row.allocation_evaluations=m.unified.allocation_evaluations>UINT16_MAX?UINT16_MAX:
                (uint16_t)m.unified.allocation_evaluations;
            float rpy[3],rate[3];fresh=fresh&&motion_body(&m.config,nav.attitude_quaternion,nav.gyro_rps,rpy,rate);
            bool heading=fresh&&m.config.stabilize&&m.heading_valid;
            row.target_yaw_deg=heading?m.target_yaw_deg:NAN;
            row.yaw_error_deg=heading?m.yaw_error_deg:NAN;
            row.flags=(servo.enabled?1:0)|(m.active?2:0)|(fresh?4:0)|(m.saturated?8:0)|
                (g.protection.latched?16:0)|(g.protection.enabled?32:0)|(m.depth_valid?64:0)|
                (m.depth_rejected?128:0);
            if(fresh){row.imu_age_ms=(float)(now-nav.updated_ms);row.imu_dt_us=nav.dt_us;}
            if(isfinite(m.depth_raw_m))row.depth_raw_m=m.depth_raw_m;
            if(m.depth_sample_ms&&now>=m.depth_sample_ms)
                row.depth_sample_age_ms=(float)(now-m.depth_sample_ms);
            if(m.depth_valid) {
                row.depth_m=m.depth_m;
                row.depth_target_m=m.depth_target_m;
                row.depth_error_m=m.depth_error_m;
                row.depth_rate_mps=m.depth_rate_mps;
                row.depth_correction_us=m.depth_correction_us;
            }
            for(unsigned i=0;i<3;i++){
                row.rpy[i]=fresh?rpy[i]:NAN;row.rate[i]=fresh?rate[i]:NAN;
                row.raw_rate[i]=fresh?(float)(nav.raw_gyro_rps[i]*57.29577951308232):NAN;
                row.accel_world[i]=fresh?(float)nav.linear_accel_mps2[i]:NAN;
                row.correction[i]=m.active?m.correction_us[i]:0;
            }
            if(power.samples&&power.adc_valid[0]&&now>=power.updated_ms&&now-power.updated_ms<=500)row.voltage=power.pack_v;
            for(unsigned i=0;i<5;i++) {
                row.pwm[i]=servo.enabled&&(g.group_active||servo.servo==i)?g.pulse_us[i]:0;
                power_channel_t *c=&power.channels[i];row.current[i]=c->error==ESP_OK&&c->updated_ms&&now>=c->updated_ms&&now-c->updated_ms<=power_monitor_current_max_age_ms(&power)?c->current_a:NAN;
            }
            xSemaphoreTake(s_lock,portMAX_DELAY);row.seq=++s_sample_seq;s_samples[(row.seq-1)%SAMPLE_CAP]=row;xSemaphoreGive(s_lock);
        }
        if(servo.enabled!=was_enabled||m.active!=was_motion||reason!=servo.reason) {
            char detail[160];snprintf(detail,sizeof(detail),"pwm=%u motion=%u session=%lu reason=%s",servo.enabled,m.active,(unsigned long)m.session_id,servo.reason?servo.reason:"");
            movement_log_event("state",detail,servo.last_error);was_enabled=servo.enabled;was_motion=m.active;reason=servo.reason;
        }
        if(motion_active && last_sample_ms==now) {
            static uint32_t described_session;
            if(described_session!=m.session_id) {
                char detail[192],mapping[192],envelope[192];
                snprintf(detail,sizeof detail,"session=%lu rev=%lu fmax=%.3g depth=%.3g/%.3g/%.3g att=%.3g/%.3g/%.3g yaw=%.3g/%.3g/%.3g adapt=%u net=%.5g mass=%.5g",
                    (unsigned long)m.session_id,(unsigned long)m.parameter_revision,m.config.unified_frequency_max_hz,
                    m.config.unified_depth_kp,m.config.unified_depth_ki,m.config.unified_depth_kd,
                    m.config.unified_attitude_kp,m.config.unified_attitude_ki,m.config.unified_attitude_kd,
                    m.config.unified_yaw_kp,m.config.unified_yaw_ki,m.config.unified_yaw_kd,
                    m.config.unified_adaptation?1u:0u,m.config.unified_net_weight_n,m.config.unified_mass_kg);
                snprintf(mapping,sizeof mapping,"session=%lu ch=%u/%u/%u/%u dir=%d/%d/%d/%d center=%u/%u/%u/%u/%u flap=%.1f span=%u/%u/%u/%u",
                    (unsigned long)m.session_id,m.config.channel[0],m.config.channel[1],m.config.channel[2],m.config.channel[3],
                    m.config.direction[0],m.config.direction[1],m.config.direction[2],m.config.direction[3],
                    m.config.center_us[0],m.config.center_us[1],m.config.center_us[2],m.config.center_us[3],m.config.center_us[4],
                    m.config.flap_total_deg,m.config.pwm_half_span_us[0],m.config.pwm_half_span_us[1],m.config.pwm_half_span_us[2],m.config.pwm_half_span_us[3]);
                snprintf(envelope,sizeof envelope,"session=%lu priority=z/yaw/fwd/att_soft band=%.3g ramp_s=0.75 allocate_s=0.10 B=40..%u A=30..60 DA=0",
                    (unsigned long)m.session_id,m.config.unified_attitude_band_deg,
                    m.config.forward_force_n>.03f?50u:40u);
                movement_log_event("motion_config",detail,0);movement_log_event("motion_mapping",mapping,0);
                movement_log_event("motion_envelope",envelope,0);
                described_session=m.session_id;
            }
        }
        if(revision!=m.parameter_revision){char detail[80];snprintf(detail,sizeof(detail),"revision=%lu controller=%u waveform=%u",(unsigned long)m.parameter_revision,m.config.controller_id,m.config.waveform_id);movement_log_event("parameter_revision",detail,0);revision=m.parameter_revision;}
        if(trial.sequence.state!=last_trial_state || trial.sequence.stage!=last_trial_stage) {
            char detail[160];snprintf(detail,sizeof(detail),"trial=%u state=%u stage=%u reason=%s reference_m=%.3f target_m=%.3f depth_control=%u",
                trial.sequence.trial_id,(unsigned)trial.sequence.state,(unsigned)trial.sequence.stage,
                trial.sequence.reason?trial.sequence.reason:"",trial.sequence.reference_m,trial.sequence.target_m,
                trial.depth_control_enabled);
            movement_log_event("pool_trial",detail,trial.sequence.state==POOL_TRIAL_FAILED?-1:0);
            last_trial_state=trial.sequence.state;last_trial_stage=trial.sequence.stage;
        }
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}
esp_err_t movement_log_start(void) {
    s_lock=xSemaphoreCreateMutex();if(!s_lock)return ESP_ERR_NO_MEM;
    s_samples=heap_caps_calloc(SAMPLE_CAP,sizeof(*s_samples),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    s_events=heap_caps_calloc(EVENT_CAP,sizeof(*s_events),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!s_samples||!s_events){free(s_samples);free(s_events);s_samples=NULL;s_events=NULL;return ESP_ERR_NO_MEM;}
    movement_log_event("boot","8000 motion samples until overwritten; 30 min events; cleared on reboot",0);
    /* Keep 50 Hz sampling off the servo/IMU/depth core. Optical sampling has a
     * higher priority on this core and keeps precedence. */
    if(xTaskCreatePinnedToCore(logger_task,"movement_log",8192,NULL,3,NULL,1)!=pdPASS){free(s_samples);free(s_events);s_samples=NULL;s_events=NULL;return ESP_ERR_NO_MEM;}
    return ESP_OK;
}
static void values(cJSON *o,const char *key,const float *v,unsigned n){cJSON *a=cJSON_AddArrayToObject(o,key);for(unsigned i=0;i<n;i++)cJSON_AddItemToArray(a,isfinite(v[i])?cJSON_CreateNumber(v[i]):cJSON_CreateNull());}
static esp_err_t send_json(httpd_req_t *req,cJSON *o){char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return ESP_ERR_NO_MEM;httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");esp_err_t e=httpd_resp_sendstr(req,body);cJSON_free(body);return e;}
static esp_err_t log_get(httpd_req_t *req) {
    if(!s_samples){httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_sendstr(req,"{\"error\":\"Logger unavailable\"}");}
    char query[160]={0},text[24];uint64_t after=0,end=0;unsigned limit=100;bool events=false;
    if(httpd_req_get_url_query_len(req)>=sizeof(query))return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Query too long");
    httpd_req_get_url_query_str(req,query,sizeof(query));
    const char *keys[]={"after","end","limit"};uint64_t nums[3]={0,0,100};
    for(unsigned i=0;i<3;i++)if(httpd_query_key_value(query,keys[i],text,sizeof(text))==ESP_OK){char *tail;nums[i]=strtoull(text,&tail,10);if(!*text||*tail||text[0]=='-')return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid cursor");}
    after=nums[0];end=nums[1];if(nums[2]<1||nums[2]>250)return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Limit 1..250");limit=nums[2];
    if(httpd_query_key_value(query,"kind",text,sizeof(text))==ESP_OK){if(!strcmp(text,"events"))events=true;else if(strcmp(text,"samples"))return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid kind");}
    uint64_t now=millis(),latest,first;int64_t offset;bool clock;
    xSemaphoreTake(s_lock,portMAX_DELAY);latest=events?s_event_seq:s_sample_seq;offset=s_utc_offset;clock=s_clock_valid;xSemaphoreGive(s_lock);
    unsigned cap=events?EVENT_CAP:SAMPLE_CAP;first=latest>=cap?latest-cap+1:1;
    if(!end||end>latest)end=latest;
    cJSON *o=cJSON_CreateObject();char id[13];navigation_device_id(id);
    cJSON_AddStringToObject(o,"device_id",id);cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    uint64_t window_ms=events?EVENT_WINDOW_MS:SAMPLE_WINDOW_MS;
    cJSON_AddNumberToObject(o,"server_ms",now);cJSON_AddNumberToObject(o,"window_s",(double)window_ms/1000.0);cJSON_AddNumberToObject(o,"sample_hz",SAMPLE_HZ);
    cJSON_AddStringToObject(o,"sample_retention","until_overwritten_or_reboot");
    cJSON_AddStringToObject(o,"storage","psram_volatile");cJSON_AddNumberToObject(o,"memory_bytes",SAMPLE_CAP*sizeof(log_sample_t)+EVENT_CAP*sizeof(log_event_t));
    cJSON_AddStringToObject(o,"pwm_semantics","commanded_pulse_us_not_measured_angle");
    cJSON_AddStringToObject(o,"attitude_mode","soft_last_priority");
    cJSON_AddStringToObject(o,"model_reference_id",R66_REFERENCE_ID);
    cJSON_AddStringToObject(o,"yaw_model_id",UNIFIED_YAW_MODEL_ID);
    cJSON_AddBoolToObject(o,"yaw_moment_measured",false);
    cJSON_AddNumberToObject(o,"yaw_roll_bias_limit_deg",UNIFIED_YAW_ROLL_LIMIT_DEG);
    cJSON_AddStringToObject(o,"model_reference_sha256",R66_REFERENCE_SHA256);
    cJSON_AddStringToObject(o,"motion_source_sha256",R66_MOTION_SHA256);
    cJSON_AddStringToObject(o,"geometry_inventory_sha256",R66_GEOMETRY_SHA256);
    cJSON_AddBoolToObject(o,"clock_synced",clock);if(clock)cJSON_AddNumberToObject(o,"utc_offset_ms",offset);else cJSON_AddNullToObject(o,"utc_offset_ms");
    cJSON_AddNumberToObject(o,"end",end);cJSON_AddNumberToObject(o,"oldest_available",first);
    bool gap=after&&after<first-1;uint64_t cursor=after>=first?after+1:first;unsigned count=0;uint64_t next=after;
    cJSON *rows=cJSON_AddArrayToObject(o,"rows");
    for(;cursor<=end&&count<limit;cursor++) {
        log_event_t ev;log_sample_t sample;uint64_t seq,ms;
        xSemaphoreTake(s_lock,portMAX_DELAY);
        if(events){ev=s_events[(cursor-1)%cap];seq=ev.seq;ms=ev.ms;}else{sample=s_samples[(cursor-1)%cap];seq=sample.seq;ms=sample.ms;}
        xSemaphoreGive(s_lock);next=cursor;
        if(seq!=cursor){gap=true;continue;}
        /* Sample capacity measures accumulated motion time. Idle time must
         * never invalidate a page while the robot is waiting for Wi-Fi. */
        if(events&&now>ms&&now-ms>EVENT_WINDOW_MS)continue;
        cJSON *row=cJSON_CreateObject();cJSON_AddNumberToObject(row,"seq",seq);cJSON_AddNumberToObject(row,"uptime_ms",ms);
        if(clock)cJSON_AddNumberToObject(row,"utc_ms",(int64_t)ms+offset);else cJSON_AddNullToObject(row,"utc_ms");
        if(events){cJSON_AddStringToObject(row,"action",ev.action);cJSON_AddStringToObject(row,"detail",ev.detail);cJSON_AddNumberToObject(row,"result",ev.result);}
        else {
            cJSON_AddNumberToObject(row,"session",sample.session);cJSON_AddNumberToObject(row,"revision",sample.revision);cJSON_AddNumberToObject(row,"flags",sample.flags);
            values(row,"rpy_deg",sample.rpy,3);values(row,"rate_dps",sample.rate,3);values(row,"correction_us",sample.correction,3);values(row,"current_a",sample.current,5);
            values(row,"target_yaw_deg",&sample.target_yaw_deg,1);values(row,"yaw_error_deg",&sample.yaw_error_deg,1);
            values(row,"raw_gyro_dps",sample.raw_rate,3);
            values(row,"linear_accel_world_mps2",sample.accel_world,3);
            values(row,"depth_m",&sample.depth_m,1);values(row,"depth_target_m",&sample.depth_target_m,1);
            values(row,"depth_error_m",&sample.depth_error_m,1);values(row,"depth_rate_mps",&sample.depth_rate_mps,1);
            values(row,"depth_correction_us",&sample.depth_correction_us,1);
            values(row,"depth_raw_m",&sample.depth_raw_m,1);values(row,"depth_sample_age_ms",&sample.depth_sample_age_ms,1);
            values(row,"imu_age_ms",&sample.imu_age_ms,1);values(row,"imu_dt_us",&sample.imu_dt_us,1);
            cJSON_AddNumberToObject(row,"controller_id",sample.controller_id);
            cJSON_AddNumberToObject(row,"allocation_flags",sample.allocation_flags);
            cJSON_AddNumberToObject(row,"depth_rejections",sample.depth_rejections);
            cJSON_AddNumberToObject(row,"control_ticks",sample.control_ticks);
            cJSON_AddNumberToObject(row,"missed_deadlines",sample.missed_deadlines);
            cJSON_AddNumberToObject(row,"allocation_evaluations",sample.allocation_evaluations);
            cJSON_AddBoolToObject(row,"vertical_scale_identifiable",sample.estimator_flags&1);
            cJSON_AddBoolToObject(row,"physical_cg_identifiable",false);
            values(row,"gait_parameters",sample.gait,UQ_COUNT);values(row,"target_wrench",sample.target,5);
            values(row,"predicted_wrench",sample.predicted,6);values(row,"allocation_residual",sample.residual,5);
            values(row,"adaptive_parameters",sample.estimate,5);values(row,"adaptive_stddev",sample.estimate_stddev,5);
            values(row,"adaptive_trim_deg",sample.trim,2);values(row,"depth_integral_force_n",&sample.integral_force,1);
            values(row,"yaw_integral_moment_nm",&sample.yaw_integral,1);
            values(row,"depth_target_rate_mps",&sample.reference_rate,1);values(row,"depth_target_accel_mps2",&sample.reference_accel,1);
            values(row,"voltage_v",&sample.voltage,1);cJSON_AddNumberToObject(row,"frequency_hz",sample.frequency);cJSON_AddNumberToObject(row,"phase_rad",sample.phase);
            values(row,"roll_stop_deg",&sample.roll_stop_deg,1);values(row,"roll_arm_speed_mps",&sample.roll_arm_speed_mps,1);
            values(row,"ramp",&sample.ramp,1);
            cJSON *pwm=cJSON_AddArrayToObject(row,"pwm_us");for(unsigned i=0;i<5;i++)cJSON_AddItemToArray(pwm,sample.pwm[i]?cJSON_CreateNumber(sample.pwm[i]):cJSON_CreateNull());
        }cJSON_AddItemToArray(rows,row);count++;
    }
    cJSON_AddNumberToObject(o,"capacity",cap);cJSON_AddBoolToObject(o,"capacity_wrapped",latest>cap);
    cJSON_AddBoolToObject(o,"gap",gap);cJSON_AddNumberToObject(o,"next",next);cJSON_AddBoolToObject(o,"more",next<end);return send_json(req,o);
}
static esp_err_t clock_post(httpd_req_t *req) {
    char body[256];if(req->content_len<1||req->content_len>=sizeof(body))return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid clock body");
    size_t at=0;while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0)return ESP_FAIL;at+=n;}body[at]=0;
    cJSON *o=cJSON_Parse(body),*epoch=cJSON_GetObjectItemCaseSensitive(o,"utc_ms"),*boot=cJSON_GetObjectItemCaseSensitive(o,"boot_id");
    const char *device=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"device_id"));char id[13];navigation_device_id(id);
    bool valid=s_lock&&device&&!strcmp(device,id)&&cJSON_IsNumber(boot)&&boot->valuedouble==navigation_board_boot_id()&&cJSON_IsNumber(epoch)&&isfinite(epoch->valuedouble)&&epoch->valuedouble>=1577836800000.0&&epoch->valuedouble<=4102444800000.0;
    if(!valid){cJSON_Delete(o);return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid identity or clock");}
    xSemaphoreTake(s_lock,portMAX_DELAY);s_utc_offset=(int64_t)epoch->valuedouble-(int64_t)millis();s_clock_valid=true;xSemaphoreGive(s_lock);cJSON_Delete(o);
    movement_log_event("clock_sync","UTC estimated from ground station; uptime is authoritative",0);
    cJSON *reply=cJSON_CreateObject();cJSON_AddBoolToObject(reply,"accepted",true);return send_json(req,reply);
}
esp_err_t movement_log_register(httpd_handle_t server) {
    const httpd_uri_t routes[]={{.uri="/api/movement-log",.method=HTTP_GET,.handler=log_get},{.uri="/api/movement-log/clock",.method=HTTP_POST,.handler=clock_post}};
    for(unsigned i=0;i<2;i++){esp_err_t e=httpd_register_uri_handler(server,&routes[i]);if(e!=ESP_OK)return e;}return ESP_OK;
}
