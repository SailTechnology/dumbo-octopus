#include <math.h>
#include <string.h>
#include "cJSON.h"
#include "motion_http.h"
#include "servo_test.h"
#include "navigation.h"
#include "esp_timer.h"

#define CONFIG_FLOATS(X) X(frequency_hz) X(amplitude_us) X(twist_us) X(bias_us) X(yaw_rate_dps) \
    X(kp_roll) X(kd_roll) X(kp_pitch) X(kd_pitch) X(kd_yaw) X(slew_us_s) X(ramp_s) X(duration_s)

static bool number(const cJSON *o, const char *key, double *value)
{
    cJSON *n=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsNumber(n) || !isfinite(n->valuedouble))return false;
    *value=n->valuedouble;return true;
}

static bool array(const cJSON *o, const char *key, double *values, unsigned count)
{
    cJSON *a=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsArray(a) || cJSON_GetArraySize(a)!=(int)count)return false;
    for(unsigned i=0;i<count;i++) {
        cJSON *n=cJSON_GetArrayItem(a,i);
        if(!cJSON_IsNumber(n)||!isfinite(n->valuedouble))return false;
        values[i]=n->valuedouble;
    }
    return true;
}

static bool config_parse(cJSON *o, motion_config_t *c)
{
    if(!cJSON_IsObject(o))return false;
    double v,channels[4],directions[4],centers[5],mount[3];
    cJSON *mode=cJSON_GetObjectItemCaseSensitive(o,"stabilize");
    if(!cJSON_IsBool(mode))return false;
    c->stabilize=cJSON_IsTrue(mode);
#define READ_FLOAT(key) if(!number(o,#key,&v))return false; c->key=(float)v;
    CONFIG_FLOATS(READ_FLOAT)
#undef READ_FLOAT
    /* The optional field keeps existing 0.7.0 clients usable at the default rate. */
    c->frequency_slew_hz_s=.25f;
    if(cJSON_HasObjectItem(o,"frequency_slew_hz_s")) {
        if(!number(o,"frequency_slew_hz_s",&v))return false;
        c->frequency_slew_hz_s=(float)v;
    }
    cJSON *autonomous=cJSON_GetObjectItemCaseSensitive(o,"autonomous");
    if(autonomous && !cJSON_IsBool(autonomous))return false;
    c->autonomous=cJSON_IsTrue(autonomous);
    c->target_roll_deg=c->target_pitch_deg=0;
    if(cJSON_HasObjectItem(o,"target_roll_deg")) {
        if(!number(o,"target_roll_deg",&v))return false;
        c->target_roll_deg=(float)v;
    }
    if(cJSON_HasObjectItem(o,"target_pitch_deg")) {
        if(!number(o,"target_pitch_deg",&v))return false;
        c->target_pitch_deg=(float)v;
    }
    if(!array(o,"channel",channels,4)||!array(o,"direction",directions,4)||
       !array(o,"center_us",centers,5)||!array(o,"mount_deg",mount,3))return false;
    for(unsigned i=0;i<4;i++) {
        if(channels[i]!=floor(channels[i]) || channels[i]<0 || channels[i]>4 ||
           (directions[i]!=1 && directions[i]!=-1))return false;
        c->channel[i]=(uint8_t)channels[i];c->direction[i]=(int8_t)directions[i];
    }
    for(unsigned i=0;i<5;i++) {
        if(centers[i]!=floor(centers[i]) || centers[i]<0 || centers[i]>4096)return false;
        c->center_us[i]=(uint16_t)centers[i];
    }
    for(unsigned i=0;i<3;i++)c->mount_deg[i]=(float)mount[i];
    return motion_config_valid(c);
}

static cJSON *config_json(const motion_config_t *c)
{
    cJSON *o=cJSON_CreateObject();
    cJSON_AddBoolToObject(o,"stabilize",c->stabilize);
#define WRITE_FLOAT(key) cJSON_AddNumberToObject(o,#key,c->key);
    CONFIG_FLOATS(WRITE_FLOAT)
#undef WRITE_FLOAT
    cJSON_AddNumberToObject(o,"frequency_slew_hz_s",c->frequency_slew_hz_s);
    cJSON_AddBoolToObject(o,"autonomous",c->autonomous);
    cJSON_AddNumberToObject(o,"target_roll_deg",c->target_roll_deg);
    cJSON_AddNumberToObject(o,"target_pitch_deg",c->target_pitch_deg);
    cJSON *channels=cJSON_AddArrayToObject(o,"channel"),*directions=cJSON_AddArrayToObject(o,"direction"),
          *centers=cJSON_AddArrayToObject(o,"center_us"),*mount=cJSON_AddArrayToObject(o,"mount_deg");
    for(unsigned i=0;i<4;i++) {
        cJSON_AddItemToArray(channels,cJSON_CreateNumber(c->channel[i]));
        cJSON_AddItemToArray(directions,cJSON_CreateNumber(c->direction[i]));
    }
    for(unsigned i=0;i<5;i++)cJSON_AddItemToArray(centers,cJSON_CreateNumber(c->center_us[i]));
    for(unsigned i=0;i<3;i++)cJSON_AddItemToArray(mount,cJSON_CreateNumber(c->mount_deg[i]));
    return o;
}

static void floats(cJSON *o,const char *key,const float *values,unsigned count)
{
    cJSON *a=cJSON_AddArrayToObject(o,key);
    for(unsigned i=0;i<count;i++)cJSON_AddItemToArray(a,cJSON_CreateNumber(values[i]));
}

static esp_err_t respond(httpd_req_t *req,bool post,esp_err_t error)
{
    motion_snapshot_t s; servo_motion_get(&s);
    servo_group_snapshot_t group; servo_group_get(&group);
    servo_test_snapshot_t single; servo_test_get(&single);
    navigation_snapshot_t nav; navigation_get(&nav);
    char id[13];navigation_device_id(id);
    uint64_t now=esp_timer_get_time()/1000;
    float rpy[3]={0},rate[3]={0};
    bool pose_valid=nav.sensor_ready && nav.samples && nav.driver_error==ESP_OK &&
        !nav.calibrating && !nav.accel_calibrating && now>=nav.updated_ms && now-nav.updated_ms<=MOTION_IMU_MAX_MS &&
        motion_body(&s.config,nav.attitude_quaternion,nav.gyro_rps,rpy,rate);
    cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"device_id",id);
    cJSON_AddStringToObject(o,"protocol","dumbo_motion_v1");
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddNumberToObject(o,"server_ms",now);
    cJSON_AddNumberToObject(o,"updated_ms",s.updated_ms);
    cJSON_AddBoolToObject(o,"ready",group.ready);
    cJSON_AddBoolToObject(o,"active",s.active && group.enabled);
    cJSON_AddBoolToObject(o,"pwm_enabled",group.enabled);
    cJSON_AddBoolToObject(o,"saturated",s.saturated);
    cJSON_AddBoolToObject(o,"pose_valid",pose_valid);
    cJSON_AddBoolToObject(o,"depth_hold_available",false);
    cJSON_AddBoolToObject(o,"angle_feedback_available",false);
    cJSON_AddBoolToObject(o,"variable_frequency_available",true);
    cJSON_AddBoolToObject(o,"five_channel_mapping_available",true);
    cJSON_AddBoolToObject(o,"autonomous_stabilize_available",true);
    cJSON_AddBoolToObject(o,"attitude_targets_available",true);
    cJSON_AddStringToObject(o,"link_policy","manual_stop");
    cJSON_AddBoolToObject(o,"unrestricted_motion_available",true);
    cJSON_AddBoolToObject(o,"lease_required",false);
    cJSON_AddNumberToObject(o,"elapsed_ms",s.active && now>=s.started_ms?now-s.started_ms:0);
    cJSON_AddStringToObject(o,"angle_source","pwm_command_nominal_kinematics");
    cJSON_AddStringToObject(o,"reason",s.reason?s.reason:"idle");
    cJSON_AddNumberToObject(o,"session_id",s.session_id);
    cJSON_AddNumberToObject(o,"ticks",s.ticks);
    cJSON *timing=cJSON_AddObjectToObject(o,"output_timing");
    cJSON_AddNumberToObject(timing,"interval_count",s.interval_count);
    cJSON_AddNumberToObject(timing,"interval_min_ms",s.interval_min_ms);
    cJSON_AddNumberToObject(timing,"interval_max_ms",s.interval_max_ms);
    cJSON_AddNumberToObject(timing,"interval_mean_ms",s.interval_count?(double)s.interval_total_ms/s.interval_count:0);
    cJSON_AddNumberToObject(timing,"intervals_over_25_ms",s.late_intervals);
    cJSON_AddNumberToObject(timing,"missed_deadlines",s.missed_deadlines);
    cJSON_AddNumberToObject(o,"lease_ms",0);
    cJSON_AddNumberToObject(o,"remaining_ms",s.active && s.end_ms>now?s.end_ms-now:0);
    cJSON_AddNumberToObject(o,"lease_remaining_ms",s.active && s.deadline_ms>now?s.deadline_ms-now:0);
    cJSON_AddNumberToObject(o,"pose_age_ms",now>=nav.updated_ms?now-nav.updated_ms:999999);
    cJSON_AddNumberToObject(o,"phase_rad",s.phase_rad);
    cJSON_AddNumberToObject(o,"current_frequency_hz",s.current_frequency_hz);
    cJSON_AddNumberToObject(o,"target_frequency_hz",s.config.frequency_hz);
    cJSON_AddNumberToObject(o,"ramp",s.ramp);
    cJSON_AddItemToObject(o,"config",config_json(&s.config));
    if(pose_valid) { floats(o,"body_rpy_deg",rpy,3);floats(o,"body_rate_dps",rate,3); }
    else { cJSON_AddNullToObject(o,"body_rpy_deg");cJSON_AddNullToObject(o,"body_rate_dps"); }
    floats(o,"logical_us",s.logical_us,4);
    floats(o,"correction_us",s.correction_us,3);
    cJSON *pulses=cJSON_AddArrayToObject(o,"pulse_us");
    for(unsigned i=0;i<5;i++)cJSON_AddItemToArray(pulses,(group.enabled && (group.group_active || i==single.servo))?cJSON_CreateNumber(group.pulse_us[i]):cJSON_CreateNull());
    if(post){cJSON_AddBoolToObject(o,"accepted",error==ESP_OK);cJSON_AddStringToObject(o,"error",esp_err_to_name(error));}
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);
    if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(error!=ESP_OK)httpd_resp_set_status(req,error==ESP_ERR_INVALID_ARG?"400 Bad Request":"409 Conflict");
    esp_err_t result=httpd_resp_sendstr(req,body);cJSON_free(body);return result;
}

static esp_err_t motion_get(httpd_req_t *req) {return respond(req,false,ESP_OK);}
static esp_err_t motion_post(httpd_req_t *req)
{
    char type[48]={0},body[2048];
    httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16)||req->content_len<=0||req->content_len>=sizeof(body))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Use bounded JSON");
    size_t at=0;
    while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0)return ESP_FAIL;at+=n;}
    body[at]=0;cJSON *o=cJSON_ParseWithOpts(body,NULL,true);
    const char *action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"action"));
    esp_err_t error=ESP_ERR_INVALID_ARG;
    double boot,session,target;
    if(cJSON_IsObject(o)&&action) {
        if(!strcmp(action,"stop")){servo_test_stop("motion_manual_stop");error=ESP_OK;}
        else if(number(o,"boot_id",&boot) && boot==navigation_board_boot_id()) {
            if(!strcmp(action,"start")) {
                motion_config_t c={0};
                if(config_parse(cJSON_GetObjectItemCaseSensitive(o,"config"),&c))error=servo_motion_start(&c);
            } else if(number(o,"session_id",&session) &&
                      session>=1 && session<=UINT32_MAX && session==floor(session)) {
                if(!strcmp(action,"heartbeat"))error=servo_motion_refresh((uint32_t)session);
                else if(!strcmp(action,"set_frequency") && number(o,"frequency_hz",&target) &&
                        target>0)
                    error=servo_motion_set_frequency((uint32_t)session,(float)target);
            }
        } else error=ESP_ERR_INVALID_STATE;
    }
    cJSON_Delete(o);return respond(req,true,error);
}

esp_err_t motion_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[]={
        {.uri="/api/motion",.method=HTTP_GET,.handler=motion_get},
        {.uri="/api/motion",.method=HTTP_POST,.handler=motion_post}};
    for(unsigned i=0;i<2;i++){esp_err_t e=httpd_register_uri_handler(server,&routes[i]);if(e!=ESP_OK)return e;}
    return ESP_OK;
}
