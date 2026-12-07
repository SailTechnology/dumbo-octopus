#include "movement_log.h"
#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include "cJSON.h"
#include "motion_http.h"
#include "imu_mount.h"
#include "nvs.h"
#include "servo_test.h"
#include "servo_program_http.h"
#include "navigation.h"
#include "esp_timer.h"

#include "parameter_codec.h"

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

static bool config_parse(cJSON *o,motion_config_t *c) {
    if(!parameter_decode(o,c))return false;
    imu_mount_get(c->mount_deg,NULL);return true;
}
#define config_json parameter_encode

static void floats(cJSON *o,const char *key,const float *values,unsigned count)
{
    cJSON *a=cJSON_AddArrayToObject(o,key);
    for(unsigned i=0;i<count;i++)cJSON_AddItemToArray(a,cJSON_CreateNumber(values[i]));
}

static esp_err_t respond(httpd_req_t *req,bool post,esp_err_t error)
{
    motion_snapshot_t s; servo_motion_get(&s);
    if(!s.active)imu_mount_get(s.config.mount_deg,NULL);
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
    cJSON_AddStringToObject(o,"waveform",s.config.waveform_id?"asymmetric_triangle_v1":"sine_quadrature_v1");
    cJSON_AddNumberToObject(o,"http_stack_min_free_bytes",uxTaskGetStackHighWaterMark(NULL));
    cJSON_AddBoolToObject(o,"internal_imu_mount_available",true);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddNumberToObject(o,"server_ms",now);
    cJSON_AddItemToObject(o,"servo_program",servo_program_json());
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
    cJSON_AddBoolToObject(o,"heading_hold_available",true);
    cJSON_AddBoolToObject(o,"inertial_assist_available",true);
    cJSON_AddNumberToObject(o,"accel_window_s",1);
    bool inertial_valid=s.active && s.config.stabilize && s.config.inertial_assist &&
        s.inertial_valid && pose_valid;
    cJSON_AddBoolToObject(o,"inertial_valid",inertial_valid);
    cJSON_AddBoolToObject(o,"inertial_window_ready",inertial_valid && s.inertial_window_ready);
    if(inertial_valid) {
        cJSON_AddNumberToObject(o,"mean_az_mps2",s.mean_az);
        cJSON_AddNumberToObject(o,"inertial_vz_mps",s.inertial_vz);
        cJSON_AddNumberToObject(o,"inertial_z_m",s.inertial_z);
        cJSON_AddNumberToObject(o,"vertical_correction_us",s.vertical_correction_us);
    } else {
        cJSON_AddNullToObject(o,"mean_az_mps2");cJSON_AddNullToObject(o,"inertial_vz_mps");
        cJSON_AddNullToObject(o,"inertial_z_m");cJSON_AddNullToObject(o,"vertical_correction_us");
    }
    cJSON_AddBoolToObject(o,"heading_valid",s.active && s.config.stabilize && s.heading_valid && pose_valid);
    if(s.active && s.config.stabilize && s.heading_valid && pose_valid) {
        cJSON_AddNumberToObject(o,"target_yaw_deg",s.target_yaw_deg);
        cJSON_AddNumberToObject(o,"yaw_error_deg",s.yaw_error_deg);
    } else {
        cJSON_AddNullToObject(o,"target_yaw_deg");
        cJSON_AddNullToObject(o,"yaw_error_deg");
    }
    cJSON_AddBoolToObject(o,"unrestricted_motion_available",true);
    cJSON_AddBoolToObject(o,"lease_required",false);
    cJSON_AddNumberToObject(o,"elapsed_ms",s.active && now>=s.started_ms?now-s.started_ms:0);
    cJSON_AddStringToObject(o,"angle_source","pwm_command_nominal_kinematics");
    cJSON_AddStringToObject(o,"reason",s.reason?s.reason:"idle");
    cJSON_AddNumberToObject(o,"session_id",s.session_id);
    cJSON_AddNumberToObject(o,"ticks",s.ticks);
    cJSON *timing=cJSON_AddObjectToObject(o,"output_timing");
    unsigned pwm_hz=single.pwm_frequency_hz?single.pwm_frequency_hz:50;
    cJSON_AddNumberToObject(timing,"target_period_ms",1000/pwm_hz);
    cJSON_AddNumberToObject(timing,"interval_count",s.interval_count);
    cJSON_AddNumberToObject(timing,"interval_min_ms",s.interval_min_ms);
    cJSON_AddNumberToObject(timing,"interval_max_ms",s.interval_max_ms);
    cJSON_AddNumberToObject(timing,"interval_mean_ms",s.interval_count?(double)s.interval_total_ms/s.interval_count:0);
    if(pwm_hz==50) cJSON_AddNumberToObject(timing,"intervals_over_25_ms",s.late_intervals);
    cJSON_AddNumberToObject(timing,"late_intervals",s.late_intervals);
    cJSON_AddNumberToObject(timing,"late_threshold_ms",pwm_hz==50?25:8);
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
    cJSON_AddNumberToObject(o,"parameter_schema",1);
    cJSON_AddNumberToObject(o,"parameter_revision",s.parameter_revision);
    cJSON_AddBoolToObject(o,"parameters_saved",s.parameters_saved);
    cJSON_AddStringToObject(o,"parameter_load_error",esp_err_to_name(s.parameter_load_error));
    floats(o,"rate_target_dps",s.controller.target,3);
    floats(o,"pid_p",s.controller.p,3);floats(o,"pid_i",s.controller.i,3);
    floats(o,"pid_d",s.controller.d,3);floats(o,"pid_ff",s.controller.ff,3);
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
    char type[48]={0};
    httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16)||req->content_len<=0||req->content_len>=8192)
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Use bounded JSON");
    char *body=malloc(req->content_len+1);
    if(!body)return ESP_ERR_NO_MEM;
    size_t at=0;
    while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0){free(body);return ESP_FAIL;}at+=n;}
    body[at]=0;cJSON *o=cJSON_ParseWithOpts(body,NULL,true);free(body);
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
    movement_log_audit("motion",o,error);
    cJSON_Delete(o);return respond(req,true,error);
}

static esp_err_t parameters_post(httpd_req_t *req)
{
    char type[48]={0};httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16)||req->content_len<=0||req->content_len>=8192)
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Use bounded JSON");
    char *body=malloc(req->content_len+1);if(!body)return ESP_ERR_NO_MEM;
    size_t at=0;
    while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0){free(body);return ESP_FAIL;}at+=n;}
    body[at]=0;cJSON *o=cJSON_ParseWithOpts(body,NULL,true);free(body);
    char id[13];navigation_device_id(id);
    const char *device=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"device_id"));
    const char *action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"action"));
    double boot,revision;esp_err_t e=ESP_ERR_INVALID_ARG;
    if(device && !strcmp(device,id) && action && number(o,"boot_id",&boot) && boot==navigation_board_boot_id() &&
       number(o,"revision",&revision) && revision>=1 && revision<=UINT32_MAX && revision==floor(revision)) {
        if(!strcmp(action,"apply")) {
            motion_config_t c;
            if(config_parse(cJSON_GetObjectItemCaseSensitive(o,"config"),&c))e=servo_parameters_apply(&c,(uint32_t)revision);
        } else if(!strcmp(action,"save"))e=servo_parameters_save((uint32_t)revision);
    }
    movement_log_audit("parameters",o,e);
    cJSON_Delete(o);return respond(req,true,e);
}

static esp_err_t mount_respond(httpd_req_t *req, esp_err_t error)
{
    float a[3];bool saved;imu_mount_get(a,&saved);
    char id[13];navigation_device_id(id);
    cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"device_id",id);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddBoolToObject(o,"accepted",error==ESP_OK);
    cJSON_AddBoolToObject(o,"saved",saved);
    cJSON_AddStringToObject(o,"error",esp_err_to_name(error));
    floats(o,"angles_deg",a,3);
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);
    if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(error!=ESP_OK)httpd_resp_set_status(req,"409 Conflict");
    esp_err_t e=httpd_resp_sendstr(req,body);cJSON_free(body);return e;
}
static esp_err_t mount_get(httpd_req_t *req){return mount_respond(req,ESP_OK);}
static esp_err_t mount_post(httpd_req_t *req)
{
    char body[256],type[48]={0};
    httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16)||req->content_len<=0||req->content_len>=sizeof(body))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Use bounded JSON");
    size_t at=0;
    while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0)return ESP_FAIL;at+=n;}
    body[at]=0;cJSON *o=cJSON_ParseWithOpts(body,NULL,true);
    double a[3],boot;char id[13];navigation_device_id(id);
    const char *device=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"device_id"));
    esp_err_t e=ESP_ERR_INVALID_ARG;
    if(device && !strcmp(device,id) && number(o,"boot_id",&boot) && boot==navigation_board_boot_id() &&
       array(o,"angles_deg",a,3)) {
        float angles[3]={(float)a[0],(float)a[1],(float)a[2]};
        e=servo_imu_mount_save(angles);
    }
    movement_log_audit("imu_mount",o,e);
    cJSON_Delete(o);return mount_respond(req,e);
}

esp_err_t motion_http_register(httpd_handle_t server)
{
    esp_err_t load=imu_mount_load();
    if(load!=ESP_OK && load!=ESP_ERR_NVS_NOT_FOUND)return load;
    const httpd_uri_t routes[]={
        {.uri="/api/parameters",.method=HTTP_GET,.handler=motion_get},
        {.uri="/api/parameters",.method=HTTP_POST,.handler=parameters_post},
        {.uri="/api/motion",.method=HTTP_GET,.handler=motion_get},
        {.uri="/api/motion",.method=HTTP_POST,.handler=motion_post},
        {.uri="/api/imu/mount",.method=HTTP_GET,.handler=mount_get},
        {.uri="/api/imu/mount",.method=HTTP_POST,.handler=mount_post}};
    for(unsigned i=0;i<sizeof(routes)/sizeof(routes[0]);i++){esp_err_t e=httpd_register_uri_handler(server,&routes[i]);if(e!=ESP_OK)return e;}
    return ESP_OK;
}
