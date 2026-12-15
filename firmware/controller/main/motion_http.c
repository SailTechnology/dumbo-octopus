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
#include "servo_pwm_rates.h"
#include "servo_test.h"
#include "servo_program_http.h"
#include "control_http.h"
#include "navigation.h"
#include "depth_sensor.h"
#include "esp_timer.h"

#include "parameter_codec.h"

#define config_json parameter_encode

static void floats(cJSON *o,const char *key,const float *values,unsigned count)
{
    cJSON *a=cJSON_AddArrayToObject(o,key);
    for(unsigned i=0;i<count;i++)cJSON_AddItemToArray(a,cJSON_CreateNumber(values[i]));
}

static esp_err_t respond(httpd_req_t *req,bool post,esp_err_t error,const control_receipt_t *receipt)
{
    motion_snapshot_t s; servo_motion_get(&s);
    if(!s.active)imu_mount_get(s.config.mount_deg,NULL);
    servo_group_snapshot_t group; servo_group_get(&group);
    servo_test_snapshot_t single; servo_test_get(&single);
    servo_pool_trial_snapshot_t trial; servo_pool_trial_get(&trial);
    navigation_snapshot_t nav; navigation_get(&nav);
    depth_snapshot_t depth; depth_snapshot(&depth);
    char id[13];navigation_device_id(id);
    uint64_t now=esp_timer_get_time()/1000;
    float rpy[3]={0},rate[3]={0};
    bool pose_valid=nav.sensor_ready && nav.samples && nav.driver_error==ESP_OK &&
        !nav.calibrating && !nav.accel_calibrating && now>=nav.updated_ms && now-nav.updated_ms<=MOTION_IMU_MAX_MS &&
        motion_body(&s.config,nav.attitude_quaternion,nav.gyro_rps,rpy,rate);
    uint64_t wait_ms=(uint64_t)(POOL_TRIAL_PLACEMENT_WAIT_S*1000.0f);
    uint64_t armed_ms=trial.sequence.armed_us/1000;
    uint64_t wait_remaining_ms=trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT && now>armed_ms ?
        (now-armed_ms<wait_ms?wait_ms-(now-armed_ms):0) : 0;
    cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"device_id",id);
    cJSON_AddStringToObject(o,"protocol","dumbo_motion_v1");
    cJSON_AddStringToObject(o,"waveform",s.config.controller_id==3?"r66_archive_combined_v1":s.config.waveform_id?"asymmetric_triangle_v1":"sine_quadrature_v1");
    cJSON_AddBoolToObject(o,"unified_active",s.active && s.config.stabilize && s.config.controller_id==3);
    cJSON_AddStringToObject(o,"model_reference_id",R66_REFERENCE_ID);
    cJSON_AddStringToObject(o,"yaw_model_id",UNIFIED_YAW_MODEL_ID);
    cJSON_AddBoolToObject(o,"yaw_moment_measured",false);
    cJSON_AddNumberToObject(o,"yaw_roll_bias_limit_deg",UNIFIED_YAW_ROLL_LIMIT_DEG);
    cJSON_AddStringToObject(o,"model_reference_sha256",R66_REFERENCE_SHA256);
    cJSON_AddStringToObject(o,"geometry_inventory_sha256",R66_GEOMETRY_SHA256);
    cJSON_AddStringToObject(o,"motion_source_sha256",R66_MOTION_SHA256);
    floats(o,"gait_parameters",s.unified.q,UQ_COUNT);
    floats(o,"gait_angles_deg",s.unified.angles_deg,4);
    floats(o,"target_wrench",s.unified.target,5);
    floats(o,"predicted_wrench",s.unified.wrench,6);
    floats(o,"allocation_residual",s.unified.residual,5);
    floats(o,"adaptive_parameters",s.unified.estimator.theta,5);
    floats(o,"adaptive_stddev",s.unified.estimator.sigma,5);
    floats(o,"adaptive_trim_deg",s.unified.trim_deg,2);
    cJSON_AddBoolToObject(o,"vertical_scale_identifiable",s.unified.estimator.vertical_identifiable);
    cJSON_AddBoolToObject(o,"physical_cg_identifiable",false);
    cJSON_AddBoolToObject(o,"forward_velocity_closed_loop",false);
    cJSON_AddNumberToObject(o,"allocation_flags",s.unified.flags);
    cJSON_AddNumberToObject(o,"allocation_evaluations",s.unified.allocation_evaluations);
    cJSON_AddNumberToObject(o,"allocation_count",s.unified.allocations);
    cJSON_AddStringToObject(o,"control_priority","depth_yaw_forward_soft_attitude");
    cJSON_AddStringToObject(o,"attitude_mode","soft_damping");
    cJSON_AddBoolToObject(o,"roll_braking",s.unified.roll_braking);
    cJSON_AddNumberToObject(o,"roll_stop_deg",s.unified.roll_stop_deg);
    cJSON_AddNumberToObject(o,"roll_arm_speed_mps",s.unified.roll_arm_speed_mps);
    cJSON_AddNumberToObject(o,"ramp",s.ramp);
    cJSON_AddNumberToObject(o,"depth_integral_force_n",s.unified.depth_integral_force);
    cJSON_AddNumberToObject(o,"yaw_integral_moment_nm",s.unified.yaw_integral_moment);
    cJSON_AddNumberToObject(o,"depth_target_rate_mps",s.depth_target_rate_mps);
    cJSON_AddNumberToObject(o,"depth_target_accel_mps2",s.depth_target_accel_mps2);
    cJSON_AddNumberToObject(o,"http_stack_min_free_bytes",uxTaskGetStackHighWaterMark(NULL));
    cJSON_AddBoolToObject(o,"internal_imu_mount_available",true);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddNumberToObject(o,"server_ms",now);
    static const char *trial_states[]={"idle","waiting_placement","running","complete","failed","cancelled","centering"};
    static const char *trial_stages[]={"none","captured","hold_initial","descend","hold_low","ascend","hold_reference","forward","finished"};
    cJSON_AddStringToObject(o,"pool_trial_state",trial_states[trial.sequence.state<=POOL_TRIAL_CENTERING?trial.sequence.state:POOL_TRIAL_FAILED]);
    cJSON_AddNumberToObject(o,"pool_trial_default_hold_s",POOL_TRIAL_DEFAULT_HOLD_S);
    cJSON_AddNumberToObject(o,"pool_trial_forward_duration_s",POOL_TRIAL_FORWARD_S);
    cJSON_AddNumberToObject(o,"pool_trial_forward_level_duration_s",POOL_TRIAL_FORWARD_LEVEL_DURATION_US/1000000.0);
    cJSON_AddNumberToObject(o,"pool_trial_forward_model_sign",POOL_TRIAL_FORWARD_MODEL_SIGN);
    cJSON_AddNumberToObject(o,"pool_trial_center_remaining_ms",
        trial.sequence.state==POOL_TRIAL_CENTERING && group.deadline_ms>now?group.deadline_ms-now:0);
    cJSON_AddStringToObject(o,"pool_trial_stage",trial_stages[trial.sequence.stage<=POOL_TRIAL_STAGE_FINISHED?trial.sequence.stage:POOL_TRIAL_STAGE_NONE]);
    cJSON_AddNumberToObject(o,"pool_trial_id",trial.sequence.trial_id);
    cJSON_AddStringToObject(o,"pool_trial_reason",trial.sequence.reason?trial.sequence.reason:"idle");
    cJSON_AddBoolToObject(o,"pool_trial_depth_control_enabled",trial.depth_control_enabled);
    cJSON_AddNumberToObject(o,"pool_trial_reference_m",trial.sequence.reference_m);
    cJSON_AddNumberToObject(o,"pool_trial_target_m",trial.sequence.target_m);
    cJSON_AddNumberToObject(o,"pool_trial_wait_remaining_ms",wait_remaining_ms);
    floats(o,"pool_trial_forward_force_demands_n",trial.forward_force_n,POOL_TRIAL_FORWARD_LEVELS);
    cJSON_AddItemToObject(o,"servo_program",servo_program_json());
    cJSON_AddItemToObject(o,"control",control_status_json());
    if(receipt)cJSON_AddItemToObject(o,"receipt",control_receipt_json(receipt));
    cJSON_AddNumberToObject(o,"updated_ms",s.updated_ms);
    cJSON_AddBoolToObject(o,"ready",group.ready);
    cJSON_AddBoolToObject(o,"active",s.active && group.enabled);
    cJSON_AddBoolToObject(o,"pwm_enabled",group.enabled);
    cJSON_AddBoolToObject(o,"saturated",s.saturated);
    cJSON_AddBoolToObject(o,"pose_valid",pose_valid);
    cJSON_AddBoolToObject(o,"pool_frequency_available",true);
    cJSON_AddBoolToObject(o,"pool_frequency_active",motion_pool_live(&s,now));
    cJSON_AddBoolToObject(o,"pool_frequency_expired",s.pool_expired);
    cJSON_AddNumberToObject(o,"pool_sample_ms",(double)s.pool_sample_ms);
    cJSON_AddNumberToObject(o,"pool_target_hz",motion_pool_live(&s,now)?s.pool_hz:s.config.frequency_hz);
    cJSON_AddBoolToObject(o,"angle_feedback_available",false);
    cJSON_AddBoolToObject(o,"variable_frequency_available",true);
    cJSON_AddBoolToObject(o,"five_channel_mapping_available",true);
    cJSON_AddBoolToObject(o,"autonomous_stabilize_available",true);
    cJSON_AddBoolToObject(o,"attitude_targets_available",true);
    cJSON_AddStringToObject(o,"link_policy","manual_stop");
    cJSON_AddBoolToObject(o,"heading_hold_available",true);
    cJSON_AddBoolToObject(o,"inertial_assist_available",true);
    cJSON_AddBoolToObject(o,"depth_sensor_valid",depth.valid && depth.zeroed && depth.age_ms<=MOTION_DEPTH_MAX_MS);
    cJSON_AddBoolToObject(o,"depth_sensor_zeroed",depth.zeroed);
    cJSON_AddNumberToObject(o,"depth_sensor_age_ms",depth.age_ms==UINT64_MAX?999999:(double)depth.age_ms);
    if(depth.valid && depth.zeroed) cJSON_AddNumberToObject(o,"depth_sensor_m",depth.depth_m);
    else cJSON_AddNullToObject(o,"depth_sensor_m");
    cJSON_AddBoolToObject(o,"depth_hold_active",s.active && s.config.depth_hold && s.depth_valid);
    if(s.active && s.config.depth_hold && s.depth_valid) {
        cJSON_AddNumberToObject(o,"depth_target_m",s.depth_target_m);
        cJSON_AddNumberToObject(o,"depth_m",s.depth_m);
        cJSON_AddNumberToObject(o,"depth_error_m",s.depth_error_m);
        cJSON_AddNumberToObject(o,"depth_rate_mps",s.depth_rate_mps);
        cJSON_AddNumberToObject(o,"depth_correction_us",s.depth_correction_us);
        if(isfinite(s.depth_raw_m))cJSON_AddNumberToObject(o,"depth_raw_m",s.depth_raw_m);
        else cJSON_AddNullToObject(o,"depth_raw_m");
        cJSON_AddBoolToObject(o,"depth_rejected",s.depth_rejected);
        cJSON_AddNumberToObject(o,"depth_rejections",s.depth_rejections);
    } else {
        cJSON_AddNullToObject(o,"depth_target_m");
        cJSON_AddNullToObject(o,"depth_m");
        cJSON_AddNullToObject(o,"depth_error_m");
        cJSON_AddNullToObject(o,"depth_rate_mps");
        cJSON_AddNullToObject(o,"depth_correction_us");
        cJSON_AddNullToObject(o,"depth_raw_m");
        cJSON_AddBoolToObject(o,"depth_rejected",false);
        cJSON_AddNumberToObject(o,"depth_rejections",s.depth_rejections);
    }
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
    unsigned pwm_hz=single.pwm_frequency_hz?single.pwm_frequency_hz:SERVO_PWM_DEFAULT_HZ;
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

static esp_err_t motion_get(httpd_req_t *req) {return respond(req,false,ESP_OK,NULL);}
static esp_err_t motion_post(httpd_req_t *req)
{
    control_receipt_t r;esp_err_t error=control_http_request(req,"/api/motion",&r);
    return respond(req,true,error,&r);
}
static esp_err_t parameters_post(httpd_req_t *req)
{
    control_receipt_t r;esp_err_t error=control_http_request(req,"/api/parameters",&r);
    return respond(req,true,error,&r);
}

static esp_err_t mount_respond(httpd_req_t *req, esp_err_t error,const control_receipt_t *receipt)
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
    cJSON_AddItemToObject(o,"control",control_status_json());
    if(receipt)cJSON_AddItemToObject(o,"receipt",control_receipt_json(receipt));
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);
    if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(error!=ESP_OK)httpd_resp_set_status(req,"409 Conflict");
    esp_err_t e=httpd_resp_sendstr(req,body);cJSON_free(body);return e;
}
static esp_err_t mount_get(httpd_req_t *req){return mount_respond(req,ESP_OK,NULL);}
static esp_err_t mount_post(httpd_req_t *req)
{
    control_receipt_t r;esp_err_t error=control_http_request(req,"/api/imu/mount",&r);
    return mount_respond(req,error,&r);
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
