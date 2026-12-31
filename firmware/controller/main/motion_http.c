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

static void report_task(cJSON *parent,const water_task_t *t)
{
    cJSON *task=cJSON_AddObjectToObject(parent,"task");
#define REPORT_FIELD(k,lo,hi) cJSON_AddNumberToObject(task,#k,t->k);
    WATER_TASK_FIELDS(REPORT_FIELD)
#undef REPORT_FIELD
    cJSON_AddBoolToObject(task,"log_enabled",t->log_enabled);
    if(t->ballast_g<0)cJSON_AddNullToObject(task,"ballast_g");
    else cJSON_AddNumberToObject(task,"ballast_g",t->ballast_g);
    if(t->maneuver)cJSON_AddBoolToObject(task,"maneuver",true);
    if(t->c5){
        /* The float32 representation of 54.9 exceeds the wire limit. */
        if(t->a_deg==C5_MAX_DEG)cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(task,"a_deg"),54.9);
        if(t->b_deg==C5_MAX_DEG)cJSON_SetNumberValue(cJSON_GetObjectItemCaseSensitive(task,"b_deg"),54.9);
        cJSON_AddNumberToObject(task,"w480_beta_pct",t->c5_beta_pct);
        if(t->route_kind){
            unsigned n=t->route_kind==ROUTE_DIVE_RISE?4:1;
            cJSON_AddNumberToObject(task,"route_kind",t->route_kind);
            floats(task,"route_cm",t->route_cm,n);
            floats(task,"route_yaw",t->route_yaw,n);
        }
        if(t->wrist_assist)cJSON_AddNumberToObject(task,"w480_wrist_hz",water_wrist_hz_rounded(t->wrist_hz));
        if(t->w480_delay_set)cJSON_AddNumberToObject(task,"w480_delay_s",t->wrist_delay_s);
        if(t->stop_at_end)cJSON_AddTrueToObject(task,"stop_at_end");
    }
    if(t->fast_stroke){
        cJSON_AddBoolToObject(task,"fast_stroke",true);
        cJSON_AddNumberToObject(task,"stroke_ratio",t->stroke_ratio);
        cJSON_AddNumberToObject(task,"lift_ratio",t->lift_ratio);
    }
    if(t->wrist_assist && !t->c5){
        cJSON_AddBoolToObject(task,"wrist_assist",true);
        cJSON_AddNumberToObject(task,"wrist_hz",water_wrist_hz_rounded(t->wrist_hz));
        cJSON_AddNumberToObject(task,"wrist_close_pct",t->wrist_close_pct);
        cJSON_AddNumberToObject(task,"wrist_hold_pct",t->wrist_hold_pct);
        cJSON_AddNumberToObject(task,"wrist_amp_pct",t->wrist_amp_pct);
        cJSON_AddBoolToObject(task,"wrist_reverse",t->wrist_reverse);
        if(t->wrist_aggression_set)cJSON_AddNumberToObject(task,"wrist_aggression",t->wrist_aggression);
        if(t->wrist_delay_s)cJSON_AddNumberToObject(task,"wrist_delay_s",t->wrist_delay_s);
        if(t->wrist_variable)cJSON_AddBoolToObject(task,"wrist_variable",true);
    }else if(t->wrist_grasp){
        cJSON_AddBoolToObject(task,"wrist_grasp",true);
        if(t->grasp_lead_cm)cJSON_AddNumberToObject(task,"grasp_lead_cm",t->grasp_lead_cm);
        if(t->grasp_c4)cJSON_AddNumberToObject(task,"grasp_c4_beta_pct",t->grasp_beta_pct);
#define REPORT_CONTACT(k,lo,hi,def) cJSON_AddNumberToObject(task,#k,t->k);
        GRASP_CONTACT_FIELDS(REPORT_CONTACT)
#undef REPORT_CONTACT
        cJSON_AddBoolToObject(task,"wrist_reverse",t->wrist_reverse);
        cJSON_AddNumberToObject(task,"grasp_release_cm",t->grasp_release_cm);
        cJSON_AddNumberToObject(task,"grasp_close_ms",t->grasp_close_ms);
        cJSON_AddNumberToObject(task,"grasp_travel_cm",t->grasp_travel_cm);
        cJSON_AddBoolToObject(task,"grasp_auto_release",t->grasp_auto_release);
    }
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
    uint64_t wait_ms=trial.sequence.placement_ms;
    uint64_t armed_ms=trial.sequence.armed_us/1000;
    uint64_t wait_remaining_ms=trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT && now>armed_ms ?
        (now-armed_ms<wait_ms?wait_ms-(now-armed_ms):0) : 0;
    cJSON *o=cJSON_CreateObject();
    const water_result_t *water=&trial.water;
    bool pilot=water->network && water->session && water->session==s.session_id;
    bool use_c4=water->task.grasp_c4 || water->c4_folded;
    bool use_w480=water->task.c5 && !use_c4;
    const char *network_model=use_c4?WATER_C4_ID:use_w480?WATER_C5_ID:"sq35-nine-v1";
    const char *network_sha=use_c4?C4_SHA:use_w480?C5_SHA:PILOT9_SHA;
    cJSON_AddStringToObject(o,"device_id",id);
    cJSON_AddStringToObject(o,"protocol","dumbo_motion_v1");
    cJSON_AddStringToObject(o,"waveform",pilot?"pilot9-rate-v1":s.config.controller_id==3?"r66_archive_combined_v1":s.config.waveform_id?"asymmetric_triangle_v1":"sine_quadrature_v1");
    cJSON_AddBoolToObject(o,"unified_active",s.active && s.config.stabilize && s.config.controller_id==3);
    cJSON_AddStringToObject(o,"model_reference_id",pilot?network_model:R66_REFERENCE_ID);
    cJSON_AddStringToObject(o,"yaw_model_id",pilot?network_model:UNIFIED_YAW_MODEL_ID);
    cJSON_AddStringToObject(o,"yaw_controller_id",pilot?WATER_CONTROLLER_ID:UNIFIED_YAW_CONTROLLER_ID);
    if(!pilot)cJSON_AddNumberToObject(o,"side_warp_limit",UNIFIED_SIDE_WARP_LIMIT);
    cJSON_AddNumberToObject(o,"filtered_heading_rate_dps",s.unified.filtered_yaw_rate_dps);
    cJSON_AddBoolToObject(o,"yaw_eq_prior_enabled",!pilot && !s.config.unified_yaw_disable_eq);
    cJSON_AddBoolToObject(o,"yaw_dw_prior_enabled",!pilot && !s.config.unified_yaw_disable_dw);
    cJSON_AddBoolToObject(o,"bench_force_frame",s.config.unified_bench_frame);
    cJSON_AddBoolToObject(o,"heading_gate",s.config.unified_heading_gate);
    cJSON_AddNumberToObject(o,"forward_request_n",s.unified.forward_request_n);
    cJSON_AddNumberToObject(o,"forward_fraction",s.unified.forward_fraction);
    const yaw_cycle_t *yc=&s.unified.yaw_cycle;
    cJSON_AddNumberToObject(o,"yaw_response_dps",s.config.unified_yaw_response_dps);
    cJSON_AddNumberToObject(o,"yaw_cycle_state",yc->state);
    cJSON_AddNumberToObject(o,"yaw_target_dps",yc->target_dps);
    cJSON_AddNumberToObject(o,"yaw_cycle_dps",yc->mean_rate_dps);
    cJSON_AddNumberToObject(o,"yaw_bias_dps",yc->bias_dps);
    cJSON_AddNumberToObject(o,"yaw_trim_updates",yc->updates);
    cJSON_AddNumberToObject(o,"yaw_channel_command",yc->command);
    cJSON_AddBoolToObject(o,"yaw_recovery_enabled",s.config.unified_yaw_recovery);
    cJSON_AddNumberToObject(o,"yaw_recovery_state",yc->recovery);
    cJSON_AddBoolToObject(o,"yaw_lost",yc->lost);
    cJSON_AddNumberToObject(o,"yaw_losses",yc->losses);
    cJSON_AddBoolToObject(o,"yaw_capped",yc->capped);
    cJSON_AddNumberToObject(o,"yaw_limit_n",yc->limit_n);
    cJSON_AddBoolToObject(o,"cruise_refine_enabled",s.config.unified_cruise_refine);
    cJSON_AddBoolToObject(o,"cruise_refined",yc->refined);
    cJSON_AddNumberToObject(o,"yaw_weak_cycles",yc->weak_cycles);
    cJSON_AddBoolToObject(o,"yaw_recheck_enabled",s.config.unified_yaw_recheck);
    if(s.config.unified_yaw_recheck && s.active){
        cJSON_AddNumberToObject(o,"yaw_recheck_state",yc->check.state);
        cJSON_AddNumberToObject(o,"yaw_recheck_step",yc->check.step);
        cJSON_AddNumberToObject(o,"yaw_recheck_reason",yc->check.reason);
        cJSON_AddNumberToObject(o,"yaw_recheck_ratio",yc->check.ratio);
        cJSON_AddNumberToObject(o,"yaw_recheck_drive_dps",yc->check.drive);
    }
    cJSON_AddNumberToObject(o,"identification_mode",s.config.unified_identification_mode);
    cJSON_AddStringToObject(o,"yaw_probe_protocol",YAW_PROBE_PROTOCOL);
    cJSON_AddStringToObject(o,"yaw_window_protocol",YAW_WINDOW_PROTOCOL);
    cJSON_AddStringToObject(o,"water_protocol",WATER_PROTOCOL);
    cJSON_AddNumberToObject(o,"water_direct_id",WATER_DIRECT);
    cJSON_AddStringToObject(o,"water_controller",WATER_CONTROLLER_ID);
    if(WATER_C5_SUPPORTED){
        cJSON_AddStringToObject(o,"water_c5",WATER_C5_ID);
        cJSON_AddTrueToObject(o,"water_w480_delay");
        cJSON_AddStringToObject(o,"water_route",WATER_ROUTE_ID);
        cJSON_AddStringToObject(o,"water_c4",WATER_C4_ID);
        cJSON_AddStringToObject(o,"water_c4_sha256",C4_SHA);
        cJSON_AddStringToObject(o,"water_grasp_lift","c4-grasp-v1");
        cJSON_AddStringToObject(o,"water_c5_proof",C5_PROOF);
        cJSON_AddStringToObject(o,"water_c5_sha256",C5_SHA);
    }
    cJSON_AddStringToObject(o,"water_allocator",WATER_COORD_ID);
    cJSON_AddStringToObject(o,"water_maneuver",WATER_MANEUVER_ID);
    cJSON_AddStringToObject(o,"water_fast_stroke",WATER_FAST_ID);
    cJSON_AddStringToObject(o,"water_wrist_assist",WATER_WRIST_ASSIST_ID);
    cJSON_AddStringToObject(o,"water_wrist_aggression",WATER_WRIST_AGGRESSION_ID);
    cJSON_AddStringToObject(o,"water_wrist_delay",WATER_WRIST_DELAY_ID);
    cJSON_AddStringToObject(o,"water_wrist_variable",WATER_WRIST_VARIABLE_ID);
    cJSON_AddStringToObject(o,"water_wrist_grasp",WATER_WRIST_GRASP_ID);
    cJSON_AddTrueToObject(o,"water_grasp_release_on_reach");
    cJSON_AddTrueToObject(o,"water_grasp_lead");
    cJSON_AddNumberToObject(o,"water_task_version",3);
    cJSON_AddStringToObject(o,"water_task_sha256",WATER_TASK_SHA256);
    const water_plan_t *plan=&trial.pending;
    if(plan->plan_id){
        cJSON *v=cJSON_AddObjectToObject(o,"water_plan");
        cJSON_AddNumberToObject(v,"plan_id",plan->plan_id);
        cJSON_AddNumberToObject(v,"id",plan->id);
        cJSON_AddNumberToObject(v,"wrist",plan->wrist);
        cJSON_AddNumberToObject(v,"weight_mn",plan->weight_mn);
        cJSON_AddNumberToObject(v,"w4_extra_um",plan->w4_extra_um);
        cJSON_AddNumberToObject(v,"parameter_revision",plan->revision);
        cJSON_AddNumberToObject(v,"prior_session",plan->session);
        report_task(v,&plan->task);
    }
    cJSON_AddBoolToObject(o,"imu_recording",nav.recording);
    cJSON_AddBoolToObject(o,"external_supply_mode",group.external_supply_mode);
    cJSON_AddBoolToObject(o,"protection_latched",group.protection.latched || single.locked_out);
    cJSON_AddBoolToObject(o,"protection_enabled",group.protection.enabled);
    cJSON_AddTrueToObject(o,"overcurrent_stop_supported");
    cJSON_AddStringToObject(o,"servo_reason",single.reason?single.reason:"idle");
    cJSON_AddStringToObject(o,"water_clearance_sha256",WATER_CLEARANCE_SHA256);
    cJSON_AddNumberToObject(o,"water_max_hz",YAW_K_MAX_HZ);
    cJSON_AddNumberToObject(o,"water_pressure_hz",depth.config.rate_hz);
    cJSON_AddNumberToObject(o,"water_pressure_measured_hz",depth.measured_rate_hz);
    cJSON_AddNumberToObject(o,"water_s2_us",water->task.c5?
        (water->task.wrist_assist && pilot?water->wrist_pwm_us:C5_OPEN_US):lroundf(s.config.center_us[2]+s.config.trim_us[2]));
    cJSON_AddNumberToObject(o,"water_rest_ms",trial.rest_until_ms>now?trial.rest_until_ms-now:0);
    cJSON_AddBoolToObject(o,"water_battery_ready",group.battery_valid && !group.external_supply_mode &&
        !group.protection.latched && !single.locked_out);
    if(water->id){
        bool controlled=water->network;
        cJSON *v=cJSON_AddObjectToObject(o,"water");
        cJSON_AddStringToObject(v,"map",controlled?WATER_CONTROLLER_ID:water->plan_id?WATER_EFFORT_ID:R66_CFD_ID);
        cJSON_AddNumberToObject(v,"id",water->id);
        cJSON_AddNumberToObject(v,"wrist",water->wrist);
        cJSON_AddNumberToObject(v,"pressure_hz",trial.water_pressure_hz);
        if(water->wrist==WATER_OPEN)cJSON_AddNumberToObject(v,"w4_extra_um",water->w4_extra_um);
        cJSON_AddNumberToObject(v,"amplitude_a_deg",water->task.enabled?water->task.a_deg:water_amplitude(water->wrist,water->id));
        cJSON_AddNumberToObject(v,"plan_id",water->plan_id);
        if(water->task.enabled)report_task(v,&water->task);
        if(water->task.route_kind)cJSON_AddNumberToObject(v,"route_step",water->route_step);
        if(water->task.enabled && water_wrist_active(&water->task)){
            const char *phase=water->wrist_phase;
            cJSON_AddStringToObject(v,"wrist_phase",phase && *phase?phase:"ready");
            cJSON_AddNumberToObject(v,"wrist_strokes",water->wrist_strokes);
            if(water->task.wrist_grasp)cJSON_AddBoolToObject(v,"grasp_cue",water->grasp_cue);
            cJSON_AddNumberToObject(v,"wrist_pwm_us",water->wrist_pwm_us);
            cJSON_AddNumberToObject(v,"wrist_trim_mn",water->wrist_trim_mn);
            if(water->task.wrist_variable){
                cJSON_AddNumberToObject(v,"wrist_close_ms",water->wrist_close_ms);
                cJSON_AddNumberToObject(v,"wrist_cycle_ms",water->wrist_cycle_ms);
                cJSON_AddNumberToObject(v,"wrist_stroke_pct",lroundf(10*water->wrist_stroke_pct)/10.0);
            }
        }
        cJSON_AddNumberToObject(v,"amplitude_b_deg",water->task.enabled?water->task.b_deg:40);
        cJSON_AddBoolToObject(v,"prior_only",!controlled && !water->plan_id);
        cJSON_AddNumberToObject(v,"weight_mn",water->weight_mn);
        cJSON_AddNumberToObject(v,"source_session",water->source_session);
        cJSON_AddNumberToObject(v,"anchor_dps",water->anchor);
        cJSON_AddNumberToObject(v,"reference_hz",water->reference_hz);
        cJSON_AddNumberToObject(v,"lag_s",water->lag);
        cJSON_AddNumberToObject(v,"gain_dps",water->gain);
        cJSON_AddNumberToObject(v,"effective_dps",water->effective);
        cJSON_AddNumberToObject(v,"updates",water->updates);
        cJSON_AddNumberToObject(v,"beats",water->beats);
        cJSON_AddNumberToObject(v,"bias_dps",water->bias);
        cJSON_AddNumberToObject(v,"trim_mn",1000*water->trim_n);
        if(controlled){
            cJSON_AddStringToObject(v,"model_provider",WATER_CONTROLLER_ID);
            cJSON_AddStringToObject(v,"model_source",network_model);
            cJSON_AddStringToObject(v,"model_sha256",network_sha);
            if(water->task.grasp_c4 || (water->task.c5 && water->task.wrist_assist))
                cJSON_AddNumberToObject(v,"network_wrist",water->c4_folded?1:0);
            if(pilot && s.unified.allocations){
                pilot9_gait_t g=pilot9_unpack(s.unified.q);
                const float gait[]={g.f,g.a,g.b,g.c,g.d,g.r0,g.rp,g.l0,g.lp};
                floats(v,"pilot9_gait",gait,9);
                if(use_w480 || use_c4){
                    const unified_state_t *u=&s.unified;
                    const float request[]={1000*u->target[4],1000*u->target[2],1000*u->target[3]};
                    const float proxy[]={1000*u->wrench[0],1000*u->wrench[2],1000*u->wrench[5]};
                    /* Fx, Fz in mN; Mz in mN m. Not sensor measurements. */
                    floats(v,"request_fx_fz_mz",request,3);
                    if(!use_c4)floats(v,"proxy_fx_fz_mz",proxy,3);
                    cJSON_AddNumberToObject(v,"control_flags",u->flags);
                }
            }
            cJSON_AddNumberToObject(v,"model_support",water->model_support);
            cJSON_AddNumberToObject(v,"lift_confidence",water->lift_confidence);
            cJSON_AddNumberToObject(v,"yaw_confidence",water->yaw_confidence);
            cJSON_AddNumberToObject(v,"lift_updates",water->lift_updates);
            cJSON_AddNumberToObject(v,"trim_updates",water->trim_updates);
        }
    }
    bool probe=pool_trial_probe(trial.sequence.trial_id);
    if(probe){
        const yaw_probe_result_t *r=&trial.yaw_probe;
        bool current=trial.sequence.state==POOL_TRIAL_COMPLETE && !s.active && !group.enabled &&
            !single.enabled && !single.locked_out && (r->state==YP_ESTIMATE || r->state==YP_STABLE) &&
            r->session && r->session==s.session_id && r->stop_revision &&
            r->stop_revision==s.parameter_revision && now>=r->stopped_ms && now-r->stopped_ms<=300000;
        cJSON *p=cJSON_AddObjectToObject(o,"yaw_probe");
        cJSON_AddStringToObject(p,"axis",r->axis==YAW_AXIS_K?"K":r->axis==U_EQ?"EQ":r->axis==U_DW?"DW":"");
        cJSON_AddBoolToObject(p,"lock_ready",current && water->id==WATER_PAIR && water_pair_ready(r));
        cJSON_AddBoolToObject(p,"current",current);
        cJSON_AddNumberToObject(p,"cycles",yaw_probe_length(r));
        cJSON_AddNumberToObject(p,"mean_hz",r->mean_hz);
        cJSON_AddNumberToObject(p,"peak_tilt_deg",r->peak_tilt);
        cJSON_AddNumberToObject(p,"peak_pitch_deg",r->peak_pitch);
        cJSON_AddNumberToObject(p,"peak_depth_m",r->peak_depth);
        cJSON_AddNumberToObject(p,"peak_speed_mps",r->peak_speed);
        cJSON_AddNumberToObject(p,"baseline_dps",r->baseline_dps);
        cJSON_AddNumberToObject(p,"baseline_mask",r->baseline_mask);
        cJSON_AddNumberToObject(p,"previous_hz",r->previous_hz);
        cJSON_AddNumberToObject(p,"prediction_rms",r->prediction_rms);
        cJSON_AddBoolToObject(p,"reverse",yaw_probe_reverse(r));
        cJSON_AddNumberToObject(p,"state",r->state);
        cJSON_AddNumberToObject(p,"step",r->step);
        cJSON_AddNumberToObject(p,"reason",r->reason);
        cJSON_AddNumberToObject(p,"session",r->session);
        cJSON_AddNumberToObject(p,"revision",r->revision);
        cJSON_AddNumberToObject(p,"stop_revision",r->stop_revision);
        cJSON_AddNumberToObject(p,"rest_ms",r->stopped_ms && now<r->stopped_ms+10000?r->stopped_ms+10000-now:0);
        cJSON_AddNumberToObject(p,"previous_session",r->previous_session);
        cJSON_AddNumberToObject(p,"previous_response_dps",r->previous_response);
        cJSON_AddNumberToObject(p,"response_dps",r->response);
        cJSON_AddNumberToObject(p,"paired_response_dps",current?r->paired_response:0);
        cJSON_AddNumberToObject(p,"bias_dps",r->bias);
        cJSON_AddNumberToObject(p,"lag_s",r->lag);
        cJSON_AddNumberToObject(p,"train_rms",r->train_rms);
        cJSON_AddNumberToObject(p,"test_rms",r->test_rms);
        cJSON_AddNumberToObject(p,"min_hz",r->min_hz);
        cJSON_AddNumberToObject(p,"max_hz",r->max_hz);
    }
    cJSON_AddBoolToObject(o,"identification_gait_shape_locked",s.config.unified_identification_mode!=U_IDENTIFICATION_OFF &&
        !(probe && trial.yaw_probe.session==s.session_id && s.active));
    cJSON_AddBoolToObject(o,"yaw_feedback_enabled",s.active && s.config.stabilize &&
        (!water->id || (water_heading(water->id) && water->effective>0) || trial.sequence.state!=POOL_TRIAL_RUNNING) &&
        s.imu_valid && s.heading_valid && s.config.unified_identification_mode==U_IDENTIFICATION_OFF);
    cJSON_AddStringToObject(o,"identification_feedback_axes",
        s.config.unified_identification_mode==U_IDENTIFICATION_DEPTH?"world_up_force_via_frequency":
        s.config.unified_identification_mode==U_IDENTIFICATION_FIXED?"none":"disabled");
    if(!pilot){
        float side_warp[2]={s.unified.q[U_W]+s.unified.q[U_DW],s.unified.q[U_W]-s.unified.q[U_DW]};
        floats(o,"side_warp",side_warp,2);
        cJSON_AddNumberToObject(o,"yaw_roll_bias_limit_deg",UNIFIED_YAW_ROLL_LIMIT_DEG);
    }
    cJSON_AddBoolToObject(o,"yaw_moment_measured",false);
    cJSON_AddStringToObject(o,"model_reference_sha256",pilot?network_sha:R66_REFERENCE_SHA256);
    bool c5=pilot && water->task.c5;
    cJSON_AddStringToObject(o,"geometry_inventory_sha256",c5?C5_GEOMETRY_SHA256:R66_GEOMETRY_SHA256);
    cJSON_AddStringToObject(o,"motion_source_sha256",c5?C5_MOTION_SHA256:R66_MOTION_SHA256);
    if(c5){
        cJSON_AddStringToObject(o,"kinematic_reference_id",C5_REFERENCE_ID);
        cJSON_AddStringToObject(o,"kinematic_reference_sha256",C5_REFERENCE_SHA256);
    }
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
    cJSON_AddStringToObject(o,"control_priority",pilot?"joint_fx_fz_mz":s.config.unified_identification_mode?"gait_identification":"depth_yaw_forward_soft_attitude");
    cJSON_AddStringToObject(o,"attitude_mode",pilot?"heading_observation":s.config.unified_identification_mode?"disabled_for_identification":"soft_damping");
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
    cJSON_AddNumberToObject(o,"pool_trial_forward_model_sign",
        pool_trial_forward_model_force(1,s.config.unified_bench_frame));
    cJSON_AddNumberToObject(o,"pool_trial_center_remaining_ms",
        trial.sequence.state==POOL_TRIAL_CENTERING && group.deadline_ms>now?group.deadline_ms-now:0);
    cJSON_AddStringToObject(o,"pool_trial_stage",trial_stages[trial.sequence.stage<=POOL_TRIAL_STAGE_FINISHED?trial.sequence.stage:POOL_TRIAL_STAGE_NONE]);
    cJSON_AddNumberToObject(o,"pool_trial_id",water->id?water->id:trial.sequence.trial_id);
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
