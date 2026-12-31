#include "servo_test.h"
#include "movement_log.h"
#include "task_storage.h"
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
/* Nine full-config starts audit 9 * (79 parameters + command + state
 * transitions + session metadata). Keep the first release through export. */
#define EVENT_CAP 1024u
typedef struct {
    uint64_t seq,ms;
    uint64_t imu_sensor_time_us;
    uint32_t imu_sample,imu_saturation_events,imu_timing_errors,imu_invalid_frames;
    float raw_accel[3],accel[3],sensor_q[4],gravity,temperature;
    bool imu_calibrated,imu_intrinsics_active;
    uint32_t session,revision;
    float rpy[3],rate[3],accel_world[3],correction[3],current[5],voltage,phase,frequency;
    float depth_m,depth_target_m,depth_error_m,depth_rate_mps,depth_correction_us;
    float depth_raw_m,depth_sample_age_ms,raw_rate[3],imu_age_ms,imu_dt_us;
    float roll_stop_deg,roll_arm_speed_mps,ramp,target_yaw_deg,yaw_error_deg;
    float filtered_yaw_rate_dps,yaw_feedback;
    float forward_request_n,forward_fraction;
    float yaw_response_dps,yaw_bias_dps,yaw_cycle_dps,yaw_target_dps,yaw_channel_command;
    uint32_t yaw_trim_updates;
    uint8_t yaw_cycle_state;
    bool yaw_autotrim;
    uint8_t yaw_recovery_state,yaw_weak_cycles;
    uint32_t yaw_losses;
    float yaw_limit_n;
    bool yaw_recovery_enabled,yaw_lost,yaw_capped,cruise_refine_enabled,cruise_refined;
    bool yaw_recheck_enabled;
    uint8_t yaw_recheck_state,yaw_recheck_step,yaw_recheck_reason;
    uint8_t probe_state,probe_step;
    uint8_t water_id,water_updates,water_wrist;
    float water_anchor,water_gain;
    float yaw_recheck_ratio,yaw_recheck_drive_dps;
    float gait[UQ_COUNT],target[5],predicted[6],residual[5],estimate[5],estimate_stddev[5],trim[2];
    float integral_force,yaw_integral,reference_rate,reference_accel;
    uint32_t allocation_flags,depth_rejections,control_ticks,missed_deadlines;
    uint8_t controller_id,estimator_flags,identification_mode;
    bool bench_force_frame,heading_gate,disable_eq,disable_dw;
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
    /* DelayUntil owns the 50 Hz cadence. Do not drop an entire sample when
     * the previous wake was a millisecond late; reject catch-up bursts. */
    return motion_active && (!last_sample_ms || (now>=last_sample_ms && now-last_sample_ms>=SAMPLE_PERIOD_MS-2));
}
/* DML1 keeps the old world-vector slots as null. The station rotates the
 * calibrated sensor vector using the quaternion from the same snapshot. */
static void log_acceleration(log_sample_t *row,const navigation_snapshot_t *nav,bool fresh)
{
    row->imu_sample=fresh?nav->samples:0;
    row->imu_sensor_time_us=fresh?nav->sensor_time_us:0;
    row->imu_saturation_events=nav->saturation_events;
    row->imu_timing_errors=nav->timing_errors;
    row->imu_invalid_frames=nav->invalid_frames;
    row->imu_calibrated=fresh && nav->calibrated && !nav->calibrating && !nav->accel_calibrating;
    row->imu_intrinsics_active=fresh && nav->intrinsics_active;
    row->temperature=fresh?nav->temperature_c:NAN;
    row->gravity=row->imu_calibrated?(float)nav->gravity_mps2:NAN;
    for(unsigned i=0;i<4;i++)row->sensor_q[i]=fresh?(float)nav->attitude_quaternion[i]:NAN;
    for(unsigned i=0;i<3;i++){
        row->raw_accel[i]=fresh?(float)nav->raw_accel_mps2[i]:NAN;
        row->accel[i]=fresh?(float)nav->accel_mps2[i]:NAN;
        row->accel_world[i]=NAN;
    }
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
    /* The sole logger owns these snapshots; leave stack space for formatting. */
    static TASK_BUFFER motion_snapshot_t m;
    servo_group_snapshot_t g;servo_test_snapshot_t servo;
    static TASK_BUFFER navigation_snapshot_t nav;
    power_snapshot_t power;
    uint64_t last_sample_ms=0;
    bool was_enabled=false,was_motion=false;uint32_t revision=0;const char *reason=NULL;
    uint64_t last_power_fault=0;
    uint32_t grasp_session=0;
    const char *grasp_phase=NULL;
    bool grasp_cue=false;
    bool low_battery=false;
    pool_trial_state_t last_trial_state=POOL_TRIAL_IDLE;pool_trial_stage_t last_trial_stage=POOL_TRIAL_STAGE_NONE;
    while(true) {
        servo_motion_get(&m);servo_group_get(&g);servo_test_get(&servo);
        servo_pool_trial_snapshot_t trial;servo_pool_trial_get(&trial);
        uint64_t now=millis();
        bool motion_active=servo.enabled&&m.active;
        bool logging=water_log_samples(&trial.water.task,trial.water.session,m.session_id);
        if(sample_due(motion_active && logging,now,last_sample_ms)) {
            navigation_get(&nav);power_monitor_get(&power);
            now=millis();
            last_sample_ms=now;
            log_sample_t row={.ms=now,.session=m.session_id,.revision=m.parameter_revision,
                .voltage=NAN,.phase=m.phase_rad,.frequency=m.current_frequency_hz,
                .depth_m=NAN,.depth_target_m=NAN,.depth_error_m=NAN,.depth_rate_mps=NAN,
                .depth_correction_us=NAN,.depth_raw_m=NAN,.depth_sample_age_ms=NAN,
                .imu_age_ms=NAN,.imu_dt_us=NAN,.roll_stop_deg=NAN,
                .roll_arm_speed_mps=NAN,.ramp=NAN};
            bool fresh=nav.sensor_ready&&nav.samples&&nav.driver_error==ESP_OK&&
                       now>=nav.updated_ms&&now-nav.updated_ms<=MOTION_IMU_MAX_MS;
            memcpy(row.gait,m.unified.q,sizeof row.gait);memcpy(row.target,m.unified.target,sizeof row.target);
            memcpy(row.predicted,m.unified.wrench,sizeof row.predicted);memcpy(row.residual,m.unified.residual,sizeof row.residual);
            memcpy(row.estimate,m.unified.estimator.theta,sizeof row.estimate);memcpy(row.estimate_stddev,m.unified.estimator.sigma,sizeof row.estimate_stddev);
            memcpy(row.trim,m.unified.trim_deg,sizeof row.trim);row.integral_force=m.unified.depth_integral_force;
            row.yaw_integral=m.unified.yaw_integral_moment;row.allocation_flags=m.unified.flags;
            row.filtered_yaw_rate_dps=m.unified.filtered_yaw_rate_dps;
            row.yaw_feedback=m.unified.yaw_feedback;
            row.controller_id=m.config.controller_id;row.estimator_flags=m.unified.estimator.vertical_identifiable?1:0;
            row.identification_mode=m.config.unified_identification_mode;
            row.bench_force_frame=m.config.unified_bench_frame;
            row.heading_gate=m.config.unified_heading_gate;
            row.disable_eq=m.config.unified_yaw_disable_eq;
            row.disable_dw=m.config.unified_yaw_disable_dw;
            row.forward_request_n=m.unified.forward_request_n;
            row.forward_fraction=m.unified.forward_fraction;
            row.yaw_response_dps=m.config.unified_yaw_response_dps;
            row.yaw_autotrim=m.config.unified_yaw_autotrim;
            row.yaw_bias_dps=m.unified.yaw_cycle.bias_dps;
            row.yaw_cycle_dps=m.unified.yaw_cycle.mean_rate_dps;
            row.yaw_target_dps=m.unified.yaw_cycle.target_dps;
            row.yaw_channel_command=m.unified.yaw_cycle.command;
            row.yaw_trim_updates=m.unified.yaw_cycle.updates;
            row.yaw_cycle_state=m.unified.yaw_cycle.state;
            row.yaw_recovery_enabled=m.config.unified_yaw_recovery;
            row.yaw_recovery_state=m.unified.yaw_cycle.recovery;
            row.yaw_lost=m.unified.yaw_cycle.lost;
            row.yaw_losses=m.unified.yaw_cycle.losses;
            row.yaw_capped=m.unified.yaw_cycle.capped;
            row.yaw_limit_n=m.unified.yaw_cycle.limit_n;
            row.cruise_refine_enabled=m.config.unified_cruise_refine;
            row.cruise_refined=m.unified.yaw_cycle.refined;
            row.yaw_weak_cycles=m.unified.yaw_cycle.weak_cycles;
            row.yaw_recheck_enabled=m.config.unified_yaw_recheck;
            row.yaw_recheck_state=m.unified.yaw_cycle.check.state;
            row.yaw_recheck_step=m.unified.yaw_cycle.check.step;
            row.yaw_recheck_reason=m.unified.yaw_cycle.check.reason;
            row.yaw_recheck_ratio=m.unified.yaw_cycle.check.ratio;
            row.yaw_recheck_drive_dps=m.unified.yaw_cycle.check.drive;
            if(pool_trial_probe(trial.sequence.trial_id) && trial.yaw_probe.session==m.session_id){
                row.probe_state=trial.yaw_probe.state;row.probe_step=trial.yaw_probe.step;
            }
            if(trial.water.id && trial.water.session && trial.water.session==m.session_id){
                row.water_id=trial.water.id;row.water_updates=trial.water.updates;
                row.water_wrist=trial.water.wrist;
                row.water_anchor=trial.water.anchor;row.water_gain=trial.water.gain;
                row.yaw_response_dps=trial.water.effective;
                row.yaw_autotrim=trial.water.id==WATER_LOCK || (water_heading(trial.water.id) && trial.water.plan_id);
                row.yaw_recovery_enabled=trial.water.id==WATER_LOCK;
            }
            row.reference_rate=m.depth_target_rate_mps;row.reference_accel=m.depth_target_accel_mps2;
            row.roll_stop_deg=m.unified.roll_stop_deg;row.roll_arm_speed_mps=m.unified.roll_arm_speed_mps;
            row.ramp=m.ramp;row.depth_rejections=m.depth_rejections;
            row.control_ticks=m.ticks;row.missed_deadlines=m.missed_deadlines;
            row.allocation_evaluations=m.unified.allocation_evaluations>UINT16_MAX?UINT16_MAX:
                (uint16_t)m.unified.allocation_evaluations;
            float rpy[3],rate[3];
            if(row.water_id){
                memcpy(rpy,m.body_rpy_deg,sizeof rpy);
                memcpy(rate,m.body_rate_dps,sizeof rate);
            }else fresh=fresh&&motion_body(&m.config,nav.attitude_quaternion,nav.gyro_rps,rpy,rate);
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
            log_acceleration(&row,&nav,fresh);
            for(unsigned i=0;i<3;i++){
                row.rpy[i]=fresh?rpy[i]:NAN;row.rate[i]=fresh?rate[i]:NAN;
                row.raw_rate[i]=fresh?(float)(nav.raw_gyro_rps[i]*57.29577951308232):NAN;
                row.correction[i]=m.active?m.correction_us[i]:0;
            }
            if(power.samples&&power.adc_valid[0]&&now>=power.updated_ms&&now-power.updated_ms<=500)row.voltage=power.pack_v;
            for(unsigned i=0;i<5;i++) {
                row.pwm[i]=servo.enabled&&(g.group_active||servo.servo==i)?g.pulse_us[i]:0;
                power_channel_t *c=&power.channels[i];row.current[i]=c->error==ESP_OK&&c->updated_ms&&now>=c->updated_ms&&now-c->updated_ms<=power_monitor_current_max_age_ms(&power)?c->current_a:NAN;
            }
            xSemaphoreTake(s_lock,portMAX_DELAY);row.seq=++s_sample_seq;s_samples[(row.seq-1)%SAMPLE_CAP]=row;xSemaphoreGive(s_lock);
        }
        if(g.low_battery && !low_battery){
            char detail[96];
            snprintf(detail,sizeof detail,"guard=%d ext=%d pack=%.4g cells=%.4g/%.4g",
                g.protection.enabled,g.external_supply_mode,g.pack_v,g.cell_v[0],g.cell_v[1]);
            movement_log_event("low_battery",detail,-1);
        }
        low_battery=g.low_battery;
        if(m.active && trial.water.task.wrist_grasp && trial.water.session==m.session_id &&
           trial.water.wrist_phase && (grasp_session!=m.session_id || grasp_phase!=trial.water.wrist_phase ||
                                      grasp_cue!=trial.water.grasp_cue)){
            /* Phase names point to static strings. This records control intent, not optical feedback. */
            grasp_session=m.session_id;
            grasp_phase=trial.water.wrist_phase;
            grasp_cue=trial.water.grasp_cue;
            char detail[144];
            snprintf(detail,sizeof detail,"session=%lu phase=%s cue=%u folded=%u s2_us=%u",
                (unsigned long)grasp_session,grasp_phase,grasp_cue?1u:0u,
                trial.water.c4_folded?1u:0u,trial.water.wrist_pwm_us);
            movement_log_event("grasp_phase",detail,0);
        }
        const servo_water_power_fault_t *fault=&trial.power_fault;
        if(fault->ms && fault->ms!=last_power_fault){
            char detail[192];
            snprintf(detail,sizeof detail,"session=%lu at=%llu sample=%llu n=%lu ext=%d guard=%d valid=%d%d input=%d mid=%d raw=%d/%d cells=%.4g/%.4g",
                (unsigned long)fault->session,(unsigned long long)fault->ms,(unsigned long long)fault->sample_ms,
                (unsigned long)fault->samples,fault->external,fault->guard,fault->valid[0],fault->valid[1],
                fault->input,fault->midpoint,fault->raw[0],fault->raw[1],fault->cell_v[0],fault->cell_v[1]);
            movement_log_event(fault->warning_only?"water_power_warn":"water_power_fault",detail,
                               fault->warning_only?0:-1);
            last_power_fault=fault->ms;
        }
        if(servo.enabled!=was_enabled||m.active!=was_motion||reason!=servo.reason) {
            char detail[160];snprintf(detail,sizeof(detail),"pwm=%u motion=%u session=%lu reason=%s",servo.enabled,m.active,(unsigned long)m.session_id,servo.reason?servo.reason:"");
            movement_log_event("state",detail,servo.last_error);was_enabled=servo.enabled;was_motion=m.active;reason=servo.reason;
        }
        if(motion_active) {
            static uint32_t described_session;
            if(described_session!=m.session_id) {
                char detail[192],mapping[192],envelope[192],load[96];
                snprintf(detail,sizeof detail,"session=%lu rev=%lu fmax=%.3g depth=%.3g/%.3g/%.3g att=%.3g/%.3g/%.3g yaw=%.3g/%.3g/%.3g",
                    (unsigned long)m.session_id,(unsigned long)m.parameter_revision,m.config.unified_frequency_max_hz,
                    m.config.unified_depth_kp,m.config.unified_depth_ki,m.config.unified_depth_kd,
                    m.config.unified_attitude_kp,m.config.unified_attitude_ki,m.config.unified_attitude_kd,
                    m.config.unified_yaw_kp,m.config.unified_yaw_ki,m.config.unified_yaw_kd);
                bool online=trial.water.session==m.session_id && trial.water.plan_id && trial.water.task.enabled;
                snprintf(load,sizeof load,"session=%lu adapt=%u net=%.5g mass=%.5g",
                    (unsigned long)m.session_id,(online || m.config.unified_adaptation)?1u:0u,
                    m.config.unified_net_weight_n,m.config.unified_mass_kg);
                snprintf(mapping,sizeof mapping,"session=%lu ch=%u/%u/%u/%u dir=%d/%d/%d/%d center=%u/%u/%u/%u/%u flap=%.1f span=%u/%u/%u/%u",
                    (unsigned long)m.session_id,m.config.channel[0],m.config.channel[1],m.config.channel[2],m.config.channel[3],
                    m.config.direction[0],m.config.direction[1],m.config.direction[2],m.config.direction[3],
                    m.config.center_us[0],m.config.center_us[1],m.config.center_us[2],m.config.center_us[3],m.config.center_us[4],
                    m.config.flap_total_deg,m.config.pwm_half_span_us[0],m.config.pwm_half_span_us[1],m.config.pwm_half_span_us[2],m.config.pwm_half_span_us[3]);
                if(trial.water.id && trial.water.session==m.session_id)
                    snprintf(envelope,sizeof envelope,"session=%lu water=%u wrist=%u w4_extra_um=%u map=%s prior_mN=%u pressure_hz=%u source=%u ref_hz=%.4g lag=%.4g anchor=%.4g task=%u",
                        (unsigned long)m.session_id,trial.water.id,trial.water.wrist,trial.water.w4_extra_um,
                        trial.water.network?WATER_CONTROLLER_ID:
                        trial.water.task.fast_stroke?WATER_FAST_ID:trial.water.task.maneuver?WATER_MANEUVER_ID:
                        trial.water.id==WATER_COORD?WATER_COORD_ID:online?WATER_EFFORT_ID:R66_CFD_ID,trial.water.weight_mn,
                        trial.water_pressure_hz,trial.water.source_session,trial.water.reference_hz,trial.water.lag,trial.water.anchor,
                        trial.water.task.enabled?1u:0u);
                else if(m.config.unified_identification_mode)
                    snprintf(envelope,sizeof envelope,"session=%lu identification=%u feedback=%s shape=%s yaw=off attitude=off ramp_s=0.75 allocate_s=0.10",
                        (unsigned long)m.session_id,m.config.unified_identification_mode,
                        m.config.unified_identification_mode==U_IDENTIFICATION_DEPTH?"depth_frequency":"none",
                        pool_trial_probe(trial.sequence.trial_id) && trial.yaw_probe.session==m.session_id?"probe":"locked");
                else {
                    unified_allocation_problem_t bounds;unified_problem(&bounds,&m.config);
                    snprintf(envelope,sizeof envelope,"session=%lu identification=0 priority=z/yaw/fwd/att_soft band=%.3g ramp_s=0.75 allocate_s=0.10 B=%.3g..%.3g A=30..60 DA=0",
                        (unsigned long)m.session_id,m.config.unified_attitude_band_deg,
                        bounds.low[U_B],bounds.high[U_B]);
                }
                movement_log_event("motion_config",detail,0);movement_log_event("motion_mapping",mapping,0);
                movement_log_event("motion_load",load,0);
                if(trial.water.network && trial.water.session==m.session_id){
                    if(trial.water.task.grasp_c4)
                        snprintf(detail,sizeof detail,"session=%lu model=" WATER_C4_ID " sha=%s beta=%u",
                            (unsigned long)m.session_id,C4_SHA,(unsigned)trial.water.task.grasp_beta_pct);
                    else if(trial.water.task.c5)
                        snprintf(detail,sizeof detail,"session=%lu model=" WATER_C5_ID " sha=%s beta=%u",
                            (unsigned long)m.session_id,C5_SHA,(unsigned)trial.water.task.c5_beta_pct);
                    else snprintf(detail,sizeof detail,"session=%lu model=sq35-nine-v1 sha=%s",
                            (unsigned long)m.session_id,PILOT9_SHA);
                    movement_log_event("water_network",detail,0);
                    if(trial.water.task.c5 && trial.water.task.wrist_assist){
                        snprintf(detail,sizeof detail,"session=%lu model=" WATER_C4_ID " sha=%s",
                            (unsigned long)m.session_id,C4_SHA);
                        movement_log_event("water_folded",detail,0);
                    }
                }else if(online && (trial.water.id==WATER_COORD || trial.water.task.maneuver)){
                    bool maneuver=trial.water.task.maneuver;
                    snprintf(detail,sizeof detail,"session=%lu provider=%s source=%s sz=%.8g ref=%s",
                        (unsigned long)m.session_id,maneuver?R66_MNV_PROVIDER:R66_GAIT_PROVIDER,
                        maneuver?R66_MNV_SOURCE:r66_gait_source(trial.water.wrist),
                        water_coord_scale(r66_plant(trial.water.wrist)),R66_REFERENCE_SHA256);
                    movement_log_event("coord_model",detail,0);
                    snprintf(detail,sizeof detail,"session=%lu data=%s data_sha=%s",
                        (unsigned long)m.session_id,R66_CFD_DATA_ID,R66_CFD_DATA_SHA256);
                    movement_log_event("coord_data",detail,0);
                    snprintf(detail,sizeof detail,"session=%lu cfd_ref=%s cfd_ref_sha=%s",
                        (unsigned long)m.session_id,R66_CFD_REFERENCE_ID,R66_CFD_REFERENCE_SHA256);
                    movement_log_event("coord_reference",detail,0);
                    snprintf(detail,sizeof detail,"session=%lu geometry=%s motion=%s",
                        (unsigned long)m.session_id,R66_CFD_GEOMETRY_SHA256,R66_CFD_MOTION_SHA256);
                    movement_log_event("coord_assets",detail,0);
                    if(maneuver){
                        snprintf(detail,sizeof detail,"session=%lu paired_sha=%s",
                            (unsigned long)m.session_id,R66_MNV_CFD_SHA);
                        movement_log_event("maneuver_cfd",detail,0);
                    }
                }
                if(trial.water.session==m.session_id && trial.water.task.enabled){
                    const water_task_t *t=&trial.water.task;
                    snprintf(detail,sizeof detail,"session=%lu wait=%u run=%.0f hz=%.2f/%.2f/%.2f ab=%.2f/%.2f z=%.3f/%.3f/%.3f yaw=%.4f/%.4f/%.1f fwd=%.1f",
                        (unsigned long)m.session_id,(unsigned)trial.sequence.placement_ms,t->run_s,
                        t->min_hz,t->start_hz,t->max_hz,t->a_deg,t->b_deg,t->depth_kp,t->depth_ki,
                        t->depth_kd,t->yaw_kp,t->yaw_kd,t->yaw_pct,t->forward_pct);
                    movement_log_event("water_task",detail,0);
                    snprintf(detail,sizeof detail,"session=%lu plan=%u log=%u ballast_g=%d prior_mN=%u%s%s maneuver=%u%s",
                        (unsigned long)m.session_id,trial.water.plan_id,t->log_enabled?1u:0u,
                        t->ballast_g,trial.water.weight_mn,t->c5?" proof=" C5_PROOF:online?" proof=" WATER_TASK_SHA256:"",
                        trial.sequence.manual_stop_only?" end=manual":"",t->maneuver?1u:0u,
                        t->fast_stroke?" strategy=" WATER_FAST_ID:t->maneuver?" strategy=" WATER_MANEUVER_ID:"");
                    movement_log_event("water_setup",detail,0);
                    if(t->route_kind){
                        snprintf(detail,sizeof detail,"session=%lu kind=%u cm=%.0f/%.0f/%.0f/%.0f yaw=%.0f/%.0f/%.0f/%.0f",
                            (unsigned long)m.session_id,(unsigned)t->route_kind,
                            t->route_cm[0],t->route_cm[1],t->route_cm[2],t->route_cm[3],
                            t->route_yaw[0],t->route_yaw[1],t->route_yaw[2],t->route_yaw[3]);
                        movement_log_event("water_route",detail,0);
                    }
                    if(t->wrist_assist){
                        snprintf(detail,sizeof detail,"session=%lu target_m=%.2f hz=%.2f close=%.0f hold=%.0f amp=%.0f reverse=%u aggression=%u%s delay_s=%u",
                            (unsigned long)m.session_id,trial.sequence.surface_target_m,t->wrist_hz,
                            t->wrist_close_pct,t->wrist_hold_pct,t->wrist_amp_pct,t->wrist_reverse?1u:0u,
                            water_wrist_aggression(t),t->wrist_variable?" variable=1":"",(unsigned)t->wrist_delay_s);
                        movement_log_event("water_wrist",detail,0);
                    }else if(t->wrist_grasp){
                        snprintf(detail,sizeof detail,"session=%lu release_cm=%u close_ms=%u travel_cm=%u auto=%u reverse=%u",
                            (unsigned long)m.session_id,t->grasp_release_cm,t->grasp_close_ms,t->grasp_travel_cm,
                            t->grasp_auto_release?1u:0u,t->wrist_reverse?1u:0u);
                        movement_log_event("water_grasp",detail,0);
                        if(t->grasp_lead_cm){
                            snprintf(detail,sizeof detail,"session=%lu lead_cm=%u",
                                (unsigned long)m.session_id,(unsigned)t->grasp_lead_cm);
                            movement_log_event("water_grasp_lead",detail,0);
                        }
                        snprintf(detail,sizeof detail,"session=%lu min_cm=%u recent_ms=%u down_mm_s=%u stop_mm_s=%u dwell_ms=%u band_mm=%u drift_mm=%u break_mm_s=%u margin_cm=%u",
                            (unsigned long)m.session_id,t->grasp_min_cm,t->grasp_recent_ms,t->grasp_down_mm_s,
                            t->grasp_stop_mm_s,t->grasp_dwell_ms,t->grasp_band_mm,t->grasp_drift_mm,
                            t->grasp_break_mm_s,t->grasp_margin_cm);
                        movement_log_event("water_contact",detail,0);
                    }
                    if(t->fast_stroke && trial.water.network){
                        snprintf(detail,sizeof detail,"session=%lu stroke_ratio=%.8g lift_ratio=%.8g timing=pilot9-rate-v1",
                            (unsigned long)m.session_id,t->stroke_ratio,t->lift_ratio);
                        movement_log_event("water_timing",detail,0);
                    }else if(t->fast_stroke){
                        snprintf(detail,sizeof detail,"session=%lu stroke_ratio=%.8g lift_ratio=%.8g us_per_60=66000 timing=phase-v1",
                            (unsigned long)m.session_id,t->stroke_ratio,t->lift_ratio);
                        movement_log_event("water_timing",detail,0);
                        snprintf(detail,sizeof detail,"session=%lu delta_sha=%s",
                            (unsigned long)m.session_id,R66_TIMING_SHA);
                        movement_log_event("timing_cfd",detail,0);
                    }
                }
                movement_log_event("motion_envelope",envelope,0);
                described_session=m.session_id;
            }
        }
        if(revision!=m.parameter_revision){char detail[80];snprintf(detail,sizeof(detail),"revision=%lu controller=%u waveform=%u",(unsigned long)m.parameter_revision,m.config.controller_id,m.config.waveform_id);movement_log_event("parameter_revision",detail,0);revision=m.parameter_revision;}
        if(trial.sequence.state!=last_trial_state || trial.sequence.stage!=last_trial_stage) {
            char detail[192];snprintf(detail,sizeof(detail),"trial=%u state=%u stage=%u reason=%s reference_m=%.3f target_m=%.3f depth_control=%u",
                trial.water.id?trial.water.id:trial.sequence.trial_id,(unsigned)trial.sequence.state,(unsigned)trial.sequence.stage,
                trial.sequence.reason?trial.sequence.reason:"",trial.sequence.reference_m,trial.sequence.target_m,
                trial.depth_control_enabled);
            movement_log_event("pool_trial",detail,trial.sequence.state==POOL_TRIAL_FAILED?-1:0);
            if(pool_trial_probe(trial.sequence.trial_id) &&
               (trial.sequence.state==POOL_TRIAL_COMPLETE || trial.sequence.state==POOL_TRIAL_FAILED ||
                trial.sequence.state==POOL_TRIAL_CANCELLED)){
                const yaw_probe_result_t *r=&trial.yaw_probe;
                snprintf(detail,sizeof detail,"session=%lu axis=%s state=%u reason=%u step=%u rev=%lu stop=%lu dps=%.5g prev=%lu/%.5g pair=%.5g",
                    (unsigned long)r->session,r->axis==YAW_AXIS_K?"K":r->axis==U_EQ?"EQ":"DW",r->state,r->reason,r->step,
                    (unsigned long)r->revision,(unsigned long)r->stop_revision,r->response,
                    (unsigned long)r->previous_session,r->previous_response,r->paired_response);
                movement_log_event("yaw_probe",detail,r->state==YP_ESTIMATE || r->state==YP_STABLE?0:-1);
                snprintf(detail,sizeof detail,"session=%lu reverse=%u bias=%.5g lag=%.3g train=%.5g test=%.5g hz=%.4g..%.4g",
                    (unsigned long)r->session,(unsigned)yaw_probe_reverse(r),r->bias,r->lag,
                    r->train_rms,r->test_rms,r->min_hz,r->max_hz);
                movement_log_event("yaw_probe_fit",detail,0);
                snprintf(detail,sizeof detail,"session=%lu trial=%u mean_hz=%.4g tilt=%.4g depth=%.4g speed=%.4g zero=%.4g prediction=%.4g baseline_mask=%u pitch=%.4g",
                    (unsigned long)r->session,trial.water.id?trial.water.id:(unsigned)trial.sequence.trial_id,r->mean_hz,r->peak_tilt,
                    r->peak_depth,r->peak_speed,r->baseline_dps,r->prediction_rms,r->baseline_mask,r->peak_pitch);
                movement_log_event("probe_window",detail,0);
            }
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
/* DML1: explicitly ordered little-endian fields, never send struct padding.
 * Keep in sync with movement_logs.py. Each request yields the board link
 * between pages; only the copy of one ring slot is under the writer lock. */
#define MOTION_PAGE 100u
#define MOTION_FIELDS(X) \
    X(seq) X(ms) X(imu_sensor_time_us) \
    X(session) X(revision) X(imu_sample) X(imu_saturation_events) X(imu_timing_errors) X(imu_invalid_frames) \
    X(yaw_trim_updates) X(yaw_losses) X(allocation_flags) X(depth_rejections) X(control_ticks) X(missed_deadlines) \
    X(flags) X(allocation_evaluations) X(pwm) \
    X(controller_id) X(identification_mode) X(yaw_cycle_state) X(yaw_recovery_state) X(yaw_weak_cycles) \
    X(yaw_recheck_state) X(yaw_recheck_step) X(yaw_recheck_reason) X(probe_state) X(probe_step) \
    X(water_id) X(water_updates) X(water_wrist) X(estimator_flags) \
    X(imu_calibrated) X(imu_intrinsics_active) X(bench_force_frame) X(heading_gate) X(disable_eq) X(disable_dw) \
    X(yaw_autotrim) X(yaw_recovery_enabled) X(yaw_lost) X(yaw_capped) X(cruise_refine_enabled) X(cruise_refined) X(yaw_recheck_enabled) \
    X(phase) X(frequency) X(forward_request_n) X(forward_fraction) \
    X(yaw_response_dps) X(yaw_bias_dps) X(yaw_cycle_dps) X(yaw_target_dps) X(yaw_channel_command) X(yaw_limit_n) \
    X(yaw_recheck_ratio) X(yaw_recheck_drive_dps) X(water_anchor) X(water_gain) \
    X(rpy) X(rate) X(raw_rate) X(correction) X(current) \
    X(raw_accel) X(accel) X(sensor_q) X(accel_world) \
    X(temperature) X(gravity) X(voltage) X(imu_age_ms) X(imu_dt_us) \
    X(target_yaw_deg) X(yaw_error_deg) X(depth_m) X(depth_target_m) X(depth_error_m) X(depth_rate_mps) \
    X(depth_correction_us) X(depth_raw_m) X(depth_sample_age_ms) X(filtered_yaw_rate_dps) X(yaw_feedback) \
    X(roll_stop_deg) X(roll_arm_speed_mps) X(ramp) X(integral_force) X(yaw_integral) \
    X(reference_rate) X(reference_accel) \
    X(gait) X(target) X(predicted) X(residual) \
    X(estimate) X(estimate_stddev) X(trim)
#define FIELD_SIZE(k) +sizeof(((log_sample_t *)0)->k)
enum { MOTION_ROW_BYTES=0 MOTION_FIELDS(FIELD_SIZE) };
#undef FIELD_SIZE
_Static_assert(__BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__ && sizeof(float)==4 &&
               sizeof(bool)==1 && MOTION_ROW_BYTES==541,"DML1 wire layout changed");

static void encode_sample(uint8_t *dst,const log_sample_t *s)
{
#define PUT(k) memcpy(dst,&s->k,sizeof(s->k));dst+=sizeof(s->k);
    MOTION_FIELDS(PUT)
#undef PUT
}
#undef MOTION_FIELDS

/* CRC-32/ISO-HDLC, same checksum as zlib.crc32 on the station. */
static uint32_t motion_crc(const uint8_t *bytes,size_t n)
{
    static const uint32_t table[16]={
        0,0x1db71064,0x3b6e20c8,0x26d930ac,0x76dc4190,0x6b6b51f4,0x4db26158,0x5005713c,
        0xedb88320,0xf00f9344,0xd6d6a3e8,0xcb61b38c,0x9b64c2b0,0x86d3d2d4,0xa00ae278,0xbdbdf21c};
    uint32_t crc=UINT32_MAX;
    for(size_t i=0;i<n;i++){
        crc^=bytes[i];
        crc=(crc>>4)^table[crc&15];
        crc=(crc>>4)^table[crc&15];
    }
    return ~crc;
}

static esp_err_t motion_binary(httpd_req_t *req,uint64_t first,uint64_t end,uint64_t after,
                               uint64_t latest,unsigned limit)
{
    if(limit>MOTION_PAGE || after>end)return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid binary range");
    bool gap=after && after<first-1;
    uint64_t cursor=after>=first?after+1:first;
    unsigned count=0;
    size_t bytes=limit*MOTION_ROW_BYTES;
    uint8_t *body=heap_caps_calloc(1,bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!body){
        httpd_resp_set_status(req,"503 Service Unavailable");
        return httpd_resp_sendstr(req,"{\"error\":\"Motion page memory unavailable\"}");
    }
    while(!gap && cursor<=end && count<limit){
        xSemaphoreTake(s_lock,portMAX_DELAY);
        log_sample_t sample=s_samples[(cursor-1)%SAMPLE_CAP];
        xSemaphoreGive(s_lock);
        if(sample.seq!=cursor){gap=true;break;}
        encode_sample(body+count*MOTION_ROW_BYTES,&sample);
        ++count;
        ++cursor;
    }
    bytes=count*MOTION_ROW_BYTES;
    char id[13],meta[144];
    navigation_device_id(id);
    snprintf(meta,sizeof meta,"DML1,%s,%lu,%llu,%llu,%llu,%u,%u,%u,%08lx",id,
             (unsigned long)navigation_board_boot_id(),(unsigned long long)first,
             (unsigned long long)end,(unsigned long long)(cursor-1),
             (unsigned)(latest>SAMPLE_CAP),(unsigned)gap,count,(unsigned long)motion_crc(body,bytes));
    esp_err_t e=httpd_resp_set_type(req,"application/octet-stream");
    if(e==ESP_OK)e=httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(e==ESP_OK)e=httpd_resp_set_hdr(req,"X-Motion-Page",meta);
    if(e==ESP_OK)e=httpd_resp_send(req,(const char *)body,bytes);
    free(body);
    return e;
}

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
    xSemaphoreTake(s_lock,portMAX_DELAY);
    uint64_t sample_end=s_sample_seq;
    latest=events?s_event_seq:sample_end;offset=s_utc_offset;clock=s_clock_valid;
    xSemaphoreGive(s_lock);
    unsigned cap=events?EVENT_CAP:SAMPLE_CAP;first=latest>=cap?latest-cap+1:1;
    if(!end||end>latest)end=latest;
    if(httpd_query_key_value(query,"format",text,sizeof(text))==ESP_OK){
        if(events||strcmp(text,"DML1"))return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid log format");
        return motion_binary(req,first,end,after,latest,limit);
    }
    cJSON *o=cJSON_CreateObject();char id[13];navigation_device_id(id);
    cJSON_AddStringToObject(o,"device_id",id);cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    uint64_t window_ms=events?EVENT_WINDOW_MS:SAMPLE_WINDOW_MS;
    cJSON_AddNumberToObject(o,"server_ms",now);cJSON_AddNumberToObject(o,"window_s",(double)window_ms/1000.0);cJSON_AddNumberToObject(o,"sample_hz",SAMPLE_HZ);
    cJSON_AddStringToObject(o,"sample_retention","until_overwritten_or_reboot");
    cJSON_AddStringToObject(o,"sample_format","DML1");
    cJSON_AddNumberToObject(o,"sample_end",sample_end);
    cJSON_AddNumberToObject(o,"sample_first",sample_end>=SAMPLE_CAP?sample_end-SAMPLE_CAP+1:1);
    cJSON_AddStringToObject(o,"accel_source","imu_accel_and_vqf_wxyz");
    cJSON_AddStringToObject(o,"storage","psram_volatile");cJSON_AddNumberToObject(o,"memory_bytes",SAMPLE_CAP*sizeof(log_sample_t)+EVENT_CAP*sizeof(log_event_t));
    cJSON_AddStringToObject(o,"pwm_semantics","commanded_pulse_us_not_measured_angle");
    cJSON_AddStringToObject(o,"attitude_mode","per_sample_identification_mode");
    cJSON_AddStringToObject(o,"model_reference_id",R66_REFERENCE_ID);
    cJSON_AddStringToObject(o,"yaw_model_id",UNIFIED_YAW_MODEL_ID);
    cJSON_AddStringToObject(o,"water_protocol",WATER_PROTOCOL);
    cJSON_AddStringToObject(o,"water_clearance_sha256",WATER_CLEARANCE_SHA256);
    cJSON_AddStringToObject(o,"water_lift_prior",R66_CFD_ID);
    cJSON_AddStringToObject(o,"yaw_controller_id",UNIFIED_YAW_CONTROLLER_ID);
    cJSON_AddNumberToObject(o,"side_warp_limit",UNIFIED_SIDE_WARP_LIMIT);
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
            values(row,"raw_accel_mps2",sample.raw_accel,3);
            values(row,"accel_mps2",sample.accel,3);
            values(row,"attitude_quaternion_wxyz",sample.sensor_q,4);
            values(row,"gravity_mps2",&sample.gravity,1);
            values(row,"imu_temperature_c",&sample.temperature,1);
            cJSON_AddNumberToObject(row,"imu_sample",sample.imu_sample);
            cJSON_AddNumberToObject(row,"imu_sensor_time_us",sample.imu_sensor_time_us);
            cJSON_AddNumberToObject(row,"imu_saturation_events",sample.imu_saturation_events);
            cJSON_AddNumberToObject(row,"imu_timing_errors",sample.imu_timing_errors);
            cJSON_AddNumberToObject(row,"imu_invalid_frames",sample.imu_invalid_frames);
            cJSON_AddBoolToObject(row,"imu_calibrated",sample.imu_calibrated);
            cJSON_AddBoolToObject(row,"imu_intrinsics_active",sample.imu_intrinsics_active);
            values(row,"linear_accel_world_mps2",sample.accel_world,3);
            values(row,"depth_m",&sample.depth_m,1);values(row,"depth_target_m",&sample.depth_target_m,1);
            values(row,"depth_error_m",&sample.depth_error_m,1);values(row,"depth_rate_mps",&sample.depth_rate_mps,1);
            values(row,"depth_correction_us",&sample.depth_correction_us,1);
            values(row,"depth_raw_m",&sample.depth_raw_m,1);values(row,"depth_sample_age_ms",&sample.depth_sample_age_ms,1);
            values(row,"filtered_yaw_rate_dps",&sample.filtered_yaw_rate_dps,1);
            values(row,"yaw_feedback",&sample.yaw_feedback,1);
            values(row,"imu_age_ms",&sample.imu_age_ms,1);values(row,"imu_dt_us",&sample.imu_dt_us,1);
            cJSON_AddNumberToObject(row,"controller_id",sample.controller_id);
            cJSON_AddNumberToObject(row,"identification_mode",sample.identification_mode);
            cJSON_AddBoolToObject(row,"bench_force_frame",sample.bench_force_frame);
            cJSON_AddBoolToObject(row,"heading_gate",sample.heading_gate);
            cJSON_AddBoolToObject(row,"yaw_eq_prior_enabled",!sample.disable_eq);
            cJSON_AddBoolToObject(row,"yaw_dw_prior_enabled",!sample.disable_dw);
            cJSON_AddNumberToObject(row,"forward_request_n",sample.forward_request_n);
            cJSON_AddNumberToObject(row,"forward_fraction",sample.forward_fraction);
            if(sample.yaw_response_dps!=0){
                cJSON_AddNumberToObject(row,"yaw_response_dps",sample.yaw_response_dps);
                cJSON_AddBoolToObject(row,"yaw_autotrim",sample.yaw_autotrim);
                cJSON_AddNumberToObject(row,"yaw_cycle_state",sample.yaw_cycle_state);
                cJSON_AddNumberToObject(row,"yaw_bias_dps",sample.yaw_bias_dps);
                cJSON_AddNumberToObject(row,"yaw_cycle_dps",sample.yaw_cycle_dps);
                cJSON_AddNumberToObject(row,"yaw_target_dps",sample.yaw_target_dps);
                cJSON_AddNumberToObject(row,"yaw_trim_updates",sample.yaw_trim_updates);
                cJSON_AddNumberToObject(row,"yaw_channel_command",sample.yaw_channel_command);
                cJSON_AddBoolToObject(row,"yaw_recovery_enabled",sample.yaw_recovery_enabled);
                cJSON_AddNumberToObject(row,"yaw_recovery_state",sample.yaw_recovery_state);
                cJSON_AddBoolToObject(row,"yaw_lost",sample.yaw_lost);
                cJSON_AddNumberToObject(row,"yaw_losses",sample.yaw_losses);
                cJSON_AddBoolToObject(row,"yaw_capped",sample.yaw_capped);
                cJSON_AddNumberToObject(row,"yaw_limit_n",sample.yaw_limit_n);
                cJSON_AddBoolToObject(row,"cruise_refine_enabled",sample.cruise_refine_enabled);
                cJSON_AddBoolToObject(row,"cruise_refined",sample.cruise_refined);
                cJSON_AddNumberToObject(row,"yaw_weak_cycles",sample.yaw_weak_cycles);
                cJSON_AddBoolToObject(row,"yaw_recheck_enabled",sample.yaw_recheck_enabled);
                if(sample.yaw_recheck_enabled){
                    cJSON_AddNumberToObject(row,"yaw_recheck_state",sample.yaw_recheck_state);
                    cJSON_AddNumberToObject(row,"yaw_recheck_step",sample.yaw_recheck_step);
                    cJSON_AddNumberToObject(row,"yaw_recheck_reason",sample.yaw_recheck_reason);
                    cJSON_AddNumberToObject(row,"yaw_recheck_ratio",sample.yaw_recheck_ratio);
                    cJSON_AddNumberToObject(row,"yaw_recheck_drive_dps",sample.yaw_recheck_drive_dps);
                }
            }
            if(sample.water_id){
                cJSON_AddNumberToObject(row,"water_id",sample.water_id);
                cJSON_AddNumberToObject(row,"water_wrist",sample.water_wrist);
                cJSON_AddNumberToObject(row,"water_anchor_dps",sample.water_anchor);
                cJSON_AddNumberToObject(row,"water_gain_dps",sample.water_gain);
                cJSON_AddNumberToObject(row,"water_updates",sample.water_updates);
            }
            if(sample.probe_state){
                cJSON_AddNumberToObject(row,"probe_state",sample.probe_state);
                cJSON_AddNumberToObject(row,"probe_step",sample.probe_step);
            }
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
