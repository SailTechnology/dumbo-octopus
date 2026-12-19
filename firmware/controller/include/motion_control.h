#pragma once
/* Live control owner. Controller 3 uses force-domain feedback and the archived
 * R66 gait. Controllers 0..2 preserve the legacy PWM-domain commissioning path. */
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#define MOTION_PI 3.14159265358979323846f
#define MOTION_LEASE_MS 800u
#define MOTION_IMU_MAX_MS 150u
#define MOTION_DEPTH_MAX_MS 250u
#define MOTION_PULSE_MIN 0
#define MOTION_PULSE_MAX 4096

#include "parameter_types.h"
#include "control_algorithms.h"
#include "motion_generator.h"
#include "unified_control.h"
#ifdef R66_CFD_REPLAY
#include "r66_closed.h"
#endif
/* Portable WP4 entry points are compiled with firmware, but are not selected
 * by the live servo owner or the legacy HTTP/parameter APIs in this offline task. */
#include "wp4_control.h"

typedef struct {
    bool active, saturated, imu_valid, depth_valid;
    uint32_t session_id, ticks;
    uint32_t interval_count, interval_min_ms, interval_max_ms, late_intervals, missed_deadlines;
    uint64_t interval_total_ms;
    uint64_t started_ms, updated_ms, deadline_ms, end_ms;
    const char *reason;
    motion_config_t config;
    uint32_t parameter_revision;
    bool parameters_saved;
    uint64_t pool_sample_ms, pool_first_ms;
    float pool_hz;
    bool pool_expired;
    int parameter_load_error;
    controller_state_t controller;
    unified_state_t unified;
#ifdef R66_CFD_REPLAY
    r66_closed_t cfd;
#endif
    float phase_rad, current_frequency_hz, ramp, body_rpy_deg[3], body_rate_dps[3], correction_us[3];
    float logical_us[4], output_us[5];
    bool heading_valid;
    float target_yaw_deg, yaw_error_deg;
    uint32_t navigation_epoch;
    bool inertial_valid, inertial_window_ready;
    float mean_az, inertial_vz, inertial_z, vertical_correction_us;
    float depth_target_m, depth_m, depth_error_m, depth_rate_mps;
    float depth_integral_m_s, depth_correction_us;
    float depth_target_rate_mps, depth_target_accel_mps2;
    uint64_t depth_sample_ms,depth_raw_ms;
    float depth_raw_m;
    uint32_t depth_rejections;
    bool depth_rejected;
} motion_snapshot_t;

/* Compare distinct sensor frames, not 5 ms PWM ticks. A rejected pressure
 * conversion must not advance the age or derivative of the last good one. */
static inline void motion_depth_sample(motion_snapshot_t *s,float raw,uint64_t sample_ms,
                                       uint64_t age_ms,bool valid)
{
    if(!valid || !isfinite(raw) || age_ms>MOTION_DEPTH_MAX_MS || sample_ms<s->depth_raw_ms) {
        s->depth_valid=false;
        return;
    }
    if(sample_ms>s->depth_raw_ms) {
        s->depth_raw_ms=sample_ms;
        s->depth_raw_m=raw;
        float dt=(float)(sample_ms-s->depth_sample_ms)*.001f;
        float rate=(raw-s->depth_m)/dt;
        s->depth_rejected=s->config.controller_id==3 && fabsf(rate)>1.0f;
        if(s->depth_rejected) {
            s->depth_rate_mps=0.0f;
            ++s->depth_rejections;
        } else {
            s->depth_rate_mps=.25f*rate+.75f*s->depth_rate_mps;
            s->depth_m=raw;
            s->depth_sample_ms=sample_ms;
        }
    }
    s->depth_valid=sample_ms-s->depth_sample_ms<=MOTION_DEPTH_MAX_MS-age_ms;
    s->depth_error_m=s->depth_m-s->depth_target_m;
}

static inline float motion_clip(float x, float lo, float hi)
{ return fminf(hi, fmaxf(lo, x)); }

static inline float motion_wrap_deg(float angle)
{ return remainderf(angle, 360.0f); }

static inline motion_config_t motion_defaults(void)
{
    return parameter_defaults();
}

static inline bool motion_range(float x, float lo, float hi)
{ return isfinite(x) && x >= lo && x <= hi; }

static inline bool motion_config_valid(const motion_config_t *c)
{
    if (!c || ((c->inertial_assist || c->depth_hold) && !c->stabilize) || !parameter_ranges_valid(c) || !isfinite(c->frequency_hz) || c->frequency_hz<=0) return false;
    const float values[]={c->target_roll_deg,c->target_pitch_deg,c->frequency_slew_hz_s,
        c->amplitude_us,c->twist_us,c->bias_us,c->yaw_rate_dps,c->slew_us_s,c->ramp_s,
        c->duration_s,c->kp_roll,c->kp_pitch,c->kp_yaw,c->kd_roll,c->kd_pitch,c->kd_yaw,
        c->kz_position,c->kz_velocity,c->kz_accel,
        c->depth_kp_us_per_m,c->depth_ki_us_per_m_s,c->depth_kd_us_per_mps};
    for(unsigned i=0;i<sizeof(values)/sizeof(*values);++i) if(!isfinite(values[i]))return false;
    for(unsigned i=0;i<5;i++) if(c->min_us[i]>c->max_us[i] ||
        c->center_us[i]+c->trim_us[i]<c->min_us[i] || c->center_us[i]+c->trim_us[i]>c->max_us[i]) return false;
    unsigned mask=0;
    for (unsigned i=0;i<4;i++) {
        if (c->channel[i]>4 || (mask & (1u<<c->channel[i])) ||
            (c->direction[i]!=1 && c->direction[i]!=-1)) return false;
        mask |= 1u<<c->channel[i];
    }
    for (unsigned i=0;i<5;i++) if (c->center_us[i]>4096) return false;
    for (unsigned i=0;i<3;i++) if (!isfinite(c->mount_deg[i])) return false;
    if(c->unified_yaw_disable_eq && c->unified_yaw_disable_dw)return false;
    if((c->unified_heading_gate || c->unified_bench_frame || c->unified_yaw_disable_dw) &&
       (!c->stabilize || c->controller_id!=3))return false;
    if(c->unified_heading_gate && c->unified_identification_mode!=U_IDENTIFICATION_OFF)return false;
    if(c->unified_yaw_autotrim && c->unified_yaw_response_dps==0)return false;
    if(c->unified_yaw_recovery && (!c->unified_yaw_response_dps || c->yaw_rate_dps!=0))return false;
    if(c->unified_yaw_recheck && (!c->unified_yaw_recovery || !c->autonomous ||
       fabsf(c->unified_yaw_response_dps)<6 || c->unified_depth_kp<=0))return false;
    if(c->unified_cruise_refine && !c->unified_yaw_recovery)return false;
    if(c->unified_yaw_response_dps!=0 &&
       (!isfinite(c->unified_yaw_response_dps) || fabsf(c->unified_yaw_response_dps)<3 ||
        fabsf(c->unified_yaw_response_dps)>60 || !c->depth_hold || !c->unified_bench_frame ||
        !c->unified_heading_gate || c->unified_yaw_disable_dw==c->unified_yaw_disable_eq))
        return false;
    if(c->unified_bench_frame) {
        /* Reject unverified wiring and trim. Never rewrite a calibration to match. */
        static const unsigned order[4]={1,0,4,3};
        if(c->gait_mode!=1 || c->flap_total_deg!=120 || c->unified_frequency_max_hz<.75f ||
           (!c->depth_hold && c->unified_identification_mode!=U_IDENTIFICATION_FIXED))return false;
        for(unsigned i=0;i<4;i++) {
            unsigned k=order[i];
            if(c->channel[i]!=k || c->direction[i]!=-1 || c->pwm_half_span_us[i]!=1000 ||
               c->center_us[k]!=1500 || c->trim_us[k]!=0 ||
               c->min_us[k]>500 || c->max_us[k]<2500)return false;
        }
    }
    if(c->unified_identification_mode) {
        unified_allocation_problem_t p;
        if(!unified_identification_problem(&p,c))return false;
    }
    return true;
}

/* Quaternion is the existing VQF sensor-to-world (w,x,y,z). */
static inline bool motion_body(const motion_config_t *c, const double q[4],
                                const double gyro[3], float rpy[3], float rate[3])
{
    double n=0;
    for (unsigned i=0;i<4;i++) { if(!isfinite(q[i]))return false; n+=q[i]*q[i]; }
    for (unsigned i=0;i<3;i++) if(!isfinite(gyro[i]))return false;
    if(n<.5 || n>1.5)return false;
    const double w=q[0]/sqrt(n),x=q[1]/sqrt(n),y=q[2]/sqrt(n),z=q[3]/sqrt(n);
    const double R[3][3]={{1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)},
        {2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)},
        {2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)}};
    const double a=c->mount_deg[0]*MOTION_PI/180,b=c->mount_deg[1]*MOTION_PI/180,
                 d=c->mount_deg[2]*MOTION_PI/180;
    const double ca=cos(a),sa=sin(a),cb=cos(b),sb=sin(b),cd=cos(d),sd=sin(d);
    const double M[3][3]={{cd*cb,cd*sb*sa-sd*ca,cd*sb*ca+sd*sa},
        {sd*cb,sd*sb*sa+cd*ca,sd*sb*ca-cd*sa},{-sb,cb*sa,cb*ca}};
    double B[3][3]={{0}};
    for(unsigned i=0;i<3;i++)for(unsigned j=0;j<3;j++)for(unsigned k=0;k<3;k++)B[i][j]+=R[i][k]*M[k][j];
    rpy[0]=(float)(atan2(B[2][1],B[2][2])*180/MOTION_PI);
    rpy[1]=(float)(asin(motion_clip((float)-B[2][0],-1,1))*180/MOTION_PI);
    rpy[2]=(float)(atan2(B[1][0],B[0][0])*180/MOTION_PI);
    for(unsigned i=0;i<3;i++) {
        rate[i]=0;
        for(unsigned k=0;k<3;k++)rate[i]+=(float)(M[k][i]*gyro[k]*180/MOTION_PI);
    }
    for(unsigned i=0;i<3;i++)if(!isfinite(rpy[i])||!isfinite(rate[i]))return false;
    return true;
}

static inline void motion_begin(motion_snapshot_t *s, const motion_config_t *c,
                                 uint64_t now, uint32_t session)
{
    memset(s,0,sizeof(*s)); s->config=*c; s->active=true; s->session_id=session;
    s->started_ms=s->updated_ms=now; s->deadline_ms=s->end_ms=0; s->reason="running";
    s->config.duration_s=s->config.ramp_s=s->config.slew_us_s=s->config.frequency_slew_hz_s=0;
    s->current_frequency_hz=c->frequency_hz;
    for(unsigned i=0;i<5;i++)s->output_us[i]=c->center_us[i]+c->trim_us[i];
}

/* Applied at the next generator tick. Do not reset phase, ramp, outputs or clocks. */
static inline void motion_pool_cancel(motion_snapshot_t *s)
{
    if(s->pool_sample_ms)s->pool_expired=true;
}

/* One supervised overlay per manual motion session. The base frequency in
 * config is never overwritten or persisted. Both clocks are board esp_timer. */
static inline bool motion_pool_live(const motion_snapshot_t *s,uint64_t now)
{
    return s->active && s->pool_sample_ms && !s->pool_expired && now>=s->pool_sample_ms &&
        now-s->pool_sample_ms<1000 && now-s->pool_first_ms<60000;
}

static inline bool motion_pool_request(motion_snapshot_t *s,uint32_t session,uint32_t revision,
                                       uint64_t sample_ms,uint64_t now,float hz)
{
#ifdef R66_CFD_REPLAY
    if(s->cfd.mode)return false;
#endif
    if(s->config.unified_yaw_recheck || s->config.unified_identification_mode!=U_IDENTIFICATION_OFF)return false;
    if(s->pool_sample_ms && !motion_pool_live(s,now))motion_pool_cancel(s);
    if(!s->active || !session || session!=s->session_id || revision!=s->parameter_revision ||
       s->pool_expired || !sample_ms || sample_ms<=s->pool_sample_ms || sample_ms<s->started_ms ||
       now<sample_ms || now-sample_ms>350 || !s->imu_valid || s->saturated || s->config.inertial_assist ||
       !motion_range(s->config.frequency_hz,.65f,.85f) || !motion_range(hz,.65f,.85f) ||
       fabsf(hz-s->config.frequency_hz)>.100001f)return false;
    for(unsigned i=0;i<4;i++)if(s->config.channel[i]==4)return false; /* S4 is the wrist. */
    if(!s->pool_sample_ms)s->pool_first_ms=sample_ms;
    s->pool_hz=hz;s->pool_sample_ms=sample_ms;return true;
}

static inline bool motion_set_frequency(motion_snapshot_t *s, float target_hz)
{
#ifdef R66_CFD_REPLAY
    if(s->cfd.mode)return false;
#endif
    if(!s->active || s->config.unified_yaw_recheck || s->config.unified_identification_mode!=U_IDENTIFICATION_OFF ||
       !isfinite(target_hz) || target_hz<=0)return false;
    motion_pool_cancel(s);
    if(s->config.controller_id==3)s->config.unified_frequency_max_hz=target_hz;
    s->config.frequency_hz=target_hz;return true;
}

static inline bool motion_advance(motion_snapshot_t *s, uint64_t now,
                                   bool imu_fresh, const double q[4], const double gyro[3])
{
    if(!s->active)return false;
    if(s->config.depth_hold && !s->depth_valid) { s->reason="motion_depth_stale"; return false; }
    if(now<s->updated_ms)return true;
    s->imu_valid=imu_fresh && motion_body(&s->config,q,gyro,s->body_rpy_deg,s->body_rate_dps);
#ifdef R66_CFD_REPLAY
    if(s->cfd.mode && (!s->imu_valid || !s->depth_valid || !r66_trial_config(&s->config))){
        s->reason="cfd_input";return false;
    }
#endif
    /* Capture the initial heading from a real sample, including at start time.
     * After an IMU gap reacquire instead of pursuing an unobserved old heading.
     * Existing gap behavior (hold last correction) is retained. */
    bool captured=false;
    if (!s->imu_valid || !s->config.stabilize) s->heading_valid=false;
    else if (!s->heading_valid) {
        s->target_yaw_deg=s->body_rpy_deg[2];
        s->yaw_error_deg=0; s->heading_valid=true; captured=true;
    }
    if(now==s->updated_ms)return true;
    const motion_config_t *c=&s->config;
    const float dt=(now-s->updated_ms)*.001f;
    if(s->pool_sample_ms && (!s->imu_valid || s->saturated || !motion_pool_live(s,now)))motion_pool_cancel(s);
    if(c->stabilize && c->controller_id==3) {
        if(!captured && s->imu_valid)s->target_yaw_deg=motion_wrap_deg(s->target_yaw_deg+c->yaw_rate_dps*dt);
        s->yaw_error_deg=motion_wrap_deg(s->target_yaw_deg-s->body_rpy_deg[2]);
        s->unified.depth_held=s->depth_rejected;
#ifdef R66_CFD_REPLAY
        if(s->cfd.mode){
            float stamp=(float)((int64_t)s->depth_sample_ms-(int64_t)s->started_ms)*.001f;
            const char *failure=r66_step(&s->cfd,&s->unified,c,dt,s->body_rpy_deg,s->body_rate_dps,
                s->yaw_error_deg,s->depth_error_m,stamp);
            if(failure){s->reason=failure;return false;}
        }else
#endif
        if(!unified_update(&s->unified,c,dt,s->imu_valid,s->body_rpy_deg,s->body_rate_dps,s->yaw_error_deg,
             s->depth_valid,s->depth_error_m,s->depth_rate_mps,s->depth_target_rate_mps,s->depth_target_accel_mps2)) {
            s->reason="motion_numeric_fault";return false;
        }
        s->current_frequency_hz=s->unified.q[U_F];s->phase_rad=s->unified.phase;
        s->ramp=s->unified.ramp;
        /* Attitude is intentionally a soft last-priority objective. Only
         * mission-force or command-limit residuals mark the output saturated. */
        s->saturated=(s->unified.flags&(U_DEPTH_RESIDUAL|U_YAW_RESIDUAL|
            U_FORWARD_RESIDUAL|U_FORCE_LIMITED|U_PWM_CLIPPED))!=0;
        s->vertical_correction_us=s->depth_correction_us=0;
        for(unsigned i=0;i<3;i++)s->correction_us[i]=0;
        for(unsigned i=0;i<4;i++) {
            float degrees=i%2?c->flap_total_deg*.5f:90;
            s->logical_us[i]=s->ramp*s->unified.angles_deg[i]*c->pwm_half_span_us[i]/degrees;
        }
    } else {
    s->current_frequency_hz=motion_pool_live(s,now)?s->pool_hz:c->frequency_hz;
    const float cycles=s->current_frequency_hz*dt;
    s->phase_rad=fmodf(s->phase_rad+2*MOTION_PI*cycles,2*MOTION_PI);
    if (!isfinite(s->phase_rad)) { s->reason="motion_numeric_fault"; return false; }
    s->ramp=1;
    bool was_saturated=s->saturated;
    s->saturated=false;
    float roll=0,pitch=0,yaw=0;
    if(c->stabilize && s->imu_valid) {
        if (!captured) s->target_yaw_deg=motion_wrap_deg(s->target_yaw_deg+
            motion_wrap_deg(c->yaw_rate_dps*dt));
        s->yaw_error_deg=motion_wrap_deg(s->target_yaw_deg-s->body_rpy_deg[2]);
        float control[3];
        controller_step(c,&s->controller,dt,s->body_rpy_deg,s->body_rate_dps,s->yaw_error_deg,was_saturated,control);
        roll=control[0];pitch=control[1];yaw=control[2];
    } else if(c->stabilize && c->controller_id==0) {
        roll=s->correction_us[0];pitch=s->correction_us[1];yaw=s->correction_us[2];
    } else controller_reset(&s->controller);

    float correction[3]={roll,pitch,yaw};
    for(unsigned i=0;i<3;i++) {
        if (!isfinite(correction[i])) { s->reason="motion_numeric_fault"; return false; }
        s->correction_us[i]=correction[i];
    }
    s->vertical_correction_us=0;
    if(c->stabilize && c->inertial_assist && s->imu_valid && s->inertial_valid && s->inertial_window_ready)
        s->vertical_correction_us=-c->kz_position*s->inertial_z-c->kz_velocity*s->inertial_vz-c->kz_accel*s->mean_az;
    float previous_depth_correction=s->depth_correction_us;
    s->depth_correction_us=0;
    if(c->stabilize && c->depth_hold && s->depth_valid) {
        float candidate_integral=motion_clip(s->depth_integral_m_s+s->depth_error_m*dt,-1.0f,1.0f);
        float rate_term=c->depth_kd_us_per_mps*s->depth_rate_mps;
        /* Depth is positive downward and increasing common stroke increases
         * upward fin force. Positive depth error therefore demands more
         * stroke, not less. Rate remains damping for that upward force. */
        float candidate_correction=c->depth_kp_us_per_m*s->depth_error_m+rate_term+
            c->depth_ki_us_per_m_s*candidate_integral;
        bool saturation_worsens=was_saturated &&
            fabsf(candidate_correction)>fabsf(previous_depth_correction);
        if(!saturation_worsens)s->depth_integral_m_s=candidate_integral;
        s->depth_correction_us=c->depth_kp_us_per_m*s->depth_error_m+rate_term+
            c->depth_ki_us_per_m_s*s->depth_integral_m_s;
    }
    float amplitude=c->amplitude_us+s->vertical_correction_us+s->depth_correction_us;
    if(!isfinite(amplitude)) { s->reason="motion_numeric_fault";return false; }
    if(c->stabilize && c->inertial_assist && amplitude<0) { amplitude=0;s->saturated=true; }
    generator_mix(c,s->phase_rad,amplitude,s->correction_us,s->logical_us);
    }
    for(unsigned i=0;i<4;i++) {
        if (!isfinite(s->logical_us[i])) { s->reason="motion_numeric_fault"; return false; }
        unsigned ch=c->channel[i];
        float requested=c->center_us[ch]+c->trim_us[ch]+c->direction[i]*s->logical_us[i];
        float center=c->center_us[ch]+c->trim_us[ch];
        float span=fminf(c->pwm_half_span_us[i],fminf(center-c->min_us[ch],c->max_us[ch]-center));
        float bounded=motion_clip(requested,center-span,center+span);
        s->saturated |= bounded!=requested;
        if(c->controller_id==3 && bounded!=requested)s->unified.flags|=U_PWM_CLIPPED;
#ifdef R66_CFD_REPLAY
        if(s->cfd.mode && bounded!=requested){s->reason="cfd_pwm_limit";return false;}
#endif
        s->output_us[ch]=bounded;
    }
    s->updated_ms=now; ++s->ticks; return true;
}
