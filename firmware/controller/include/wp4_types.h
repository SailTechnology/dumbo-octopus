#pragma once
/* WP4 portable, offline control contract. No GPIO, networking or NVS calls.
 * Joint order A1/B1/A2/B2/wrist; +X forward, +Y left, +Z up.
 * Wrenches are N and N m about the conditional WP3 centre of mass.
 * All angles below are PWM command angles, never measured joint angles. */
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

typedef enum { WP4_M1, WP4_M2, WP4_M3, WP4_M4, WP4_MODE_COUNT } wp4_mode_t;
typedef enum { WP4_STOPPED, WP4_RUNNING, WP4_CONTRACTING, WP4_EXPANDING, WP4_FAULT } wp4_state_t;
enum {
    WP4_LIMIT_FREQUENCY=1u, WP4_LIMIT_B=2u, WP4_LIMIT_WARP=4u,
    WP4_LIMIT_PWM=8u, WP4_LOST_MOTION=16u, WP4_LOST_IMU=32u,
    WP4_OUTSIDE_MODEL=64u, WP4_TRANSIENT=128u, WP4_INVALID=256u,
    WP4_UNQUALIFIED=512u, WP4_RESIDUAL=1024u
};
typedef struct {
    double frequency_hz, a_deg, b_deg, a_bias_deg, b_bias_deg;
    double common_warp, differential_warp;
    double arm_open_deg, arm_closed_deg, arm_hold_deg;
    double arm_close_fraction, arm_phase_cycles;
    bool arm_cycle;
} wp4_params_t;
typedef struct {
    uint8_t channel[5];
    double zero_us[5], us_per_deg[5], min_us[5], max_us[5];
    int8_t direction[5];
    bool measured, mapping_confirmed;
} wp4_calibration_t;
typedef struct {
    double baseline[6], derivative[6][8], b_up[6], b_down[6];
    double com_m[3];
    /* Seconds in the original CFD records, retained independently per column. */
    double source_window_s[8][3][2]; /* baseline, negative, positive */
    bool expanded_transfer_hypothesis;
} wp4_model_t;
typedef struct {
    wp4_params_t trim;
    bool enable[3]; /* vertical, forward, yaw; roll/pitch deliberately passive */
    bool vertical_velocity_only;
    unsigned model_index;
    double kp[3], kd[3], ki[3], integral_limit[3];
    double net_weight_g, passive_cds_m2;
} wp4_mode_table_t;
typedef struct {
    wp4_model_t model[2]; /* D120 substitute, expanded transfer assumption */
    wp4_mode_table_t mode[WP4_MODE_COUNT];
    double startup_s, transition_s, frequency_slew_hz_s;
    double update_cycles, motion_max_age_s, imu_max_age_s, max_tick_s;
    double frequency_min_hz, frequency_max_hz;
    double local_frequency_min_hz, local_frequency_max_hz;
    double trim_frequency_min_hz, trim_frequency_max_hz;
} wp4_tables_t;
typedef struct {
    bool motion_valid, imu_valid;
    double motion_time_s, imu_time_s;
    double z_m, vz_m_s, vx_relative_m_s;
    double roll_rad, pitch_rad, yaw_rad, yaw_rate_rad_s;
} wp4_observation_t;
typedef struct {
    double z_m, vz_m_s, vx_relative_m_s, yaw_rad;
} wp4_reference_t;
typedef struct {
    double time_s, phase_cycles, phase_hz, startup_fraction, blend_fraction;
    double target[6], predicted[6], residual[6];
    double command_deg[5], velocity_deg_s[5], acceleration_deg_s2[5], pwm_us[5];
    double integral[3];
    wp4_params_t selected;
    wp4_observation_t observation;
    wp4_reference_t reference;
    wp4_mode_t mode, requested_mode;
    wp4_state_t state;
    uint32_t reasons, update_count;
    bool valid, target_valid, predicted_valid, calibration_measured;
    bool hardware_ready; /* Always false in this WP4 offline implementation. */
} wp4_sample_t;
typedef void (*wp4_log_fn)(void *user, const wp4_sample_t *sample);

static inline double wp4_clip(double v,double lo,double hi) {
    return fmin(hi,fmax(lo,v));
}
static inline bool wp4_mode_valid(wp4_mode_t m) {
    return (unsigned)m<WP4_MODE_COUNT;
}
static inline bool wp4_params_valid(const wp4_params_t *p) {
    if(!p) return false;
    const double v[]={p->frequency_hz,p->a_deg,p->b_deg,p->a_bias_deg,p->b_bias_deg,
        p->common_warp,p->differential_warp,p->arm_open_deg,p->arm_closed_deg,
        p->arm_hold_deg,p->arm_close_fraction,p->arm_phase_cycles};
    for(unsigned i=0;i<sizeof(v)/sizeof(*v);i++) if(!isfinite(v[i])) return false;
    return p->frequency_hz>=.1 && p->frequency_hz<=1.5 && p->a_deg>=0 && p->b_deg>=0 &&
        p->a_deg+fabs(p->a_bias_deg)<=90 && p->b_deg+fabs(p->b_bias_deg)<=60 &&
        fabs(p->common_warp)+fabs(p->differential_warp)<1 &&
        fabs(p->arm_open_deg)<=90 && fabs(p->arm_closed_deg)<=90 && fabs(p->arm_hold_deg)<=90 &&
        p->arm_close_fraction>=.1 && p->arm_close_fraction<=.9;
}
static inline bool wp4_calibration_valid(const wp4_calibration_t *c) {
    if(!c) return false;
    unsigned used=0;
    for(unsigned j=0;j<5;j++) {
        if(c->channel[j]>4 || (used&(1u<<c->channel[j])) ||
            (c->direction[j]!=1 && c->direction[j]!=-1) ||
            !isfinite(c->zero_us[j]) || !isfinite(c->us_per_deg[j]) || c->us_per_deg[j]<=0 ||
            !isfinite(c->min_us[j]) || !isfinite(c->max_us[j]) ||
            c->min_us[j]<0 || c->max_us[j]>4096 || c->min_us[j]>=c->max_us[j] ||
            c->zero_us[j]<c->min_us[j] || c->zero_us[j]>c->max_us[j]) return false;
        used|=1u<<c->channel[j];
    }
    return true;
}
