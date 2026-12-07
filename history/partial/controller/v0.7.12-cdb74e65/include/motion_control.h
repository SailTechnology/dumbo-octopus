#pragma once
/* Bounded bicopter-style allocation + phase-locked fin generator.
 * Units are PWM us, seconds and degrees. This is a commissioning controller,
 * not a calibrated force model or a depth/position controller. */
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#define MOTION_PI 3.14159265358979323846f
#define MOTION_LEASE_MS 800u
#define MOTION_IMU_MAX_MS 150u
#define MOTION_PULSE_MIN 0
#define MOTION_PULSE_MAX 4096

typedef struct {
    bool stabilize, autonomous;
    float frequency_hz, frequency_slew_hz_s, amplitude_us, twist_us, bias_us, yaw_rate_dps;
    float kp_roll, kd_roll, kp_pitch, kd_pitch, kd_yaw;
    float target_roll_deg, target_pitch_deg;
    float slew_us_s, ramp_s, duration_s;
    /* Logical A1, B1, A2, B2 map to four distinct physical channels. */
    uint8_t channel[4];
    int8_t direction[4];
    uint16_t center_us[5];
    /* R_sensor_body = Rz(yaw) Ry(pitch) Rx(roll), rotates body into sensor. */
    float mount_deg[3];
} motion_config_t;

typedef struct {
    bool active, saturated, imu_valid;
    uint32_t session_id, ticks;
    uint32_t interval_count, interval_min_ms, interval_max_ms, late_intervals, missed_deadlines;
    uint64_t interval_total_ms;
    uint64_t started_ms, updated_ms, deadline_ms, end_ms;
    const char *reason;
    motion_config_t config;
    float phase_rad, current_frequency_hz, ramp, body_rpy_deg[3], body_rate_dps[3], correction_us[3];
    float logical_us[4], output_us[5];
} motion_snapshot_t;

static inline float motion_clip(float x, float lo, float hi)
{ return fminf(hi, fmaxf(lo, x)); }

static inline motion_config_t motion_defaults(void)
{
    motion_config_t c = {.frequency_hz=.5f, .frequency_slew_hz_s=0, .amplitude_us=20, .twist_us=10,
        .kp_roll=.8f, .kd_roll=.25f, .kp_pitch=.8f, .kd_pitch=.25f, .kd_yaw=.25f,
        .slew_us_s=0, .ramp_s=0, .duration_s=0,
        .channel={0,1,2,3}, .direction={1,1,1,1},
        .center_us={1500,1500,1500,1500,1500}};
    return c;
}

static inline bool motion_range(float x, float lo, float hi)
{ return isfinite(x) && x >= lo && x <= hi; }

static inline bool motion_config_valid(const motion_config_t *c)
{
    if (!c || !isfinite(c->frequency_hz) || c->frequency_hz<=0) return false;
    const float values[]={c->target_roll_deg,c->target_pitch_deg,c->frequency_slew_hz_s,
        c->amplitude_us,c->twist_us,c->bias_us,c->yaw_rate_dps,c->slew_us_s,c->ramp_s,
        c->duration_s,c->kp_roll,c->kp_pitch,c->kd_roll,c->kd_pitch,c->kd_yaw};
    for(unsigned i=0;i<sizeof(values)/sizeof(*values);++i) if(!isfinite(values[i]))return false;
    unsigned mask=0;
    for (unsigned i=0;i<4;i++) {
        if (c->channel[i]>4 || (mask & (1u<<c->channel[i])) ||
            (c->direction[i]!=1 && c->direction[i]!=-1)) return false;
        mask |= 1u<<c->channel[i];
    }
    for (unsigned i=0;i<5;i++) if (c->center_us[i]>4096) return false;
    for (unsigned i=0;i<3;i++) if (!isfinite(c->mount_deg[i])) return false;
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
    return true;
}

static inline void motion_begin(motion_snapshot_t *s, const motion_config_t *c,
                                 uint64_t now, uint32_t session)
{
    memset(s,0,sizeof(*s)); s->config=*c; s->active=true; s->session_id=session;
    s->started_ms=s->updated_ms=now; s->deadline_ms=s->end_ms=0; s->reason="running";
    s->config.duration_s=s->config.ramp_s=s->config.slew_us_s=s->config.frequency_slew_hz_s=0;
    s->current_frequency_hz=c->frequency_hz;
    for(unsigned i=0;i<5;i++)s->output_us[i]=c->center_us[i];
}

/* Applied at the next generator tick. Do not reset phase, ramp, outputs or clocks. */
static inline bool motion_set_frequency(motion_snapshot_t *s, float target_hz)
{
    if(!s->active || !isfinite(target_hz) || target_hz<=0)return false;
    s->config.frequency_hz=target_hz;return true;
}

static inline bool motion_advance(motion_snapshot_t *s, uint64_t now,
                                   bool imu_fresh, const double q[4], const double gyro[3])
{
    if(!s->active)return false;
    if(now<s->updated_ms)return true;
    s->imu_valid=imu_fresh && motion_body(&s->config,q,gyro,s->body_rpy_deg,s->body_rate_dps);
    if(now==s->updated_ms)return true;
    const motion_config_t *c=&s->config;
    const float dt=(now-s->updated_ms)*.001f;
    s->current_frequency_hz=c->frequency_hz;
    const float cycles=s->current_frequency_hz*dt;
    s->phase_rad=fmodf(s->phase_rad+2*MOTION_PI*cycles,2*MOTION_PI);
    if (!isfinite(s->phase_rad)) { s->reason="motion_numeric_fault"; return false; }
    s->ramp=1;
    s->saturated=false;
    float roll=0,pitch=0,yaw=0;
    if(c->stabilize && s->imu_valid) {
        roll=c->kp_roll*(c->target_roll_deg-s->body_rpy_deg[0])-c->kd_roll*s->body_rate_dps[0];
        pitch=c->kp_pitch*(c->target_pitch_deg-s->body_rpy_deg[1])-c->kd_pitch*s->body_rate_dps[1];
        yaw=c->kd_yaw*(c->yaw_rate_dps-s->body_rate_dps[2]);
    } else if(c->stabilize) {
        roll=s->correction_us[0];pitch=s->correction_us[1];yaw=s->correction_us[2];
    }
    float correction[3]={roll,pitch,yaw};
    for(unsigned i=0;i<3;i++) {
        if (!isfinite(correction[i])) { s->reason="motion_numeric_fault"; return false; }
        s->correction_us[i]=correction[i];
    }
    /* No integral: avoid wind-up until thrust, direction and trim are measured. */
    roll=s->correction_us[0];pitch=s->correction_us[1];yaw=s->correction_us[2];
    float common=c->bias_us+pitch;
    float left=c->amplitude_us-roll,right=c->amplitude_us+roll;
    s->logical_us[0]=(-common+yaw+c->twist_us*cosf(s->phase_rad))*s->ramp;
    s->logical_us[1]=left*sinf(s->phase_rad)*s->ramp;
    s->logical_us[2]=(common+yaw-c->twist_us*cosf(s->phase_rad))*s->ramp;
    s->logical_us[3]=-right*sinf(s->phase_rad)*s->ramp;
    for(unsigned i=0;i<4;i++) {
        if (!isfinite(s->logical_us[i])) { s->reason="motion_numeric_fault"; return false; }
        unsigned ch=c->channel[i];
        float requested=c->center_us[ch]+c->direction[i]*s->logical_us[i];
        float bounded=motion_clip(requested,MOTION_PULSE_MIN,MOTION_PULSE_MAX);
        s->saturated |= bounded!=requested;
        s->output_us[ch]=bounded;
    }
    s->updated_ms=now; ++s->ticks; return true;
}
