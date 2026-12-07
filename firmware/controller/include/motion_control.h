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
#define MOTION_PULSE_MIN 1400
#define MOTION_PULSE_MAX 1600

typedef struct {
    bool stabilize, autonomous;
    float frequency_hz, frequency_slew_hz_s, amplitude_us, twist_us, bias_us, yaw_rate_dps;
    float kp_roll, kd_roll, kp_pitch, kd_pitch, kd_yaw;
    float target_roll_deg, target_pitch_deg;
    float slew_us_s, ramp_s, duration_s;
    /* Logical A1, B1, A2, B2 (saved CAD -Y side, then +Y side) -> physical S0..S3.
     * S4 remains at its configured center; no grasp motion is generated. */
    uint8_t channel[4];
    int8_t direction[4];
    uint16_t center_us[5];
    /* R_sensor_body = Rz(yaw) Ry(pitch) Rx(roll), rotates body into sensor. */
    float mount_deg[3];
} motion_config_t;

typedef struct {
    bool active, saturated, imu_valid;
    uint32_t session_id, ticks;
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
    motion_config_t c = {.frequency_hz=.5f, .frequency_slew_hz_s=.25f, .amplitude_us=20, .twist_us=10,
        .kp_roll=.8f, .kd_roll=.25f, .kp_pitch=.8f, .kd_pitch=.25f, .kd_yaw=.25f,
        .slew_us_s=150, .ramp_s=2, .duration_s=15,
        .channel={0,1,2,3}, .direction={1,1,1,1},
        .center_us={1500,1500,1500,1500,1500}};
    return c;
}

static inline bool motion_range(float x, float lo, float hi)
{ return isfinite(x) && x >= lo && x <= hi; }

static inline bool motion_config_valid(const motion_config_t *c)
{
    if (!c || !motion_range(c->frequency_hz,.1f,1.5f) ||
        (c->autonomous && !c->stabilize) ||
        !motion_range(c->target_roll_deg,-20,20) || !motion_range(c->target_pitch_deg,-20,20) ||
        !motion_range(c->frequency_slew_hz_s,.05f,1.0f) ||
        !motion_range(c->amplitude_us,0,80) || !motion_range(c->twist_us,0,60) ||
        !motion_range(c->bias_us,-40,40) || !motion_range(c->yaw_rate_dps,-30,30) ||
        !motion_range(c->slew_us_s,10,300) || !motion_range(c->ramp_s,1,10) ||
        !motion_range(c->duration_s,1,60) ||
        !motion_range(c->kp_roll,-3,3) || !motion_range(c->kp_pitch,-3,3) ||
        !motion_range(c->kd_roll,-2,2) || !motion_range(c->kd_pitch,-2,2) ||
        !motion_range(c->kd_yaw,-2,2)) return false;
    unsigned mask=0;
    for (unsigned i=0;i<4;i++) {
        if (c->channel[i]>3 || (mask & (1u<<c->channel[i])) ||
            (c->direction[i]!=1 && c->direction[i]!=-1)) return false;
        mask |= 1u<<c->channel[i];
    }
    for (unsigned i=0;i<5;i++) if (c->center_us[i]<1450 || c->center_us[i]>1550) return false;
    for (unsigned i=0;i<3;i++) if (!motion_range(c->mount_deg[i],-180,180)) return false;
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
    s->started_ms=s->updated_ms=now; s->deadline_ms=now+MOTION_LEASE_MS;
    s->end_ms=now+(uint64_t)(c->duration_s*1000); s->reason="running";
    if(c->autonomous)s->deadline_ms=s->end_ms; /* Explicit bounded water trial, never an infinite lease. */
    s->current_frequency_hz=c->frequency_hz;
    for(unsigned i=0;i<5;i++)s->output_us[i]=c->center_us[i];
}

/* Applied at the next generator tick. Do not reset phase, ramp, outputs or clocks. */
static inline bool motion_set_frequency(motion_snapshot_t *s, float target_hz)
{
    if(!s->active || !motion_range(target_hz,.1f,1.5f))return false;
    s->config.frequency_hz=target_hz;return true;
}

static inline bool motion_advance(motion_snapshot_t *s, uint64_t now,
                                   bool imu_fresh, const double q[4], const double gyro[3])
{
    if(!s->active)return false;
    const char *fault=NULL;
    if(now>=s->end_ms)fault="motion_complete";
    else if(now>=s->deadline_ms)fault="motion_lease_expired";
    else if(now<s->updated_ms || now-s->updated_ms>100)fault="motion_timing_fault";
    s->imu_valid=imu_fresh && motion_body(&s->config,q,gyro,s->body_rpy_deg,s->body_rate_dps);
    if(!fault && s->config.stabilize && !s->imu_valid)fault="motion_imu_stale";
    if(!fault && s->config.stabilize &&
       (fabsf(s->body_rpy_deg[0])>35 || fabsf(s->body_rpy_deg[1])>35))fault="motion_tilt_limit";
    if(fault){s->active=false;s->reason=fault;return false;}
    if(now==s->updated_ms)return true;
    const motion_config_t *c=&s->config;
    const float dt=(now-s->updated_ms)*.001f;
    const float previous=s->current_frequency_hz;
    const float difference=c->frequency_hz-previous;
    const float transition=fminf(dt,fabsf(difference)/c->frequency_slew_hz_s);
    s->current_frequency_hz=previous+motion_clip(difference,-c->frequency_slew_hz_s*dt,c->frequency_slew_hz_s*dt);
    /* Integrate the linear frequency ramp, including a target reached within a tick. */
    const float cycles=(previous+s->current_frequency_hz)*.5f*transition+
        s->current_frequency_hz*(dt-transition);
    s->phase_rad=fmodf(s->phase_rad+2*MOTION_PI*cycles,2*MOTION_PI);
    float t=motion_clip((now-s->started_ms)*.001f/c->ramp_s,0,1);
    s->ramp=t*t*(3-2*t); /* zero slope at both ends */
    s->saturated=false;
    float roll=0,pitch=0,yaw=0;
    if(c->stabilize) {
        roll=c->kp_roll*(c->target_roll_deg-s->body_rpy_deg[0])-c->kd_roll*s->body_rate_dps[0];
        pitch=c->kp_pitch*(c->target_pitch_deg-s->body_rpy_deg[1])-c->kd_pitch*s->body_rate_dps[1];
        yaw=c->kd_yaw*(c->yaw_rate_dps-s->body_rate_dps[2]);
    }
    float correction[3]={roll,pitch,yaw};
    for(unsigned i=0;i<3;i++) {
        s->correction_us[i]=motion_clip(correction[i],-20,20);
        s->saturated |= fabsf(correction[i])>20;
    }
    /* No integral: avoid wind-up until thrust, direction and trim are measured. */
    roll=s->correction_us[0];pitch=s->correction_us[1];yaw=s->correction_us[2];
    float common=c->bias_us+pitch;
    float left=motion_clip(c->amplitude_us-roll,0,80),right=motion_clip(c->amplitude_us+roll,0,80);
    s->saturated |= left!=c->amplitude_us-roll || right!=c->amplitude_us+roll;
    s->logical_us[0]=(-common+yaw+c->twist_us*cosf(s->phase_rad))*s->ramp;
    s->logical_us[1]=left*sinf(s->phase_rad)*s->ramp;
    s->logical_us[2]=(common+yaw-c->twist_us*cosf(s->phase_rad))*s->ramp;
    s->logical_us[3]=-right*sinf(s->phase_rad)*s->ramp;
    for(unsigned i=0;i<4;i++) {
        unsigned ch=c->channel[i];
        float requested=c->center_us[ch]+c->direction[i]*s->logical_us[i];
        float bounded=motion_clip(requested,MOTION_PULSE_MIN,MOTION_PULSE_MAX);
        float step=motion_clip(bounded-s->output_us[ch],-c->slew_us_s*dt,c->slew_us_s*dt);
        s->saturated |= bounded!=requested || fabsf(bounded-s->output_us[ch])>c->slew_us_s*dt+.001f;
        s->output_us[ch]+=step;
    }
    s->updated_ms=now; ++s->ticks; return true;
}
