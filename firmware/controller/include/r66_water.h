#pragma once
#include "r66_closed.h"
#include "yaw_probe.h"
#include "water_task.h"

/* Private finite-session state. Nothing in this header is an NVS parameter. */
#define WATER_PROTOCOL "r66_wrist_k4b"
#define WATER_SUPPORT_LOW 65536u
#define WATER_BASELINE_RECOVERY 131072u
#define WATER_DEPTH_EXCURSION 262144u
#define WATER_HEAVE_EXCURSION 524288u
#define WATER_PITCH_EXCURSION 1048576u
#define WATER_COURSE_EXCURSION 2097152u
#define WATER_EXCURSIONS (WATER_DEPTH_EXCURSION|WATER_HEAVE_EXCURSION|WATER_PITCH_EXCURSION|WATER_COURSE_EXCURSION)
#define WATER_KP .68f
#define WATER_KD .95f
#define WATER_KI .13f
#define WATER_RETURN_MS 300u
#define WATER_CLEARANCE_SHA256 "c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550"
/* W4 outer plane lower bound rounded down, less the 15 mm design reserve.
 * The direct preset reserves this full budget; it is not a measurement. */
#define WATER_W4_EXTRA_MAX_UM (15680u-15000u)
#define WATER_DIRECT_WEIGHT_MN 70u
/* Control normalization for direct PD, never a measured response. */
#define WATER_DIRECT_SCALE_DPS 15.f
enum { WATER_FOLDED=1, WATER_OPEN=2 };
enum { WATER_HOLD=10, WATER_FORWARD, WATER_PAIR, WATER_LOCK, WATER_ZERO, WATER_DIRECT };
static inline bool water_trial(unsigned id)
{ return id==WATER_HOLD || id==WATER_FORWARD || id==WATER_DIRECT; }
typedef struct {
    unsigned id, wrist, weight_mn, w4_extra_um, updates, beats, source_session, session;
    float anchor, reference_hz, lag, gain, effective, bias, trim_n;
    water_task_t task;
} water_result_t;
typedef struct {
    r66_closed_t depth;
    uint32_t session, wrist, w4_extra_um;
    uint64_t sample_ms[10], rejected_ms, local_since_ms, gyro_clip_ms;
    float z[10];
    unsigned count;
    float phase, filtered, sum, rotation, duration, heading;
    bool open, dirty, locked, support_low;
    unsigned sinking;
    int correction;
    unsigned unresponsive;
    float x[10], y[10];
} water_work_t;

static inline bool water_profile(unsigned id)
{ return id>=WATER_HOLD && id<=WATER_DIRECT; }

static inline bool water_heading(unsigned id)
{ return id==WATER_LOCK || id==WATER_DIRECT; }

static inline bool water_direct_preset(unsigned wrist,unsigned weight_mn,unsigned extra_um)
{ return wrist==WATER_OPEN && weight_mn==WATER_DIRECT_WEIGHT_MN && extra_um==WATER_W4_EXTRA_MAX_UM; }

static inline bool water_clearance_valid(unsigned wrist,unsigned extra_um)
{
    if(wrist==WATER_OPEN)return extra_um>0 && extra_um<=WATER_W4_EXTRA_MAX_UM;
    return wrist==WATER_FOLDED && extra_um==0;
}

static inline float water_a_limit(unsigned wrist)
{ return wrist==WATER_OPEN?37.5f:wrist==WATER_FOLDED?47.5f:0; }

static inline float water_amplitude(unsigned wrist,unsigned id)
{
    float a=water_a_limit(wrist);
    if(!a || !water_profile(id))return 0;
    return a-(id==WATER_HOLD || id==WATER_FORWARD?2.5f:YAW_K_EQ_DEG);
}

static inline bool water_task_allowed(const water_task_t *t,unsigned id,unsigned wrist,
                                      unsigned weight_mn,unsigned extra_um)
{
    return water_trial(id) &&
        water_task_valid(t) && water_clearance_valid(wrist,extra_um) &&
        (wrist!=WATER_OPEN || extra_um==WATER_W4_EXTRA_MAX_UM) &&
        weight_mn>=20 && weight_mn<=150 && t->a_deg<=water_amplitude(wrist,id) &&
        (id==WATER_FORWARD || (t->a_deg>=30 && t->b_deg==40)) &&
        (id!=WATER_DIRECT || t->yaw_kp>0);
}

/* The rigid continuous-angle proof includes 5 degrees of tracking error
 * and 0.25 degrees for quantization. It does not certify the soft membrane. */
static inline bool water_angles_allowed(unsigned wrist,const float angles[4])
{
    float a=water_a_limit(wrist);
    if(!a)return false;
    for(unsigned i=0;i<4;++i)
        if(!motion_range(fabsf(angles[i]),0,i%2?40:a))return false;
    return true;
}

/* Back-check the integer pulses, including the fifth channel, before any
 * write. Only the rounding allowance is consumed here, not tracking margin. */
static inline bool water_pulses_allowed(unsigned wrist,const motion_config_t *c,const uint16_t us[5])
{
    float a=water_a_limit(wrist);
    if(!a || us[2]!=lroundf(c->center_us[2]+c->trim_us[2]))return false;
    static const unsigned ch[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){
        float deg=fabsf((float)us[ch[i]]-1500)*(i%2?.06f:.09f);
        if(deg>(i%2?40:a)+.05f)return false;
    }
    return true;
}

static inline bool water_config(const motion_config_t *c)
{
    float s2=c->center_us[2]+c->trim_us[2];
    return (s2==0 || motion_range(s2,500,2500)) &&
        c->controller_id==3 && c->stabilize && c->depth_hold && c->autonomous &&
        c->unified_bench_frame && !c->inertial_assist && !c->unified_adaptation &&
        !c->unified_yaw_disable_eq && !c->unified_yaw_disable_dw &&
        !c->unified_yaw_response_dps && !c->unified_yaw_autotrim && !c->unified_heading_gate &&
        !c->unified_yaw_recovery && !c->unified_yaw_recheck && !c->unified_cruise_refine &&
        c->unified_identification_mode==U_IDENTIFICATION_OFF && !c->yaw_rate_dps &&
        !c->forward_force_n && motion_range(c->unified_frequency_max_hz,.8f,YAW_K_MAX_HZ) &&
        motion_range(c->unified_net_weight_n,.020f,.150f);
}

/* Above the last bare-fin CFD node only a relative lift prior is available.
 * Never extrapolate yaw torque or claim a measured fore-aft force. */
static inline float water_lift_mn(bool forward,float hz,float drive)
{
    if(hz<=1.25f)return r66_predict(forward,hz,drive,2);
    float f=hz/1.25f;
    return r66_predict(forward,1.25f,drive,2)*f*f;
}

static inline float water_hz(bool forward,float mn,float drive)
{
    float last=r66_predict(forward,1.25f,drive,2);
    if(mn<=last)return r66_hz(forward,mn,drive,1.25f);
    return fminf(YAW_K_MAX_HZ,1.25f*sqrtf(mn/last));
}

static inline float water_warp(unsigned wrist,float hz)
{
    /* Preserve the low-speed cruise gait, taper before the 460 deg/s gate. */
    return wrist==WATER_FOLDED?-.20f+.14f*unified_clip((hz-1.30f)/.20f,0,1):-.20f;
}

static inline unsigned water_sequence(unsigned id)
{
    /* The older 12 s timer cannot fit the settling phase. The owner
     * enforces the shorter K deadline within the 30 s probe watchdog. */
    return id==WATER_PAIR || id==WATER_ZERO?POOL_TRIAL_YAW_PROBE:1;
}

static inline float water_seconds(unsigned id)
{
    return id==WATER_DIRECT?60:id==WATER_LOCK?18:id==WATER_FORWARD?8:id==WATER_HOLD?16:19;
}

/* R66 nominal 1 Hz hover (mN m to deg/s), not a measured gain or a pair. */
static inline float water_direct_response(void)
{ return 7.4f*r66_predict(0,1,YAW_K_DRIVE,5); }

static inline bool water_pair_ready(const yaw_probe_result_t *r)
{
    return r->axis==YAW_AXIS_K && r->profile==YP_SHORT && r->state==YP_ESTIMATE &&
        r->step==yaw_probe_length(r) && r->stop_revision && r->session && r->previous_session &&
        r->session==r->previous_session+1 && motion_range(r->paired_response,6,60) &&
        motion_range(r->lag,.12f,1.15f) && motion_range(r->previous_lag,.12f,1.15f) &&
        motion_range(r->mean_hz,.8f,YAW_K_MAX_HZ) && motion_range(r->previous_hz,.8f,YAW_K_MAX_HZ);
}

/* At lock, only refine an already measured positive gain. Use disjoint
 * bidirectional windows and a free intercept, never a heading-error ratio. */
static inline bool water_fit(water_work_t *w,water_result_t *r,float x,float y)
{
    if(r->beats>=10 || !isfinite(x) || !isfinite(y))return false;
    w->x[r->beats]=x;w->y[r->beats++]=y;
    unsigned n=r->beats;
    if(n<6)return true;
    float sx=0,sy=0,xx=0,yy=0,xy=0;
    unsigned pos=0,neg=0;
    for(unsigned i=0;i<n;++i){
        float a=w->x[i],b=w->y[i];
        sx+=a;sy+=b;xx+=a*a;yy+=b*b;xy+=a*b;
        pos+=a>.20f && b>1.5f;neg+=a<-.20f && b< -1.5f;
    }
    xx-=sx*sx/n;yy-=sy*sy/n;xy-=sx*sy/n;
    if(n==10)r->beats=0;
    if(xx<.07f*n || yy<8)return true;
    float slope=xy/xx,rho=xy/sqrtf(xx*yy);
    if(rho<-.85f && slope<-.35f*r->anchor)return false;
    if(pos<2 || neg<2 || rho<.85f || !motion_range(slope/r->anchor,.5f,1.6f))return true;
    float delta=unified_clip(.3f*(slope-r->gain),-.05f*r->anchor,.05f*r->anchor);
    float updated=unified_clip(r->gain+delta,fmaxf(6,.7f*r->anchor),fminf(60,1.3f*r->anchor));
    if(fabsf(updated-r->gain)>.002f*r->anchor){r->gain=updated;++r->updates;}
    r->beats=0;
    return true;
}

static inline bool water_observe(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
                                  float dt,float rate)
{
    unified_state_t *s=&m->unified;
    yaw_cycle_t *v=&s->yaw_cycle;
    float hz=s->q[U_F],u=s->q[U_EQ]/YAW_K_EQ_DEG;
    float scale=r->gain;
    float ratio=hz<=1.25f && r->reference_hz<=1.25f?
        unified_clip(r66_predict(0,hz,1,5)/r66_predict(0,r->reference_hz,1,5),.7f,1.3f):1;
    r->effective=unified_clip(scale*ratio,6,60);
    bool clean=!m->depth_rejected && s->ramp>=1 && fabsf(m->body_rpy_deg[1])<15 &&
        fabsf(m->depth_error_m)<.055f && fabsf(m->depth_rate_mps)<.045f &&
        !(s->flags&(U_FORCE_LIMITED|U_YAW_RESIDUAL));
    yaw_cycle_observe(v,&m->config,s->phase,s->q,dt,m->body_rpy_deg[2],rate,
        m->yaw_error_deg,s->ramp>=1,clean,r->effective,u,true,!fixed);
    r->bias=v->bias_dps;
    /* An external hold can look like a stalled yaw response. Keep observing
     * it, but never fit a gain or terminate the fixed disturbance trial. */
    if(fixed)return true;
    if(v->lost || v->state==YC_STALLED)return false;
    w->filtered+=dt/(r->lag+dt)*(u*ratio-w->filtered);
    if(w->open){
        w->sum+=dt*w->filtered;w->duration+=dt;w->rotation+=dt*rate;
        if(w->correction*m->yaw_error_deg<=5 || w->correction*u<=0)w->correction=0;
        w->dirty|=!clean || fabsf(u)>.96f || v->weak_cycles;
    }
    bool wrap=s->phase<w->phase;
    w->phase=s->phase;
    if(wrap){
        float delta=motion_wrap_deg(m->body_rpy_deg[2]-w->heading);
        bool whole=w->open && motion_range(w->duration,.64f,1.30f) &&
                   fabsf(delta-w->rotation)<=3;
        /* Also catch a persistent miss outside the 5 degree lock band.
         * Compare whole beats to lagged applied effort, including clipping.
         * A reversal, partial beat or return to the band breaks the streak. */
        float expected=w->correction*w->sum*scale;
        if(whole && w->correction && expected>=1.5f*w->duration &&
           w->correction*delta<.10f*expected){
            if(++w->unresponsive>=3)return false;
        }else w->unresponsive=0;
        w->correction=m->yaw_error_deg>5 && u>0?1:m->yaw_error_deg< -5 && u<0?-1:0;
        if(!whole || w->dirty)r->beats=0;
        else if(!water_fit(w,r,w->sum/w->duration,delta/w->duration))return false;
        w->heading=m->body_rpy_deg[2];w->open=true;w->dirty=false;
        w->duration=w->sum=w->rotation=0;
    }
    return true;
}

/* Distinct, accepted pressure frames only. Differencing even a few mm at
 * 50 Hz creates large apparent spikes. Keep the independent raw depth gate. */
static inline bool water_velocity(water_work_t *w,motion_snapshot_t *m,uint64_t now)
{
    if(!w->count || m->depth_sample_ms>=w->sample_ms[w->count-1]+35){
        unsigned skip=w->count==10;
        while(skip<w->count && m->depth_sample_ms-w->sample_ms[skip]>450)++skip;
        if(skip){
            w->count-=skip;
            memmove(w->sample_ms,w->sample_ms+skip,w->count*sizeof(uint64_t));
            memmove(w->z,w->z+skip,w->count*sizeof(float));
        }
        w->sample_ms[w->count]=m->depth_sample_ms;
        w->z[w->count++]=m->depth_m;
    }
    unsigned n=w->count;
    if(n<3 || w->sample_ms[n-1]-w->sample_ms[0]<150){
        m->depth_rate_mps=0;
        return now-m->started_ms<=600;
    }
    float sx=0,sz=0,xx=0,xz=0;
    for(unsigned i=0;i<n;++i){
        float x=.001f*(w->sample_ms[i]-w->sample_ms[0]),z=w->z[i]-w->z[0];
        sx+=x;sz+=z;xx+=x*x;xz+=x*z;
    }
    m->depth_rate_mps=(xz-sx*sz/n)/(xx-sx*sx/n);
    return isfinite(m->depth_rate_mps);
}

/* The amplitude ramp initially loses lift. A slow or reversing descent
 * after ramp-up indicates excess support. Only take lift out when both
 * depth estimates agree in sign. Keep room above minimum lift and retain PI. */
static inline float water_start_trim(const water_work_t *w,const motion_snapshot_t *m,
                                     float interval,float target,float lo,float hi)
{
    const r66_closed_t *b=&w->depth;
    const unified_state_t *s=&m->unified;
    if(w->wrist!=WATER_FOLDED || b->elapsed<.8f || b->elapsed>=1.6f ||
       b->count!=10 || w->count<4 || s->ramp<1 || m->depth_rejected || m->depth_rejections ||
       !motion_range(interval,.04f,.18f) || m->depth_sample_ms<w->sample_ms[0]+280 ||
       b->stamp[9]<=b->stamp[8] || b->stamp[9]-b->stamp[0]>1.25f ||
       fabsf(m->body_rpy_deg[1])>=15 ||
       target<=lo || target>=hi)return 0;
    float z=.5f*(m->depth_error_m+b->dz),v=.5f*(m->depth_rate_mps+b->vz);
    if(fabsf(m->depth_error_m)<.002f || fabsf(b->dz)<.002f ||
       m->depth_error_m*b->dz<=0)return 0;
    float shallow=unified_clip((.030f-z)/.015f,0,1);
    float slowing=unified_clip((.024f-v)/.012f,0,1)*
                  unified_clip((.026f-m->depth_rate_mps)/.012f,0,1);
    if(shallow<=0 || slowing<=0)return 0;
    float room=fmaxf(0,m->config.unified_net_weight_n-lo-.002f);
    float goal=-fminf(.024f,room)*shallow*slowing;
    float step=unified_clip(s->depth_integral_force-goal,0,.060f*interval);
    return fminf(step,target-lo);
}

/* Detect sustained descent before excitation, never from commanded force
 * alone. Both estimates share one pressure sensor. Session-local latch. */
static inline void water_support_observe(water_work_t *w,const motion_snapshot_t *m,float dt)
{
    const r66_closed_t *b=&w->depth;
    if(w->support_low || w->wrist!=WATER_OPEN)return;
    bool down=b->elapsed>=1.2f && b->elapsed<3.5f && b->count==10 &&
        w->count>=4 && !m->depth_rejections && !m->depth_rejected && motion_range(dt,.04f,.18f) &&
        fabsf(m->body_rpy_deg[1])<15 &&
        m->depth_error_m>.050f && b->dz>.050f && m->depth_rate_mps>.010f && b->vz>.010f;
    w->sinking=down?w->sinking+1:0;
    w->support_low=w->sinking>=2;
}

/* Use a single bounded state. In weak support, a positive trim estimates
 * the loss at the weight prior, not a physical fin-efficiency measurement.
 * Demand and residual remain in bare-fin equivalent force units. */
static inline float water_support_target(float net,float prior,float trim)
{
    return trim>0?net/(1-trim/prior):net+trim;
}

static inline float water_open_trim(const water_work_t *w,const motion_snapshot_t *m,
                                    float interval,float target,float lo,float hi)
{
    const r66_closed_t *b=&w->depth;
    const unified_state_t *s=&m->unified;
    if(!w->support_low || w->wrist!=WATER_OPEN || s->depth_integral_force<0 ||
       b->elapsed<1.2f || b->elapsed>=2.6f ||
       b->count!=10 || w->count<4 || s->ramp<1 || m->depth_rejected || m->depth_rejections ||
       !motion_range(interval,.04f,.18f) || m->depth_sample_ms<w->sample_ms[0]+280 ||
       b->stamp[9]<=b->stamp[8] || b->stamp[9]-b->stamp[0]>1.25f ||
       fabsf(m->body_rpy_deg[1])>=15 ||
       target<=lo || target>=hi)return 0;
    float depth=unified_clip((fminf(m->depth_error_m,b->dz)-.035f)/.010f,0,1);
    float rate=unified_clip((fminf(m->depth_rate_mps,b->vz)-.012f)/.012f,0,1);
    float goal=.020f*depth*rate;
    float step=unified_clip(goal-s->depth_integral_force,0,.025f*interval);
    return fminf(step,(m->config.unified_net_weight_n-s->depth_integral_force)*(1-target/hi));
}

/* At the smaller open stroke a transient sag can persist past ramp-up.
 * Use only the remaining sag after allowing for recovery already in progress.
 * This term creates no new learned state and fades before the probe window. */
static inline float water_recover(const water_work_t *w,const motion_snapshot_t *m,
                                  unsigned id,float target,float hi)
{
    const r66_closed_t *b=&w->depth;
    if(w->wrist!=WATER_OPEN || (id!=WATER_ZERO && id!=WATER_PAIR) ||
       b->elapsed<2.6f || b->elapsed>=4.8f || b->count!=10 || w->count<4 ||
       m->unified.ramp<1 || m->depth_rejected || m->depth_rejections ||
       b->stamp[9]<=b->stamp[8] || b->stamp[9]-b->stamp[0]>1.25f ||
       m->depth_sample_ms<w->sample_ms[0]+280 ||
       fabsf(m->body_rpy_deg[1])>=15 ||
       target>=.95f*hi)return 0;
    float sag=fminf(m->depth_error_m,b->dz)+.65f*fminf(0,b->vz)-.030f;
    float blend=unified_clip(fminf(b->elapsed-2.6f,4.8f-b->elapsed)/.4f,0,1);
    /* Leave at least 5% model headroom and spend at most half the remainder. */
    return fminf(.5f*(.95f*hi-target),blend*unified_clip(sag,0,.014f));
}

/* R66-specific strict envelope. Use the common sensor transforms, trajectory
 * and installed PWM calibration; reject rather than clip any output. */
static inline const char *water_advance(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        uint64_t now,bool fresh,const double q[4],const double gyro[3])
{
    const motion_config_t *c=&m->config;
    unified_state_t *s=&m->unified;
    r66_closed_t *b=&w->depth;
    bool trial=water_trial(r->id);
    if(!water_profile(r->id) || !m->active || !w->session || m->session_id!=w->session ||
       now<=m->updated_ms || !water_config(c))return "water_session";
    if(now-m->updated_ms>(trial?MOTION_IMU_MAX_MS:20))return "water_timing";
    const water_task_t *t=&r->task;
    bool tuned=t->enabled;
    if(tuned && (!water_task_allowed(t,r->id,r->wrist,r->weight_mn,r->w4_extra_um) ||
       t->max_hz!=c->unified_frequency_max_hz))return "water_task";
    float amplitude=tuned?t->a_deg:water_amplitude(r->wrist,r->id);
    float flap=tuned?t->b_deg:40;
    float min_hz=tuned?t->min_hz:.8f,max_hz=tuned?t->max_hz:YAW_K_MAX_HZ;
    float forward_scale=tuned?t->forward_pct*.01f:1;
    if(!amplitude || r->wrist!=w->wrist)return "water_wrist";
    /* Don't jump to a later point of the stroke after a delayed scheduler tick. */
    float dt=fminf(.020f,(now-m->updated_ms)*.001f);
    m->imu_valid=fresh && motion_body(c,q,gyro,m->body_rpy_deg,m->body_rate_dps);
    if(!m->imu_valid || !m->heading_valid || !m->depth_valid ||
       !isfinite(m->depth_error_m) || !isfinite(m->depth_rate_mps))return "water_sensor";
    if(m->depth_rejected){
        /* Ordinary tasks use age since the last accepted pressure conversion.
         * Identification still needs consecutive good frames. */
        if(!m->depth_raw_ms || (!tuned && w->rejected_ms && m->depth_raw_ms!=w->rejected_ms) ||
           r->id==WATER_PAIR || r->id==WATER_ZERO)return "water_sensor";
        w->rejected_ms=m->depth_raw_ms;
    }else w->rejected_ms=0;
    m->yaw_error_deg=motion_wrap_deg(m->target_yaw_deg-m->body_rpy_deg[2]);
    float rate=unified_heading_rate_dps(m->body_rpy_deg,m->body_rate_dps);
    bool forward=r->id==WATER_FORWARD,lock=water_heading(r->id);
    if(!isfinite(rate) || !isfinite(m->yaw_error_deg) || (!trial && fabsf(rate)>=249))return "water_rate";
    if(!water_velocity(w,m,now) && (!trial || !isfinite(m->depth_rate_mps)))return "water_heave";
    /* Excursions are experiment observations, not invalid measurements. */
    unsigned excursion=0;
    if(fabsf(m->body_rpy_deg[1])>=20)excursion|=WATER_PITCH_EXCURSION;
    if(fabsf(m->depth_error_m)>.08f)excursion|=WATER_DEPTH_EXCURSION;
    if(fabsf(m->depth_rate_mps)>.10f)excursion|=WATER_HEAVE_EXCURSION;
    if(fabsf(m->yaw_error_deg)>((forward || lock)?30:60))excursion|=WATER_COURSE_EXCURSION;
    if(!trial){
        if(excursion&WATER_PITCH_EXCURSION)return "water_pitch";
        if(excursion&WATER_DEPTH_EXCURSION)return "water_depth";
        if(excursion&WATER_HEAVE_EXCURSION)return "water_heave";
        if(excursion&WATER_COURSE_EXCURSION)return "water_course";
    }
    if(!s->initialized){
        unified_reset(s,c);s->initialized=true;
        memset(s->q,0,sizeof s->q);
        s->q[U_F]=b->hz_goal=tuned?t->start_hz:1;
        s->q[U_W]=forward?forward_scale*water_warp(r->wrist,b->hz_goal):0;
        s->q[U_A]=amplitude;s->q[U_AP]=-30;s->q[U_B]=flap;
    }
    b->elapsed+=dt;
    if(r->id==WATER_DIRECT){
        if(!tuned && !water_direct_preset(r->wrist,r->weight_mn,r->w4_extra_um))return "water_clearance";
        w->locked=true;
        /* An external disturbance can hold yaw against the fins for many
         * beats. No response fit or stall classifier in direct PD control. */
        r->effective=WATER_DIRECT_SCALE_DPS;
    }else if(lock){
        if(!r->source_session || !motion_range(r->gain,6,60) ||
           !motion_range(r->reference_hz,.8f,YAW_K_MAX_HZ))return "water_yaw_lost";
        bool local=fabsf(s->q[U_F]-r->reference_hz)<=.15f;
        if(w->locked && !local)return "water_yaw_band";
        if(!w->locked){
            /* Let a transient depth correction settle before engaging yaw. */
            bool weak=w->wrist==WATER_OPEN && w->support_low;
            bool ready=local && b->elapsed>=3.5f && !m->depth_rejected &&
                       (!weak || fabsf(b->hz_goal-r->reference_hz)<=.15f);
            if(!ready)w->local_since_ms=0;
            else if(!w->local_since_ms)w->local_since_ms=now;
            if(now-m->started_ms>7000)return "water_yaw_band";
            if(ready && (!weak || now-w->local_since_ms>=500))w->locked=true;
            if(!w->locked && now-m->started_ms>=7000)return "water_yaw_band";
        }
    }
    if(!w->gyro_clip_ms)s->filtered_yaw_rate_dps+=dt/(.15f+dt)*(rate-s->filtered_yaw_rate_dps);
    b->next-=dt*s->q[U_F];
    if(b->next<=0){
        b->next+=.1f;
        float interval=b->elapsed-b->last_sample;b->last_sample=b->elapsed;
        float stamp=((int64_t)m->depth_sample_ms-(int64_t)m->started_ms)*.001f;
        float pressure_dt=b->count?stamp-b->stamp[b->count-1]:0;
        bool fresh_pressure=!m->depth_rejected && (!b->count || pressure_dt>0);
        if(fresh_pressure)r66_pressure(b,m->depth_error_m,stamp);
        s->flags=0;
        float level=r->id==WATER_PAIR && s->probe_active?s->probe_level:0;
        if(lock && w->locked){
            float g=r->effective;
            float error=m->yaw_error_deg;
            /* At the antipode, avoid reversing every tick on wraparound noise. */
            if(direct && fabsf(error)>175 && error*s->yaw_cycle.target_dps<0)error=-error;
            /* Faster small-error recovery, with the same rate and actuator limits. */
            s->yaw_cycle.target_dps=unified_clip((direct?.90f:.60f)*error,-g,g);
            float raw=(1.35f*s->yaw_cycle.target_dps-.35f*s->filtered_yaw_rate_dps-r->bias)/g;
            float limit=1;
            if(tuned){
                raw=t->yaw_kp*m->yaw_error_deg-t->yaw_kd*s->filtered_yaw_rate_dps;
                limit=t->yaw_pct*.01f;
            }
            level=unified_clip(raw,-limit,limit);
            if(level!=raw)s->flags|=U_YAW_RESIDUAL;
            s->yaw_cycle.command=level;
        }
        b->demand=YAW_K_DRIVE*level;
        /* Use the accepted short pressure window while the amplitude ramp
         * distorts a whole-beat fit. Blend back to reject cyclic loads. */
        float early=m->depth_rejected?0:unified_clip((4.f-b->elapsed)*.5f,0,1);
        float z=b->dz+early*(m->depth_error_m-b->dz);
        float v=b->vz+early*(m->depth_rate_mps-b->vz);
        if(w->wrist==WATER_FOLDED){
            /* Ease in the depth loop across the amplitude ramp. Near the
             * lower frequency bound, attenuate within-beat heave ripple. */
            float near=unified_clip((.030f-fabsf(z))/.015f,0,1);
            float start=1-.35f*unified_clip((1.4f-b->elapsed)/.4f,0,1)*
                        unified_clip((.028f-v)/.014f,0,1)*near;
            float low=near*unified_clip((.96f-s->q[U_F])/.09f,0,1)*
                      unified_clip((b->elapsed-1.8f)/.4f,0,1);
            z*=start*(1-.35f*low);
            v*=start*(1-.50f*low);
        }
        float prior=c->unified_net_weight_n;
        float net=prior+(tuned?t->depth_kp:WATER_KP)*z+(tuned?t->depth_kd:WATER_KD)*v;
        float target=net+s->depth_integral_force;
        float lo=.001f*water_lift_mn(forward,min_hz,b->demand);
        float hi=.001f*water_lift_mn(forward,max_hz,b->demand);
        bool integrate=!m->depth_rejected;
        if(w->wrist==WATER_FOLDED){
            /* Do not learn twice from a held depth conversion. */
            integrate=fresh_pressure && pressure_dt<=.2005f;
            interval=pressure_dt;
            if(integrate){
                float correction=water_start_trim(w,m,interval,target,lo,hi);
                s->depth_integral_force-=correction;
                target-=correction;
            }
        }else{
            if(fresh_pressure)water_support_observe(w,m,pressure_dt);
            if(w->support_low){
                s->flags|=WATER_SUPPORT_LOW;
                integrate=fresh_pressure && pressure_dt<=.2005f;
                interval=pressure_dt;
                s->depth_integral_force=fminf(s->depth_integral_force,.50f*prior);
                target=water_support_target(net,prior,s->depth_integral_force);
                if(integrate){
                    float correction=water_open_trim(w,m,interval,target,lo,hi);
                    s->depth_integral_force+=correction;
                    if(correction>0)target=water_support_target(net,prior,s->depth_integral_force);
                }
            }
        }
        float recovery=water_recover(w,m,r->id,target,hi);
        if(recovery>0){
            target+=recovery;
            s->flags|=WATER_BASELINE_RECOVERY;
        }
        if(target<lo || target>hi)s->flags|=U_FORCE_LIMITED|U_DEPTH_RESIDUAL;
        if(trial && (excursion || m->depth_rejected || !fresh_pressure))integrate=false;
        if(integrate && b->count==10 && s->ramp>=1 && (target<hi || b->dz<0) && (target>lo || b->dz>0))
            s->depth_integral_force=unified_clip(s->depth_integral_force+
                (tuned?t->depth_ki:WATER_KI)*interval*unified_clip(b->dz,-.045f,.045f),-.040f,.040f);
        if(w->support_low)s->depth_integral_force=fminf(s->depth_integral_force,.50f*prior);
        r->trim_n=s->depth_integral_force;
        b->hz_goal=unified_clip(water_hz(forward,1000*target,b->demand),min_hz,max_hz);
        s->target[2]=target;
        ++s->allocations;
    }
    s->flags=(s->flags&~WATER_EXCURSIONS)|excursion;
    if(w->gyro_clip_ms)s->flags|=U_IMU_HELD;
    else s->flags&=~U_IMU_HELD;
    if(tuned && (amplitude!=water_amplitude(r->wrist,r->id) || flap!=40 ||
       (forward && t->forward_pct!=100)))s->flags|=U_MODEL_EXTRAPOLATED;
    b->drive+=unified_clip(b->demand-b->drive,-2.5f*dt,2.5f*dt);
    s->q[U_F]+=unified_clip(b->hz_goal-s->q[U_F],-.5f*dt,.5f*dt);
    if(!motion_range(s->q[U_F],min_hz,max_hz))return "water_frequency";
    /* The slew may cross the local pair's validity boundary on this tick. */
    if(r->id==WATER_LOCK && w->locked && fabsf(s->q[U_F]-r->reference_hz)>.15f)return "water_yaw_band";
    if(forward)s->q[U_W]=forward_scale*water_warp(r->wrist,s->q[U_F]);
    s->q[U_EQ]=YAW_K_EQ_DEG*(b->drive/YAW_K_DRIVE);s->q[U_DW]=YAW_K_DW*(b->drive/YAW_K_DRIVE);
    s->phase=fmodf(s->phase+2*MOTION_PI*s->q[U_F]*dt,2*MOTION_PI);
    s->ramp=fminf(1,b->elapsed/.75f);s->last_dt=dt;
    if(s->ramp<1)s->flags|=U_STARTING;
    unified_angles(s->q,s->phase,s->angles_deg);
    if(!water_angles_allowed(r->wrist,s->angles_deg) ||
       s->q[U_A]!=amplitude || s->q[U_B]!=flap ||
       !motion_range(fabsf(b->drive),0,YAW_K_DRIVE))return "water_clearance";
    uint16_t pulses[5]={0};
    pulses[2]=(uint16_t)lroundf(m->output_us[2]);
    for(unsigned i=0;i<4;++i){
        unsigned ch=c->channel[i];
        float scale=c->pwm_half_span_us[i]/(i%2?c->flap_total_deg*.5f:90.f);
        float logical=s->ramp*s->angles_deg[i]*scale;
        float step=scale*460*dt;
        if(trial && isfinite(logical) && fabsf(logical-m->logical_us[i])>step){
            logical=m->logical_us[i]+copysignf(step,logical-m->logical_us[i]);
            s->flags|=U_PWM_CLIPPED;
        }
        float pulse=c->center_us[ch]+c->trim_us[ch]+c->direction[i]*logical;
        if(!motion_range(pulse,c->min_us[ch],c->max_us[ch]) ||
           fabsf(logical)>c->pwm_half_span_us[i] ||
           fabsf(logical-m->logical_us[i])>step+.0001f)return "water_pwm_limit";
        m->logical_us[i]=logical;m->output_us[ch]=pulse;
        pulses[ch]=(uint16_t)lroundf(pulse);
    }
    if(!water_pulses_allowed(r->wrist,c,pulses))return "water_clearance";
    s->wrench[2]=.001f*water_lift_mn(forward,s->q[U_F],b->drive);
    s->residual[2]=s->target[2]-s->wrench[2];
    m->saturated=(s->flags&(U_FORCE_LIMITED|U_YAW_RESIDUAL|U_PWM_CLIPPED))!=0;
    m->current_frequency_hz=s->q[U_F];m->phase_rad=s->phase;m->ramp=s->ramp;
    m->updated_ms=now;++m->ticks;
    return NULL;
}
