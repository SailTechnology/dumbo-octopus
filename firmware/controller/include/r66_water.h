#pragma once
#include "r66_closed.h"
#include "yaw_probe.h"
#include "water_task.h"
#include "r66_coord_adaptive.h"
#include "r66_plant.h"

/* Private finite-session state. Nothing in this header is an NVS parameter. */
#define WATER_PROTOCOL "r66_wrist_k4b"
#define WATER_SUPPORT_LOW       (1u<<16)
#define WATER_BASELINE_RECOVERY (1u<<17)
/* Bit 31 is carried unchanged by DML1, independent of the pressure warnings. */
#define WATER_GRASP_W480 (1u<<31)
#define WATER_KP .68f
#define WATER_KD .95f
#define WATER_KI .13f
#define WATER_RETURN_MS 300u
#define WATER_CLEARANCE_SHA256 "c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550"
#define WATER_DIRECT_WEIGHT_MN 70u
/* Control normalization for direct PD, never a measured response. */
#define WATER_DIRECT_SCALE_DPS 15.f
enum { WATER_HOLD=10, WATER_FORWARD, WATER_PAIR, WATER_LOCK, WATER_ZERO, WATER_DIRECT, WATER_COORD };
#define WATER_COORD_ID "r66-coord-v1"
static inline bool water_trial(unsigned id)
{ return id==WATER_HOLD || id==WATER_FORWARD || id==WATER_DIRECT || id==WATER_COORD; }
typedef struct {
    unsigned id, wrist, weight_mn, w4_extra_um, updates, beats, source_session, session, plan_id;
    float anchor, reference_hz, lag, gain, effective, bias, trim_n, model_support;
    float lift_confidence, yaw_confidence;
    unsigned lift_updates, trim_updates;
    const char *wrist_phase;
    bool grasp_cue;
    bool grasp_w480_active;
    unsigned wrist_strokes, wrist_pwm_us;
    float wrist_trim_mn;
    unsigned wrist_close_ms, wrist_cycle_ms;
    float wrist_stroke_pct; /* Latched command for the current / most recent stroke. */
    bool network; /* Board-selected controller, never a task option. */
    water_task_t task;
} water_result_t;
#include "r66_online.h"
#include "r66_wrist_front.h"
#include "r66_grasp.h"
typedef struct {
    r66_closed_t depth;
    wrist_front_t front;
    grasp_work_t grasp;
    water_online_t online;
    r66_coord_adaptive_t adaptive;
    const r66_plant_t *plant;
    float coord_limit_deg;
    bool beat_end,combined,transient,wrist_assist;
    float effort_scale,capacity_error,capacity_gait[UQ_COUNT];
    uint32_t session, wrist, w4_extra_um;
    uint64_t sample_ms[10], rejected_ms, local_since_ms, gyro_clip_ms;
    float z[10];
    unsigned count;
    float phase, filtered, sum, rotation, duration, heading;
    bool open, dirty, locked, support_low;
    bool maneuver_turn;
    float maneuver_floor, maneuver_forward;
    float turn_target_s, turn_assist;
    bool strong_beat;
    unsigned sinking;
    int correction;
    unsigned unresponsive;
    float x[10], y[10];
} water_work_t;

static inline bool water_profile(unsigned id)
{ return id>=WATER_HOLD && id<=WATER_COORD; }

static inline bool water_heading(unsigned id)
{ return id==WATER_LOCK || id==WATER_DIRECT || id==WATER_COORD; }

static inline bool water_direct_preset(unsigned wrist,unsigned weight_mn,unsigned extra_um)
{ return wrist==WATER_OPEN && weight_mn==WATER_DIRECT_WEIGHT_MN && extra_um==WATER_W4_EXTRA_MAX_UM; }

static inline float water_amplitude(unsigned wrist,unsigned id)
{
    float a=water_a_limit(wrist,false);
    if(!a || !water_profile(id) || id==WATER_COORD)return 0;
    return a-(id==WATER_HOLD || id==WATER_FORWARD?2.5f:YAW_K_EQ_DEG);
}

static inline bool water_task_allowed(const water_task_t *t,unsigned id,unsigned wrist,
                                      unsigned weight_mn,unsigned extra_um)
{
    const r66_plant_t *p=r66_plant(wrist);
    if(!water_trial(id) || !t || !water_task_valid(t) || !p || extra_um!=p->extra_um ||
       weight_mn<20 || weight_mn>150)return false;
    if(t->c5)return wrist==WATER_OPEN && (!t->wrist_assist || id==WATER_COORD) &&
        (id==WATER_COORD || t->forward_pct>=1) &&
        ((id!=WATER_DIRECT && id!=WATER_COORD) || t->yaw_kp>0);
    if(t->maneuver && id!=WATER_DIRECT && id!=WATER_COORD)return false;
    if(t->fast_stroke && wrist!=WATER_OPEN)return false;
    if(water_wrist_active(t) && (id!=WATER_COORD || wrist!=WATER_OPEN || t->forward_pct!=0 ||
       t->b_deg!=40 || t->maneuver || t->fast_stroke))return false;
    if(id==WATER_COORD)
        return t->yaw_kp>0 && t->a_deg>=30 && t->b_deg>=30 &&
            (t->forward_pct>=1 || (t->forward_pct==0 && t->b_deg==40));
    return t->forward_pct>=1 &&
        ((wrist==WATER_OPEN && id!=WATER_FORWARD) || t->a_deg<=water_amplitude(wrist,id)) &&
        (id==WATER_FORWARD || (t->a_deg>=30 && t->b_deg==40)) &&
        (id!=WATER_DIRECT || t->yaw_kp>0);
}

/* The rigid continuous-angle proof includes 5 degrees of tracking error
 * and 0.25 degrees for quantization. It does not certify the soft membrane. */
static inline bool water_angles_within(float a,const float angles[4])
{
    if(!(a>0) || !isfinite(a))return false;
    for(unsigned i=0;i<4;++i)
        if(!motion_range(fabsf(angles[i]),0,i%2?40:a))return false;
    return true;
}

/* D8 nominal rigid box, fixed open only. No loaded tracking allowance. */
static inline bool water_c5_angles(const float angles[4])
{
    for(unsigned i=0;i<4;i++)
        if(!motion_range(fabsf(angles[i]),0,C5_MAX_DEG))return false;
    return true;
}

static inline bool water_c5_pulses(const motion_config_t *c,const uint16_t us[5])
{
    static const unsigned ch[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){
        int diff=(int)us[ch[i]]-1500, limit=i%2?915:610;
        if(diff>limit || diff< -limit)return false;
    }
    return us[2]==C5_OPEN_US && c->min_us[2]<=C5_OPEN_US && c->max_us[2]>=C5_OPEN_US;
}

static inline bool water_angles_allowed(unsigned wrist,bool online,const float angles[4])
{ return water_angles_within(water_a_limit(wrist,online),angles); }

/* Back-check the integer pulses, including the fifth channel, before any
 * write. Only the rounding allowance is consumed here, not tracking margin. */
static inline bool water_fin_pulses_within(float a,const uint16_t us[5])
{
    if(!(a>0) || !isfinite(a))return false;
    static const unsigned ch[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){
        float deg=fabsf((float)us[ch[i]]-1500)*(i%2?.06f:.09f);
        if(deg>(i%2?40:a)+.05f)return false;
    }
    return true;
}

static inline bool water_pulses_within(float a,const motion_config_t *c,const uint16_t us[5])
{ return us[2]==lroundf(c->center_us[2]+c->trim_us[2]) && water_fin_pulses_within(a,us); }

static inline bool water_pulses_allowed(unsigned wrist,bool online,const motion_config_t *c,const uint16_t us[5])
{ return water_pulses_within(water_a_limit(wrist,online),c,us); }

static inline void water_gains(motion_config_t *c,const water_task_t *task)
{
    c->frequency_hz=task?task->start_hz:1;
    c->unified_frequency_max_hz=task?task->max_hz:YAW_K_MAX_HZ;
    c->unified_depth_kp=task?task->depth_kp:WATER_KP;
    c->unified_depth_ki=task?task->depth_ki:WATER_KI;
    c->unified_depth_kd=task?task->depth_kd:WATER_KD;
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

#include "r66_identification.h"
#include "r66_feedback.h"
#include "r66_maneuver_model.h"

static inline float water_eq_unit(const water_task_t *t)
{ return t->maneuver?WATER_M_EQ:YAW_K_EQ_DEG; }

#include "r66_coord.h"
#include "r66_maneuver.h"
#include "r66_pilot9.h"

static inline const char *water_output(water_result_t *r,motion_snapshot_t *m,float dt,float limit)
{
    const water_task_t *t=&r->task;
    unified_state_t *s=&m->unified;
    const motion_config_t *c=&m->config;
    bool coord=r->network || r->id==WATER_COORD;
    bool winch=water_wrist_active(t),trial=water_trial(r->id);
    uint16_t pulses[5]={0};
    pulses[2]=winch?(uint16_t)r->wrist_pwm_us:(uint16_t)lroundf(m->output_us[2]);
    for(unsigned i=0;i<4;++i){
        unsigned ch=c->channel[i];
        float scale=c->pwm_half_span_us[i]/(i%2?c->flap_total_deg*.5f:90.f);
        float logical=s->ramp*s->angles_deg[i]*scale;
        float step=scale*water_step_dps(t)*dt;
        if(coord || t->maneuver)step=floorf(step);
        if(trial && isfinite(logical) && fabsf(logical-m->logical_us[i])>step){
            logical=m->logical_us[i]+copysignf(step,logical-m->logical_us[i]);
            s->flags|=U_PWM_CLIPPED;
        }
        float pulse=c->center_us[ch]+c->trim_us[ch]+c->direction[i]*logical;
        if(!motion_range(pulse,c->min_us[ch],c->max_us[ch]) ||
           fabsf(logical)>c->pwm_half_span_us[i] ||
           fabsf(logical-m->logical_us[i])>step+.0001f)return "water_pwm_limit";
        float previous_us=(coord || t->maneuver)?roundf(m->output_us[ch]):0;
        pulses[ch]=(uint16_t)lroundf(pulse);
        if((coord || t->maneuver) && fabsf((float)pulses[ch]-previous_us)>step)return "water_pwm_limit";
        m->logical_us[i]=logical;m->output_us[ch]=pulse;
    }
    if(winch && !(t->c5 && limit==C5_MAX_DEG)){
        if(!water_fin_pulses_within(limit,pulses) || pulses[2]<500 || pulses[2]>2500 ||
           pulses[2]<c->min_us[2] || pulses[2]>c->max_us[2])return "water_clearance";
        m->output_us[2]=pulses[2];
    }else if(t->c5?!water_c5_pulses(c,pulses):!water_pulses_within(limit,c,pulses))return "water_clearance";
    return NULL;
}

static inline const char *water_tick_complete(motion_snapshot_t *m,uint64_t now,bool wide)
{
    unified_state_t *s=&m->unified;
    unsigned limits=U_FORCE_LIMITED|U_YAW_RESIDUAL|U_PWM_CLIPPED;
    if(wide)limits|=U_DEPTH_RESIDUAL|U_FORWARD_RESIDUAL;
    m->saturated=(s->flags&limits)!=0;
    m->current_frequency_hz=s->q[U_F];m->phase_rad=s->phase;m->ramp=s->ramp;
    m->updated_ms=now;++m->ticks;
    return NULL;
}

/* R66-specific strict envelope. Use the common sensor transforms, trajectory
 * and installed PWM calibration; reject rather than clip any output. */
static inline const char *water_advance_core(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        uint64_t now,bool fresh,const double q[4],const double gyro[3],const r66_plant_view_t *view,
        bool assist)
{
    const motion_config_t *c=&m->config;
    unified_state_t *s=&m->unified;
    r66_closed_t *b=&w->depth;
    bool trial=water_trial(r->id);
    if(!water_profile(r->id) || !m->active || !w->session || m->session_id!=w->session ||
       now<=m->updated_ms || !water_config(c))return "water_session";
    if(now-m->updated_ms>(trial?MOTION_IMU_MAX_MS:20))return "water_timing";
    const water_task_t *t=&r->task;
    bool tuned=t->enabled,online=tuned && r->plan_id;
    bool coord=r->id==WATER_COORD;
    if(t->fast_stroke?(!online || !t->maneuver):(t->stroke_ratio || t->lift_ratio))return "water_task";
    if(t->maneuver && (!online || (r->id!=WATER_DIRECT && !coord)))return "water_task";
    if(coord && !online)return "water_task";
    bool expanded=online && r->id!=WATER_FORWARD;
    if(tuned && (!water_task_allowed(t,r->id,r->wrist,r->weight_mn,r->w4_extra_um) ||
       t->max_hz!=c->unified_frequency_max_hz))return "water_task";
    float amplitude=tuned?t->a_deg:water_amplitude(r->wrist,r->id);
    if(!online && amplitude>water_amplitude(r->wrist,r->id))return "water_task";
    float flap=tuned?t->b_deg:40;
    float min_hz=tuned?t->min_hz:.8f,max_hz=tuned?t->max_hz:YAW_K_MAX_HZ;
    float forward_scale=tuned?t->forward_pct*.01f:1;
    if(!amplitude || r->wrist!=w->wrist)return "water_wrist";
    /* The older host preview supplies synthetic feedback. The board path
     * uses the one open prior and a fixed swept envelope, even between beats. */
    bool winch=water_wrist_active(t);
    if(winch && (view || !online))return "water_task";
    if(assist){
        if(!coord || !view || view->endpoint!=WATER_OPEN || w->wrist!=WATER_OPEN ||
           t->fast_stroke)return "water_task";
    }else if(view && (!coord || t->maneuver))return "water_task";
    bool assisted=assist || winch;
    if(!r->network && coord && s->initialized && (!w->plant || w->combined!=(view!=NULL) ||
       w->wrist_assist!=assisted || (!view && w->plant->wrist!=w->wrist)))return "water_wrist";
    if(r->w4_extra_um!=w->w4_extra_um)return "water_clearance";
    if(t->c5 && (!online || !r->network || view || assist || t->wrist_grasp || r->wrist!=WATER_OPEN))
        return "water_task";
    float limit=t->c5?C5_MAX_DEG:water_a_limit(r->wrist,expanded);
    if(winch){
        /* The wide box is only available while fully open and at rest. */
        bool open=t->c5 && now>=m->started_ms+1000u*t->wrist_delay_s &&
            w->front.fin_only && w->front.stage==WR_READY &&
            !w->front.position && r->wrist_pwm_us==C5_OPEN_US;
        if(!open){
            limit=fminf(limit,WRIST_SWEEP_DEG);
            flap=fminf(flap,40);
        }
    }
    if(view){
        const r66_plant_t *p=r66_plant(view->endpoint);
        if(!p || (!s->initialized && p->wrist!=w->wrist) ||
           !motion_range(view->limit_deg,30,p->online_a_deg))return "water_clearance";
        limit=view->limit_deg;
    }
    /* Don't jump to a later point of the stroke after a delayed scheduler tick. */
    float dt=fminf(.020f,(now-m->updated_ms)*.001f);
    m->imu_valid=fresh && motion_body(c,q,gyro,m->body_rpy_deg,m->body_rate_dps);
    if(!m->imu_valid || !m->heading_valid || !m->depth_valid ||
       !isfinite(m->depth_error_m) || !isfinite(m->depth_rate_mps))return "water_sensor";
    if(m->depth_rejected){
        /* Ordinary tasks use age since the last accepted pressure conversion.
         * Identification still needs consecutive good frames. */
        if(!m->depth_raw_ms || (!trial && w->rejected_ms && m->depth_raw_ms!=w->rejected_ms) ||
           r->id==WATER_PAIR || r->id==WATER_ZERO)return "water_sensor";
        w->rejected_ms=m->depth_raw_ms;
    }else w->rejected_ms=0;
    m->yaw_error_deg=motion_wrap_deg(m->target_yaw_deg-m->body_rpy_deg[2]);
    float rate=unified_heading_rate_dps(m->body_rpy_deg,m->body_rate_dps);
    bool forward=r->id==WATER_FORWARD;
    if(!isfinite(rate) || !isfinite(m->yaw_error_deg) || (!trial && fabsf(rate)>=249))return "water_rate";
    if(!water_velocity(w,m,now) && (!trial || !isfinite(m->depth_rate_mps)))return "water_heave";
    if(!s->initialized){
        unified_reset(s,c);s->initialized=true;
        memset(s->q,0,sizeof s->q);
        s->q[U_F]=b->hz_goal=tuned?t->start_hz:1;
        if(!r->network){
            s->q[U_W]=forward?forward_scale*water_warp(r->wrist,b->hz_goal):0;
            s->q[U_A]=amplitude;s->q[U_AP]=-30;s->q[U_B]=flap;
        }
    }
    if(r->network){
        if(!trial || view || assist)return "water_task";
        if(s->allocations && fabsf(s->q[U_A])+fabsf(s->q[U_RB])+fabsf(s->q[U_EQ])>limit)
            return "water_clearance";
        /* Command narrow gaits first. The PWM slew limiter may still need
         * several ticks in the open box. A new pull cannot begin until both
         * the gait and the rounded, rate-limited outputs are inside. */
        bool narrow=t->c5 && t->wrist_assist && w->front.narrowing;
        if(!pilot9_step(w,r,m,now,dt,rate,narrow?WRIST_SWEEP_DEG:limit,amplitude,
                        narrow?fminf(flap,40):flap,min_hz,max_hz))
            return "water_network";
        const char *error=water_output(r,m,dt,limit);
        if(!error && narrow && w->front.narrowing && w->front.stage==WR_READY &&
           r->wrist_pwm_us==C5_OPEN_US){
            uint16_t us[5];
            for(unsigned i=0;i<5;i++)us[i]=(uint16_t)lroundf(m->output_us[i]);
            if(water_fin_pulses_within(WRIST_SWEEP_DEG,us)){
                w->front.narrowing=w->front.fin_only=false;
                w->front.deep_last_ms=w->front.deep_since_ms=0;
                w->depth.next=0;
            }
        }
        return error?error:water_tick_complete(m,now,t->c5);
    }
    if(t->wrist_grasp)return "water_task";
    if(coord || t->maneuver){
        const r66_plant_t *p=r66_plant(view?view->endpoint:w->wrist);
        if(t->wrist_assist)wrist_assist_update(&w->front,r,m,now,dt);
        /* Variable pulls can hover at the demand threshold. During prepare
         * S2 has not moved; keep collecting full fin beats until contraction. */
        bool moving=t->wrist_assist?wrist_transient(&w->front,t):view && view->transient;
        if(!w->plant || w->plant->prior!=p->prior || moving!=w->transient){
            if(w->plant && assisted){
                /* Same installation after a pulse. Flush partial beats and
                 * regression windows, retaining the last qualified gains. */
                w->adaptive=(r66_coord_adaptive_t){.estimate=w->adaptive.estimate};
                w->capacity_error=0;
                memset(w->capacity_gait,0,sizeof w->capacity_gait);
                w->depth.next=0;
            }else if(w->plant)water_coord_rebase(w,r,m);
            w->plant=p;
            w->effort_scale=water_coord_scale(w->plant);
            if(!(w->effort_scale>0))return "water_allocator";
        }
        w->combined=view!=NULL;
        w->wrist_assist=assisted;
        w->transient=moving;
        w->coord_limit_deg=limit;
    }
    b->elapsed+=dt;
    if(!trial){
        const char *failure=water_identify(w,r,m,now,dt,rate);
        if(failure)return failure;
    }else if(r->id==WATER_DIRECT || coord){
        if(!tuned && !water_direct_preset(r->wrist,r->weight_mn,r->w4_extra_um))return "water_clearance";
        w->locked=true;
        if(!online || !r->effective)r->effective=WATER_DIRECT_SCALE_DPS;
    }
    if(!w->gyro_clip_ms)s->filtered_yaw_rate_dps+=dt/(.15f+dt)*(rate-s->filtered_yaw_rate_dps);
    b->next-=dt*(winch?1:s->q[U_F]);
    if(b->next<=0){
        b->next+=winch?.020f:.1f;
        s->flags=0;
        b->demand=YAW_K_DRIVE*(t->maneuver?water_maneuver_demand(w,r,m):
                               water_yaw_demand(r,m,w->locked));
        water_depth_demand(w,r,m,min_hz,max_hz);
        if(t->maneuver){
            if(!water_maneuver_allocate(w,r,m))return "water_allocator";
        }else if(coord && !water_coord_allocate(w,t,m))return "water_allocator";
        ++s->allocations;
    }
    if(w->gyro_clip_ms)s->flags|=U_IMU_HELD;
    else s->flags&=~U_IMU_HELD;
    if(tuned && (amplitude!=water_amplitude(r->wrist,r->id) || flap!=40 ||
       (forward && t->forward_pct!=100)))s->flags|=U_MODEL_EXTRAPOLATED;
    if(coord || t->maneuver){
        if(!water_coord_slew(w,t,m,dt))return "water_allocator";
    }else{
        b->drive+=unified_clip(b->demand-b->drive,-2.5f*dt,2.5f*dt);
        s->q[U_F]+=unified_clip(b->hz_goal-s->q[U_F],-.5f*dt,.5f*dt);
        if(forward)s->q[U_W]=forward_scale*water_warp(r->wrist,s->q[U_F]);
        s->q[U_EQ]=YAW_K_EQ_DEG*(b->drive/YAW_K_DRIVE);s->q[U_DW]=YAW_K_DW*(b->drive/YAW_K_DRIVE);
        if(expanded)s->q[U_A]=fminf(amplitude,water_a_limit(r->wrist,true)-fabsf(s->q[U_EQ]));
    }
    if(!motion_range(s->q[U_F],min_hz,max_hz))return "water_frequency";
    /* The slew may cross the local pair's validity boundary on this tick. */
    if(r->id==WATER_LOCK && w->locked && fabsf(s->q[U_F]-r->reference_hz)>.15f)return "water_yaw_band";
    float previous_phase=s->phase;
    s->phase=fmodf(s->phase+2*MOTION_PI*s->q[U_F]*dt,2*MOTION_PI);
    s->ramp=fminf(1,b->elapsed/.75f);s->last_dt=dt;
    if(s->ramp<1)s->flags|=U_STARTING;
    unified_timed_angles(s->q,s->phase,s->angles_deg,t->stroke_ratio);
    if(!water_angles_within(limit,s->angles_deg) ||
       !motion_range(s->q[U_A],0,amplitude) || (coord?!motion_range(s->q[U_B],30,flap):s->q[U_B]!=flap) ||
       !motion_range(fabsf(b->drive),0,YAW_K_DRIVE))return "water_clearance";
    const char *error=water_output(r,m,dt,limit);
    if(error)return error;
    if(t->maneuver)water_maneuver_beat(w,m,rate,dt,s->phase<previous_phase);
    if((coord || t->maneuver) && !water_coord_observe(w,r,m))return "water_allocator";
    if(coord){
        w->beat_end=s->phase<previous_phase;
    }else{
        if(t->maneuver){
            w->online.beat.bad_depth|=w->maneuver_turn || w->maneuver_floor>b->hz_goal || s->q[U_AR] ||
                (s->flags&(U_FORCE_LIMITED|U_ALLOCATION_HELD));
            w->online.beat.bad_yaw|=w->maneuver_turn || s->yaw_cycle.lost;
        }
        if(online)water_online_step(&w->online,b,r,m,dt,rate,s->phase<previous_phase);
        if(!t->maneuver){
            s->wrench[2]=online?water_effort(s->q[U_F]):.001f*water_lift_mn(forward,s->q[U_F],b->drive);
            s->residual[2]=s->target[2]-s->wrench[2];
        }
    }
    return water_tick_complete(m,now,false);
}

static inline const char *water_advance_context(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        uint64_t now,bool fresh,const double q[4],const double gyro[3],const r66_plant_view_t *view)
{ return water_advance_core(w,r,m,now,fresh,q,gyro,view,false); }

/* Board entry. Only an explicitly uploaded wrist task drives S2. */
static inline const char *water_advance(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        uint64_t now,bool fresh,const double q[4],const double gyro[3])
{ return water_advance_context(w,r,m,now,fresh,q,gyro,NULL); }
