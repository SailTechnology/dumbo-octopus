#pragma once
#include "r66_wrist_coord.h"

/* V1 host only. The existing fin PID owns the steady balance. This
 * supervisor can only add finite empty-wrist strokes on the deep side. */
typedef struct {
    float enter_m,reset_m,brake_mps;
    unsigned confirm_ms,hold_ms,interval_ms,max_strokes;
} r66_wrist_depth_t;

static inline r66_wrist_depth_t r66_wrist_depth_defaults(void)
{
    return (r66_wrist_depth_t){.enter_m=.16f,.reset_m=.02f,.brake_mps=.025f,
        .confirm_ms=350,.hold_ms=150,.interval_ms=1500,.max_strokes=1};
}

/* Virtual actuator fixture only, never a servo calibration. */
static inline r66_wrist_profile_t r66_wrist_preview_profile(float close_ms,float open_ms)
{
    return (r66_wrist_profile_t){42,1000.f/close_ms,1000.f/open_ms,.01f,.20f,30,100,1200};
}

typedef struct {
    bool empty_confirmed,grip_requested,power_ok;
    uint64_t deadline_ms; /* Absolute stop time; zero for manual-stop sessions. */
} r66_wrist_permit_t;

typedef enum {
    WA_READY,WA_PREPARE,WA_CLOSE,WA_HOLD,WA_OPEN,WA_OBSERVE,WA_LOCKED,WA_FAULT
} r66_assist_phase_t;

enum {
    WA_PERMISSION=1u,WA_PRESSURE=2u,WA_STEERING=4u,WA_MOTION=8u,
    WA_TRAVEL=16u,WA_RISING=32u,WA_LIMIT=64u,WA_TIME=128u
};

typedef struct {
    r66_wrist_coord_t wrist;
    r66_wrist_depth_t tuning;
    r66_assist_phase_t phase;
    uint64_t first_ms,last_ms,swept_ms,held_ms,opened_ms;
    unsigned samples,blocks,pulses,burst;
    float observed_beats,stroke_error_m;
} r66_wrist_assist_t;

static inline bool r66_wrist_assist_configure(r66_wrist_assist_t *a,const water_work_t *w,
        const r66_wrist_profile_t *p,r66_wrist_depth_t t,uint64_t now)
{
    if(!a || !w || w->wrist!=WATER_OPEN || !p || p->close_per_s<=p->open_per_s ||
       !motion_range(t.enter_m,.03f,.30f) || !motion_range(t.reset_m,.005f,t.enter_m-.0099f) ||
       !motion_range(t.brake_mps,.005f,.08f) || t.confirm_ms<150 || t.confirm_ms>2000 ||
       t.hold_ms>1000 || t.interval_ms<200 || t.interval_ms>10000 ||
       !t.max_strokes || t.max_strokes>3)return false;
    r66_wrist_assist_t next={.tuning=t};
    if(!r66_wrist_begin(&next.wrist,w,p,now))return false;
    *a=next;
    return true;
}

static inline bool r66_wrist_assist_begin(r66_wrist_assist_t *a,const water_work_t *w,
        const r66_wrist_profile_t *p,uint64_t now)
{ return r66_wrist_assist_configure(a,w,p,r66_wrist_depth_defaults(),now); }

static inline unsigned r66_assist_blocks(const r66_wrist_assist_t *a,r66_wrist_permit_t permit,
        const water_work_t *w,const water_result_t *r,const motion_snapshot_t *m)
{
    const r66_wrist_profile_t *p=&a->wrist.profile;
    const r66_wrist_depth_t *t=&a->tuning;
    const unified_state_t *s=&m->unified;
    unsigned mask=0;
    if(!permit.empty_confirmed || permit.grip_requested || !permit.power_ok)mask|=WA_PERMISSION;
    if(m->depth_rejected || !m->depth_valid || !m->depth_sample_ms ||
       m->depth_sample_ms>m->updated_ms || m->updated_ms-m->depth_sample_ms>120 ||
       w->count<3 || w->sample_ms[w->count-1]-w->sample_ms[0]<150)mask|=WA_PRESSURE;
    if(w->maneuver_turn || s->yaw_cycle.lost || fabsf(m->yaw_error_deg)>=12 ||
       fabsf(unified_heading_rate_dps(m->body_rpy_deg,m->body_rate_dps))>=6 ||
       (s->flags&(WATER_M_BRAKE|WATER_M_REVERSE|WATER_M_BOOST)))mask|=WA_STEERING;
    if(s->ramp<1 || w->gyro_clip_ms || fabsf(m->body_rpy_deg[0])>=15 ||
       fabsf(m->body_rpy_deg[1])>=15 || (s->flags&(U_IMU_HELD|U_PWM_CLIPPED|U_ALLOCATION_HELD)))
        mask|=WA_MOTION;
    float preview=.25f+1/p->close_per_s+.001f*t->hold_ms;
    float rise=-preview*fminf(m->depth_rate_mps,0);
    if(!(m->depth_error_m>=t->enter_m && m->depth_m-rise>.080f))mask|=WA_TRAVEL;
    if(!(m->depth_rate_mps> -t->brake_mps && m->depth_error_m-rise>t->reset_m))mask|=WA_RISING;
    /* A retry requires measurable progress, even if a persistent error
     * would otherwise keep crossing the threshold with sensor noise. */
    if(a->burst && (a->burst>=t->max_strokes || a->stroke_error_m-m->depth_error_m<.010f ||
       !a->opened_ms || m->updated_ms-a->opened_ms<t->interval_ms))mask|=WA_LIMIT;
    /* Reserve preparation, two endpoint timeouts, both strokes and a beat. */
    float reserve=3*.001f*p->timeout_ms+1/p->close_per_s+1/p->open_per_s+
                  .001f*t->hold_ms+1/r->task.min_hz;
    if(permit.deadline_ms && (m->updated_ms>=permit.deadline_ms ||
       .001f*(permit.deadline_ms-m->updated_ms)<=reserve))mask|=WA_TIME;
    return mask;
}

/* Only count allocations with distinct accepted pressure conversions.
 * An intervening veto breaks the dwell even between two allocations. */
static inline bool r66_assist_confirm(r66_wrist_assist_t *a,bool good,bool allocated,uint64_t stamp)
{
    if(!good || stamp<a->last_ms || stamp-a->last_ms>180){
        a->samples=0;
        a->first_ms=a->last_ms=0;
    }
    if(!good || !allocated || stamp<=a->last_ms)return false;
    if(!a->samples)a->first_ms=stamp;
    a->last_ms=stamp;
    ++a->samples;
    return a->samples>=3 && stamp-a->first_ms>=a->tuning.confirm_ms;
}

static inline const char *r66_assist_step(r66_wrist_assist_t *a,r66_wrist_feedback_t f,
        const water_work_t *w,const motion_snapshot_t *m,bool allocated)
{
    r66_wrist_coord_t *c=&a->wrist;
    uint64_t now=m->updated_ms;
    if(a->phase>=WA_CLOSE && a->phase<=WA_OPEN){
        /* Once underway, never interpret an interlock as permission to
         * release an unknown load. Stop and require an explicit takeover. */
        if(a->blocks&WA_PERMISSION)return "wrist_interlock";
        if(!f.fins_clear)return "wrist_sweep";
    }
    switch(a->phase){
    case WA_READY:
        if(a->burst && a->blocks){
            a->phase=WA_LOCKED;
            a->samples=0;
            break;
        }
        if(r66_assist_confirm(a,!a->blocks && w->coord_limit_deg==water_a_limit(WATER_OPEN,true),
                              allocated,m->depth_sample_ms)){
            a->phase=WA_PREPARE;
            a->swept_ms=0;
            a->samples=0;
            f.fins_clear=false;
        }
        break;
    case WA_PREPARE:
        if(a->blocks)a->phase=a->burst?WA_LOCKED:WA_READY;
        /* Require new clearance and pressure AFTER issuing a swept-limit
         * fin tick, not an earlier observation from the wider envelope. */
        if(!a->swept_ms && w->coord_limit_deg==c->profile.swept_a_deg)a->swept_ms=now;
        if(!a->swept_ms || !allocated || f.sample_ms<=a->swept_ms ||
           m->depth_sample_ms<=a->swept_ms)f.fins_clear=false;
        break;
    case WA_HOLD:
        if(now-a->held_ms>=a->tuning.hold_ms)a->phase=WA_OPEN;
        break;
    case WA_OBSERVE:
        a->observed_beats+=m->unified.q[U_F]*m->unified.last_dt;
        if(a->observed_beats>=1)a->phase=WA_LOCKED;
        break;
    case WA_LOCKED: {
        bool balanced=now-a->opened_ms>=a->tuning.interval_ms &&
            !(a->blocks&(WA_PERMISSION|WA_PRESSURE|WA_MOTION|WA_STEERING|WA_TIME)) &&
            fabsf(m->depth_error_m)<=a->tuning.reset_m && fabsf(m->depth_rate_mps)<=.015f;
        if(r66_assist_confirm(a,balanced,allocated,m->depth_sample_ms)){
            a->burst=0;
            a->phase=WA_READY;
            a->samples=0;
        }else if(!a->blocks){
            a->phase=WA_READY;
            a->samples=0;
        }
        break;
    }
    case WA_CLOSE:case WA_OPEN:break;
    default:return "wrist_session";
    }
    bool close=a->phase==WA_PREPARE || a->phase==WA_CLOSE || a->phase==WA_HOLD;
    const char *err=r66_wrist_step(c,close?1.f:0.f,f,now);
    if(err)return err;
    if(a->phase==WA_PREPARE && c->command>0){
        a->phase=WA_CLOSE;
        a->stroke_error_m=m->depth_error_m;
        ++a->burst;
        ++a->pulses;
    }
    if(a->phase==WA_CLOSE && c->phase==WRIST_AT_END && c->view.endpoint==WATER_FOLDED){
        a->phase=WA_HOLD;
        a->held_ms=now;
    }
    if(a->phase==WA_OPEN && c->phase==WRIST_AT_END && c->view.endpoint==WATER_OPEN){
        a->phase=WA_OBSERVE;
        a->opened_ms=now;
        a->observed_beats=0;
    }
    /* Do not let even a confirmed short hold borrow folded clearance. */
    if(a->phase>=WA_CLOSE && a->phase<=WA_OPEN)c->view.limit_deg=c->profile.swept_a_deg;
    return NULL;
}

/* Evaluate current sensors and the fin allocation BEFORE deciding the
 * wrist command. A smaller limit is applied to the fins on the next tick;
 * r66_wrist_step cannot move until that limit is already in effect.
 * Commit once with water_coord_commit after a successful simulated write. */
static inline const char *r66_wrist_assist_advance(r66_wrist_assist_t *a,r66_wrist_permit_t permit,
        r66_wrist_feedback_t f,water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        uint64_t now,bool fresh,const double q[4],const double gyro[3])
{
    if(!a || !w || !m || !r || !a->wrist.session || a->phase==WA_FAULT)return "wrist_session";
    if(a->wrist.session!=w->session || a->wrist.tick_ms!=m->updated_ms){
        a->phase=WA_FAULT;
        return "wrist_session";
    }
    r66_plant_view_t view={WATER_OPEN,a->wrist.view.limit_deg,
                           a->phase>=WA_PREPARE && a->phase<=WA_OBSERVE};
    /* PC only: discard both candidate outputs together on any error. */
    water_work_t work=*w;
    water_result_t result=*r;
    motion_snapshot_t snapshot=*m;
    r66_wrist_assist_t next=*a;
    const char *err=water_advance_core(&work,&result,&snapshot,now,fresh,q,gyro,&view,true);
    if(!err){
        next.blocks=r66_assist_blocks(&next,permit,&work,&result,&snapshot);
        err=r66_assist_step(&next,f,&work,&snapshot,snapshot.unified.allocations!=m->unified.allocations);
    }
    if(err){
        a->phase=WA_FAULT;
        return err;
    }
    *w=work;*r=result;*m=snapshot;*a=next;
    return NULL;
}
