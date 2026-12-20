#pragma once
#include "r66_water.h"

/* PC controller path. Closure is a normalized stroke, not a pulse or angle.
 * The caller supplies the swept A bound (including B +/-40), actuator rates
 * and a time-stamped position/clearance observation. No hardware defaults. */
typedef struct {
    float swept_a_deg,close_per_s,open_per_s,tolerance,max_lag;
    unsigned max_age_ms,settle_ms,timeout_ms;
} r66_wrist_profile_t;

typedef struct {
    uint64_t sample_ms;
    float position;
    bool fins_clear;
} r66_wrist_feedback_t;

typedef enum { WRIST_AT_END, WRIST_PREPARE, WRIST_TRACK, WRIST_HOLD, WRIST_SETTLE } r66_wrist_phase_t;
typedef struct {
    r66_wrist_profile_t profile;
    r66_plant_view_t view;
    r66_wrist_phase_t phase;
    uint64_t tick_ms,sample_ms,settling_ms,waiting_ms;
    float command;
    unsigned session;
} r66_wrist_coord_t;

static inline bool r66_wrist_begin(r66_wrist_coord_t *c,const water_work_t *w,
                                   const r66_wrist_profile_t *p,uint64_t now)
{
    if(!c || !w || !p)return false;
    const r66_plant_t *end=r66_plant(w->wrist);
    float both=fminf(water_a_limit(WATER_OPEN,true),water_a_limit(WATER_FOLDED,true));
    /* A30 plus the full differential, yaw and bias budget needs 41.75 deg. */
    if(!end || !w->session || w->plant || !motion_range(p->swept_a_deg,42,both) ||
       !isfinite(p->close_per_s) || !(p->close_per_s>0) ||
       !isfinite(p->open_per_s) || !(p->open_per_s>0) ||
       !(p->tolerance>0 && p->tolerance<p->max_lag && p->max_lag<.5f) ||
       !p->max_age_ms || p->max_age_ms>=p->settle_ms || p->settle_ms>=p->timeout_ms)return false;
    *c=(r66_wrist_coord_t){.profile=*p,.session=w->session,.tick_ms=now,
        .command=w->wrist==WATER_FOLDED?1.f:0.f,.view={w->wrist,end->online_a_deg,false}};
    return true;
}

static inline const char *r66_wrist_step(r66_wrist_coord_t *c,float target,r66_wrist_feedback_t f,uint64_t now)
{
    const r66_wrist_profile_t *p=&c->profile;
    if(!motion_range(target,0,1) || !motion_range(f.position,0,1) ||
       now<=c->tick_ms || !f.sample_ms || f.sample_ms>now || f.sample_ms<c->sample_ms ||
       now-f.sample_ms>p->max_age_ms)return "wrist_feedback";
    float dt=.001f*fminf(20,now-c->tick_ms);
    c->sample_ms=f.sample_ms;c->tick_ms=now;
    float lag=fabsf(f.position-c->command);
    if(lag>p->max_lag)return "wrist_tracking";
    if(c->phase==WRIST_AT_END || c->phase==WRIST_PREPARE){
        if(lag>p->tolerance)return "wrist_endpoint";
        if(target==c->command){
            c->phase=WRIST_AT_END;c->view.transient=false;c->waiting_ms=0;
            c->view.limit_deg=fminf(water_a_limit(c->view.endpoint,true),c->view.limit_deg+16*dt);
            return NULL;
        }
        c->phase=WRIST_PREPARE;c->view.transient=true;
        if(!c->waiting_ms)c->waiting_ms=now;
        if(now-c->waiting_ms>p->timeout_ms)return "wrist_timeout";
        float prev=c->view.limit_deg;
        c->view.limit_deg=fmaxf(p->swept_a_deg,prev-16*dt);
        if(prev>p->swept_a_deg || !f.fins_clear)return NULL;
        c->waiting_ms=0;
    }
    if(!f.fins_clear)return "wrist_sweep";
    if(target!=c->command){
        c->phase=WRIST_TRACK;
        c->settling_ms=c->waiting_ms=0;
        c->command=target>c->command?fminf(target,c->command+p->close_per_s*dt):
                                    fmaxf(target,c->command-p->open_per_s*dt);
        return NULL;
    }
    if(!c->waiting_ms)c->waiting_ms=now;
    if(now-c->waiting_ms>p->timeout_ms)return "wrist_timeout";
    if(lag>p->tolerance || f.sample_ms<c->waiting_ms){
        c->phase=WRIST_TRACK;c->settling_ms=0;
    }else if(target>0 && target<1){
        c->phase=WRIST_HOLD;c->waiting_ms=0;
    }else{
        c->phase=WRIST_SETTLE;
        if(!c->settling_ms)c->settling_ms=f.sample_ms;
        if(f.sample_ms-c->settling_ms>=p->settle_ms){
            c->view.endpoint=target==1?WATER_FOLDED:WATER_OPEN;
            c->phase=WRIST_AT_END;c->view.transient=false;
            c->settling_ms=c->waiting_ms=0;
        }
    }
    return NULL;
}

/* On error discard the tick and stop the session, as with water_advance.
 * The normal board path does not call this and still checks neutral S2. */
static inline const char *r66_combined_advance(r66_wrist_coord_t *c,float target,r66_wrist_feedback_t f,
        water_work_t *w,water_result_t *r,motion_snapshot_t *m,uint64_t now,
        bool fresh,const double q[4],const double gyro[3])
{
    if(!c || !c->session || c->session!=w->session || c->tick_ms!=m->updated_ms)return "wrist_session";
    r66_wrist_coord_t next=*c;
    const char *err=r66_wrist_step(&next,target,f,now);
    if(err)return err;
    err=water_advance_context(w,r,m,now,fresh,q,gyro,&next.view);
    if(!err)*c=next;
    return err;
}
