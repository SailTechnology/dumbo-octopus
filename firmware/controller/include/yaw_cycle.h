#pragma once
#include "allocator.h"
#include "yaw_recheck.h"

/* Local response at the two small input levels in the R66 trial card.
 * Units are deg/s per signed test amplitude, not a torque derivative. */
enum { YC_OFF, YC_WAIT, YC_COLLECT, YC_ACCEPT, YC_REJECT, YC_STALLED };
typedef struct {
    float phase, start_heading, start_rate, elapsed, turn, command_time;
    float start_w, start_f, start_a, start_ap, min_u, max_u;
    bool open, clean, mature, steady, sensor_rejected;
    int direction;
    unsigned repeats, stalled, updates, state;
    float last_innovation, bias_dps, mean_rate_dps, target_dps, command;
    float forward_n;
    unsigned recovery, resume_steps;
    bool directed, lost, response_seen, capped, refined;
    int previous_direction;
    unsigned weak_cycles, losses, locked_cycles;
    float limit_n, ceiling_n, effective_n, start_n;
    yaw_recheck_t check;
} yaw_cycle_t;

static inline unsigned yaw_axis(const motion_config_t *c)
{ return c->unified_yaw_disable_eq?U_DW:U_EQ; }
static inline float yaw_unit(const motion_config_t *c)
{ return yaw_axis(c)==U_EQ?4.0f:.02f; }

static inline void yaw_discard(yaw_cycle_t *v)
{
    v->open=false;v->mature=false;v->repeats=0;v->stalled=0;
    v->weak_cycles=v->locked_cycles=0;v->response_seen=false;
    v->previous_direction=0;
    yaw_recheck_interrupt(&v->check,YF_INPUT);
    v->state=YC_WAIT;
}

/* A net turn in the right direction can be passive drift. Measure progress
 * relative to the applied (interpolated) input, not the requested effort.
 * Invalidate observations on a sign change, never reverse the learned sign. */
static inline void yaw_check_authority(yaw_cycle_t *v,float response,float delta,float error)
{
    float expected=v->direction*response*v->command_time;
    float toward=v->direction*delta;
    if(v->direction!=v->previous_direction){
        v->weak_cycles=0;v->response_seen=false;
    }
    v->previous_direction=v->direction;
    /* Drift can mimic both return and braking. This observation is only
     * diagnostic. Only an explicitly armed recheck may clear a lost latch. */
    v->response_seen=false;
    if(v->directed && expected>=1.5f*v->elapsed) {
        if(toward<.30f*expected) {
            if(v->weak_cycles<2)++v->weak_cycles;
            if(v->weak_cycles>=2 && !v->lost) {
                v->lost=true;++v->losses;
                v->bias_dps=0;v->repeats=0;
                /* Do not punish a forward gear for a loss during hover. */
                float used=fminf(fabsf(v->effective_n),fabsf(v->start_n));
                if(used>.01f) {
                    v->limit_n=fmaxf(.01f,.5f*used);
                    v->ceiling_n=fmaxf(.01f,.8f*used);
                    v->capped=true;
                }
            }
        } else {
            v->weak_cycles=0;
            if(v->lost && toward>=fmaxf(1.5f*v->elapsed,.4f*expected))v->response_seen=true;
        }
    } else v->weak_cycles=0;
    /* Regain some headroom only on four clean loaded cycles. Stay below
     * the last failed demand; a fresh session starts without this limit. */
    if(v->capped && !v->lost && !v->recovery && v->clean && !v->weak_cycles &&
       fabsf(error)<5 && fabsf(delta)<2 && fabsf(v->effective_n)>.95f*v->limit_n &&
       fabsf(v->start_n)>.95f*v->limit_n && v->min_u>-.65f && v->max_u<.65f){
        if(++v->locked_cycles>=4){
            float step=v->check.state==YQ_PASS && v->check.ratio>=.65f &&
                v->check.ratio<=1.4f?.010f:.005f;
            v->limit_n=fminf(v->ceiling_n,v->limit_n+step);
            v->locked_cycles=0;
        }
    } else v->locked_cycles=0;
}

/* Compare actual heading at successive phase wraps with the integrated
 * Euler rate. Learn only a bounded trim; contact and currents are not
 * separately observable and this must never learn a channel polarity. */
static inline void yaw_cycle_observe(yaw_cycle_t *v,const motion_config_t *c,
    float phase,const float q[UQ_COUNT],float dt,float heading,float rate,float error,
    bool valid,bool steady,float response,float u,bool recovery,bool autotrim)
{
    yaw_recheck_t *t=&v->check;
    if(c->unified_yaw_recheck)yaw_recheck_time(t,dt);
    if(v->forward_n!=c->forward_force_n) {
        yaw_recheck_interrupt(t,YF_GEAR);
        v->bias_dps=0;v->forward_n=c->forward_force_n;yaw_discard(v);
    }
    if(!valid || dt<=0 || dt>.03f || !isfinite(rate) || !isfinite(heading) ||
       fabsf(rate)>=249 || !isfinite(u) || fabsf(u)>1.001f || v->sensor_rejected) {
        yaw_discard(v);return;
    }
    bool wrap=v->mature && phase<v->phase;
    v->mature=true;v->phase=phase;
    bool usable=c->unified_yaw_recheck && v->lost && steady && fabsf(error)<=8 &&
        fabsf(v->effective_n)<1e-6f && fabsf(u)<.98f;
    if(!usable && c->unified_yaw_recheck)yaw_recheck_interrupt(t,YF_BOUNDS);
    if(usable) {
        /* Trial-only reference lag, not a measured time constant. Compare
         * both halves against the same causal response to the actual input. */
        t->lagged+=(u*response-t->lagged)*dt/(.4f+dt);
        t->integral+=t->lagged*dt;
    }
    if(v->open) {
        t->usable=t->usable && usable;
        v->elapsed+=dt;v->turn+=rate*dt;v->command_time+=u*dt;
        v->min_u=fminf(v->min_u,u);v->max_u=fmaxf(v->max_u,u);
        v->clean=v->clean && steady && fabsf(error)<20 && fabsf(u)<.85f &&
            fabsf(q[U_W]-v->start_w)<.06f && fabsf(q[U_F]-v->start_f)<.12f &&
            fabsf(q[U_A]-v->start_a)<5 && fabsf(q[U_AP]-v->start_ap)<8;
        v->steady=v->steady && fabsf(error)>60 && fabsf(u)>.70f &&
            v->direction*u*response>0 && v->direction*error>0;
        v->directed=v->directed && v->direction*error>(v->lost?2:10) && v->direction*u*response>0;
    }
    if(!wrap)return;
    v->state=YC_COLLECT;
    if(v->open) {
        float delta=remainderf(heading-v->start_heading,360);
        if(v->elapsed<.60f || v->elapsed>1.40f || fabsf(delta-v->turn)>3) {
            yaw_recheck_interrupt(t,YF_WINDOW);
            v->state=YC_REJECT;v->repeats=v->stalled=v->weak_cycles=v->locked_cycles=0;v->response_seen=false;
        } else {
            v->mean_rate_dps=delta/v->elapsed;
            if(recovery)yaw_check_authority(v,response,delta,error);
            if(c->unified_yaw_recheck && v->lost){
                if(t->state==YQ_IDLE)t->state=YQ_WAIT;
                if(v->losses>1)yaw_recheck_interrupt(t,YF_REPEAT);
                if(yaw_recheck_cycle(t,t->integral/v->elapsed,v->mean_rate_dps,error,v->elapsed)){
                    v->lost=false;v->response_seen=false;v->weak_cycles=v->stalled=0;
                }
            }
            if(v->steady && v->direction*delta<2) {
                if(v->stalled<3)++v->stalled;
            } else v->stalled=0;
            float observation=v->mean_rate_dps-response*v->command_time/v->elapsed;
            float innovation=observation-v->bias_dps;
            float max_bias=.25f*fabsf(response);
            if(!autotrim || v->recovery || v->weak_cycles || !v->clean || v->max_u-v->min_u>.30f ||
               fabsf(rate-v->start_rate)>10 || fabsf(observation)>2*max_bias ||
               fabsf(innovation)<.35f){
                v->repeats=0;v->state=YC_REJECT;
            } else {
                if(v->last_innovation*innovation<=0)v->repeats=0;
                v->last_innovation=innovation;
                if(++v->repeats==3){
                    float step=unified_clip(.25f*innovation,-.2f*max_bias,.2f*max_bias);
                    v->bias_dps=unified_clip(v->bias_dps+step,-max_bias,max_bias);
                    v->repeats=0;++v->updates;v->state=YC_ACCEPT;
                }
            }
            if(v->stalled>=3)v->state=YC_STALLED;
        }
    }
    v->open=true;v->clean=steady;v->steady=true;
    t->usable=usable;
    t->integral=0;
    if(recovery && v->direction*error<0)v->stalled=0;
    v->direction=error>=0?1:-1;
    v->directed=fabsf(error)>(v->lost?2:10) && v->direction*u*response>0;
    v->start_n=v->effective_n;
    v->start_heading=heading;v->start_rate=rate;
    v->elapsed=v->turn=v->command_time=0;
    v->min_u=v->max_u=u;
    v->start_f=q[U_F];v->start_w=q[U_W];v->start_a=q[U_A];v->start_ap=q[U_AP];
}

static inline void yaw_cycle_sample(yaw_cycle_t *v,const motion_config_t *c,
    float phase,const float q[UQ_COUNT],float dt,float heading,float rate,float error,
    bool valid,bool steady)
{
    yaw_cycle_observe(v,c,phase,q,dt,heading,rate,error,valid,steady,
        c->unified_yaw_response_dps,q[yaw_axis(c)]/yaw_unit(c),
        c->unified_yaw_recovery,c->unified_yaw_autotrim);
}

static inline void yaw_rate_allocate(yaw_cycle_t *v,const motion_config_t *c,
    unified_allocation_problem_t *p,float feedback,float filtered_rate)
{
    float response=c->unified_yaw_response_dps;
    float limit=fabsf(response);
    /* feedback already selects a continuous direction at the antipode. */
    v->target_dps=unified_clip(30*feedback+c->yaw_rate_dps,-limit,limit);
    float drive=v->target_dps+.4f*(v->target_dps-filtered_rate)-v->bias_dps;
    if(c->unified_yaw_recheck){
        v->check.drive=yaw_recheck_drive(&v->check,response);
        drive+=v->check.drive;
    }
    unsigned axis=yaw_axis(c);
    float unit=yaw_unit(c),step=.25f*unit;
    float desired=unit*unified_clip(drive/response,-1,1);
    float command=unified_clip(desired,fmaxf(p->low[axis],p->start[axis]-step),
                               fminf(p->high[axis],p->start[axis]+step));
    p->start[axis]=p->low[axis]=p->high[axis]=v->command=command;
    p->target[3]=0;
    unified_project(p,p->start);
}
