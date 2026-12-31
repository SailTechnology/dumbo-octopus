#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Supply the issued, post-slew commands, NOT a request or a
 * prediction already multiplied by our correction. Depth is positive down. */
typedef struct {
    uint64_t now_ms, pressure_ms;
    float effort_n, yaw_u, heading_deg, yaw_rate_dps, depth_error_m, balance_n;
    bool beat_end, valid, depth_ok, yaw_ok, wrist_assist, network, independent_axes;
} r66_coord_sample_t;

typedef struct {
    float lift_scale, yaw_gain_dps, yaw_bias_dps;
    float trim_delta_n; /* One call only. Apply once to the bounded depth I. */
    float lift_confidence, yaw_confidence;
    unsigned lift_updates, yaw_updates, bias_updates, trim_updates;
} r66_coord_estimate_t;

typedef struct {
    float x[12], y[12];
    unsigned n, head;
} r66_coord_window_t;

typedef struct {
    float seconds, impulse, displacement, drive, lagged, rate;
    float z, t, tt, ttt, tz, model_z, model_tz;
    unsigned samples;
    bool bad_depth, bad_yaw;
} r66_coord_beat_t;

typedef struct {
    float velocity, mean_z, remaining_impulse, to_end_s;
    bool valid;
} r66_coord_heave_t;

/* One zero-initialized instance per session, wrist, load and gait family. */
typedef struct {
    r66_coord_estimate_t estimate;
    r66_coord_window_t lift, yaw;
    r66_coord_beat_t beat;
    r66_coord_heave_t previous;
    uint64_t last_ms, pressure_ms, start_ms;
    float heading, last_heading, filtered_u, filtered_force;
    bool started, synced;
} r66_coord_adaptive_t;

static inline r66_coord_estimate_t r66_coord_estimate(const r66_coord_adaptive_t *a)
{
    r66_coord_estimate_t out=a->estimate;
    if(!out.lift_updates)out.lift_scale=1.f;
    if(!out.yaw_updates)out.yaw_gain_dps=15.f;
    return out;
}

static inline float r66_coord_bound(float x,float limit)
{ return fminf(limit,fmaxf(-limit,x)); }

static inline void r66_coord_discard(r66_coord_window_t *w,float *confidence)
{
    w->n=w->head=0;
    *confidence=0;
}

typedef struct {
    float slope, bias, coherence, slope_error, bias_error;
} r66_coord_line_t;

/* Fit a free intercept. A constant load or current provides no information
 * about the slope. Require repeated support, not just a single large kick. */
static inline bool r66_coord_fit(const r66_coord_window_t *w,bool yaw,r66_coord_line_t *line)
{
    unsigned n=0;
    float mx=0,my=0;
    for(unsigned i=0;i<w->n;i++){
        if(yaw && fabsf(w->x[i])<=.18f)continue;
        mx+=w->x[i];my+=w->y[i];++n;
    }
    if(n<(yaw?4u:8u))return false;
    mx/=n;my/=n;
    unsigned high=0,low=0,turns=0;
    int last=0;
    float xx=0,xy=0,yy=0;
    for(unsigned j=0;j<w->n;j++){
        unsigned i=(w->head+j)%12;
        if(yaw && fabsf(w->x[i])<=.18f)continue;
        float dx=w->x[i]-mx,dy=w->y[i]-my;
        xx+=dx*dx;xy+=dx*dy;yy+=dy*dy;
        float d=yaw?w->x[i]:dx,threshold=yaw?.18f:.004f;
        int side=(d>threshold)-(d<-threshold);
        if(side){
            high+=side>0;low+=side<0;
            if(last && side!=last)++turns;
            last=side;
        }
    }
    /* Require 8 mN RMS excitation, twice the 4 mN heave deadband. */
    if(high<2 || low<2 || (!yaw && turns<2) || xx<n*(yaw?.04f:.000064f) ||
       !(xy>0 && yy>0))return false;
    float slope=xy/xx,bias=my-slope*mx,r2=xy*xy/(xx*yy);
    if(!(r2>=.90f) || !isfinite(r2) || !isfinite(bias))return false;
    if(yaw){
        if(slope<6 || slope>30 || fabsf(bias)>3)return false;
    }else if(slope<.4f || slope>1.8f || -bias/slope<.015f || -bias/slope>.25f)return false;
    float residual_ss=0;
    for(unsigned i=0;i<w->n;i++){
        if(yaw && fabsf(w->x[i])<=.18f)continue;
        float residual=w->y[i]-bias-slope*w->x[i];
        if(fabsf(residual)>(yaw?1.25f:.004f))return false;
        residual_ss+=residual*residual;
    }
    float variance=residual_ss/(n-2);
    *line=(r66_coord_line_t){slope,bias,fminf(1,r2),
        sqrtf(variance/xx),sqrtf(variance*(1.f/n+mx*mx/xx))};
    return true;
}

static inline void r66_coord_response(r66_coord_adaptive_t *a,bool yaw,float x,float y)
{
    r66_coord_window_t *w=yaw?&a->yaw:&a->lift;
    r66_coord_estimate_t *e=&a->estimate;
    /* Slide until a fit qualifies, then consume all supporting beats. Weak
     * turns age the window but cannot trigger an update from old samples. */
    unsigned i=(w->head+w->n)%12;
    w->x[i]=x;w->y[i]=y;
    if(w->n<12)++w->n;
    else w->head=(w->head+1)%12;
    r66_coord_line_t fit;
    if((yaw && fabsf(x)<=.18f) || !r66_coord_fit(w,yaw,&fit)){
        if(w->n==12){
            if(yaw)e->yaw_confidence=0;
            else e->lift_confidence=0;
        }
        return;
    }
    w->head=w->n=0;
    r66_coord_estimate_t old=r66_coord_estimate(a);
    /* The fit scatter is a deadband, not a calibrated confidence interval.
     * A fixed floor covers small lag and pressure discretization errors. */
    if(yaw){
        float gain=old.yaw_gain_dps+r66_coord_bound(.3f*(fit.slope-old.yaw_gain_dps),1);
        float bias=e->yaw_bias_dps+r66_coord_bound(.25f*(fit.bias-e->yaw_bias_dps),.3f);
        gain=15+r66_coord_bound(gain-15,3);
        if(gain!=old.yaw_gain_dps && fabsf(fit.slope-old.yaw_gain_dps)>fmaxf(.35f,2*fit.slope_error)){
            e->yaw_gain_dps=gain;++e->yaw_updates;
        }
        if(fabsf(fit.bias-e->yaw_bias_dps)>fmaxf(.12f,2*fit.bias_error)){
            e->yaw_bias_dps=bias;++e->bias_updates;
        }
        e->yaw_confidence=fit.coherence;
    }else{
        float scale=old.lift_scale+r66_coord_bound(.25f*(fit.slope-old.lift_scale),.04f);
        scale=1+r66_coord_bound(scale-1,.2f);
        if(scale!=old.lift_scale && fabsf(fit.slope-old.lift_scale)>fmaxf(.05f,2*fit.slope_error)){
            e->lift_scale=scale;++e->lift_updates;
        }
        e->lift_confidence=fit.coherence;
    }
}

static inline void r66_coord_depth_end(r66_coord_adaptive_t *a,const r66_coord_sample_t *s)
{
    bool wrist_assist=s->wrist_assist;
    float balance=s->balance_n;
    const r66_coord_beat_t *p=&a->beat;
    r66_coord_heave_t prev=a->previous;
    float mt=p->t/p->samples,mz=p->z/p->samples;
    float xx=p->tt-mt*p->t;
    if(xx<.08f){
        a->previous.valid=false;
        r66_coord_discard(&a->lift,&a->estimate.lift_confidence);
        return;
    }
    float v=(p->tz-mt*p->z)/xx;
    /* Regress the twice-integrated command and t^2/2 on exactly the same
     * pressure stamps as the measured depth. The difference of consecutive
     * slopes sees the tail of one impulse plus the head of the next. */
    float impulse=(p->model_tz-mt*p->model_z)/xx;
    float centroid=.5f*(p->ttt-mt*p->tt)/xx;
    a->previous=(r66_coord_heave_t){v,mz,p->impulse-impulse,p->seconds-centroid,fabsf(v)<.080f};
    if(!prev.valid || !a->previous.valid){
        r66_coord_discard(&a->lift,&a->estimate.lift_confidence);
        return;
    }
    /* Difference whole-beat pressure slopes, never raw 5 ms samples.
     * W4: nominal open disk added mass and projected vertical drag.
     * The legacy fixed-wrist experiments retain their original scaling. */
    float dt=prev.to_end_s+centroid;
    if(!(dt>=.4f && dt<=(s->network?5.1f:1.6f))){
        r66_coord_discard(&a->lift,&a->estimate.lift_confidence);
        return;
    }
    float mid_v=.5f*(v+prev.velocity);
    float accel=(v-prev.velocity)/dt;
    float effect=wrist_assist?-5.969f*accel-24.90f*fabsf(mid_v)*mid_v:
                              -accel-(.31f+3.5f*fabsf(mid_v))*mid_v;
    float force=(prev.remaining_impulse+impulse)/dt;
    /* A long or downward stroke can correct local balance, but it is
     * not evidence for the positive-lift response slope. */
    if(s->network && (dt>1.6f || force<=0))
        r66_coord_discard(&a->lift,&a->estimate.lift_confidence);
    else r66_coord_response(a,false,force,effect);
    if(wrist_assist){
        if(fabsf(mz)>.065f || fabsf(mid_v)>.035f ||
           (mz*mid_v<0 && fabsf(mid_v)>.004f))return;
        float estimate=force-effect/r66_coord_estimate(a).lift_scale;
        float delta=r66_coord_bound(.48f*(estimate-balance),.012f*fminf(dt,1.6f));
        if(fabsf(delta)>.00012f){
            a->estimate.trim_delta_n=delta;
            ++a->estimate.trim_updates;
        }
        return;
    }

    /* A persistent slow drift can identify the direction of a local trim
     * even when it cannot separate lift scale from a constant net load. */
    if(v*prev.velocity<=0 || fabsf(v)<.0025f || fabsf(prev.velocity)<.0025f ||
       fabsf(mid_v)>.060f || fabsf(accel)>.025f || v*mz<=0 || v*prev.mean_z<=0 ||
       (mz-prev.mean_z)*v<=0 || fabsf((mz-prev.mean_z)/dt-mid_v)>.006f)return;
    float residual=force-effect/r66_coord_estimate(a).lift_scale-balance;
    if(residual*v<=0 || fabsf(residual)<.001f || fabsf(residual)>.050f)return;
    a->estimate.trim_delta_n=r66_coord_bound(.30f*residual,.005f*p->seconds);
    ++a->estimate.trim_updates;
}

static inline void r66_coord_yaw_end(r66_coord_adaptive_t *a,float heading)
{
    const r66_coord_beat_t *p=&a->beat;
    float u=p->drive/p->seconds,x=p->lagged/p->seconds,rate=p->rate/p->seconds;
    float observed=remainderf(heading-a->heading,360)/p->seconds;
    /* A decaying turn after release is not evidence for the other direction. */
    if(fabsf(observed-rate)>2.5f ||
       (fabsf(x)>.18f && (rate*x<=0 ||
                         observed*x<=0 || fabsf(observed)<.5f*fabsf(rate)))){
        r66_coord_discard(&a->yaw,&a->estimate.yaw_confidence);
        return;
    }
    /* Age the window on a weak turn or command reversal, without fitting
     * the lag transient or forgetting valid observations on either side. */
    if(u*x<=0 || fabsf(u)<.18f || fabsf(rate)<1.5f)r66_coord_response(a,true,0,0);
    else r66_coord_response(a,true,x,rate);
}

static inline void r66_coord_adapt_step(r66_coord_adaptive_t *a,const r66_coord_sample_t *s)
{
    r66_coord_beat_t *p=&a->beat;
    a->estimate.trim_delta_n=0;
    bool tick=a->started && s->now_ms>a->last_ms && s->now_ms-a->last_ms<=20;
    float dt=tick?.001f*(float)(s->now_ms-a->last_ms):0;
    bool fresh=!a->started || s->now_ms>a->last_ms;
    if(fresh)a->last_ms=s->now_ms;
    a->started=true;
    bool lift=isfinite(s->effort_n) && s->effort_n>(s->network?-.5f:0.f) && s->effort_n<.5f;
    bool turn=isfinite(s->yaw_u) && fabsf(s->yaw_u)<=1.0001f;
    if(!s->independent_axes)lift=turn=lift && turn;
    if(turn)
        a->filtered_u+=dt/(.35f+dt)*(s->yaw_u-a->filtered_u);
    if(lift)
        a->filtered_force+=dt/(.12f+dt)*(s->effort_n-a->filtered_force);
    bool ok=tick && a->synced && s->valid;
    p->seconds+=dt;
    float step=fabsf(s->heading_deg-a->last_heading);
    if(step>180)step=fabsf(360-step);
    p->bad_yaw|=!ok || !turn || !s->yaw_ok || !isfinite(step) || step>2+60*dt ||
        !isfinite(s->yaw_rate_dps) || fabsf(s->yaw_rate_dps)>60;
    a->last_heading=s->heading_deg;
    p->bad_depth|=!ok || !lift || !s->depth_ok || !isfinite(s->balance_n) ||
        !isfinite(s->depth_error_m) || fabsf(s->depth_error_m)>.25f ||
        s->pressure_ms>s->now_ms || s->now_ms-s->pressure_ms>150 ||
        s->pressure_ms<a->pressure_ms || (a->pressure_ms && s->pressure_ms-a->pressure_ms>150);
    if(!p->bad_yaw){
        p->drive+=s->yaw_u*dt;p->lagged+=a->filtered_u*dt;p->rate+=s->yaw_rate_dps*dt;
    }
    if(!p->bad_depth){
        p->displacement+=dt*(p->impulse+.5f*dt*a->filtered_force);
        p->impulse+=dt*a->filtered_force;
        if(s->pressure_ms>a->pressure_ms && s->pressure_ms>a->start_ms){
            float t=.001f*(float)(s->pressure_ms-a->start_ms);
            float age=.001f*(float)(s->now_ms-s->pressure_ms);
            float model=p->displacement-age*(p->impulse-.5f*age*a->filtered_force);
            p->model_z+=model;p->model_tz+=t*model;
            p->t+=t;p->tt+=t*t;p->ttt+=t*t*t;
            p->z+=s->depth_error_m;p->tz+=t*s->depth_error_m;
            ++p->samples;
        }
    }
    if(s->pressure_ms<=s->now_ms && s->pressure_ms>a->pressure_ms)a->pressure_ms=s->pressure_ms;
    if(!s->beat_end || !fresh)return;
    bool whole=p->seconds>=.62f && p->seconds<=(s->network?5.1f:1.32f);
    if(whole && !p->bad_depth && p->samples>=5)r66_coord_depth_end(a,s);
    else{
        a->previous.valid=false;
        r66_coord_discard(&a->lift,&a->estimate.lift_confidence);
    }
    if(whole && !p->bad_yaw && isfinite(a->heading))r66_coord_yaw_end(a,s->heading_deg);
    else r66_coord_discard(&a->yaw,&a->estimate.yaw_confidence);
    a->heading=s->heading_deg;a->start_ms=s->now_ms;a->synced=true;
    *p=(r66_coord_beat_t){0};
}
