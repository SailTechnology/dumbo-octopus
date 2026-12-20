#pragma once
/* Private to r66_water.h. Only trials 12-14 require an identified response,
 * a local frequency band or a pre-excitation recovery window. */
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
        m->yaw_error_deg,s->ramp>=1,clean,r->effective,u,true,true);
    r->bias=v->bias_dps;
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


static inline float water_probe_trim(water_work_t *w,motion_snapshot_t *m,unsigned id,
                                      float net,float lo,float hi,float pressure_dt,bool fresh_pressure)
{
    unified_state_t *s=&m->unified;
    float prior=m->config.unified_net_weight_n;
    float target=net+s->depth_integral_force;
    bool integrate=fresh_pressure && pressure_dt>0 && pressure_dt<=.2005f;
    if(w->wrist==WATER_FOLDED){
        /* Do not learn twice from a held depth conversion. */
        if(integrate){
            float correction=water_start_trim(w,m,pressure_dt,target,lo,hi);
            s->depth_integral_force-=correction;
            target-=correction;
        }
    }else{
        if(fresh_pressure)water_support_observe(w,m,pressure_dt);
        if(w->support_low){
            s->flags|=WATER_SUPPORT_LOW;
            s->depth_integral_force=fminf(s->depth_integral_force,.50f*prior);
            target=water_support_target(net,prior,s->depth_integral_force);
            if(integrate){
                float correction=water_open_trim(w,m,pressure_dt,target,lo,hi);
                s->depth_integral_force+=correction;
                if(correction>0)target=water_support_target(net,prior,s->depth_integral_force);
            }
        }
    }
    float recovery=water_recover(w,m,id,target,hi);
    if(recovery>0){
        target+=recovery;
        s->flags|=WATER_BASELINE_RECOVERY;
    }
    return target;
}

static inline const char *water_identify(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
                                          uint64_t now,float dt,float rate)
{
    /* Identification validity limits are not ordinary pool-trial limits. */
    if(fabsf(m->body_rpy_deg[1])>=20)return "water_pitch";
    if(fabsf(m->depth_error_m)>.08f)return "water_depth";
    if(fabsf(m->depth_rate_mps)>.10f)return "water_heave";
    if(fabsf(m->yaw_error_deg)>(r->id==WATER_LOCK?30:60))return "water_course";
    if(r->id!=WATER_LOCK)return NULL;
    r66_closed_t *b=&w->depth;
    unified_state_t *s=&m->unified;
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
    if(w->locked && !water_observe(w,r,m,dt,rate))return "water_yaw_lost";
    return NULL;
}
