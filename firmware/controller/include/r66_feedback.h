#pragma once
/* Private to r66_water.h. These loops produce demands, never stop decisions. */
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

static inline float water_yaw_demand(const water_result_t *r,motion_snapshot_t *m,bool locked)
{
    unified_state_t *s=&m->unified;
    if(r->id==WATER_PAIR && s->probe_active)return s->probe_level;
    if(!locked)return 0;
    const water_task_t *t=&r->task;
    float error=m->yaw_error_deg;
    /* Keep the previous turn direction through noise at the antipode. */
    if(fabsf(error)>175 && error*s->yaw_cycle.target_dps<0)error=-error;
    float g=r->effective;
    s->yaw_cycle.target_dps=unified_clip((r->id==WATER_DIRECT || r->id==WATER_COORD?.90f:.60f)*error,-g,g);
    float raw=t->enabled?t->yaw_kp*error-t->yaw_kd*s->filtered_yaw_rate_dps:
        (1.35f*s->yaw_cycle.target_dps-.35f*s->filtered_yaw_rate_dps-r->bias)/g;
    if(r->plan_id)raw=(WATER_DIRECT_SCALE_DPS*raw-s->yaw_cycle.bias_dps)/g;
    float limit=t->enabled?t->yaw_pct*.01f:1;
    float level=unified_clip(raw,-limit,limit);
    if(level!=raw)s->flags|=U_YAW_RESIDUAL;
    s->yaw_cycle.command=level;
    return level;
}

static inline void water_depth_demand(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
                                       float min_hz,float max_hz)
{
    const motion_config_t *c=&m->config;
    unified_state_t *s=&m->unified;
    r66_closed_t *b=&w->depth;
    bool forward=r->id==WATER_FORWARD;
    float stamp=((int64_t)m->depth_sample_ms-(int64_t)m->started_ms)*.001f;
    float pressure_dt=b->count?stamp-b->stamp[b->count-1]:0;
    bool fresh_pressure=!m->depth_rejected && (!b->count || pressure_dt>0);
    if(fresh_pressure)r66_pressure(b,m->depth_error_m,stamp);
    /* Use the accepted short pressure window while the amplitude ramp
     * distorts a whole-beat fit. Blend back to reject cyclic loads. */
    float early=m->depth_rejected?0:unified_clip((4.f-b->elapsed)*.5f,0,1);
    float z=b->dz+early*(m->depth_error_m-b->dz);
    float v=b->vz+early*(m->depth_rate_mps-b->vz);
    float prior=c->unified_net_weight_n;
    float net=prior+c->unified_depth_kp*z+c->unified_depth_kd*v;
    /* The learned slope is local around the same raw effort balance.
     * Correct the feedback increment, never scale the balance twice. */
    if(r->id==WATER_COORD)net=prior+(net-prior)/r66_coord_estimate(&w->adaptive).lift_scale;
    bool online=r->task.enabled && r->plan_id;
    if(online)s->depth_integral_force=water_balance_limit(r,s->depth_integral_force);
    float target=net+s->depth_integral_force;
    float lo=online?water_effort(min_hz):.001f*water_lift_mn(forward,min_hz,b->demand);
    float hi=online?water_effort(max_hz):.001f*water_lift_mn(forward,max_hz,b->demand);
    bool integrate=fresh_pressure && pressure_dt>0 && pressure_dt<=.2005f;
    if(!water_trial(r->id))
        target=water_probe_trim(w,m,r->id,net,lo,hi,pressure_dt,fresh_pressure);
    if(r->id==WATER_COORD){
        /* A frequency-only ceiling is not the reachable lift of a variable
         * gait. Block integration into the previous constrained residual. */
        if(fabsf(w->capacity_error)>.003f && b->dz*w->capacity_error>0)integrate=false;
    }else if(target<lo || target>hi)s->flags|=U_FORCE_LIMITED|U_DEPTH_RESIDUAL;
    if(integrate && b->count==10 && s->ramp>=1 &&
       (r->id==WATER_COORD || ((target<hi || b->dz<0) && (target>lo || b->dz>0)))){
        float next=s->depth_integral_force+c->unified_depth_ki*pressure_dt*unified_clip(b->dz,-.045f,.045f);
        s->depth_integral_force=online?water_balance_limit(r,next):unified_clip(next,-.040f,.040f);
    }
    if(w->support_low)s->depth_integral_force=fminf(s->depth_integral_force,.50f*prior);
    r->trim_n=s->depth_integral_force;
    b->hz_goal=online?unified_clip(sqrtf(unified_clip(target,lo,hi)/.070f),min_hz,max_hz):
        unified_clip(water_hz(forward,1000*target,b->demand),min_hz,max_hz);
    s->target[2]=target;
}
