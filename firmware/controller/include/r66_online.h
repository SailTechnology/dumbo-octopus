#pragma once
/* Private to r66_water.h. All state belongs to one uploaded trial. */
#define WATER_TASK_SHA256 "23b5c808f1fbfc2dd1dbc26a7644c92ed38611e980f1599464b7b4aada21cc4f"
#define WATER_EFFORT_ID "r66-effort-v1"

typedef struct {
    float seconds, effort, rate, drive, error;
    bool bad_depth, bad_yaw;
} water_beat_t;

typedef struct {
    water_beat_t beat;
    float heading, lagged, last_pressure, previous_bias;
    unsigned age, n[2];
    float command[2], rotation[2];
} water_online_t;

/* Command coordinate, not a measured lift curve. 1 Hz is 70 mN-equivalent.
 * Changing amplitude, wrist or ballast changes the balance learned below. */
static inline float water_effort(float hz)
{
    return .070f*hz*hz;
}

static inline float water_balance_limit(const water_result_t *r,float correction)
{
    float prior=r->weight_mn*.001f;
    if(r->network)return unified_clip(correction,-.10f-prior,.22f-prior);
    /* In the multi-parameter allocator f is not a force limit. Bound the
     * local balance in the admitted load interval even at fixed frequency. */
    if(r->id==WATER_COORD)return unified_clip(correction,.020f-prior,.150f-prior);
    return unified_clip(correction,water_effort(r->task.min_hz)-prior,water_effort(r->task.max_hz)-prior);
}

static inline bool water_maneuver_depth_active(const water_result_t *r)
{
    return r->plan_id && r->task.enabled && r->task.maneuver &&
        (r->id==WATER_DIRECT || r->id==WATER_COORD);
}

/* Neither a constrained command nor a large displacement identifies hover.
 * Check the issued effort as well as the request: slew can separate them. */
static inline bool water_depth_effort_free(const water_task_t *t,float effort)
{
    return effort>water_effort(t->min_hz)+.003f && effort<water_effort(t->max_hz)-.003f;
}

/* A slow, direction-consistent drift gives a local estimate of the effort
 * needed to hover. Use the issued frequency, not the unsatisfied request.
 * Share one bounded trim with the position integral instead of winding up two. */
static inline void water_learn_depth(water_online_t *o,const r66_closed_t *b,
                                     water_result_t *r,unified_state_t *s)
{
    const water_beat_t *p=&o->beat;
    if(p->bad_depth || b->count<10 || b->stamp[9]<=o->last_pressure)return;
    o->last_pressure=b->stamp[9];
    float v=b->vz;
    if(fabsf(v)<.002f || fabsf(v)>.060f || v*b->dz<0)return;
    bool maneuver=water_maneuver_depth_active(r);
    if(maneuver && (r->id!=WATER_DIRECT || !(p->seconds>0) ||
       (s->flags&(U_FORCE_LIMITED|U_DEPTH_RESIDUAL|U_PWM_CLIPPED|U_DEPTH_HELD)) ||
       !water_depth_effort_free(&r->task,p->effort/p->seconds) ||
       fabsf(b->dz)>.045f || fabsf(v)>.015f || v*b->dz<=0 ||
       (b->depth[9]-b->depth[0])*v<=0))return;
    float estimate=p->effort/p->seconds+.31f*v;
    float delta=estimate-r->weight_mn*.001f-s->depth_integral_force;
    if(delta*v<=0)return;
    float limit=(maneuver?.003f:.008f)*p->seconds;
    float next=s->depth_integral_force+unified_clip(.35f*delta,-limit,limit);
    r->trim_n=s->depth_integral_force=water_balance_limit(r,next);
}

/* No injected pulses. Two natural turns per sign in the same short window
 * separate a response slope from constant drift. No excitation: keep the prior. */
static inline void water_learn_yaw(water_online_t *o,water_result_t *r,unified_state_t *s,
                                   float heading)
{
    const water_beat_t *p=&o->beat;
    float rate=p->rate/p->seconds, u=p->drive/p->seconds;
    float observed=motion_wrap_deg(heading-o->heading)/p->seconds;
    bool valid=!p->bad_yaw && fabsf(observed-rate)<5;
    s->yaw_cycle.mean_rate_dps=rate;
    if(!valid || o->age>=12){
        o->age=0;
        for(int i=0;i<2;i++){o->n[i]=0;o->command[i]=o->rotation[i]=0;}
    }
    if(!valid){o->previous_bias=0;return;}
    ++o->age;
    if(fabsf(u)>.18f && rate*u>0 && fabsf(rate)>1.5f){
        unsigned i=u>0;
        o->command[i]+=u;o->rotation[i]+=rate;++o->n[i];
        if(o->n[0]>=2 && o->n[1]>=2){
            float step=o->command[1]/o->n[1]-o->command[0]/o->n[0];
            float slope=(o->rotation[1]/o->n[1]-o->rotation[0]/o->n[0])/step;
            if(motion_range(slope,6,30)){
                float change=unified_clip(.3f*(slope-r->effective),-1,1);
                r->gain=r->effective=unified_clip(r->effective+change,12,18);
                ++r->updates;
            }
            o->age=12;
        }
    }
    float residual=rate-r->effective*u;
    if(fabsf(rate)>5 || fabsf(p->error/p->seconds)>15 ||
       fabsf(u)>.6f || fabsf(residual)>6){o->previous_bias=0;return;}
    if(residual*o->previous_bias>0 && fabsf(residual-o->previous_bias)<1.5f){
        float bias=s->yaw_cycle.bias_dps;
        float delta=unified_clip(.18f*(residual-bias),-.3f,.3f);
        if(fabsf(delta)>.01f){
            s->yaw_cycle.bias_dps=unified_clip(bias+delta,-3,3);
            ++s->yaw_cycle.updates;
        }
    }
    o->previous_bias=residual;
}

static inline void water_online_step(water_online_t *o,const r66_closed_t *b,water_result_t *r,
                                     motion_snapshot_t *m,float dt,float rate,bool end)
{
    unified_state_t *s=&m->unified;
    water_beat_t *p=&o->beat;
    p->seconds+=dt;
    float issued=water_maneuver_depth_active(r) && s->allocation_evaluations?
        s->target[2]-s->residual[2]:water_effort(s->q[U_F]);
    p->effort+=issued*dt;
    p->bad_depth|=m->depth_rejected || s->ramp<1 || (s->flags&U_PWM_CLIPPED);
    if(water_maneuver_depth_active(r))
        p->bad_depth|=!water_depth_effort_free(&r->task,water_effort(s->q[U_F])) ||
            (s->flags&(U_FORCE_LIMITED|U_DEPTH_RESIDUAL|U_DEPTH_HELD));
    if(r->id==WATER_DIRECT){
        o->lagged+=dt/(.35f+dt)*(b->drive/YAW_K_DRIVE-o->lagged);
        p->drive+=o->lagged*dt;
        p->rate+=rate*dt;
        p->error+=m->yaw_error_deg*dt;
        p->bad_yaw|=s->ramp<1 || (s->flags&(U_PWM_CLIPPED|U_IMU_HELD|U_YAW_RESIDUAL));
    }
    if(!end)return;
    ++r->beats;
    water_learn_depth(o,b,r,s);
    if(r->id==WATER_DIRECT)water_learn_yaw(o,r,s,m->body_rpy_deg[2]);
    r->bias=s->yaw_cycle.bias_dps;
    o->heading=m->body_rpy_deg[2];
    *p=(water_beat_t){0};
}
