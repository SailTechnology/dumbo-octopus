#pragma once
#include <float.h>
#include "r66_gait_model.h"
/* Private to r66_water.h. No actuator writes, heap, or persistent state.
 * The signed K channel owns yaw. The unmeasured Mz stays diagnostic. */
/* At 200 Hz the installed A and B slopes allow at most 25 and 38 whole
 * microseconds per tick normally, 50 and 75 in the logged fast trial.
 * The shape allocator stays at 450. Only the time map uses the headroom. */
#define WATER_COORD_STROKE_DPS 450.f
static inline float water_stroke_dps(const water_task_t *t)
{ return t->fast_stroke?900.f:WATER_COORD_STROKE_DPS; }

static inline float water_step_dps(const water_task_t *t)
{ return (t->c5 || t->fast_stroke)?C5_RATE_DPS:460.f; }
#define WATER_COORD_MAX_EVAL 47u

static inline float water_coord_scale(const r66_plant_t *plant)
{
    float ref[UQ_COUNT],body[6],support;
    unified_seed(1,ref);ref[U_F]=1;
    return plant && r66_predict_prior(ref,plant->prior,body,&support) && body[2]>.001f?water_effort(1)/body[2]:0;
}

/* Independent continuous-angle boxes, not sampled phase checks. Restrict
 * time warp before reducing stroke: |d phase/d theta| <= 1+|W +/- DW|+2|R|. */
static inline bool water_coord_project(const water_task_t *t,float limit,float q[UQ_COUNT])
{
    if(!t || !isfinite(limit) || limit<=0)return false;
    bool cruise=t->forward_pct>0;
    for(unsigned i=0;i<UQ_COUNT;i++)if(!isfinite(q[i]))return false;
    q[U_F]=unified_clip(q[U_F],t->min_hz,t->max_hz);
    float eq=water_eq_unit(t)*t->yaw_pct*.01f;
    q[U_EQ]=unified_clip(q[U_EQ],-eq,eq);
    q[U_DW]=(t->maneuver?WATER_M_DW:YAW_K_DW)*(q[U_EQ]/water_eq_unit(t));
    q[U_RB]=cruise?unified_clip(q[U_RB],-4,4):0;
    q[U_FB]=cruise?unified_clip(q[U_FB],-3,3):0;
    float da=cruise?fminf(2,.5f*(t->a_deg-30)):0;
    q[U_DA]=unified_clip(q[U_DA],-da,da);
    float room=WATER_COORD_STROKE_DPS/(2*MOTION_PI*q[U_F]);
    float base=1+fabsf(q[U_DW]);
    float max_a=fminf(t->a_deg,room/base);
    /* With peak-side warp max(|DW0|+|W|,|DW_boost|), reserve the
     * zero-cruise differential before clipping W on either wrist. */
    if(t->maneuver)max_a=fminf(max_a,room/(1+fabsf(r66_mnv_dw(q[U_F],q[U_EQ],0))));
    float side1=fminf(max_a,limit-fabsf(q[U_EQ]-q[U_RB]));
    float side2=fminf(max_a,limit-fabsf(q[U_EQ]+q[U_RB]));
    float cap=fminf(side1+q[U_DA],side2-q[U_DA]);
    if(cap<30+fabsf(q[U_DA])-.0001f)return false;
    q[U_A]=(cruise || t->maneuver)?unified_clip(q[U_A],30+fabsf(q[U_DA]),cap):cap;
    /* Undo roundoff from subtracting DA and then adding it back at a peak.
     * Keep the downstream angle gate exact, including during reversals. */
    if(q[U_A]-q[U_DA]>side1 || q[U_A]+q[U_DA]>side2)
        q[U_A]-=2*FLT_EPSILON*limit;
    q[U_B]=cruise?unified_clip(q[U_B],30,fminf(t->b_deg,40-fabsf(q[U_FB]))):40;
    q[U_AP]=unified_clip(q[U_AP],-45,-15);
    float side_limit=fminf(.30f,UNIFIED_SIDE_WARP_LIMIT-fabsf(q[U_DW]));
    q[U_W]=unified_clip(q[U_W],-side_limit,side_limit);
    float ar=room/(q[U_A]+fabsf(q[U_DA]))-base,br=room/q[U_B]-base;
    if(ar<-.000001f || br<0)return false;
    ar=fmaxf(0,ar);
    float common=fabsf(q[U_W]),max_w=fminf(ar,br);
    if(common>max_w)q[U_W]=copysignf(max_w,q[U_W]);
    if(t->maneuver){
        q[U_DW]=r66_mnv_dw(q[U_F],q[U_EQ],q[U_W]);
        float factor=1+fabsf(q[U_DW])+fabsf(q[U_W]);
        if(factor*fmaxf(q[U_A]+fabsf(q[U_DA]),q[U_B])>room+.0001f ||
           factor>1+UNIFIED_SIDE_WARP_LIMIT)return false;
        if(t->fast_stroke){
            /* p'=1+w cos(phi)+2h cos(2phi) stays >=0.10, also while
             * fading a symmetric lift pulse into a turn or a cruise. */
            float max_h=.5f*fminf(t->lift_ratio-1,1.9f-factor);
            q[U_BR]=q[U_AR]=unified_clip(q[U_AR],0,max_h);
            for(unsigned side=0;side<2;side++){
                unified_side_timing_t p=unified_side_timing(q,side,t->stroke_ratio);
                float peak=(1+fabsf(p.warp)+2*q[U_AR])*p.ratio*fmaxf(q[U_A],q[U_B]);
                if(2*MOTION_PI*q[U_F]*peak>water_stroke_dps(t)+.003f)return false;
            }
            return true;
        }
    }
    q[U_AR]=unified_clip(q[U_AR],-.06f,.06f);
    q[U_BR]=unified_clip(q[U_BR],-.06f,.06f);
    ar=.5f*(ar-fabsf(q[U_W]));br=.5f*(br-fabsf(q[U_W]));
    q[U_AR]=unified_clip(q[U_AR],-ar,ar);
    q[U_BR]=unified_clip(q[U_BR],-br,br);
    return true;
}

static inline float water_coord_dot(const float a[3],const float b[3])
{ return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }

/* Five channels: Mx, My, vertical command equivalent, signed K level,
 * horizontal thrust prior. Keep raw body-frame wrench separate in logs. */
static inline void water_coord_channels(const float q[UQ_COUNT],const float w[6],
        const float up[3],const float heading[3],float scale,float yaw_unit_deg,float y[5])
{
    y[0]=w[3];y[1]=w[4];y[2]=scale*water_coord_dot(up,w);
    y[3]=q[U_EQ]/yaw_unit_deg;y[4]=water_coord_dot(heading,w);
}

typedef struct {
    unified_allocation_problem_t p;
    r66_prior_t prior;
    float limit_deg;
    const water_task_t *task;
    float best_cost,depth_band,achieved[5],trial_z;
    float forward_cost,forward_q[UQ_COUNT],forward_z;
    bool seek_forward;
} water_search_t;

static inline float water_coord_cost(const water_search_t *search,const float y[5])
{
    const unified_allocation_problem_t *p=&search->p;
    if(!search->seek_forward)return unified_allocation_cost(p,y);
    float rated[5]={y[0],y[1],y[2],y[3],p->target[4]};
    /* Within the same depth band, find usable positive thrust without an
     * arbitrary force ceiling. The yaw and soft damping terms stay active. */
    return unified_allocation_cost(p,rated)-UNIFIED_WEIGHT_FORWARD*y[4]/p->range[4];
}

static inline bool water_coord_try(water_search_t *search,float q[UQ_COUNT])
{
    unified_allocation_problem_t *p=&search->p;
    /* The signed K channel is feasible throughout the angle box. A lift
     * shortfall must not silently cancel a requested heading correction. */
    q[U_EQ]=p->target[3]*YAW_K_EQ_DEG;
    if(!water_coord_project(search->task,search->limit_deg,q) ||
       ++p->evaluations>WATER_COORD_MAX_EVAL)return false;
    float w[6],y[5],support;
    if(!r66_predict_prior(q,search->prior,w,&support))return false;
    water_coord_channels(q,w,p->up,p->heading,p->scale_z,water_eq_unit(search->task),y);
    search->trial_z=y[2];
    float cost=water_coord_cost(search,y);
    /* Candidates outside 3 mN-equivalent may not buy extra forward thrust
     * with another full mN of depth error. This is local feasibility only. */
    float band=ceilf(fmaxf(0,fabsf(y[2]-p->target[2])-.003f)/.001f);
    if(!isfinite(cost))return false;
    /* A search step can cross zero thrust. Keep the best positive solution
     * in the feasible depth band so that damping cannot reverse cruise. */
    if(!search->seek_forward && p->target[4]>0 && !band && y[4]>0 && cost<search->forward_cost){
        search->forward_cost=cost;
        search->forward_z=y[2];
        memcpy(search->forward_q,q,sizeof search->forward_q);
    }
    if(!p->start[U_F] || band<search->depth_band || (band==search->depth_band && cost<search->best_cost)){
        search->best_cost=cost;search->depth_band=band;
        memcpy(p->start,q,sizeof p->start);
        memcpy(search->achieved,y,sizeof search->achieved);
    }
    return true;
}

/* Compare each seed at approximately equal lift. Re-evaluate the complete
 * projected gait: the square law is only a frequency proposal. */
static inline bool water_coord_fit_hz(water_search_t *search,float q[UQ_COUNT])
{
    if(!water_coord_try(search,q))return false;
    if(search->trial_z<=.001f || search->p.target[2]<=0 || search->task->min_hz==search->task->max_hz)return true;
    q[U_F]*=sqrtf(search->p.target[2]/search->trial_z);
    return water_coord_try(search,q);
}

/* Capacity and requested thrust are separate searches: a partial command
 * must not become the next cycle's definition of full authority. */
static inline bool water_coord_allocate(water_work_t *work,const water_task_t *t,motion_snapshot_t *m)
{
    unified_state_t *s=&m->unified;
    const motion_config_t *c=&m->config;
    if(!work->plant || !t)return false;
    const r66_closed_t *b=&work->depth;
    water_search_t search={.prior=work->plant->prior,.limit_deg=work->coord_limit_deg,.task=t,
        .p={.range={.002f,.002f,.04f,1,.04f},.attitude_tolerance=.0002f}};
    unified_allocation_problem_t *p=&search.p;
    unified_axes(m->body_rpy_deg,p->up,p->heading);
    float omega=m->body_rate_dps[0]*.01745329252f;
    s->target[0]=unified_roll_demand(s,c,0,omega,0);
    s->target[1]=unified_clip(-c->unified_attitude_kd*m->body_rate_dps[1]*.01745329252f,-.0015f,.0015f);
    if(s->roll_braking)s->flags|=U_ROLL_BRAKING;
    s->target[3]=b->demand/YAW_K_DRIVE;
    s->forward_request_n=0;
    s->forward_fraction=unified_forward_fraction(m->yaw_error_deg);
    s->target[4]=0;
    memcpy(p->target,s->target,sizeof p->target);
    p->scale_z=work->effort_scale;
    bool cruise=t->forward_pct>0;
    search.seek_forward=cruise;
    float q[UQ_COUNT];
    memcpy(q,cruise?work->capacity_gait:s->goal,sizeof q);
    if(!q[U_F])memcpy(q,s->q,sizeof q);
    if(!water_coord_try(&search,q))return false;
    unified_seed(t->max_hz,q);
    q[U_F]=b->hz_goal;q[U_A]=t->a_deg;q[U_B]=t->b_deg;
    q[U_W]=cruise?-.30f:0;
    bool seed_ok=cruise?water_coord_fit_hz(&search,q):water_coord_try(&search,q);
    if(!seed_ok)return false;
    q[U_F]=t->max_hz;q[U_AP]=-15;q[U_BR]=.06f;q[U_W]=0;
    if(!water_coord_try(&search,q))return false;
    static const float step[UQ_COUNT]={.12f,.10f,.04f,0,.04f,0,2,1.5f,3,9,3,1};
    for(unsigned pass=0;pass<2;++pass){
        if(pass && search.seek_forward){
            memcpy(work->capacity_gait,p->start,sizeof work->capacity_gait);
            s->forward_request_n=fmaxf(0,search.achieved[4])*t->forward_pct*.01f;
            if(search.depth_band>0){
                s->forward_fraction=0;
                s->flags|=U_FORWARD_RESIDUAL;
            }
            s->target[4]=p->target[4]=s->forward_request_n*s->forward_fraction;
            search.seek_forward=false;
            search.best_cost=water_coord_cost(&search,search.achieved);
            search.forward_cost=search.best_cost;
            search.forward_z=search.achieved[2];
            memcpy(search.forward_q,p->start,sizeof search.forward_q);
            memcpy(q,s->goal[U_F]?s->goal:s->q,sizeof q);
            if(!water_coord_try(&search,q))return false;
            unified_seed(t->max_hz,q);
            q[U_F]=b->hz_goal;q[U_A]=t->a_deg;q[U_B]=t->b_deg;
            if(!water_coord_fit_hz(&search,q))return false;
            float fraction=t->forward_pct*.01f*s->forward_fraction;
            for(unsigned j=0;j<UQ_COUNT;j++)q[j]+=fraction*(work->capacity_gait[j]-q[j]);
            if(!water_coord_try(&search,q))return false;
        }
        for(unsigned j=0;j<UQ_COUNT;j++){
            if(!step[j] || (cruise && !pass && j==U_F) ||
               (!cruise && (j==U_RB || j==U_FB || j==U_A || j==U_B || j==U_DA)))continue;
            float center=p->start[j];
            for(int sign=-1;sign<=1;sign+=2){
                memcpy(q,p->start,sizeof q);
                q[j]=center+sign*step[j]*(pass?.30f:1.f);
                if(!water_coord_try(&search,q))return false;
            }
        }
    }
    if(cruise && search.achieved[2]>.001f && p->target[2]>0){
        memcpy(q,p->start,sizeof q);
        q[U_F]*=sqrtf(p->target[2]/search.achieved[2]);
        if(!water_coord_try(&search,q))return false;
    }
    bool reverse=p->target[4]>0 && search.achieved[4]<=0;
    memcpy(s->goal,reverse?search.forward_q:p->start,sizeof s->goal);
    s->allocation_evaluations=p->evaluations;
    work->capacity_error=s->target[2]-(reverse?search.forward_z:search.achieved[2]);
    if(fabsf(work->capacity_error)>.003f)s->flags|=U_FORCE_LIMITED;
    if(t->forward_pct>0 && (s->forward_request_n<=0 || s->forward_request_n-s->target[4]>.001f))
        s->flags|=U_FORWARD_RESIDUAL;
    return true;
}

/* Re-project every intermediate command. A bounded search accounts for the
 * extra joint velocity caused by changing parameters and by the start ramp. */
static inline bool water_coord_slew(water_work_t *work,const water_task_t *t,motion_snapshot_t *m,float dt)
{
    if(!work->plant)return false;
    unified_state_t *s=&m->unified;
    const motion_config_t *c=&m->config;
    static const float slew[UQ_COUNT]={.5f,.7f,.25f,0,.25f,12.5f,10,8,16,35,12,6};
    float q[UQ_COUNT],delta[UQ_COUNT];
    for(unsigned j=0;j<UQ_COUNT;j++){
        float speed=t->fast_stroke && (j==U_AR || j==U_BR)?.70f:slew[j];
        delta[j]=unified_clip(s->goal[j]-s->q[j],-speed*dt,speed*dt);
    }
    for(unsigned n=0;n<5;n++){
        float alpha=n==4?0:1.f/(1u<<n);
        for(unsigned j=0;j<UQ_COUNT;j++)q[j]=s->q[j]+alpha*delta[j];
        if(!water_coord_project(t,work->coord_limit_deg,q))return false;
        float angles[4],ramp=fminf(1,work->depth.elapsed/.75f);
        unified_timed_angles(q,s->phase+2*MOTION_PI*q[U_F]*dt,angles,t->stroke_ratio);
        bool feasible=true;
        for(unsigned j=0;j<4;j++){
            float scale=c->pwm_half_span_us[j]/(j%2?c->flap_total_deg*.5f:90.f);
            float next=ramp*angles[j]*scale;
            if(fabsf(next-m->logical_us[j])>floorf(scale*water_step_dps(t)*dt))feasible=false;
        }
        if(feasible || n==4){
            if(n)s->flags|=U_ALLOCATION_HELD;
            memcpy(s->q,q,sizeof q);
            work->depth.drive=YAW_K_DRIVE*q[U_EQ]/water_eq_unit(t);
            return true;
        }
    }
    return false;
}

static inline bool water_coord_observe(water_work_t *work,water_result_t *r,motion_snapshot_t *m)
{
    unified_state_t *s=&m->unified;
    if(!work->plant)return false;
    if(r->task.maneuver){
        r->model_support=R66_CFD_SUPPORT_NONE;
        if(!r66_mnv_predict(s->q,s->wrench,r->task.stroke_ratio))return false;
    }else if(!r66_predict_prior(s->q,work->plant->prior,s->wrench,&r->model_support))return false;
    unified_axes(m->body_rpy_deg,s->up,s->heading);
    float y[5];
    water_coord_channels(s->q,s->wrench,s->up,s->heading,work->effort_scale,water_eq_unit(&r->task),y);
    for(unsigned j=0;j<5;j++){
        s->residual[j]=s->target[j]-y[j];
        if(!isfinite(s->residual[j]))return false;
    }
    s->flags|=U_MODEL_EXTRAPOLATED|U_YAW_GEOMETRY_PRIOR;
    if(fabsf(s->residual[2])>.003f)s->flags|=U_DEPTH_RESIDUAL;
    if(fabsf(s->residual[3])>.10f)s->flags|=U_YAW_RESIDUAL;
    if(fabsf(s->residual[4])>.005f)s->flags|=U_FORWARD_RESIDUAL;
    if(fabsf(s->residual[0])>.0015f || fabsf(s->residual[1])>.0015f)s->flags|=U_ATTITUDE_RESIDUAL;
    return true;
}

/* Keep the bounded I term, phase and sensor history across a model change.
 * A partial beat or a regression window must never span two configurations. */
static inline void water_coord_rebase(water_work_t *work,water_result_t *r,motion_snapshot_t *m)
{
    unified_state_t *s=&m->unified;
    memset(&work->adaptive,0,sizeof work->adaptive);
    work->capacity_error=0;
    memset(work->capacity_gait,0,sizeof work->capacity_gait);
    work->depth.next=0;
    r->effective=WATER_DIRECT_SCALE_DPS;
    r->gain=r->bias=r->lift_confidence=r->yaw_confidence=0;
    r->updates=r->trim_updates=r->lift_updates=0;
    s->yaw_cycle.updates=0;s->yaw_cycle.bias_dps=0;
    s->estimator.theta[3]=1;s->estimator.vertical_identifiable=false;
}

/* Called only after all five PWM writes have succeeded. Saturated, held or
 * ramped commands do not constitute a complete usable beat. */
static inline void water_coord_commit(water_work_t *work,water_result_t *r,motion_snapshot_t *m)
{
    unified_state_t *s=&m->unified;
    if(water_wrist_active(&r->task))r->wrist_trim_mn=r->weight_mn+1000.f*s->depth_integral_force;
    /* Do not fit a closed-wrist payload from the open-wrist C5 proxy. */
    if(work->transient || r->grasp_w480_active){
        if(work->beat_end)++r->beats;
        work->beat_end=false;
        return;
    }
    r66_coord_sample_t sample={
        .now_ms=m->updated_ms,.pressure_ms=m->depth_sample_ms,
        .effort_n=r->network?s->wrench[2]:work->effort_scale*water_coord_dot(s->up,s->wrench),
        .yaw_u=r->network?s->wrench[5]/.012f:s->q[U_EQ]/water_eq_unit(&r->task),
        .heading_deg=m->body_rpy_deg[2],
        .yaw_rate_dps=unified_heading_rate_dps(m->body_rpy_deg,m->body_rate_dps),
        .depth_error_m=m->depth_error_m,.balance_n=m->config.unified_net_weight_n+s->depth_integral_force,
        .beat_end=work->beat_end,
        .wrist_assist=r->network || r->task.wrist_assist,.network=r->network,
        .independent_axes=r->task.c5,
        .valid=s->ramp>=1 && !(s->flags&(U_PWM_CLIPPED|U_ALLOCATION_HELD|U_IMU_HELD)),
        .depth_ok=m->depth_valid && !m->depth_rejected && !(s->flags&U_FORCE_LIMITED),
        .yaw_ok=m->imu_valid && m->heading_valid && !(s->flags&U_YAW_RESIDUAL)
    };
    if(r->task.c5){
        sample.depth_ok&=!(s->flags&U_DEPTH_RESIDUAL);
        sample.yaw_ok&=water_heading(r->id);
    }
    if(r->task.maneuver && !r->network){
        sample.depth_ok&=!work->maneuver_turn && !(s->flags&U_DEPTH_RESIDUAL) && !s->q[U_AR];
        sample.yaw_ok&=!work->maneuver_turn && !s->yaw_cycle.lost;
    }
    r66_coord_adapt_step(&work->adaptive,&sample);
    if(!work->beat_end)return;
    work->beat_end=false;
    ++r->beats;
    r66_coord_estimate_t e=r66_coord_estimate(&work->adaptive);
    r->trim_n=s->depth_integral_force=water_balance_limit(r,s->depth_integral_force+e.trim_delta_n);
    if(water_wrist_active(&r->task))r->wrist_trim_mn=r->weight_mn+1000.f*r->trim_n;
    r->effective=e.yaw_gain_dps;
    r->gain=e.yaw_updates?e.yaw_gain_dps:0;
    r->updates=e.yaw_updates;r->trim_updates=e.trim_updates;r->lift_updates=e.lift_updates;
    r->lift_confidence=e.lift_confidence;r->yaw_confidence=e.yaw_confidence;
    r->bias=s->yaw_cycle.bias_dps=e.yaw_bias_dps;
    s->yaw_cycle.updates=e.bias_updates;
    s->estimator.theta[3]=e.lift_scale;
    s->estimator.vertical_identifiable=e.lift_confidence>0;
}
