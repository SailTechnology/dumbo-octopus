#pragma once
/* Private to r66_water.h. One immutable task, no identification pulses.
 * The rate servo uses a normalized issued gait, not a measured moment. */
#define WATER_M_ACTIVE     (1u<<25)
#define WATER_M_TURN       (1u<<26)
#define WATER_M_BRAKE      (1u<<27)
#define WATER_M_BOOST      (1u<<28)
#define WATER_M_RECOVER    (1u<<29)
#define WATER_M_REVERSE    (1u<<30)

/* Reserve about one second of heave travel before spending depth margin.
 * There is no altimeter: a pressure reading must never imply bottom clearance. */
static inline float water_maneuver_budget(const motion_snapshot_t *m)
{
    if(m->depth_rejected || !isfinite(m->depth_m) || !isfinite(m->depth_rate_mps))return 0;
    float travel=.85f*unified_clip(m->depth_rate_mps,-.20f,.20f);
    float margin=fmaxf(fabsf(m->depth_error_m),fabsf(m->depth_error_m+travel));
    float top=m->depth_m+fminf(travel,0);
    return fminf(unified_clip((.065f-margin)/.030f,0,1),
                 unified_clip((top-.018f)/.025f,0,1));
}

/* A partial heave recovery can still yield a usable heading observation.
 * Keep the frequency floor on the original, stricter depth budget. */
static inline bool water_turn_observable(const water_work_t *w,const motion_snapshot_t *m)
{
    return !w->gyro_clip_ms && !w->transient && fabsf(m->depth_rate_mps)<.05f &&
        m->depth_m+.85f*fminf(m->depth_rate_mps,0)>.043f && water_maneuver_budget(m)>.20f &&
        fabsf(m->body_rpy_deg[0])<15 && fabsf(m->body_rpy_deg[1])<15;
}

static inline float water_maneuver_demand(water_work_t *w,const water_result_t *r,motion_snapshot_t *m)
{
    unified_state_t *s=&m->unified;
    const water_task_t *t=&r->task;
    yaw_cycle_t *y=&s->yaw_cycle;
    s->flags|=WATER_M_ACTIVE;
    float error=m->yaw_error_deg;
    if(fabsf(error)>175 && y->target_dps*error<0)error=-error;
    float e=fabsf(error),sign=error<0?-1.f:1.f;
    float rate=s->filtered_yaw_rate_dps;
    float closing=fmaxf(0,rate*sign);
    /* Provisional stopping angle: servo lag plus rate-limited deceleration.
     * Only the component already moving toward the target needs preview. */
    float stop=.20f*closing+closing*closing/(2*65.f);
    float left=fmaxf(0,e-stop);
    float fraction=t->yaw_pct*.01f;
    float target=sign*fminf(24.f*fraction,15.f*t->yaw_kp*left);
    float raw=(target-y->bias_dps)/r->effective+t->yaw_kd*(target-rate);
    /* Invert the signed yaw response relative to the 1.10 Hz K pair.
     * Use issued frequency, not the unachieved goal during acceleration. */
    raw*=r66_mnv_k_mnm(1.1f)/r66_mnv_k_mnm(s->q[U_F]);
    bool braking=closing>4 && stop>=e;
    bool turn=!y->lost && (e>=(w->maneuver_turn?7.f:15.f) || braking);
    float budget=water_maneuver_budget(m);
    /* An empty-wrist pulse invalidates learning, not the measured depth
     * margin. Keep the same steering, braking and cruise priorities. */
    if(w->gyro_clip_ms || (w->transient && !w->wrist_assist))budget=0;
    /* Feedback is local to one turn. Do not carry it across a brake, a
     * heading crossing, a rejected stroke or a return to depth priority. */
    if(y->lost || braking || sign!=w->correction || left<4 || !water_turn_observable(w,m)){
        w->turn_assist=0;
        y->weak_cycles=0;
    }
    bool boost=y->weak_cycles>=2 && e>=10;
    float assist=w->turn_assist*unified_clip((left-4)/6,0,1)*budget;
    if(raw*sign>0 && closing<fabsf(target))raw+=sign*assist*fraction;
    else assist=0;
    float strength=unified_clip((e-5)/10,0,1);
    float authority=.625f+budget*(boost?.375f:strength*(.20f+.175f*unified_clip((e-15)/30,0,1)));
    authority=fminf(1,authority+assist);
    float limit=authority*fraction;
    y->target_dps=y->lost?0:target;
    y->command=y->lost?0:unified_clip(raw,-limit,limit);
    y->capped=fabsf(raw-y->command)>.0001f;
    if(y->capped)s->flags|=U_YAW_RESIDUAL;
    if(turn)s->flags|=WATER_M_TURN;
    if(braking&&!y->lost)s->flags|=WATER_M_BRAKE;
    if(boost || assist>0)s->flags|=WATER_M_BOOST;
    if(budget<1)s->flags|=WATER_M_RECOVER;
    if(y->lost)s->flags|=WATER_M_REVERSE;
    w->maneuver_turn=turn;
    /* Steering has priority; fade cruise before a large turn. A sign fault
     * latches depth-only operation, never an automatic reversal. */
    float forward=unified_clip((45-e)/35,0,1);
    w->maneuver_forward=(y->lost || braking || boost)?0:forward*budget;
    float cruise=r->id==WATER_COORD?t->forward_pct*.01f*w->maneuver_forward:0;
    float yaw=unified_clip((e-4)/26,0,1);
    float minimum=0;
    if(!y->lost && (yaw>0 || braking)){
        float requested=braking?1.35f:1.20f+.30f*sqrtf(yaw);
        float engage=unified_clip((e-4)/3,0,1);
        minimum=t->min_hz+(requested-t->min_hz)*budget*fraction*(braking?1:engage);
    }
    if(cruise>0)minimum=fmaxf(minimum,t->min_hz+(1.48f-t->min_hz)*sqrtf(cruise));
    w->maneuver_floor=minimum>t->min_hz?fminf(minimum,t->max_hz):0;
    return y->command;
}

/* The depth loop requests a shared second harmonic, not another oscillator.
 * Use the exact same harmonic in projection, prediction and execution. */
static inline float water_lift_harmonic(const water_work_t *w,const water_task_t *t,
                                        const motion_snapshot_t *m)
{
    const unified_state_t *s=&m->unified;
    if(!t->fast_stroke || t->lift_ratio<=1 || w->maneuver_turn || s->yaw_cycle.lost ||
       w->gyro_clip_ms || m->depth_rejected || !(m->depth_m>.06f) ||
       !(fabsf(m->body_rpy_deg[0])<15 && fabsf(m->body_rpy_deg[1])<15) ||
       !isfinite(m->depth_error_m) || !isfinite(m->depth_rate_mps))return 0;
    float remaining=m->depth_error_m+.85f*fminf(m->depth_rate_mps,0);
    return .5f*(t->lift_ratio-1)*unified_clip((remaining-.012f)/.038f,0,1);
}

typedef struct {
    float cost,z,x,lift,min_hz;
    unsigned count;
} water_mnv_fit_t;

/* Score projected candidates, including the CFD shape when supported. */
static inline bool water_mnv_score(unified_state_t *s,water_mnv_fit_t *best,const float *q,
                                   const float *body,float z,bool capacity)
{
    float target=s->target[2],x=water_coord_dot(s->heading,body);
    float dz=(z-target)/.006f,dx=(x-s->target[4])/.005f;
    float dr=(body[3]-s->target[0])/.002f,dp=(body[4]-s->target[1])/.002f;
    float cost=dz*dz+(q[U_W]<0?dx*dx:0)+.05f*(dr*dr+dp*dp);
    float mz=.001f*r66_mnv_k_mnm(q[U_F])*unified_clip(q[U_EQ]/5,-1,1);
    float dm=(mz-body[5])/.0006f;
    cost+=dm*dm+.08f*(q[U_F]-best->min_hz);
    if(capacity){
        float outside=fmaxf(0,fabsf(z-target)-.006f)/.003f;
        cost=outside*outside-x/.005f;
    }
    if(!isfinite(cost) || best->count>WATER_COORD_MAX_EVAL)return false;
    if(cost<best->cost){
        best->cost=cost;best->z=z;best->x=x;
        memcpy(s->goal,q,UQ_COUNT*sizeof(float));
    }
    return true;
}

/* A and B^2 give a baseline proposal. Always score the final projected gait. */
static inline bool water_mnv_fit(water_work_t *w,const water_task_t *t,unified_state_t *s,
        water_mnv_fit_t *best,float hz,float warp,float *next_hz,bool capacity)
{
    float q[UQ_COUNT]={[U_F]=hz,[U_EQ]=s->target[3]*WATER_M_EQ,[U_W]=warp,
                       [U_AP]=-30,[U_A]=t->a_deg,[U_B]=t->b_deg};
    bool cruise=warp<0;
    if(cruise){
        float peak=fabsf(q[U_W])+fabsf(r66_mnv_dw(hz,q[U_EQ],q[U_W]));
        float room=WATER_COORD_STROKE_DPS/(2*MOTION_PI*hz*(1+peak));
        q[U_B]=fminf(q[U_B],room);
        q[U_A]=fminf(q[U_A],room);
    }
    if(!cruise && fabsf(q[U_EQ])<.75f)q[U_AR]=q[U_BR]=best->lift;
    if(!water_coord_project(t,w->coord_limit_deg,q))return false;
    float body[6];
    if(!r66_mnv_predict(q,body,t->stroke_ratio))return false;
    ++best->count;
    float high=w->effort_scale*water_coord_dot(s->up,body);
    float target=s->target[2];
    if(next_hz && high>.001f && target>0)
        *next_hz=unified_clip(hz*sqrtf(target/high),fmaxf(t->min_hz,w->maneuver_floor),t->max_hz);
    if(high>target){
        unsigned j=cruise?U_B:U_A;
        float upper=q[j],lower=cruise || !w->maneuver_turn?30:fminf(35,upper);
        float xhigh=water_coord_dot(s->heading,body);
        q[j]=lower;
        if(!r66_mnv_predict(q,body,t->stroke_ratio))return false;
        ++best->count;
        float low=w->effort_scale*water_coord_dot(s->up,body);
        float u=high>low?unified_clip((target-low)/(high-low),0,1):1;
        /* B^2 moves both channels. Minimize the same normalized force
         * residual on the segment; limit deliberate excess lift to 6 mN. */
        if(cruise && high>low+.0001f){
            float xlow=water_coord_dot(s->heading,body);
            float dz=(high-low)/.006f,dx=(xhigh-xlow)/.005f;
            float upper_u=unified_clip((target+.006f-low)/(high-low),0,1);
            u=capacity?upper_u:unified_clip((dz*(target-low)/.006f+dx*(s->target[4]-xlow)/.005f)/
                                            (dz*dz+dx*dx),0,upper_u);
        }
        q[j]=cruise?sqrtf(lower*lower+u*(upper*upper-lower*lower)):lower+u*(upper-lower);
        if(!water_coord_project(t,w->coord_limit_deg,q) || !r66_mnv_predict(q,body,t->stroke_ratio))return false;
        ++best->count;
    }
    float z=w->effort_scale*water_coord_dot(s->up,body);
    return water_mnv_score(s,best,q,body,z,capacity);
}

static inline bool water_maneuver_allocate(water_work_t *w,const water_result_t *r,motion_snapshot_t *m)
{
    unified_state_t *s=&m->unified;
    const water_task_t *t=&r->task;
    const motion_config_t *c=&m->config;
    unified_axes(m->body_rpy_deg,s->up,s->heading);
    s->target[0]=unified_roll_demand(s,c,0,m->body_rate_dps[0]*.01745329252f,0);
    s->target[1]=unified_clip(-c->unified_attitude_kd*m->body_rate_dps[1]*.01745329252f,-.0015f,.0015f);
    if(s->roll_braking)s->flags|=U_ROLL_BRAKING;
    s->target[3]=s->yaw_cycle.command;
    float fraction=r->id==WATER_COORD?t->forward_pct*.01f:0;
    s->forward_fraction=fraction?w->maneuver_forward:0;
    float forward=fraction*s->forward_fraction;
    float hz=fmaxf(w->depth.hz_goal,w->maneuver_floor);
    water_mnv_fit_t best={.cost=FLT_MAX,.min_hz=t->min_hz};
    s->forward_request_n=s->target[4]=0;
    /* Measure available positive thrust at this depth demand and K. Scale
     * this capacity, never a nominal 45/40 gait that cannot be issued. */
    /* Keep the task-level forward capacity visible while steering suppresses
     * the applied fraction. The target wrench remains zero in that interval. */
    float full=-.30f;
    if(fraction>0){
        for(unsigned i=0;i<2;i++){
            float f=i?t->max_hz:hz;
            if(i && f==hz)break;
            if(!water_mnv_fit(w,t,s,&best,f,-.20f,NULL,true) ||
               !water_mnv_fit(w,t,s,&best,f,full,NULL,true))return false;
        }
        s->forward_request_n=fraction*fmaxf(0,best.x);
        s->target[4]=s->forward_request_n*s->forward_fraction;
        if(s->target[4]<=0)forward=0;
        best.cost=FLT_MAX;
    }
    best.lift=forward?0:water_lift_harmonic(w,t,m);
    float warp[]={full*forward,-.20f*forward,full};
    for(unsigned i=0;i<(forward>0?3u:1u);i++){
        float next=hz;
        if(!water_mnv_fit(w,t,s,&best,hz,warp[i],&next,false))return false;
        if(fabsf(next-hz)>.001f && !water_mnv_fit(w,t,s,&best,next,warp[i],NULL,false))return false;
        if(hz<t->max_hz-.001f && next<t->max_hz-.001f &&
           !water_mnv_fit(w,t,s,&best,t->max_hz,warp[i],NULL,false))return false;
    }
#if R66_TIMING_AVAILABLE
    /* At most two extra evaluations. Never override a reduced forward budget
     * or trade lift against a larger turn outside the measured LK family. */
    float eq=s->target[3]*WATER_M_EQ;
    bool lifting=best.lift>0 && fabsf(eq)<=3.75f;
    bool turning=!forward && fabsf(fabsf(eq)-6)<.0001f;
    bool cruising=forward>=2.f/3.f && t->b_deg>=35;
    if(t->fast_stroke && t->a_deg>=35 && t->max_hz>=1 &&
       (lifting || (t->stroke_ratio>1 && (turning || cruising)))){
        float q[UQ_COUNT]={[U_EQ]=eq,[U_W]=cruising?-.20f:0,[U_AP]=-30,
                           [U_A]=35,[U_B]=cruising?35:40,[U_AR]=lifting?best.lift:0};
        for(unsigned i=0;i<2;i++){
            q[U_F]=i?t->max_hz:fmaxf(hz,1);
            if(i && t->max_hz==fmaxf(hz,1))break;
            if(!water_coord_project(t,w->coord_limit_deg,q))continue;
            if(q[U_A]!=35 || q[U_B]!=(cruising?35:40) || q[U_B]>t->b_deg ||
               q[U_W]!=(cruising?-.20f:0))continue;
            float body[6];
            if(!r66_mnv_predict(q,body,t->stroke_ratio))return false;
            ++best.count;
            float z=w->effort_scale*water_coord_dot(s->up,body);
            if(!water_mnv_score(s,&best,q,body,z,false))return false;
        }
    }
#endif
    s->allocation_evaluations=best.count;
    w->capacity_error=s->target[2]-best.z;
    if(fabsf(w->capacity_error)>.003f)s->flags|=U_FORCE_LIMITED;
    if(fraction && (!forward || s->forward_request_n-s->target[4]>.001f))s->flags|=U_FORWARD_RESIDUAL;
    return best.cost<FLT_MAX;
}

/* Use the same-phase observed rotation and the actual post-slew EQ sign.
 * A saturated request is eligible here; a clipped or reversing stroke is not.
 * The identification fields are disjoint from trials 12-14 in this mode. */
static inline void water_maneuver_beat(water_work_t *w,motion_snapshot_t *m,
                                       float rate,float dt,bool end)
{
    unified_state_t *s=&m->unified;
    yaw_cycle_t *y=&s->yaw_cycle;
    float u=s->q[U_EQ]/WATER_M_EQ;
    int dir=u>.18f?1:u<-.18f?-1:0;
    bool clean=s->ramp>=1 && fabsf(rate)<60 && water_turn_observable(w,m) &&
        !(s->flags&(U_PWM_CLIPPED|U_IMU_HELD|U_ALLOCATION_HELD|WATER_M_BRAKE));
    bool strong=fabsf(u)>.52f && dir*m->yaw_error_deg>=10;
    w->dirty|=!clean || !dir || dir!=w->correction || dir*m->yaw_error_deg<4 || dir*y->target_dps<2;
    if(w->dirty){
        w->turn_assist=0;
        y->weak_cycles=0;
    }
    w->strong_beat&=strong;
    w->turn_target_s+=dir*y->target_dps*dt;
    w->duration+=dt;w->rotation+=rate*dt;
    if(!end)return;
    float delta=motion_wrap_deg(m->body_rpy_deg[2]-w->heading);
    bool good=w->open && !w->dirty && motion_range(w->duration,.62f,1.32f) &&
        fabsf(delta-w->rotation)<3;
    float progress=dir*delta/w->duration;
    if(!y->lost){
        /* Same-phase mean error (deg/s). A bounded two-beat low-pass, not
         * an integrator or a learned left/right offset. No gain on reversal. */
        float gap=w->turn_target_s/w->duration-progress;
        w->turn_assist=good && progress>=0 && gap>1.5f?
            .5f*(w->turn_assist+unified_clip((gap-1.5f)/30,0,.25f)):0;
        if(!good || !w->strong_beat || progress<0 || progress>=1.5f)y->weak_cycles=0;
        else if(y->weak_cycles<255)++y->weak_cycles;
        w->unresponsive=good && w->strong_beat && progress< -1.5f?w->unresponsive+1:0;
        if(w->unresponsive>=3){
            y->lost=true;++y->losses;
            y->state=YC_STALLED;
            w->depth.next=0;
        }
    }
    w->open=true;w->dirty=false;w->correction=dir;
    w->strong_beat=true;w->turn_target_s=0;
    w->heading=m->body_rpy_deg[2];w->duration=w->rotation=0;
}
