#pragma once
#include "r66_pilot9_model.h"
#include "r66_c5.h"
#include "r66_c4.h"

/* Keep the 12-float DML1 row. Under WATER_CONTROLLER_ID the four former
 * timing fields are the positive, per-side rates at phases 0 and pi. */
static inline void pilot9_pack(float q[UQ_COUNT],const pilot9_gait_t *g)
{
    q[U_F]=g->f;q[U_A]=g->a;q[U_B]=g->b;q[U_RB]=-g->c;q[U_EQ]=g->d;
    q[U_W]=g->r0;q[U_BR]=g->rp;q[U_DW]=g->l0;q[U_AR]=g->lp;
    q[U_AP]=-30;q[U_FB]=q[U_DA]=0;
}

static inline pilot9_gait_t pilot9_unpack(const float q[UQ_COUNT])
{
    return (pilot9_gait_t){q[U_F],q[U_A],q[U_B],-q[U_RB],q[U_EQ],q[U_W],q[U_BR],q[U_DW],q[U_AR]};
}

/* The simulator allows 870 deg/s. Respect the slower standard V1 setup
 * and the tighter sweep envelope throughout each changing gait. */
static inline void pilot9_rate_bound(float *v0,float *vp,float room,float symmetric)
{
    float mean=sqrtf(*v0 * *vp);
    if(mean>=room && symmetric>room){
        /* The ordinary bound already makes this pair symmetric. Retain
         * more common acceleration, never invent a left/right timing bias. */
        *v0=*vp=fminf(mean,symmetric);
        return;
    }
    float d=unified_clip(mean-1,1-room,room-1);
    float ratio=room/(1+fabsf(d));
    float side=unified_clip(sqrtf(*v0 / *vp),1/ratio,ratio);
    *v0=(1+d)*side;
    *vp=(1+d)/side;
}

static inline void pilot9_limits(pilot9_gait_t *g,const water_task_t *t,
        float min_hz,float max_hz,float a,float b,float limit,bool lifting)
{
    float hz=unified_clip(g->f,min_hz,max_hz);
    /* Preserve f*B if a user's higher frequency floor binds. */
    g->b=fminf(b,g->b*fminf(1,g->f/hz));
    g->f=hz;
    g->a=unified_clip(g->a,-a,a);
    float sweep=fabsf(g->a)+fabsf(g->c)+fabsf(g->d);
    if(sweep>limit-.05f){
        float k=(limit-.05f)/sweep;
        g->a*=k;g->c*=k;g->d*=k;
    }
    float peak=t->c5?C5_RATE_DPS:t->fast_stroke?870.f:450.f;
    float room=fmaxf(1,peak/(2*MOTION_PI*hz*fmaxf(1,fmaxf(fabsf(g->a),g->b))));
    float symmetric=room;
    if(lifting && g->a>g->b && room<1.30f){
        /* Symmetric timing: p'=1+h*cos(2*phase), 0<=h<=.30. Within pi/6
         * of k*pi, |sin(p-pi/6)| <= sin(2.30*pi/6) < .935 for Roll.
         * Elsewhere p'<=1+h/2. Flap still needs the full peak bound. */
        float flap=peak/(2*MOTION_PI*hz*fmaxf(1,g->b));
        symmetric=fminf(fminf(1.30f,flap),fminf(room/.935f,2*room-1));
    }
    pilot9_rate_bound(&g->r0,&g->rp,room,symmetric);
    pilot9_rate_bound(&g->l0,&g->lp,room,symmetric);
}

static inline void pilot9_update_trim(water_work_t *w,const water_result_t *r,
        motion_snapshot_t *m)
{
    if(m->depth_rejected || m->depth_sample_ms<=w->local_since_ms)return;
    float dt=.001f*(m->depth_sample_ms-w->local_since_ms);
    w->local_since_ms=m->depth_sample_ms;
    unified_state_t *s=&m->unified;
    if(w->transient || dt>.21f || s->ramp<1)return;
    float z=m->depth_error_m,v=m->depth_rate_mps;
    bool loaded=r->task.wrist_grasp &&
        (w->grasp.stage==GR_LIFT || w->grasp.stage==GR_ARRIVED);
    /* A fast rise on approach can mean loss of the payload, even after
     * arrival. Shed only positive trim, without declaring a slip. */
    if(loaded && z<.15f && v<-.025f && s->depth_integral_force>0){
        s->depth_integral_force=fmaxf(0,s->depth_integral_force-
            dt*unified_clip(2*(-v-.025f),0,.060f));
        return;
    }
    /* A loaded equilibrium can lie outside the normal 10 cm window.
     * Don't integrate into an already saturated positive command. */
    if(loaded && z>0 && (s->target[2]>(r->c4_folded?.47f:.31f) || s->residual[2]>.010f))return;
    bool slow=loaded && z>.05f && z<.25f && v>-.020f;
    if(fabsf(v)>=.035f || (fabsf(z)>=.10f && !slow))return;
    float delta=m->config.unified_depth_ki*dt*unified_clip(z,-.05f,slow?.15f:.05f);
    if(r->task.c5 || r->c4_folded){
        /* The previous constrained goal, not the moving 180 ms blend.
         * Allow opposite corrections to unwind a saturated command. */
        if(w->capacity_error*delta>0 || w->gyro_clip_ms || (s->flags&U_PWM_CLIPPED))return;
        float feedback=(m->config.unified_depth_kp*z+m->config.unified_depth_kd*v)/
            r66_coord_estimate(&w->adaptive).lift_scale;
        float raw=m->config.unified_net_weight_n+s->depth_integral_force+feedback;
        delta=unified_clip(delta,fminf(0,C5_FZ_MIN_MN/1000-raw),fmaxf(0,C5_FZ_MAX_MN/1000-raw));
    }
    s->depth_integral_force=water_balance_limit(r,s->depth_integral_force+delta);
}

/* Depth positive down. Requests are in N here, converted to mN once at
 * the network boundary. Only accepted measurements update the trim. */
static inline float pilot9_vertical(water_work_t *w,water_result_t *r,motion_snapshot_t *m)
{
    const motion_config_t *c=&m->config;
    unified_state_t *s=&m->unified;
    const float z=m->depth_error_m,v=m->depth_rate_mps;
    if(r->task.wrist_grasp && w->grasp.stage<=GR_SECURE){
        /* Command negative heave at rest, even with zero/positive buoyancy.
         * Brake by speed, never by predicted depth at the contact surface. */
        if(w->grasp.stage==GR_SEEK)return unified_clip(4.f*(v-.025f),-.065f,.16f);
        /* Contact depth is not a hold target. Do not fight the closing
         * impulse; load the fins gently once the wrist has fully closed. */
        if(w->grasp.stage!=GR_SECURE)return 0;
        float remaining=m->depth_m-.01f*r->task.grasp_release_cm;
        float support=c->unified_net_weight_n+c->unified_depth_kd*fminf(v,0);
        return unified_clip(support,0,fminf(.10f,fmaxf(0,remaining)))*wrist_cosine(2*w->grasp.elapsed);
    }
    float prior=c->unified_net_weight_n;
    pilot9_update_trim(w,r,m);
    float balance=prior+s->depth_integral_force;
    if(r->task.wrist_grasp && w->grasp.stage==GR_RELEASE && balance>prior)
        balance=prior+w->grasp.position*s->depth_integral_force;
    /* The short-window derivative can exceed 20 cm/s during a pull, even
     * with 60 cm left. Blend back to the normal damper on approach. */
    float rate=v;
    if(r->task.wrist_assist){
        float far=unified_clip((z-.025f)/.10f,0,1);
        if(r->task.c5 && w->transient)far=1;
        rate+=far*(w->front.trend_mps-v);
    }
    float correction=c->unified_depth_kp*z+c->unified_depth_kd*rate;
    float demand=balance+correction/r66_coord_estimate(&w->adaptive).lift_scale;
    if(!isfinite(demand))return demand;
    if(r->task.wrist_assist){
        demand=wrist_fin_demand(&w->front,&r->task,demand,balance);
        /* The trend suppresses a sign reversal but can still request full
         * lift during the impulse. Use fast rise only to shed excess lift. */
        float relief=unified_clip((-v-.05f)/.10f,0,1);
        float high=r->task.c5?C5_FZ_MAX_MN/1000:.32f;
        float ceiling=high-relief*(high-fmaxf(0,balance));
        if(demand>ceiling){
            s->flags|=U_FORCE_LIMITED;
            demand=ceiling;
        }
    }
    if(r->task.wrist_assist || (r->task.wrist_grasp && w->grasp.stage==GR_LIFT)){
        /* Coast while still below the goal. Restore signed braking smoothly
         * over the first 2 cm of overshoot. Seek and ordinary hold are independent. */
        float floor_n=-.32f*unified_clip(-z/.02f,0,1);
        /* Do not brake into the wrist impulse or a pressure ripple. Signed
         * braking returns after the wake, only on genuine overshoot. */
        if(r->task.c5 && r->task.wrist_assist)
            floor_n=w->transient?0:-.32f*unified_clip((-z-.005f)/.02f,0,1);
        if(demand<floor_n){
            s->flags|=U_FORCE_LIMITED;
            demand=floor_n;
        }
    }
    return demand;
}

static inline bool pilot9_demand(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        float wrist,pilot9_gait_t *goal)
{
    const water_task_t *t=&r->task;
    unified_state_t *s=&m->unified;
    r66_coord_estimate_t est=r66_coord_estimate(&w->adaptive);
    float z=pilot9_vertical(w,r,m);
    s->flags&=~U_PWM_CLIPPED;
    if(!isfinite(z))return false;
    float yaw=0;
    if(water_heading(r->id)){
        float error=m->yaw_error_deg;
        if(fabsf(error)>175 && error*s->yaw_cycle.target_dps<0)error=-error;
        float raw=(t->enabled?t->yaw_kp:.054f)*error-
            (t->enabled?t->yaw_kd:.0233f)*s->filtered_yaw_rate_dps;
        float cap=t->enabled?.01f*t->yaw_pct:1;
        s->yaw_cycle.target_dps=WATER_DIRECT_SCALE_DPS*raw;
        raw=(s->yaw_cycle.target_dps-est.yaw_bias_dps)/est.yaw_gain_dps;
        if(!isfinite(raw))return false;
        yaw=unified_clip(raw,-cap,cap);
        if(raw!=yaw)s->flags|=U_YAW_RESIDUAL;
    }
    s->yaw_cycle.command=yaw;
    bool forward=r->id==WATER_FORWARD || (r->id==WATER_COORD && t->forward_pct>0);
    if((t->route_kind==ROUTE_DIVE_RISE && r->route_step==4) ||
       (t->route_kind==ROUTE_CRUISE && !r->route_step))forward=false;
    s->forward_request_n=forward?.2f*(t->enabled?.01f*t->forward_pct:1.f):0;
    s->forward_fraction=forward?(r->id==WATER_FORWARD?1.f:.5f*(1+cosf(m->yaw_error_deg*MOTION_PI/180))):0;
    if(t->maneuver){
        s->flags|=WATER_M_ACTIVE;
        s->forward_fraction*=1-.7f*fabsf(yaw);
    }
    s->target[4]=s->forward_request_n*s->forward_fraction;
    s->target[3]=.012f*yaw;
    s->target[2]=(t->c5 || r->c4_folded)?unified_clip(z,C5_FZ_MIN_MN/1000,C5_FZ_MAX_MN/1000):unified_clip(z,-.32f,.32f);
    if(s->target[2]!=z)s->flags|=U_FORCE_LIMITED;
    if(t->grasp_c4 || r->c4_folded){
        unsigned beta=t->grasp_c4?t->grasp_beta_pct:t->c5_beta_pct;
        c4_goal_t v;
        if(!c4_allocate(s->target[4]*1000,s->target[2]*1000,s->target[3]*1000,
                        r->c4_folded?1:0,.01f*beta,&v))return false;
        *goal=v.q;
    }else if(t->c5){
        if(wrist!=1 || !c5_inverse(s->target[4]*1000,s->target[2]*1000,s->target[3]*1000,
                                   .01f*t->c5_beta_pct,goal))return false;
    }else if(!pilot9_inverse(s->target[4]*1000,s->target[2]*1000,s->target[3]*1000,wrist,goal))return false;
    if(t->fast_stroke){
        /* Requested timing boost is applied to the network's own two
         * rate pairs, then bounded by the common joint-speed envelope. */
        float h=1+(t->lift_ratio-1)*unified_clip((z-.07f)/.09f,0,1);
        float k=t->stroke_ratio;
        float right=powf(goal->r0/goal->rp,(k-1)*.5f);
        float left=powf(goal->l0/goal->lp,(k-1)*.5f);
        goal->r0*=h*right;goal->rp*=h/right;
        goal->l0*=h*left;goal->lp*=h/left;
    }
    s->allocation_evaluations=1;
    ++s->allocations;
    return true;
}

/* Route headings are offsets from the single launch capture. Never
 * integrate an offset into the previous leg. One conversion advances at
 * most one leg, even if the same pressure frame spans many control ticks. */
static inline void water_route_step(water_work_t *w,water_result_t *r,motion_snapshot_t *m,uint64_t now)
{
    const water_task_t *t=&r->task;
    if(!w->route_started){
        w->route_origin_deg=m->target_yaw_deg;
        w->route_started=true;
        r->route_since_ms=now;
    }
    uint64_t stamp=m->depth_sample_ms;
    bool fresh=m->depth_valid && !m->depth_rejected && stamp && stamp<=now && now-stamp<=210 &&
        isfinite(m->depth_m) && stamp>=w->route_sample_ms;
    bool next=fresh && stamp>w->route_sample_ms;
    if(next)w->route_sample_ms=stamp;
    unsigned prev=r->route_step;
    if(t->route_kind==ROUTE_CRUISE){
        /* Pressure depth only. There is no bottom range measurement. */
        r->route_step=fresh && fabsf(m->depth_m-t->route_cm[0]/100.f)<=.050001f;
    }else if(prev<4){
        float err=m->depth_m-t->route_cm[prev]/100.f;
        if(next && (prev%2?err<=.020001f:err>=-.020001f))w->route_arrived=true;
        /* Finish a committed stroke before changing the target. */
        if(w->route_arrived && fresh && (w->front.stage<WR_CLOSE || w->front.stage==WR_RECOVER)){
            ++r->route_step;
            w->route_arrived=false;
            w->front=(wrist_front_t){0};
        }
    }
    if(prev!=r->route_step){
        r->route_since_ms=now;
        w->depth.next=0;
        w->capacity_error=0;
        w->adaptive=(r66_coord_adaptive_t){.estimate=w->adaptive.estimate};
    }
    unsigned i=t->route_kind==ROUTE_CRUISE?0:r->route_step<4?r->route_step:3;
    m->depth_target_m=t->route_cm[i]/100.f;
    m->depth_error_m=m->depth_m-m->depth_target_m;
    m->target_yaw_deg=motion_wrap_deg(w->route_origin_deg+t->route_yaw[i]);
    m->yaw_error_deg=motion_wrap_deg(m->target_yaw_deg-m->body_rpy_deg[2]);
}

/* One inverse-network evaluation per 20 ms. The oscillator and actual
 * five-channel output run at 200 Hz; no legacy allocator follows the net. */
static inline bool pilot9_step(water_work_t *w,water_result_t *r,motion_snapshot_t *m,
        uint64_t now,float dt,float rate,float limit,float a,float b,float min_hz,float max_hz)
{
    const water_task_t *t=&r->task;
    unified_state_t *s=&m->unified;
    r66_closed_t *clock=&w->depth;
    bool transient=false;
    float wrist=r->wrist==WATER_OPEN?1:-1;
    if(t->route_kind)water_route_step(w,r,m,now);
    if(t->route_kind==ROUTE_DIVE_RISE && !(r->route_step%2)){
        r->wrist_phase="fin";
        r->wrist_pwm_us=C5_OPEN_US;
    }else if(t->wrist_assist){
        wrist_assist_update(&w->front,r,m,now,dt);
        transient=t->c5?(w->front.stage>=WR_CLOSE):wrist_transient(&w->front,t);
        wrist=1-2*w->front.position;
    }else if(t->wrist_grasp){
        grasp_stage_t before=w->grasp.stage;
        grasp_step(&w->grasp,r,m,now,dt);
        /* Shed the extra upward trim with the release command. Actual
         * detachment is unknown; normal trim resumes after opening. */
        if(before==GR_RELEASE && w->grasp.stage==GR_DONE)
            s->depth_integral_force=fminf(0,s->depth_integral_force);
        if(before!=w->grasp.stage)clock->next=0;
        transient=grasp_transient(&w->grasp);
        wrist=1-2*w->grasp.position;
    }
    /* Classify the command on every 200 Hz tick, before the 50 Hz allocation.
     * Both strokes use the folded proxy until the exact OPEN command. */
    bool endpoint=t->grasp_c4 || (t->c5 && t->wrist_assist);
    bool folded=endpoint && r->wrist_pwm_us!=C5_OPEN_US;
    if(folded!=r->c4_folded){
        r->c4_folded=folded;
        clock->next=0;
        w->capacity_error=0;
    }
    if(transient!=w->transient){
        w->adaptive=(r66_coord_adaptive_t){.estimate=w->adaptive.estimate};
        w->transient=transient;
        clock->next=0;
    }
    w->locked=water_heading(r->id);
    if(w->locked && !r->effective)r->effective=WATER_DIRECT_SCALE_DPS;
    if(!w->gyro_clip_ms)s->filtered_yaw_rate_dps+=dt/(.15f+dt)*(rate-s->filtered_yaw_rate_dps);
    clock->elapsed+=dt;
    clock->next-=dt;
    bool lifting=t->wrist_grasp && w->grasp.stage==GR_LIFT;
    bool wide_model=t->c5 || t->grasp_c4;
    bool c4=t->grasp_c4 || folded;
    if(clock->next<=0){
        clock->next+=.020f;
        /* Keep the last actuator limit through this pressure update only. */
        s->flags=U_MODEL_EXTRAPOLATED|(wide_model?(s->flags&U_PWM_CLIPPED):0);
        if(r->c4_folded)s->flags|=WATER_C4_FOLDED;
        pilot9_gait_t goal;
        if(!pilot9_demand(w,r,m,wrist,&goal))return false;
        if(!endpoint)pilot9_limits(&goal,t,min_hz,max_hz,a,b,limit,lifting);
        if(wide_model){
            /* Only persistent allocation error invalidates a fitted axis.
             * A clipped PWM step still disqualifies the whole beat. */
            float f[3];
            if(c4?!c4_forward(&goal,folded,f):!c5_forward(&goal,f))return false;
            float dz=s->target[2]-.001f*f[1];
            w->capacity_error=0;
            if(fabsf(dz)>fmaxf(.005f,.05f*fabsf(s->target[2]))){
                s->flags|=U_DEPTH_RESIDUAL;
                w->capacity_error=dz;
            }
            if(fabsf(s->target[3]-.001f*f[2])>.0012f)s->flags|=U_YAW_RESIDUAL;
            if(fabsf(s->target[4]-.001f*f[0])>.010f)s->flags|=U_FORWARD_RESIDUAL;
        }
        pilot9_pack(s->goal,&goal);
        if(s->allocations==1){
            float start=s->q[U_F];
            memcpy(s->q,s->goal,sizeof s->q);
            s->q[U_F]=start;
        }
    }
    if(w->gyro_clip_ms)s->flags|=U_IMU_HELD;
    else s->flags&=~U_IMU_HELD;
    float blend=dt/((t->maneuver?.12f:.18f)+dt);
    for(unsigned i=0;i<UQ_COUNT;i++){
        if(i>=U_W && i<=U_AR)s->q[i]*=expf(blend*logf(s->goal[i]/s->q[i]));
        else s->q[i]+=blend*(s->goal[i]-s->q[i]);
    }
    pilot9_gait_t gait=pilot9_unpack(s->q);
    if(!endpoint)pilot9_limits(&gait,t,min_hz,max_hz,a,b,limit,lifting);
    pilot9_pack(s->q,&gait);
    float phase=s->phase;
    s->phase=fmodf(phase+2*MOTION_PI*gait.f*dt,2*MOTION_PI);
    w->beat_end=s->phase<phase;
    s->ramp=fminf(1,clock->elapsed/.75f);
    s->last_dt=dt;
    if(s->ramp<1)s->flags|=U_STARTING;
    float force[3];
    if(!pilot9_angles(&gait,s->phase,s->angles_deg))return false;
    if(c4?!c4_forward(&gait,folded,force):wide_model?!c5_forward(&gait,force):!pilot9_forward(&gait,wrist,force))return false;
    s->wrench[0]=force[0]*.001f;s->wrench[2]=force[1]*.001f;s->wrench[5]=force[2]*.001f;
    s->residual[2]=s->target[2]-s->wrench[2];
    s->residual[3]=s->target[3]-s->wrench[5];
    s->residual[4]=s->target[4]-s->wrench[0];
    /* The decoder supplies the target. The continuous oscillator can still
     * contain the previous endpoint during a transition. Never recrop it. */
    if(endpoint)return pilot9_valid_gait(&gait) && motion_range(gait.f,.19999f,1.50001f) &&
        c4_sweep(gait)<=75.001f && motion_range(gait.b,0,60.001f);
    return motion_range(gait.f,min_hz,max_hz) && fabsf(gait.a)+fabsf(gait.c)+fabsf(gait.d)<=limit &&
        fabsf(gait.a)<=a && motion_range(gait.b,0,b) &&
        (t->c5 && limit==C5_MAX_DEG?water_c5_angles(s->angles_deg):water_angles_within(limit,s->angles_deg));
}
