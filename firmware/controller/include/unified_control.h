#pragma once
#include "allocator.h"

#define UNIFIED_ESTIMATE_COUNT 5
#define UNIFIED_WINDOW_CAP 128
#define UNIFIED_ROLL_INERTIA 0.0014217774f
#define UNIFIED_FIN_ARM_M 0.0887629f
#define UNIFIED_ALLOCATION_S .10f
typedef struct {
    /* effective roll/pitch disturbance Nm, forward/vertical force scales,
     * and net downward load N. These are conditional model estimates. */
    float theta[5],sigma[5],normal[5][5],rhs[5];
    float elapsed,cycles,last_sample_s;
    float sum_t,sum_tt,sum_v[3],sum_tv[3],sum_rate[3],sum_w[6],sum_up[3],sum_vdrag;
    unsigned count,updates;
    bool vertical_identifiable,physical_cg_identifiable;
} unified_estimator_t;
typedef struct {
    bool initialized,depth_held,roll_braking;
    float q[UQ_COUNT],angles_deg[4],wrench[6],target[5],residual[5],phase;
    float goal[UQ_COUNT],range[5],ramp,roll_arm_speed_mps,roll_stop_deg;
    float depth_integral_force,yaw_integral_moment,attitude_integral[2];
    float filtered_yaw_rate_dps,hover_yaw_feedback;
    float trim_deg[2],up[3],heading[3],accumulator,last_dt;
    unsigned flags,allocation_evaluations,allocations;
    unified_estimator_t estimator;
} unified_state_t;

static inline void unified_estimator_reset(unified_estimator_t *e,const motion_config_t *c)
{
    memset(e,0,sizeof(*e));e->theta[2]=e->theta[3]=1;e->theta[4]=c->unified_net_weight_n;
    float stddev[5]={.004f,.004f,.35f,.35f,.03f};
    for(unsigned i=0;i<5;i++)e->sigma[i]=stddev[i];
}
static inline void unified_reset(unified_state_t *s,const motion_config_t *c)
{
    memset(s,0,sizeof(*s));unified_seed(c->unified_frequency_max_hz,s->q);
    unified_estimator_reset(&s->estimator,c);
}
static inline bool unified_solve5(float a[5][5],const float b[5],float x[5],float stddev[5])
{
    float m[5][11];
    for(unsigned i=0;i<5;i++)for(unsigned j=0;j<11;j++)m[i][j]=j<5?a[i][j]:j==5?b[i]:(j-6==i?1:0);
    for(unsigned i=0;i<5;i++) {
        unsigned pivot=i;for(unsigned j=i+1;j<5;j++)if(fabsf(m[j][i])>fabsf(m[pivot][i]))pivot=j;
        if(fabsf(m[pivot][i])<1e-9f)return false;
        for(unsigned k=0;k<11;k++){float t=m[i][k];m[i][k]=m[pivot][k];m[pivot][k]=t;}
        float d=m[i][i];for(unsigned k=0;k<11;k++)m[i][k]/=d;
        for(unsigned j=0;j<5;j++)if(j!=i){float r=m[j][i];for(unsigned k=0;k<11;k++)m[j][k]-=r*m[i][k];}
    }
    for(unsigned i=0;i<5;i++){x[i]=m[i][5];stddev[i]=sqrtf(fmaxf(0,m[i][i+6]));if(!isfinite(x[i]))return false;}
    return true;
}

static inline void unified_observation(unified_estimator_t *e,const float row[5],float value,float noise)
{
    float precision=1/(noise*noise);
    for(unsigned i=0;i<5;i++) {
        e->rhs[i]+=precision*row[i]*value;
        for(unsigned j=0;j<5;j++)e->normal[i][j]+=precision*row[i]*row[j];
    }
}

/* Nonoverlapping two-cycle windows. Slopes use every pressure-rate/gyro sample
 * by least-squares regression, not noisy endpoint differences. */
static inline void unified_estimator_sample(unified_state_t *s,const motion_config_t *c,float dt,
                                             const float rate[3],float depth_rate,bool valid)
{
    unified_estimator_t *e=&s->estimator;
    if(!c->unified_adaptation || !valid || !(dt>0) || dt>.25f) {
        e->elapsed=e->cycles=e->last_sample_s=0;e->count=0;
        memset(e->sum_v,0,sizeof e->sum_v);memset(e->sum_tv,0,sizeof e->sum_tv);
        memset(e->sum_w,0,sizeof e->sum_w);memset(e->sum_up,0,sizeof e->sum_up);
        e->sum_t=e->sum_tt=e->sum_vdrag=0;return;
    }
    e->elapsed+=dt;e->cycles+=s->q[U_F]*dt;
    if(e->elapsed-e->last_sample_s<.049f)return;
    e->last_sample_s=e->elapsed;
    float v[3]={rate[0]*.01745329252f,rate[1]*.01745329252f,depth_rate};
    float model_w[6];unified_model(s->q,c->gait_mode,model_w);
    e->sum_t+=e->elapsed;e->sum_tt+=e->elapsed*e->elapsed;
    for(unsigned i=0;i<3;i++) {
        e->sum_v[i]+=v[i];e->sum_tv[i]+=e->elapsed*v[i];e->sum_up[i]+=s->up[i];
    }
    for(unsigned i=0;i<6;i++)e->sum_w[i]+=model_w[i];
    e->sum_vdrag+=depth_rate*fabsf(depth_rate);++e->count;
    if(e->cycles<2 || e->count<8)return;
    float n=(float)e->count,denom=e->sum_tt-e->sum_t*e->sum_t/n;
    if(denom>1e-5f) {
        float slope[3],up[3],w[6];
        for(unsigned i=0;i<3;i++){slope[i]=(e->sum_tv[i]-e->sum_t*e->sum_v[i]/n)/denom;up[i]=e->sum_up[i]/n;}
        for(unsigned i=0;i<6;i++)w[i]=e->sum_w[i]/n;
        float zr[5]={0,0,up[0]*w[0]+up[1]*w[1],up[2]*w[2],-1};
        float load=-c->unified_mass_kg*slope[2]-c->unified_vertical_drag*e->sum_vdrag/n;
        unified_observation(e,zr,load,.025f);
        float buoyancy=c->unified_mass_kg*9.80665f-e->theta[4];
        float restoring[2]={buoyancy*(-.00001049063f*up[2]-.0047925075f*up[1]),
                              buoyancy*(.0047925075f*up[0]+.00012023486f*up[2])};
        /* Angular samples support an effective trim estimate. Unmeasured
         * angular hydrodynamics are covered by its prior/noise, not CG truth. */
        for(unsigned axis=0;axis<2;axis++) {
            float row[5]={0};row[axis]=up[2];row[3]=w[3+axis];
            float angular=(axis?.0014756201f:UNIFIED_ROLL_INERTIA)*slope[axis]+
                .001f*e->sum_v[axis]/n-restoring[axis];
            unified_observation(e,row,angular,.002f);
        }
        float stddev[5]={.004f,.004f,.35f,.35f,.03f};
        float prior[5]={0,0,1,1,c->unified_net_weight_n},a[5][5],b[5],x[5],sd[5];
        for(unsigned i=0;i<5;i++)for(unsigned j=0;j<5;j++)a[i][j]=e->normal[i][j];
        for(unsigned i=0;i<5;i++){float precision=1/(stddev[i]*stddev[i]);a[i][i]+=precision;b[i]=e->rhs[i]+precision*prior[i];}
        if(unified_solve5(a,b,x,sd)) {
            /* No forward velocity measurement means forward force gain is
             * deliberately left at its prior, even if cross-terms suggest it. */
            x[2]=1;sd[2]=stddev[2];
            if(x[3]>.1f && x[3]<4 && fabsf(x[4])<2 && fabsf(x[0])<.2f && fabsf(x[1])<.2f) {
                memcpy(e->theta,x,sizeof x);memcpy(e->sigma,sd,sizeof sd);++e->updates;
            }
        }
        /* Schur complement measures vertical scale information after the
         * constant load has been removed, rather than counting samples. */
        float info=e->normal[3][3]-e->normal[3][4]*e->normal[4][3]/fmaxf(e->normal[4][4],1e-9f);
        e->vertical_identifiable=info>25 && e->sigma[3]<.15f;
        e->physical_cg_identifiable=false;
        /* Exponential forgetting allows slow buoyancy/CG changes. */
        for(unsigned i=0;i<5;i++){e->rhs[i]*=.97f;for(unsigned j=0;j<5;j++)e->normal[i][j]*=.97f;}
    }
    e->elapsed=e->cycles=e->last_sample_s=e->sum_t=e->sum_tt=e->sum_vdrag=0;e->count=0;
    memset(e->sum_v,0,sizeof e->sum_v);memset(e->sum_tv,0,sizeof e->sum_tv);
    memset(e->sum_w,0,sizeof e->sum_w);memset(e->sum_up,0,sizeof e->sum_up);
}

static inline void unified_axes(const float rpy[3],float up[3],float heading[3])
{
    float roll=rpy[0]*.01745329252f,pitch=rpy[1]*.01745329252f;
    up[0]=-sinf(pitch);up[1]=sinf(roll)*cosf(pitch);up[2]=cosf(roll)*cosf(pitch);
    /* R^T times world up and the current horizontal heading. */
    heading[0]=cosf(pitch);heading[1]=sinf(roll)*sinf(pitch);heading[2]=cosf(roll)*sinf(pitch);
}

/* Never turn unmet torque/force into an opposite-sign integral bias. */
static inline float unified_integral(float value,float increment,float residual,float tolerance,
                                     float unwinding,float limit)
{
    if(fabsf(residual)>tolerance) {
        if(increment*residual>0)increment=0;
        if(value*residual>0)value-=copysignf(fminf(fabsf(value),fabsf(residual)*unwinding),value);
    }
    return unified_clip(value+increment,-limit,limit);
}

/* Keep roll soft: damping is useful, but the hull's passive righting moment
 * dominates fin authority. Use only a bounded moment request and reserve the
 * reverse request for inertia-limited braking. These are nominal estimates,
 * not identified underwater inertia or fin-torque data. */
static inline float unified_roll_demand(unified_state_t *s,const motion_config_t *c,
                                        float excess,float omega,float integral)
{
    float fn=fminf(1.5f,c->unified_frequency_max_hz);
    float torque=0.0030f*(fn/1.5f)*(fn/1.5f);
    float stopping=UNIFIED_ROLL_INERTIA*omega*omega/(2*fmaxf(torque,1e-6f));
    s->roll_stop_deg=stopping*57.29577951f;
    s->roll_arm_speed_mps=omega*UNIFIED_FIN_ARM_M;
    s->roll_braking=fabsf(s->roll_arm_speed_mps)>.06f ||
        (omega*excess>0 && stopping+fabsf(omega)*UNIFIED_ALLOCATION_S>=fabsf(excess));
    if(s->roll_braking)
        return -copysignf(torque,omega);
    return unified_clip(c->unified_attitude_kp*excess-c->unified_attitude_kd*omega+integral,
                        -torque,torque);
}

static inline float unified_hover_yaw_feedback(unified_state_t *s,float error_deg)
{
    float error=remainderf(error_deg,360.0f);
    /* Keep the chosen turn within five degrees of the antipode. At larger
     * errors retain full correction instead of sin(error) fading to zero. */
    if(fabsf(error)>175.0f && error*s->hover_yaw_feedback<0)
        error=copysignf(fabsf(error),s->hover_yaw_feedback);
    s->hover_yaw_feedback=sinf(unified_clip(error,-90.0f,90.0f)*.01745329252f);
    return s->hover_yaw_feedback;
}

static inline float unified_heading_rate_dps(const float rpy[3],const float rate[3])
{
    const float rad=.01745329252f;
    /* Euler heading rate includes body pitch rate when rolled. Bound the
     * denominator where a near-vertical heading becomes ill-conditioned. */
    return (sinf(rpy[0]*rad)*rate[1]+cosf(rpy[0]*rad)*rate[2])/
        fmaxf(.25f,cosf(rpy[1]*rad));
}

static inline bool unified_update(unified_state_t *s,const motion_config_t *c,float dt,bool imu_valid,
                                    const float rpy[3],const float rate[3],float yaw_error,
                                    bool depth_valid,float depth_error,float depth_rate,
                                    float target_rate,float target_accel)
{
    if(!isfinite(dt) || dt<=0 || (depth_valid && (!isfinite(depth_error) ||
       !isfinite(depth_rate) || !isfinite(target_rate) || !isfinite(target_accel))))return false;
    if(!s->initialized){
        bool held=s->depth_held;
        unified_reset(s,c);s->initialized=true;s->depth_held=held;
    }
    if(!imu_valid){s->flags|=U_IMU_HELD;unified_estimator_sample(s,c,dt,rate,depth_rate,false);return true;}
    unified_axes(rpy,s->up,s->heading);
    s->filtered_yaw_rate_dps+=dt/(.25f+dt)*
        (unified_heading_rate_dps(rpy,rate)-s->filtered_yaw_rate_dps);
    if(s->depth_held)depth_rate=0;
    float omega=rate[0]*.01745329252f;
    s->roll_arm_speed_mps=omega*UNIFIED_FIN_ARM_M;
    bool rapid=fabsf(s->roll_arm_speed_mps)>.06f;
    bool adaptive=depth_valid && !s->depth_held && !rapid && s->ramp>=1;
    unified_estimator_sample(s,c,dt,rate,depth_rate,adaptive);
    unified_allocation_problem_t p;
    memcpy(p.up,s->up,sizeof p.up);memcpy(p.heading,s->heading,sizeof p.heading);
    unified_estimator_t *e=&s->estimator;
    bool solve=!s->allocations || s->accumulator>=UNIFIED_ALLOCATION_S-1e-6f;
    if(solve)unified_problem(&p,c);
    p.mode=c->gait_mode;p.scale_f=1;p.evaluations=0;
    p.scale_z=e->vertical_identifiable?e->theta[3]:1;
    if(solve) {
        float update_dt=fminf(.15f,s->accumulator);s->accumulator=0;
        if(!s->allocations)memcpy(s->q,p.start,sizeof s->q);
        float net_load=e->vertical_identifiable?e->theta[4]:c->unified_net_weight_n;
        float buoyancy=c->unified_mass_kg*9.80665f-net_load;
        /* A posterior is used for trim only when its disturbance uncertainty
         * is small and the force scale is distinguishable from net load. */
        bool trim_valid=e->vertical_identifiable && e->sigma[0]<.002f && e->sigma[1]<.002f;
        float kz=fmaxf(.001f,buoyancy*.0047925075f);
        s->trim_deg[0]=trim_valid?atan2f(e->theta[0],kz)*57.29577951f:0;
        s->trim_deg[1]=trim_valid?atan2f(e->theta[1],kz)*57.29577951f:0;
        float angle_error[2]={remainderf(c->target_roll_deg+s->trim_deg[0]-rpy[0],360)*.01745329252f,
            remainderf(c->target_pitch_deg+s->trim_deg[1]-rpy[1],360)*.01745329252f};
        float band=c->unified_attitude_band_deg*.01745329252f;
        float angle_excess[2]={angle_error[0]-unified_clip(angle_error[0],-band,band),
            angle_error[1]-unified_clip(angle_error[1],-band,band)};
        float unwind=c->unified_antiwindup*update_dt;
        for(unsigned i=0;i<2;i++) {
            if(!rapid && s->ramp>=1)s->attitude_integral[i]=unified_integral(s->attitude_integral[i],
                c->unified_attitude_ki*angle_excess[i]*update_dt,s->residual[i],p.attitude_tolerance,unwind,.0008f);
        }
        p.target[0]=unified_roll_demand(s,c,angle_excess[0],omega,s->attitude_integral[0]);
        float fn=fminf(1.5f,c->unified_frequency_max_hz);
        float pitch_limit=.0022f*(fn/1.5f)*(fn/1.5f);
        p.target[1]=unified_clip(c->unified_attitude_kp*angle_excess[1]-
            c->unified_attitude_kd*rate[1]*.01745329252f+s->attitude_integral[1],
            -pitch_limit,pitch_limit);
        unified_local_bounds(&p,s->q);
        memcpy(s->q,p.start,sizeof s->q);
        bool limited=false;
        if(depth_valid&&c->depth_hold) {
            float fn=fminf(1.5f,c->unified_frequency_max_hz);
            float b_limit=fmaxf(p.start[U_B],p.high[U_B]);
            float limit=.14f*b_limit*b_limit/1600*fn*fn;
            float base=net_load+c->unified_depth_kp*depth_error+
                c->unified_depth_kd*(depth_rate-target_rate)-c->unified_mass_kg*target_accel+
                -c->unified_vertical_drag*depth_rate*fabsf(depth_rate);
            if(!s->depth_held && s->ramp>=1) {
                float candidate=unified_integral(s->depth_integral_force,
                    c->unified_depth_ki*depth_error*update_dt,s->residual[2],.005f,unwind,fminf(limit,.12f));
                float old_raw=base+s->depth_integral_force,new_raw=base+candidate;
                bool saturated_same_direction=fabsf(old_raw)>limit &&
                    fabsf(new_raw)>fabsf(old_raw);
                if(!saturated_same_direction)
                    s->depth_integral_force=candidate;
            }
            float demand=base+s->depth_integral_force;
            p.target[2]=unified_clip(demand,-limit,limit);
            limited=demand!=p.target[2];
        } else p.target[2]=c->unified_net_weight_n;
        bool hover=unified_hover_hold(c);
        float yaw_rad=yaw_error*.01745329252f;
        /* Suppress stroke-frequency gyro ripple in the hover damping term. */
        float yaw_feedback=hover?unified_hover_yaw_feedback(s,yaw_error):yaw_rad;
        float yaw_rate=hover?s->filtered_yaw_rate_dps:rate[2];
        if(s->ramp>=1)s->yaw_integral_moment=unified_integral(s->yaw_integral_moment,
            c->unified_yaw_ki*yaw_feedback*update_dt,s->residual[3],.0002f,unwind,.002f);
        p.target[3]=c->unified_yaw_kp*yaw_feedback+
            c->unified_yaw_kd*(c->yaw_rate_dps-yaw_rate)*.01745329252f+s->yaw_integral_moment;
        p.target[4]=c->forward_force_n;
        float candidate[UQ_COUNT],w[6],residual[5];
        unified_allocate(&p,candidate,w,residual);bool finite=true;
        for(unsigned i=0;i<UQ_COUNT;i++)finite=finite&&isfinite(candidate[i]);
        for(unsigned i=0;i<6;i++)finite=finite&&isfinite(w[i]);
        for(unsigned i=0;i<5;i++)finite=finite&&isfinite(p.target[i])&&isfinite(residual[i]);
        if(!finite)return false;
        memcpy(s->goal,candidate,sizeof candidate);memcpy(s->range,p.range,sizeof p.range);
        s->flags=limited?U_FORCE_LIMITED:0;
        memcpy(s->target,p.target,sizeof s->target);s->allocation_evaluations=p.evaluations;++s->allocations;
    }
    float blend=fminf(1,dt/(UNIFIED_ALLOCATION_S-s->accumulator));
    for(unsigned i=0;i<UQ_COUNT;i++)s->q[i]+=blend*(s->goal[i]-s->q[i]);
    s->accumulator+=dt;
    s->ramp=fminf(1,s->ramp+dt/.75f);
    memcpy(p.target,s->target,sizeof p.target);memcpy(p.range,s->range,sizeof p.range);
    p.attitude_tolerance=.0002f;
    s->flags=(s->flags&U_FORCE_LIMITED)|unified_result(&p,s->q,s->wrench,s->residual);
    if(!e->vertical_identifiable)s->flags|=U_ESTIMATOR_UNEXCITED;
    if(s->depth_held)s->flags|=U_DEPTH_HELD;
    if(s->ramp<1)s->flags|=U_STARTING;
    if(s->roll_braking)s->flags|=U_ROLL_BRAKING;
    if(rapid)s->flags|=U_ROLL_FLOW;
    s->phase=fmodf(s->phase+6.28318530718f*s->q[U_F]*dt,6.28318530718f);
    unified_angles(s->q,s->phase,s->angles_deg);s->last_dt=dt;
    for(unsigned i=0;i<4;i++)if(!isfinite(s->angles_deg[i]))return false;
    return true;
}
