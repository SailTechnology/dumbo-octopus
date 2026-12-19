#pragma once

#include "unified_control.h"
#include "r66_closed_map.h"
#include "pool_trial_sequence.h"

/* Offline harness IDs, not wire commands or persistent tuning fields. */
enum { R66_HOLD=8, R66_CRUISE=9 };
typedef struct {
    uint8_t mode, count, samples, valid_beats, weak;
    bool bad_beat;
    float elapsed, next, last_sample, depth[10], stamp[10], error[3];
    float sum_error, sum_rate, last_yaw, trim, drive, demand, hz_goal;
    float dz, vz, response;
} r66_closed_t;

static inline bool r66_trial_config(const motion_config_t *c)
{
    return c->controller_id==3 && c->stabilize && c->depth_hold && c->autonomous &&
        c->unified_bench_frame && !c->inertial_assist && !c->unified_adaptation &&
        !c->unified_yaw_disable_eq && !c->unified_yaw_disable_dw &&
        !c->unified_yaw_response_dps && !c->unified_yaw_autotrim && !c->unified_heading_gate &&
        !c->unified_yaw_recovery && !c->unified_yaw_recheck && !c->unified_cruise_refine &&
        c->unified_identification_mode==U_IDENTIFICATION_OFF && !c->yaw_rate_dps &&
        !c->forward_force_n && c->unified_frequency_max_hz>=1 && c->unified_frequency_max_hz<=1.25f &&
        c->unified_net_weight_n>=.060f && c->unified_net_weight_n<=.095f;
}

static inline float r66_node(unsigned mode,unsigned index,unsigned axis,float drive)
{
    const float (*row)[6]=r66_mean[mode][index];
    float u=(axis==1 || axis==3 || axis==5)?drive:fabsf(drive);
    return row[0][axis]+u*(row[1][axis]-row[0][axis]);
}

static inline float r66_predict(unsigned mode,float hz,float drive,unsigned axis)
{
    unsigned i=0;
    while(i+2<R66_CFD_N && hz>r66_grid_hz[i+1])++i;
    float t=(hz-r66_grid_hz[i])/(r66_grid_hz[i+1]-r66_grid_hz[i]);
    float a=r66_node(mode,i,axis,drive);
    return a+t*(r66_node(mode,i+1,axis,drive)-a);
}

static inline float r66_hz(unsigned mode,float force,float drive,float ceiling)
{
    unsigned i=0;
    while(i+2<R66_CFD_N && force>r66_node(mode,i+1,2,drive))++i;
    float a=r66_node(mode,i,2,drive);
    float t=(force-a)/(r66_node(mode,i+1,2,drive)-a);
    return unified_clip(r66_grid_hz[i]+t*(r66_grid_hz[i+1]-r66_grid_hz[i]),r66_grid_hz[0],ceiling);
}

/* Depth positive down. Regress accepted, distinct pressure samples on actual
 * sample time; a rejected frame never injects a fictitious zero velocity. */
static inline void r66_pressure(r66_closed_t *b,float z,float stamp)
{
    if(b->count && stamp<=b->stamp[b->count-1])return;
    if(b->count==10) {
        memmove(b->depth,b->depth+1,9*sizeof(float));
        memmove(b->stamp,b->stamp+1,9*sizeof(float));
        --b->count;
    }
    b->depth[b->count]=z;
    b->stamp[b->count++]=stamp;
    float mean=0,mid=0,xx=0,xz=0;
    for(unsigned j=0;j<b->count;++j){mean+=b->depth[j];mid+=b->stamp[j];}
    mid/=b->count;mean/=b->count;
    for(unsigned j=0;j<b->count;++j){
        float x=b->stamp[j]-mid;
        xx+=x*x;xz+=x*(b->depth[j]-mean);
    }
    b->vz=b->count>=5 && xx>.03f?unified_clip(xz/xx,-.20f,.20f):0;
    b->dz=mean+.40f*b->vz;
}

static inline bool r66_beat(r66_closed_t *b,float yaw)
{
    float e=b->sum_error/10,rate=b->sum_rate/10;
    float progress=remainderf(yaw-b->last_yaw,360)*(e>=0?1:-1);
    if(fabsf(e)>38 && fabsf(b->drive)>.50f && progress<1)++b->weak;
    else b->weak=0;
    if(b->weak>=3)return false;
    if(!b->bad_beat && fabsf(e)<22 && fabsf(rate)<7 && fabsf(b->dz)<.06f && fabsf(b->vz)<.045f){
        b->error[0]=b->error[1];b->error[1]=b->error[2];b->error[2]=e;
        if(b->valid_beats<3)++b->valid_beats;
        if(b->valid_beats==3){
            if(e*b->error[0]>0 && e*b->error[1]>0){
                float delta=.0183879f*(e+b->error[0]+b->error[1])/3;
                b->trim=unified_clip(b->trim+unified_clip(delta,-.105f,.105f),-.85f,.85f);
            }else if(e*b->trim<0 && fabsf(e)>1.5f)b->trim*=.94f;
        }
    }else b->valid_beats=0;
    b->last_yaw=yaw;b->bad_beat=false;
    b->samples=0;b->sum_error=0;b->sum_rate=0;
    return true;
}

static inline const char *r66_step(r66_closed_t *b,unified_state_t *s,const motion_config_t *c,
    float dt,const float rpy[3],const float rate[3],float error,float depth,float stamp)
{
    if((b->mode!=R66_HOLD && b->mode!=R66_CRUISE) || !r66_trial_config(c) ||
       !isfinite(dt) || dt<=0 || dt>.030f ||
       !isfinite(depth) || !isfinite(stamp) || !isfinite(error))return "cfd_input";
    bool cruise=b->mode==R66_CRUISE;
    if(fabsf(rpy[0])>=POOL_TRIAL_TILT_LIMIT_DEG || fabsf(rpy[1])>=POOL_TRIAL_TILT_LIMIT_DEG ||
       fabsf(depth)>=POOL_TRIAL_HOLD_DEPTH_LIMIT_M)return "cfd_envelope";
    if(cruise && fabsf(error)>45)return "cfd_course_lost";
    if(!s->initialized){
        bool held=s->depth_held;
        unified_reset(s,c);s->initialized=true;s->depth_held=held;
        s->q[U_F]=b->hz_goal=1;b->last_yaw=rpy[2];b->response=1;
        s->q[U_W]=cruise?-.20f:0;
        s->q[U_A]=45;s->q[U_AP]=-30;s->q[U_B]=40;
    }
    b->elapsed+=dt;
    if(s->depth_held || fabsf(rpy[0])>15 || fabsf(rpy[1])>15 || s->ramp<1)b->bad_beat=true;
    b->next-=s->q[U_F]*dt;
    if(b->next<=0){
        b->next+=.1f;
        float interval=b->elapsed-b->last_sample;b->last_sample=b->elapsed;
        if(interval>.18f)return "cfd_timing";
        if(!s->depth_held)r66_pressure(b,depth,stamp);
        if(b->samples==10 && !r66_beat(b,rpy[2]))return "cfd_yaw_lost";
        if(fabsf(error)>165 && error*s->yaw_feedback<0)error=-error;
        s->yaw_feedback=error;
        float omega=unified_heading_rate_dps(rpy,rate);
        s->filtered_yaw_rate_dps+=interval/(.1153919f+interval)*(omega-s->filtered_yaw_rate_dps);
        b->sum_error+=error;b->sum_rate+=s->filtered_yaw_rate_dps;++b->samples;
        if(!(b->response>=.7f && b->response<=1.3f))return "cfd_response";
        float moment=(unified_clip(.5938043f*error,-26,26)-.35f*s->filtered_yaw_rate_dps)/(7.4f*b->response)+
            .1864762f*tanhf(error/4.1020531f)+b->trim;
        /* SI internally for depth, mN / mN m in the CFD lookup. */
        float target=c->unified_net_weight_n+.31038f*b->dz+.49186f*b->vz+s->depth_integral_force;
        float ceiling=c->unified_frequency_max_hz;
        float hz=s->q[U_F];
        for(unsigned k=0;k<3;++k){
            b->demand=unified_clip(moment/r66_predict(cruise,hz,1,5),-1,1);
            hz=r66_hz(cruise,1000*target,b->demand,ceiling);
        }
        float lo=.001f*r66_predict(cruise,.8f,b->demand,2);
        float hi=.001f*r66_predict(cruise,ceiling,b->demand,2);
        s->flags=U_ESTIMATOR_UNEXCITED;
        if(target<lo || target>hi)s->flags|=U_FORCE_LIMITED|U_DEPTH_RESIDUAL;
        if(fabsf(b->demand)>=.9999f)s->flags|=U_YAW_RESIDUAL;
        if(fabsf(b->demand)>.96f || (s->flags&U_FORCE_LIMITED))b->bad_beat=true;
        if(!s->depth_held && b->count==10 && s->ramp>=1 &&
           (target<hi || b->dz<0) && (target>lo || b->dz>0))
            s->depth_integral_force=unified_clip(s->depth_integral_force+
                .080f*interval*unified_clip(b->dz,-.045f,.045f),-.040f,.040f);
        b->hz_goal=hz;
        s->target[2]=target;s->target[3]=moment*.001f;
        ++s->allocations;s->allocation_evaluations=3;
    }
    float limit=cruise?2.2f:2.f;
    b->drive+=unified_clip(b->demand-b->drive,-limit*dt,limit*dt);
    s->q[U_F]+=unified_clip(b->hz_goal-s->q[U_F],-.5f*dt,.5f*dt);
    s->q[U_DW]=(cruise?-.15f:-.10f)*b->drive;
    s->q[U_EQ]=cruise?0:5*b->drive;
    s->phase=fmodf(s->phase+6.28318530718f*s->q[U_F]*dt,6.28318530718f);
    s->ramp=fminf(1,b->elapsed/.75f);s->last_dt=dt;
    s->flags&=~(U_DEPTH_HELD|U_STARTING);
    if(s->depth_held)s->flags|=U_DEPTH_HELD;
    if(s->ramp<1)s->flags|=U_STARTING;
    unified_angles(s->q,s->phase,s->angles_deg);
    for(unsigned k=0;k<4;k++)if(!isfinite(s->angles_deg[k]))return "cfd_numeric";
    for(unsigned k=0;k<6;k++)s->wrench[k]=.001f*r66_predict(cruise,s->q[U_F],b->drive,k);
    s->residual[2]=s->target[2]-s->wrench[2];s->residual[3]=s->target[3]-s->wrench[5];
    return NULL;
}
