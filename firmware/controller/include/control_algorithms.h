#pragma once
/* Pure controller interface: no SDK, transport, NVS or PWM writes. */
#include "parameter_types.h"
#include <string.h>
typedef struct {
    float integral[3], previous_rate[3], derivative[3];
    float target[3], p[3], i[3], d[3], ff[3];
    bool initialized;
} controller_state_t;
static inline float control_clip(float v,float lo,float hi) {return fminf(hi,fmaxf(lo,v));}
static inline void controller_reset(controller_state_t *s) {memset(s,0,sizeof(*s));}
static inline void controller_step(const motion_config_t *c,controller_state_t *s,float dt,
    const float rpy[3],const float rate[3],float yaw_error,bool allocation_saturated,float out[3])
{
    if(c->controller_id==0) {
        out[0]=c->kp_roll*(c->target_roll_deg-rpy[0])-c->kd_roll*rate[0];
        out[1]=c->kp_pitch*(c->target_pitch_deg-rpy[1])-c->kd_pitch*rate[1];
        out[2]=c->kp_yaw*yaw_error+c->kd_yaw*(c->yaw_rate_dps-rate[2]);
        return;
    }
    if(dt<=0 || dt>.2f) {controller_reset(s);dt=.02f;}
    float error_angle[3]={remainderf(c->target_roll_deg-rpy[0],360),c->target_pitch_deg-rpy[1],yaw_error};
    float alpha=dt/(dt+1.0f/(6.28318530718f*c->d_filter_hz));
    for(unsigned j=0;j<3;j++) {
        float target=c->controller_id==1?c->rate_target_dps[j]:c->angle_p[j]*error_angle[j]+(j==2?c->yaw_rate_dps:0);
        s->target[j]=control_clip(target,-c->rate_limit_dps,c->rate_limit_dps);
        float error=s->target[j]-rate[j];
        float derivative=s->initialized?-(rate[j]-s->previous_rate[j])/dt:0;
        s->derivative[j]+=alpha*(derivative-s->derivative[j]);
        s->previous_rate[j]=rate[j];
        s->p[j]=c->rate_p[j]*error;s->d[j]=c->rate_d[j]*s->derivative[j];
        s->ff[j]=c->rate_ff[j]*s->target[j];
        float candidate=control_clip(s->integral[j]+c->rate_i[j]*error*dt,-c->rate_imax[j],c->rate_imax[j]);
        float sum=s->p[j]+candidate+s->d[j]+s->ff[j];
        /* Freeze growth at actuator or controller saturation; allow unwinding. */
        bool unwind=candidate*s->integral[j]>=0 && fabsf(candidate)<fabsf(s->integral[j]);
        if((!allocation_saturated && fabsf(sum)<=c->control_limit_us) || unwind)s->integral[j]=candidate;
        s->integral[j]=control_clip(s->integral[j],-c->rate_imax[j],c->rate_imax[j]);
        s->i[j]=s->integral[j];
        out[j]=control_clip(s->p[j]+s->i[j]+s->d[j]+s->ff[j],-c->control_limit_us,c->control_limit_us);
    }
    s->initialized=true;
}
