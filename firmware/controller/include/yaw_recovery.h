#pragma once
#include "yaw_cycle.h"

enum { YR_TRACK, YR_HOLD, YR_SHAPE, YR_RESUME };

/* Recover the shape at zero forward demand. Once the turn has progressed,
 * the normal cos^2 gate already limits thrust. Cap the slew on re-entry. */
static inline float yaw_recovery_gate(yaw_cycle_t *v,float error,float fraction,bool valid)
{
    float angle=fabsf(remainderf(error,360.f));
    if(v->capped && fabsf(v->forward_n)>.001f)
        fraction=fminf(fraction,v->limit_n/fabsf(v->forward_n));
    if(angle>=90 || v->state==YC_STALLED || v->lost) {
        if(!v->recovery){v->bias_dps=0;v->repeats=0;}
        v->recovery=YR_HOLD;v->resume_steps=0;
    }
    if(!v->recovery)return fraction;
    v->clean=false;
    if(!valid || (angle>85 && v->recovery!=YR_RESUME) || v->state==YC_STALLED || v->lost) {
        v->recovery=YR_HOLD;v->resume_steps=0;
        return 0;
    }
    v->recovery=YR_RESUME;
    if(++v->resume_steps>=5){v->recovery=YR_TRACK;v->resume_steps=0;return fraction;}
    return fminf(fraction,.2f*v->resume_steps);
}

/* Correct vertical force inside the local frequency step, checking the
 * nonlinear model again at the interpolated point. */
static inline bool yaw_match_support(unified_allocation_problem_t *p,float x[UQ_COUNT],
                                      float y[5],float w[6])
{
    float lo[5],hi[5],a=p->low[U_F],b=p->high[U_F];
    unified_project(p,x);
    if(fabsf(x[U_EQ]-p->start[U_EQ])>1e-5f || fabsf(x[U_DW]-p->start[U_DW])>1e-6f)
        return false;
    x[U_F]=a;unified_predict(p,x,w,lo);
    x[U_F]=b;unified_predict(p,x,w,hi);
    /* The 0.20 Hz local box can cross one interior frequency knot. A
     * secant spanning both slopes can miss even a feasible 3 mN budget. */
    for(unsigned j=1;j<3;++j) {
        float knot=r66_frequency_1_k[j];
        if(knot<=a || knot>=b)continue;
        float mid[5];x[U_F]=knot;unified_predict(p,x,w,mid);
        float z=p->target[2];
        bool left=(lo[2]-z)*(mid[2]-z)<=0,right=(mid[2]-z)*(hi[2]-z)<=0;
        if(left || (!right && fabsf(lo[2]-z)<fabsf(hi[2]-z))){
            b=knot;hi[2]=mid[2];
        } else {a=knot;lo[2]=mid[2];}
        break;
    }
    float span=hi[2]-lo[2];
    if(!isfinite(span) || fabsf(span)<1e-6f)return false;
    float t=unified_clip((p->target[2]-lo[2])/span,0,1);
    x[U_F]=a+t*(b-a);
    unified_predict(p,x,w,y);
    return isfinite(y[2]) && isfinite(y[4]);
}

/* Approach the shape used for water registration, keeping the signed yaw
 * axis pinned. A bad bracket or worse support leaves the old solve intact. */
static inline bool yaw_recovery_shape(unified_allocation_problem_t *p,float q[UQ_COUNT],
                                      const float residual[5])
{
    float anchor[UQ_COUNT];unified_seed(1,anchor);
    unified_project(p,anchor);
    for(unsigned step=0;step<3;step++) {
        float x[UQ_COUNT],w[6],y[5],alpha=1.f/(1u<<step);
        for(unsigned j=0;j<UQ_COUNT;j++)x[j]=q[j]+alpha*(anchor[j]-q[j]);
        if(!yaw_match_support(p,x,y,w))continue;
        if(fabsf(y[2]-p->target[2])>fmaxf(.003f,fabsf(residual[2])) ||
           fabsf(y[4]-p->target[4])>fmaxf(.010f,fabsf(residual[4])))continue;
        memcpy(q,x,sizeof x);return true;
    }
    return false;
}

static inline float yaw_lateral_force(const unified_allocation_problem_t *p,const float w[6])
{
    const float *z=p->up,*x=p->heading;
    return (z[1]*x[2]-z[2]*x[1])*w[0]+(z[2]*x[0]-z[0]*x[2])*w[1]+
        (z[0]*x[1]-z[1]*x[0])*w[2];
}

/* A second, bounded search for the straight segment. Test only local
 * excursions, correcting frequency for each one. Never change the signed
 * yaw input to chase an unobserved speed. */
static inline bool yaw_cruise_refine(unified_allocation_problem_t *p,float q[UQ_COUNT],
                                    const float residual[5],const float wrench[6],float error)
{
    /* Model demands after the heading gate, not measured weight or speed.
     * The additional search increased cross impulse at light support. */
    if(!(p->target[2]>.10f && p->target[4]>.20f))return false;
    float from[UQ_COUNT];memcpy(from,q,sizeof from);
    float co=cosf(error*.01745329252f),si=sinf(error*.01745329252f);
    float fx=p->target[4]-residual[4],fy=yaw_lateral_force(p,wrench);
    float side=co*fy-si*fx,along=co*fx+si*fy;
    float miss=p->target[4]-along;
    float best=5*residual[2]*residual[2]+miss*miss+4*side*side;
    bool changed=false;
    for(unsigned k=0;k<7;k++) {
        float x[UQ_COUNT],w[6],y[5];memcpy(x,from,sizeof x);
        if(k==1)x[U_W]=p->low[U_W];
        if(k==2){x[U_RB]=p->low[U_RB];x[U_FB]=p->low[U_FB];}
        if(k>=3){
            unsigned i=k<=4?U_BR:U_AR;
            x[i]=(k%2)?p->low[i]:p->high[i];
        }
        if(!yaw_match_support(p,x,y,w))continue;
        float lateral=yaw_lateral_force(p,w);
        float dz=y[2]-p->target[2],dx=co*y[4]+si*lateral-p->target[4],dy=co*lateral-si*y[4];
        if(fabsf(dz)>fmaxf(.003f,fabsf(residual[2])) ||
           fabsf(y[4]-p->target[4])>fmaxf(.010f,fabsf(residual[4])) ||
           fabsf(dx)>fmaxf(.003f,fabsf(miss)) || fabsf(dy)>fmaxf(.003f,fabsf(side)))continue;
        float cost=5*dz*dz+dx*dx+4*dy*dy;
        if(cost+1e-6f<best){memcpy(q,x,sizeof x);best=cost;changed=true;}
    }
    return changed;
}
