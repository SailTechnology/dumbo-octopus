#pragma once
#include "r66_c4_model.h"
#include "r66_c5_weights.h"

/* R4/DC coefficients match W480 exactly. Restore the two endpoint terms
 * from R3 learn.py. w=0 open, w=1 folded D120. Not measured payload force. */
static inline bool c4_forward(const pilot9_gait_t *g,bool folded,float out[3])
{
    if(!out || !pilot9_valid_gait(g))return false;
    float s=folded?-1:1;
    float r=.5f*logf(g->rp/g->r0),l=.5f*logf(g->lp/g->l0);
    float x=.5f*(r+l),y=.5f*(r-l),a=(fabsf(g->a)-42.25f)/32,b=(g->b-40)/20;
    float df=1.5f-g->f,h=sqrtf(g->r0*g->rp)+sqrtf(g->l0*g->lp)-2;
    float phi[]={1,s,fabsf(x),fabsf(y),fabsf(g->d)/6,h,a,b,
        df*(1+s)*.5f,s*fabsf(x),x*x,df*(1-s)*.5f,a*b,a*a,b*b};
    float force[]={265*x,250*g->a/42.25f,30*y+.35f*g->d*g->a/42.25f};
    for(unsigned i=0;i<3;i++){
        float k=0;
        for(unsigned j=0;j<15;j++)k+=phi[j]*c5_coeff[j][i];
        force[i]*=c4_sq(g->f*g->b/60)*expf(c4_minmax(k,-1.25f,.65f));
    }
    float th=g->c*(C4_TAU/360),co=cosf(th),si=sinf(th);
    out[0]=force[0]*co+force[1]*si;
    out[1]=force[1]*co-force[0]*si;
    out[2]=force[2];
    return isfinite(out[0]) && isfinite(out[1]) && isfinite(out[2]);
}
