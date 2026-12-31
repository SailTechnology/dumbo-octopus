#pragma once
#include "r66_pilot9_model.h"
#include "r66_c5_weights.h"

/* W480 fixed-open force domain. Not a task parameter or measured thrust. */
#define C5_FZ_MIN_MN (-320.f)
#define C5_FZ_MAX_MN 480.f

#ifndef C5_MAX_DEG
#define C5_MAX_DEG 54.9f
#endif
#ifndef C5_RATE_DPS
#define C5_RATE_DPS (60.f/.066f)
#endif

/* Fixed OPEN endpoint. Keep the same signed nine-parameter oscillator and
 * geometric zero as Pilot9. The network only runs on the allocation tick. */
static inline float c5_sq(float x) { return x*x; }
static inline float c5_softplus(float x) { return fmaxf(x,0)+log1pf(expf(-fabsf(x))); }

static inline bool c5_inverse(float x,float z,float m,float beta,pilot9_gait_t *out)
{
    if(!out || !isfinite(x) || !isfinite(z) || !isfinite(m) || !isfinite(beta) ||
       fabsf(x)>200 || z<C5_FZ_MIN_MN || z>C5_FZ_MAX_MN || fabsf(m)>14 || beta<0 || beta>1)return false;
    float a[48]={log1pf(c5_sq(x/45)),log1pf(c5_sq(z/70)),log1pf(c5_sq(m/3.5f)),1};
    float t[48],p[14];
    for(int i=0;i<48;i++)t[i]=tanhf(pilot9_dot(c5_w0[i],a,4,c5_b0[i]));
    for(int i=0;i<48;i++)a[i]=tanhf(pilot9_dot(c5_w1[i],t,48,c5_b1[i]));
    for(int i=0;i<14;i++)p[i]=pilot9_dot(c5_w2[i],a,48,c5_b2[i]);
    float b=beta-.5f;
    for(int i=2;i<7;i++)p[i]+=b*p[i+7];
    float f=.2f+1.3f*pilot9_sigmoid(p[0]-b*c5_softplus(p[7]));
    float v=z/sqrtf(z*z+676);
    float A=C5_MAX_DEG*v*pilot9_sigmoid(p[1]+b*c5_softplus(p[8]));
    float mag=c5_sq(x/20)+c5_sq(z/20)+c5_sq(m/2);
    float B=C5_MAX_DEG*pilot9_sigmoid(p[2])*mag/sqrtf((mag+.01f)*(mag+1));
    float aa=sqrtf(A*A+.01f),room=C5_MAX_DEG-aa;
    float tilt=v*tanhf(x/50)*tanhf(p[3]);
    float C=room*tilt;
    float D=room*(1-sqrtf(.9999f*c5_sq(tilt)+.0001f))*v*tanhf(m/4)*tanhf(p[4]);
    float peak=.5f*(aa+B+sqrtf(c5_sq(aa-B)+1));
    float L=logf(C5_RATE_DPS/(6.28318530718f*f*peak));
    L=.5f*(L+1.15f-sqrtf(c5_sq(L-1.15f)+.0025f));
    float u=x/200*c5_softplus(p[5]),y=m/14*c5_softplus(p[6]);
    float r=L*tanhf((u+y)/L),l=L*tanhf((u-y)/L);
    pilot9_gait_t q={f,A,B,C,D,expf(-r),expf(r),expf(-l),expf(l)};
    if(!pilot9_valid_gait(&q) || f<.2f || f>1.5f || B<0 || B>C5_MAX_DEG ||
       fabsf(A)+fabsf(C)+fabsf(D)>C5_MAX_DEG)return false;
    *out=q;
    return true;
}

/* R4/C4 DC proxy with the OPEN wrist sign. Do not use the old 11-term
 * narrow-stroke regression to report residuals from the wide decoder. */
static inline bool c5_forward(const pilot9_gait_t *g,float out[3])
{
    if(!out || !pilot9_valid_gait(g))return false;
    float r=.5f*logf(g->rp/g->r0),l=.5f*logf(g->lp/g->l0);
    float x=(r+l)*.5f,y=(r-l)*.5f;
    float h=.5f*(sqrtf(g->r0*g->rp)+sqrtf(g->l0*g->lp))-1;
    float a=(fabsf(g->a)-42.25f)/32,b=(g->b-40)/20;
    float v[15]={1,1,fabsf(x),fabsf(y),fabsf(g->d)/6,h,a,b,1.5f-g->f,
                 fabsf(x),x*x,0,a*b,a*a,b*b};
    float f[3]={265*x,250*g->a/42.25f,30*y+.35f*g->d*g->a/42.25f};
    float scale=c5_sq(g->f*g->b/60);
    for(int j=0;j<3;j++){
        float gain=0;
        for(int k=0;k<15;k++)gain+=v[k]*c5_coeff[k][j];
        f[j]*=scale*expf(fmaxf(-1.25f,fminf(.65f,gain)));
    }
    float theta=g->c*.01745329252f,co=cosf(theta),si=sinf(theta);
    out[0]=f[0]*co+f[1]*si;
    out[1]=f[1]*co-f[0]*si;
    out[2]=f[2];
    return isfinite(out[0]) && isfinite(out[1]) && isfinite(out[2]);
}
