#pragma once
#include "motion_model.h"
#include "r66_timing_data.h"

/* Increment relative to the same q with both extra timing terms disabled.
 * Never add another W, DW or legacy retime-table contribution. The table
 * is for bare fins at A35 only; other shapes retain the extrapolation flag. */
#if R66_TIMING_AVAILABLE
enum { R66_L, R66_LK, R66_K, R66_R, R66_RK };

static inline void r66_timing_curve(unsigned family,float hz,float ratio,float delta[6])
{
    /* Frequency knots 1, 1.25, 1.5 Hz. The identity row is exactly zero. */
    bool lift=family<=R66_LK;
    float f=(hz-1)*4;
    unsigned i=f>=1?1:0;
    float s=f-i;
    float k=lift?(ratio<=1.3f?(ratio-1)/.3f:
                  ratio<=1.5f?1+(ratio-1.3f)/.2f:2+(ratio-1.5f)/.3f):(ratio-1)*4;
    unsigned j=(unsigned)unified_clip(k,0,lift?2:3);
    float t=unified_clip(k-j,0,1);
    const float (*v)[5][6]=r66_timing_delta[family];
    for(unsigned n=0;n<6;n++){
        float lo=v[i][j][n]+t*(v[i][j+1][n]-v[i][j][n]);
        float hi=v[i+1][j][n]+t*(v[i+1][j+1][n]-v[i+1][j][n]);
        delta[n]=lo+s*(hi-lo);
    }
}
#endif

static inline bool r66_timing_increment(const float q[UQ_COUNT],float limit,float body[6])
{
#if R66_TIMING_AVAILABLE
    float f=q[U_F],eq=fabsf(q[U_EQ]);
    if(limit<1 || f<1 || f>1.5f || fabsf(q[U_A]-35)>.0001f)return false;
    float ratio,mix;
    unsigned base,pair;
    if(q[U_W]==0 && q[U_B]==40){
        if(q[U_AR]>0 && eq<=3.75f){
            ratio=1+2*q[U_AR];
            base=R66_L;pair=R66_LK;mix=eq/3.75f;
        }else if(!q[U_AR] && fabsf(eq-6)<.0001f){
            ratio=unified_side_timing(q,0,limit).ratio;
            base=pair=R66_K;mix=1;
        }else return false;
    }else if(!q[U_AR] && fabsf(q[U_W]+.2f)<.00001f && fabsf(q[U_B]-35)<.0001f){
        /* Common forward warp saturates the stronger side. The paired CFD
         * also includes the weaker side's cancellation at the same limit. */
        ratio=fmaxf(unified_side_timing(q,0,limit).ratio,unified_side_timing(q,1,limit).ratio);
        base=R66_R;pair=R66_RK;mix=eq/6;
    }else return false;
    if(ratio<=1)return false;
    float a[6],b[6];
    r66_timing_curve(base,f,ratio,a);
    r66_timing_curve(pair,f,ratio,b);
    for(unsigned j=0;j<6;j++){
        float sign=(j==1 || j==3 || j==5) && q[U_EQ]<0?-1.f:1.f;
        body[j]+=sign*(a[j]+mix*(b[j]-a[j]));
    }
    return true;
#else
    (void)q;(void)limit;(void)body;
    return false;
#endif
}
