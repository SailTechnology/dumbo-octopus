#pragma once
#include "r66_gait_model.h"
#include "r66_closed.h"
#include "yaw_probe.h"
#include "r66_maneuver_cfd.h"
#include "r66_timing.h"

#define R66_MNV_PROVIDER "r66-zkr-v1"
#define R66_MNV_SOURCE "bare_zkr_shape"
#define WATER_M_EQ 6.f
#define WATER_M_DW (-.02f*WATER_M_EQ)

/* Same oscillator on both sides. Transfer the extra 0.06 phase warp to
 * cruise one-for-one; never stack it on top of an existing W allowance.
 * The high-rate relative sweep suggests more yaw but its neutral failed
 * the absolute bias test. Do not credit additional Mz in the estimator. */
static inline float r66_mnv_dw(float hz,float eq,float warp)
{
    float turn=unified_clip((fabsf(eq)-YAW_K_EQ_DEG)/(WATER_M_EQ-YAW_K_EQ_DEG),0,1);
    float headroom=.06f*turn*unified_clip((hz-1.25f)*4,0,1);
    return -.02f*eq-copysignf(fmaxf(0,headroom-fabsf(warp)),eq);
}

/* The installed shape has no measured Mz. Only use the signed odd part of
 * the bare-fin +/-K pair. Above 1.25 Hz no additional hover credit is given.
 * K = (EQ 5 deg, DW -0.10), not a separate oscillator per fin. */
static inline float r66_mnv_k_mnm(float hz)
{
    return r66_predict(0,fminf(hz,1.25f),1,5);
}

/* Restricted Z/K/R family: frequency, A, B, common warp and one differential
 * K coordinate. Shape corrections are ratios to the 45/40 anchors at 1.1 Hz.
 * Interpolate B in squared amplitude and extend the last A secant only to 30.
 * Farther than R (W=-.20), extend thrust but not the small lift difference. */
static inline void r66_mnv_shape(float a,float b,unsigned warp,float *x,float *z)
{
    const float (*v)[2][2][6]=r66_cfd_flap_v;
    float t=(a-35)*.1f,u=(b*b-625)/975;
    float shape[2];
    for(unsigned j=0;j<2;j++){
        unsigned axis=2*j;
        float low=v[0][0][warp][axis]+t*(v[1][0][warp][axis]-v[0][0][warp][axis]);
        float high=v[0][1][warp][axis]+t*(v[1][1][warp][axis]-v[0][1][warp][axis]);
        shape[j]=low+u*(high-low);
    }
    *x=shape[0];*z=shape[1];
}

static inline bool r66_mnv_predict(const float q[UQ_COUNT],float out[6],float stroke_limit)
{
    if(!isfinite(stroke_limit) || (stroke_limit!=0 && (stroke_limit<1 || stroke_limit>2)))return false;
    for(unsigned j=0;j<UQ_COUNT;j++)if(!isfinite(q[j]))return false;
    float hz=q[U_F],a=q[U_A],b=q[U_B],k=q[U_EQ]/5;
    if(hz<.8f || hz>1.5f || a<30 || a>45 || b<30 || b>40 ||
       q[U_W]<-.30001f || q[U_W]>0 || fabsf(q[U_EQ])>WATER_M_EQ ||
       fabsf(q[U_W])+fabsf(q[U_DW])>UNIFIED_SIDE_WARP_LIMIT+.000001f ||
       fabsf(q[U_DW]-r66_mnv_dw(hz,q[U_EQ],q[U_W]))>.00001f || q[U_DA] || q[U_RB] ||
       q[U_FB] || q[U_AR]!=q[U_BR] || q[U_AR]<0 || q[U_AR]>(stroke_limit>=1?.4f:0) ||
       2*q[U_AR]+fabsf(q[U_W])+fabsf(q[U_DW])>.90001f || q[U_AP]!=-30)return false;
    /* Shape prior at identity timing. The paired delta is added once below. */
    float f=fminf(hz,1.25f),mix=-5*q[U_W],u=fminf(mix,1);
    float neutral[6],x0,z0,xr,zr;
    if(!r66_cfd_frequency(hz,neutral))return false;
    r66_mnv_shape(a,b,1,&x0,&z0);
    r66_mnv_shape(a,b,0,&xr,&zr);
    float hold=z0/r66_cfd_flap_v[1][1][1][2];
    float cruise=zr/r66_cfd_flap_v[1][1][0][2];
    float scale=neutral[2]/r66_predict(0,f,0,2);
    float x=neutral[0]+x0-r66_cfd_flap_v[1][1][1][0];
    float x_forward=scale*r66_predict(1,f,0,0)*xr/r66_cfd_flap_v[1][1][0][0];
    float z=hold*neutral[2];
    float z_forward=scale*cruise*r66_predict(1,f,0,2);
    float shape=hold+u*(cruise-hold);
    /* Do not add the differential-warp geometric Mz again. A K+R superposition,
     * a larger stroke bias, and the top frequency band remain extrapolations. */
    float signed_k=unified_clip(k,-1,1),gain=shape*fabsf(signed_k);
    out[0]=.001f*(x+mix*(x_forward-x)+gain*(r66_predict(0,f,1,0)-r66_predict(0,f,0,0)));
    out[1]=.001f*shape*r66_predict(0,f,signed_k,1);
    out[2]=.001f*(z+u*(z_forward-z)+gain*(r66_predict(0,f,1,2)-r66_predict(0,f,0,2)));
    out[3]=.001f*shape*r66_predict(0,f,signed_k,3);
    out[4]=.001f*shape*(r66_predict(0,f,signed_k,4)+u*(r66_predict(1,f,0,4)-r66_predict(0,f,0,4)));
    out[5]=.001f*shape*signed_k*r66_mnv_k_mnm(f);
    /* At full forward warp interpolate the co-simulated R and +/-RK forces
     * instead of adding separate K and R responses. Fade both in frequency
     * and in common warp. Use the odd moment only; no inferred motor trim. */
    if(hz>1.25f && u>0){
        float xref,zref;
        r66_mnv_shape(35,35,0,&xref,&zref);
        float level=q[U_EQ]/WATER_M_EQ;
        float rx=R66_MNV_R_X_MN+fabsf(level)*(R66_MNV_RK_X_MN-R66_MNV_R_X_MN);
        float rz=R66_MNV_R_Z_MN+fabsf(level)*(R66_MNV_RK_Z_MN-R66_MNV_R_Z_MN);
        float blend=(hz-1.25f)*4*u;
        out[0]+=blend*(.001f*fmaxf(1,mix)*rx*xr/xref-out[0]);
        out[2]+=blend*(.001f*rz*zr/zref-out[2]);
        out[5]+=blend*(.001f*R66_MNV_RK_ODD_MNM*level*zr/zref-out[5]);
    }
    if(stroke_limit>=1)r66_timing_increment(q,stroke_limit,out);
    for(unsigned j=0;j<6;j++)if(!isfinite(out[j]))return false;
    return true;
}
