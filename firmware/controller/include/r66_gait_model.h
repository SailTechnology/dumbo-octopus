#pragma once
#include "motion_model.h"
#include "r66_cfd_data.h"
#include "r66_plant.h"

#define R66_GAIT_PROVIDER "r66-cfd-first-v1"
static inline const char *r66_gait_source(int wrist)
{
    const r66_plant_t *p=r66_plant(wrist);
    if(!p)return NULL;
    return p->prior==R66_PRIOR_OPEN8 || p->prior==R66_PRIOR_BARE ? "cfd_bare_plus_delta" : NULL;
}

/* CFD anchors cover the symmetric bare-fin core. Frequency correction away
 * from 1.10 Hz is separable and therefore marked weaker than an anchor. */
static inline bool r66_predict_cfd_core(const float q[UQ_COUNT],float out[6],float *support)
{
    if(!q || !out || !support)return false;
    float raw[6],f[6],f11[6];
    if(!r66_cfd_flap(q[U_A],q[U_B],q[U_W],raw) ||
       !r66_cfd_frequency(q[U_F],f) || !r66_cfd_frequency(1.10f,f11))return false;
    for(unsigned j=0;j<6;j++){
        float value=raw[j]+f[j]-f11[j];
        /* The table stores mN and mN*m, not mN*mm. */
        out[j]=value*.001f;
        if(!isfinite(out[j]))return false;
    }
    *support=fabsf(q[U_F]-1.10f)<.0001f?R66_CFD_SUPPORT_ANCHOR:R66_CFD_SUPPORT_SEPARABLE;
    return true;
}

/* Physical wrist is a discrete selector, never a table index or blend.
 * N, Nm, body forward/left/up. Zero support means that a six-axis load for
 * this installed shape has not been validated; it is not a probability. */
static inline bool r66_predict_prior(const float q[UQ_COUNT],r66_prior_t prior,float wrench[6],float *support)
{
    if(!q || !wrench || !support || (prior!=R66_PRIOR_BARE && prior!=R66_PRIOR_OPEN8))return false;
    for(unsigned i=0;i<UQ_COUNT;i++)if(!isfinite(q[i]))return false;
    if(q[U_F]<.75f || q[U_F]>1.5f || q[U_B]<30 || q[U_B]>40 ||
       q[U_A]-fabsf(q[U_DA])<29.9999f || q[U_A]+fabsf(q[U_DA])>45.0001f ||
       fabsf(q[U_W])+fabsf(q[U_DW])>UNIFIED_SIDE_WARP_LIMIT ||
       fabsf(q[U_DW])>.30f || fabsf(q[U_EQ])>12 || fabsf(q[U_RB])>15 ||
       fabsf(q[U_FB])>8 || fabsf(q[U_AR])>.15f || fabsf(q[U_BR])>.15f ||
       fabsf(q[U_AP])>90)return false;
    float cfd[6],base[UQ_COUNT],measured[6],measured_base[6],cfd_support;
    memcpy(base,q,sizeof base);
    base[U_EQ]=base[U_DW]=base[U_AR]=base[U_BR]=base[U_RB]=base[U_FB]=base[U_DA]=0;
    base[U_AP]=-30;
    /* Fade the correction at the nearest CFD boundary. A small change
     * across W=0, for example, must not switch the whole force model. */
    base[U_A]=fmaxf(35,base[U_A]);
    base[U_W]=unified_clip(base[U_W],-.20f,0);
    base[U_F]=fmaxf(.8f,base[U_F]);
    float weight=fmaxf(0,1-(base[U_A]-q[U_A])/5)*
                 fmaxf(0,1-fabsf(base[U_W]-q[U_W])/.10f)*
                 fmaxf(0,1-(base[U_F]-q[U_F])/.05f);
    unified_model_in_frame(q,prior==R66_PRIOR_BARE,true,measured);
    if(weight>0 && r66_predict_cfd_core(base,cfd,&cfd_support)){
        unified_model_in_frame(base,prior==R66_PRIOR_BARE,true,measured_base);
        for(unsigned j=0;j<6;j++)wrench[j]=measured[j]+weight*(cfd[j]-measured_base[j]);
        *support=weight==1?cfd_support:R66_CFD_SUPPORT_NONE;
    }else{
        memcpy(wrench,measured,sizeof measured);
        *support=R66_CFD_SUPPORT_NONE;
    }
    for(unsigned j=0;j<6;j++)if(!isfinite(wrench[j]))return false;
    return true;
}

static inline bool r66_gait_predict(const float q[UQ_COUNT],int wrist,float wrench[6],float *support)
{
    const r66_plant_t *p=r66_plant(wrist);
    return p && r66_predict_prior(q,p->prior,wrench,support);
}
