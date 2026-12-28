#pragma once
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "r66_model_data.h"

#define UQ_COUNT 12
#define UNIFIED_YAW_MODEL_ID "r66-dw-proxy-roll-geometry-20261215"
#define UNIFIED_YAW_CONTROLLER_ID "heading-recheck-20261218"
#define UNIFIED_SIDE_WARP_LIMIT .45f
#define UNIFIED_YAW_ROLL_LIMIT_DEG 12.0f
#define UNIFIED_YAW_ROLL_ARM_M .0887629f
/* f, common warp, B retime, differential warp, A retime, equal A bias,
 * mirrored A bias, mirrored B bias, A amplitude, A phase, B amplitude,
 * differential A amplitude. Angles are mechanical degrees. */
enum { U_F, U_W, U_BR, U_DW, U_AR, U_EQ, U_RB, U_FB, U_A, U_AP, U_B, U_DA };
enum { U_MODEL_EXTRAPOLATED=1u, U_ALLOCATION_HELD=2u, U_ATTITUDE_RESIDUAL=4u,
       U_DEPTH_RESIDUAL=8u, U_YAW_RESIDUAL=16u, U_FORWARD_RESIDUAL=32u,
       U_ESTIMATOR_UNEXCITED=64u, U_PWM_CLIPPED=128u, U_IMU_HELD=256u,
       U_DEPTH_HELD=512u, U_FORCE_LIMITED=1024u, U_STARTING=2048u,
       U_ROLL_BRAKING=4096u, U_ROLL_FLOW=8192u, U_YAW_GEOMETRY_PRIOR=16384u,
       U_IDENTIFICATION=32768u };
static inline float unified_clip(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }
static inline float unified_roll_yaw_arm(float bias_deg)
{
    return UNIFIED_YAW_ROLL_ARM_M*tanf(unified_clip(bias_deg,
        -UNIFIED_YAW_ROLL_LIMIT_DEG,UNIFIED_YAW_ROLL_LIMIT_DEG)*.01745329252f);
}
static inline void r66_line(const float *k,const float (*v)[3],unsigned n,float x,float out[3])
{
    unsigned i=0;
    while(i+2<n && x>k[i+1])++i;
    float t=(unified_clip(x,k[0],k[n-1])-k[i])/(k[i+1]-k[i]);
    for(unsigned j=0;j<3;j++)out[j]=v[i][j]+t*(v[i+1][j]-v[i][j]);
}
#define R66_LINE(name,mode,x,out) do { \
    if(mode)r66_line(r66_##name##_1_k,r66_##name##_1_v,sizeof(r66_##name##_1_k)/sizeof(float),x,out); \
    else r66_line(r66_##name##_0_k,r66_##name##_0_v,sizeof(r66_##name##_0_k)/sizeof(float),x,out); \
} while(0)
static inline void r66_grid(const float v[3][3][3],float x,float y,float out[3])
{
    x=unified_clip(x,-1,1);y=unified_clip(y,-1,1);
    unsigned i=x>=0?1:0,j=y>=0?1:0;
    float a=x+1-i,b=y+1-j;
    for(unsigned k=0;k<3;k++)out[k]=(1-a)*((1-b)*v[i][j][k]+b*v[i][j+1][k])+
        a*((1-b)*v[i+1][j][k]+b*v[i+1][j+1][k]);
}

/* Matches dual_model.Proxy on its measured 10-parameter family. Scaling B
 * amplitude and splitting unequal A amplitudes are explicitly unmeasured
 * geometric extensions. Force coordinates are forward, left, up. */
static inline unsigned unified_model_in_frame(const float q[UQ_COUNT],unsigned mode,
                                              bool bench_frame,float out[6])
{
    float f[3],w[3],d[3],e[3],bias[3],rt[3],amp[3],ap[3],al[3],ar[3];
    float zero[3];
    const float (*retime)[3][3]=mode?r66_retime_1:r66_retime_0;
    const float (*opposed)[3][3]=mode?r66_opposed_1:r66_opposed_0;
    for(unsigned j=0;j<3;j++)zero[j]=retime[1][1][j];
    float fc=unified_clip(q[U_F],.75f,1.5f);
    R66_LINE(frequency,mode,fc,f);
    float freq_scale=q[U_F]*q[U_F]/(fc*fc);
    /* With four negative PWM slopes, shifting phase by pi negates the
     * fundamental, not the second harmonic. Convert the five signed knots
     * only here. The physical waveform and unmeasured moment priors stay in
     * command coordinates. No measured Mz is available from this table. */
    float sign=bench_frame?-1.0f:1.0f;
    R66_LINE(common,mode,sign*q[U_W],w);R66_LINE(differential,mode,sign*q[U_DW],d);
    R66_LINE(equal,mode,sign*q[U_EQ],e);
    r66_grid(opposed,-sign*q[U_RB]/15,sign*q[U_FB]/8,bias);
    r66_grid(retime,q[U_AR]/.15f,q[U_BR]/.15f,rt);
    R66_LINE(amplitude,mode,q[U_A]-q[U_DA],al);
    R66_LINE(amplitude,mode,q[U_A]+q[U_DA],ar);
    R66_LINE(phase,mode,q[U_AP],ap);
    float bscale=q[U_B]*q[U_B]/1600;
    for(unsigned j=0;j<3;j++) {
        amp[j]=(al[j]+ar[j])*.5f;
        out[j]=(f[j]*freq_scale+q[U_F]*q[U_F]*(w[j]+d[j]+e[j]+
            .001f*(bias[j]+rt[j]+amp[j]+ap[j]-4*zero[j])))*bscale;
    }
    float arm[3]={-.004909955f+.00024264267f,
        .00000001f-.00001927849f-.074f*q[U_DW],.00390464f+.0110472597f};
    out[3]=arm[1]*out[2]-arm[2]*out[1];
    out[4]=arm[2]*out[0]-arm[0]*out[2]+.25f*q[U_AR]/.15f*fabsf(out[2])*.0345083922f;
    out[5]=arm[0]*out[1]-arm[1]*out[0]+q[U_F]*q[U_F]*q[U_DW]*(mode?.01240503f:.01117935f)*bscale;
    /* Opposite CAD roll axes turn equal joint bias into opposite fore/aft
     * thrust. This symmetric force split is an unmeasured pool-test prior. */
    out[5]+=unified_roll_yaw_arm(q[U_EQ])*out[2];
    /* The left/right force split provides a roll moment through the measured
     * amplitude increment and the CAD 88.76 mm lever arm. */
    out[3]+=.0887629f*.5f*(ar[2]-al[2])*.001f*q[U_F]*q[U_F]*bscale;
    unsigned flags=U_YAW_GEOMETRY_PRIOR;
    if(q[U_F]<.75f || q[U_F]>1.5f || fabsf(q[U_W])+fabsf(q[U_DW])>UNIFIED_SIDE_WARP_LIMIT+1e-6f ||
       fabsf(q[U_DW])>.30f ||
       fabsf(q[U_AR])>.15f || fabsf(q[U_BR])>.15f || fabsf(q[U_EQ])>12 ||
       fabsf(q[U_RB])>15 || fabsf(q[U_FB])>8 || q[U_A]-fabsf(q[U_DA])<30 ||
       q[U_A]+fabsf(q[U_DA])>60 || fabsf(q[U_AP])>90 || fabsf(q[U_B]-40)>.001f ||
       fabsf(q[U_DA])>.001f)flags|=U_MODEL_EXTRAPOLATED;
    return flags;
}

static inline unsigned unified_model(const float q[UQ_COUNT],unsigned mode,float out[6])
{
    return unified_model_in_frame(q,mode,false,out);
}

/* A smooth circle map speeds up the selected midstroke, leaving the other
 * midstroke slower. Its derivative is (1-k^2)/(1-2k cos(p)+k^2), in [1/r,r].
 * No gain at neutral or on a side whose two timing requests cancel. */
static inline float unified_stroke_ratio(const float q[UQ_COUNT],float side_warp,float max_ratio)
{
    if(max_ratio<=1)return 1;
    float yaw=unified_clip((fabsf(q[U_EQ])-3.75f)/2.25f,0,1);
    float strength=fminf(1,fminf(fabsf(side_warp)/.12f,fabsf(q[U_W])/.12f+yaw));
    float base=1+fabsf(side_warp);
    /* A switching transient may contain both timing modes. Share, never
     * multiply, the twofold speed allowance with the second harmonic. */
    return fminf(1+(max_ratio-1)*strength,2*base/(base+2*fabsf(q[U_AR])));
}

/* Derived only. No additional control, task, or log coordinates. */
typedef struct { float warp,ratio; } unified_side_timing_t;

static inline unified_side_timing_t unified_side_timing(const float q[UQ_COUNT],
                                                        unsigned side,float limit)
{
    float warp=q[U_W]+(side?-q[U_DW]:q[U_DW]);
    return (unified_side_timing_t){warp,unified_stroke_ratio(q,warp,limit)};
}

static inline float unified_timed_phase(float p,float warp,float ratio)
{
    if(ratio<=1)return p;
    float k=copysignf((ratio-1)/(ratio+1),warp);
    return p+2*atan2f(k*sinf(p),1-k*cosf(p));
}

static inline void unified_timed_angles(const float q[UQ_COUNT],float phase,float out[4],float max_ratio)
{
    const float rad=.0174532925199433f;
    for(unsigned side=0;side<2;side++) {
        float sign=side?-1:1;
        unified_side_timing_t timing=unified_side_timing(q,side,max_ratio);
        float p=phase+timing.warp*sinf(phase);
        float a,b;
        if(max_ratio>1){
            /* Fast tasks share A/B timing; preserve their geometric loop. */
            b=unified_timed_phase(p+q[U_BR]*sinf(2*phase),timing.warp,timing.ratio);
            a=b+q[U_AP]*rad;
        }else{
            a=p+q[U_AP]*rad+q[U_AR]*sinf(2*phase);
            b=p+q[U_BR]*sinf(2*phase);
        }
        out[2*side]=q[U_EQ]-sign*q[U_RB]+sign*(q[U_A]-sign*q[U_DA])*cosf(a);
        out[2*side+1]=sign*q[U_FB]+sign*q[U_B]*sinf(b);
    }
}

static inline void unified_angles(const float q[UQ_COUNT],float phase,float out[4])
{ unified_timed_angles(q,phase,out,0); }
