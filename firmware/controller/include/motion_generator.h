#pragma once
#include "parameter_types.h"
#include "fin_gait_v2.h"
#include "wp4_types.h"
/* Algorithm selection is independent of controller and hardware mapping. */
static inline float generator_wave(const motion_config_t *c,float phase) {
    if(c->waveform_id==0)return sinf(phase);
    float t=phase/6.28318530718f+.25f;t-=floorf(t);
    return t<c->stroke_fraction?-1+2*t/c->stroke_fraction:1-2*(t-c->stroke_fraction)/(1-c->stroke_fraction);
}
static inline void generator_mix(const motion_config_t *c,float phase,float amplitude,
    const float correction[3],float logical[4]) {
    float common=c->bias_us+correction[1],yaw=correction[2];
    float p[4];for(unsigned i=0;i<4;i++)p[i]=phase+c->phase_deg[i]*.01745329251994f;
    logical[0]=(-common+yaw+c->twist_us*generator_wave(c,p[0]+1.57079632679f))*c->logical_gain[0];
    logical[1]=(amplitude-correction[0])*generator_wave(c,p[1])*c->logical_gain[1];
    logical[2]=(common+yaw-c->twist_us*generator_wave(c,p[2]+1.57079632679f))*c->logical_gain[2];
    logical[3]=-(amplitude+correction[0])*generator_wave(c,p[3])*c->logical_gain[3];
}

/* WP4 explicit angle-domain entry, separate from the legacy waveform ID.
 * Reference implementation is vendored byte-for-byte from offline_control.
 * Its historical left/right field names mean A1/B1 and A2/B2, respectively. */
static inline fin_pair_gait_t generator_wp4_pair(const wp4_params_t *p) {
    fin_pair_gait_t pair; memset(&pair,0,sizeof(pair));
    for(unsigned k=0;k<2;k++) {
        fin_gait_t *g=k?&pair.right:&pair.left;
        for(unsigned side=0;side<2;side++) {
            g->A[side]=p->a_deg; g->B[side]=p->b_deg;
            g->A_bias[side]=(side?1:-1)*p->a_bias_deg;
            g->B_bias[side]=(side?-1:1)*p->b_bias_deg;
        }
        g->warp=p->common_warp+(k?-1:1)*p->differential_warp;
    }
    return pair;
}
/* Migration/reference adapter for existing sinusoidal parameters, including
 * unequal amplitudes, phase offsets and signed logical gains. No new shaping.
 * The scale array is an explicit mathematical conversion, not calibration. */
static inline bool generator_wp4_legacy_angles(const motion_config_t *c,double phase,
        double amplitude,const float correction[3],const double us_per_deg[4],fin_joints_t *q) {
    if(!c || !correction || !us_per_deg || c->waveform_id!=0) return false;
    fin_pair_gait_t pair; memset(&pair,0,sizeof(pair));
    for(unsigned side=0;side<2;side++) {
        fin_gait_t *g=side?&pair.right:&pair.left;
        unsigned a=side*2,b=a+1;
        if(!isfinite(us_per_deg[a]) || us_per_deg[a]<=0 || !isfinite(us_per_deg[b]) || us_per_deg[b]<=0) return false;
        double A=c->twist_us*c->logical_gain[a]/us_per_deg[a];
        double B=(amplitude+(side?1:-1)*correction[0])*c->logical_gain[b]/us_per_deg[b];
        g->A[side]=fabs(A);g->B[side]=fabs(B);
        g->side_phase[side]=c->phase_deg[b]+(B<0?180:0);
        g->A_phase[side]=c->phase_deg[a]+(A<0?180:0)-g->side_phase[side];
        g->A_bias[side]=((side?1:-1)*(c->bias_us+correction[1])+correction[2])*c->logical_gain[a]/us_per_deg[a];
    }
    return fin_pair_evaluate(&pair,phase/(2*FIN_PI),0,0,0,0,q);
}
static inline void generator_wp4_arm(const wp4_params_t *p,double phase,double hz,double hz_s,
                                    double *q,double *v,double *a) {
    if(!p->arm_cycle) { *q=p->arm_hold_deg; *v=*a=0; return; }
    double u=phase+p->arm_phase_cycles; u-=floor(u);
    bool closing=u<p->arm_close_fraction;
    double duration=closing?p->arm_close_fraction:1-p->arm_close_fraction;
    double x=closing?u:u-p->arm_close_fraction;
    double r,rd,rdd; fin_quintic(x,duration,&r,&rd,&rdd);
    double from=closing?p->arm_open_deg:p->arm_closed_deg;
    double to=closing?p->arm_closed_deg:p->arm_open_deg;
    *q=from+(to-from)*r; *v=(to-from)*rd*hz;
    *a=(to-from)*(rdd*hz*hz+rd*hz_s);
}
static inline bool generator_wp4_evaluate(const wp4_params_t *from,const wp4_params_t *to,
        double phase,double hz,double hz_s,double blend_elapsed,double blend_s,
        double startup_elapsed,double startup_s, const wp4_calibration_t *cal,wp4_sample_t *out) {
    if(!out || !wp4_params_valid(from) || !wp4_params_valid(to) || !wp4_calibration_valid(cal) ||
        !isfinite(phase) || !isfinite(hz) || hz<0 || !isfinite(hz_s) ||
        !isfinite(blend_elapsed) || !isfinite(blend_s) || blend_s<0 ||
        !isfinite(startup_elapsed) || !isfinite(startup_s) || startup_s<0) return false;
    fin_pair_gait_t a=generator_wp4_pair(from),b=generator_wp4_pair(to);
    fin_joints_t joints;
    bool ok=blend_s>0?fin_pair_transition(&a,&b,phase,hz,hz_s,blend_elapsed,blend_s,&joints):
        fin_pair_evaluate(&b,phase,hz,hz_s,0,0,&joints);
    if(!ok) return false;
    double r,rd,rdd,s,sd,sdd;
    fin_quintic(blend_elapsed,blend_s,&r,&rd,&rdd);
    fin_quintic(startup_elapsed,startup_s,&s,&sd,&sdd);
    double aq,av,aa,bq,bv,ba;
    generator_wp4_arm(from,phase,hz,hz_s,&aq,&av,&aa);
    generator_wp4_arm(to,phase,hz,hz_s,&bq,&bv,&ba);
    double q[5],v[5],acc[5],pwm[5];
    for(unsigned j=0;j<4;j++) {q[j]=joints.q[j];v[j]=joints.velocity[j];acc[j]=joints.acceleration[j];}
    q[4]=(1-r)*aq+r*bq; v[4]=(1-r)*av+r*bv+rd*(bq-aq);
    acc[4]=(1-r)*aa+r*ba+2*rd*(bv-av)+rdd*(bq-aq);
    uint32_t reasons=0;
    for(unsigned j=0;j<5;j++) {
        acc[j]=s*acc[j]+2*sd*v[j]+sdd*q[j]; v[j]=s*v[j]+sd*q[j]; q[j]*=s;
        if(!isfinite(q[j]) || !isfinite(v[j]) || !isfinite(acc[j])) return false;
        double requested=cal->zero_us[j]+cal->direction[j]*cal->us_per_deg[j]*q[j];
        if(!isfinite(requested)) return false;
        double limited=wp4_clip(requested,cal->min_us[j],cal->max_us[j]);
        if(limited!=requested) reasons|=WP4_LIMIT_PWM;
        pwm[cal->channel[j]]=limited;
    }
    memcpy(out->command_deg,q,sizeof(q)); memcpy(out->velocity_deg_s,v,sizeof(v));
    memcpy(out->acceleration_deg_s2,acc,sizeof(acc)); memcpy(out->pwm_us,pwm,sizeof(pwm));
    out->startup_fraction=s; out->blend_fraction=r; out->reasons|=reasons;
    out->calibration_measured=cal->measured; out->hardware_ready=false;
    return true;
}
