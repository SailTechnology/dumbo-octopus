#ifndef OCTOPUS_FIN_GAIT_V2_H
#define OCTOPUS_FIN_GAIT_V2_H
/* Prescribed CAD joint trajectories only. No PWM, motor model or force model. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#define FIN_PI 3.14159265358979323846264338327950288
typedef struct {
    double A[2], B[2], A_bias[2], B_bias[2], A_phase[2], side_phase[2];
    double kappa, warp, warp_phase, two_stroke_phase, A_retime, B_retime;
} fin_gait_t;
typedef struct { fin_gait_t left, right; } fin_pair_gait_t;
typedef struct { double q[4], velocity[4], acceleration[4]; } fin_joints_t;

static inline bool fin_phase_advance(double *cycles, double dt_s,
                                    double previous_hz, double next_hz) {
    if (!cycles || !isfinite(*cycles) || !isfinite(dt_s) || dt_s<0 ||
        !isfinite(previous_hz) || previous_hz<0 || !isfinite(next_hz) || next_hz<0) return false;
    /* Trapezoidal integral for a linear frequency ramp. Keep both strokes. */
    double next=fmod(*cycles+0.5*(previous_hz+next_hz)*dt_s,2.0);
    if (!isfinite(next)) return false;
    *cycles=next<0?next+2:next;
    return true;
}

static inline void fin_quintic(double elapsed, double duration,
                               double *value,double *speed,double *acceleration) {
    if (duration<=0 || elapsed>=duration) { *value=1;*speed=0;*acceleration=0;return; }
    if (elapsed<=0) { *value=0;*speed=0;*acceleration=0;return; }
    double u=elapsed/duration;
    *value=u*u*u*(10-15*u+6*u*u);
    *speed=30*u*u*(1-u)*(1-u)/duration;
    *acceleration=60*u*(1-u)*(1-2*u)/(duration*duration);
}

static inline bool fin_gait_valid(const fin_gait_t *c) {
    if (!c) return false;
    for (unsigned s=0;s<2;s++) {
        if (!isfinite(c->A[s]) || !isfinite(c->B[s]) || !isfinite(c->A_bias[s]) ||
            !isfinite(c->B_bias[s]) || !isfinite(c->A_phase[s]) || !isfinite(c->side_phase[s]) ||
            c->A[s]<0 || c->B[s]<0) return false;
    }
    if (!isfinite(c->kappa) || c->kappa<0 || !isfinite(c->warp) || !isfinite(c->warp_phase) ||
        !isfinite(c->two_stroke_phase) || !isfinite(c->A_retime) || !isfinite(c->B_retime)) return false;
    return fabs(c->warp)+2*fmax(fabs(c->A_retime),fabs(c->B_retime))+
           .5*fabs(c->two_stroke_phase*FIN_PI/180)<1;
}

/* All output units are degrees, degrees/s and degrees/s^2 in A1/B1/A2/B2 order.
 * phase_hz is the actual integrated phase rate, not a time-times-target-frequency.
 * ramp_elapsed_s/ramp_s describe startup only; use ramp_s=0 after startup. */
static inline bool fin_gait_evaluate(const fin_gait_t *c,double phase_cycles,
        double phase_hz,double phase_accel_hz_s,double ramp_elapsed_s,double ramp_s,
        fin_joints_t *out) {
    if (!out || !fin_gait_valid(c) || !isfinite(phase_cycles) || !isfinite(phase_hz) || phase_hz<0 ||
        !isfinite(phase_accel_hz_s) || !isfinite(ramp_elapsed_s) || !isfinite(ramp_s) || ramp_s<0) return false;
    double w=2*FIN_PI*phase_hz,wd=2*FIN_PI*phase_accel_hz_s;
    double wp=c->warp_phase*FIN_PI/180,ma=c->two_stroke_phase*FIN_PI/180;
    fin_joints_t result;
    for (unsigned s=0;s<2;s++) {
        double x=2*FIN_PI*phase_cycles+c->side_phase[s]*FIN_PI/180;
        double phase=x+c->warp*(sin(x+wp)-sin(wp));
        double p1=1+c->warp*cos(x+wp),p2=-c->warp*sin(x+wp);
        double aa=phase+c->A_phase[s]*FIN_PI/180+ma*sin(.5*x)+c->A_retime*sin(2*x);
        double a1=p1+.5*ma*cos(.5*x)+2*c->A_retime*cos(2*x);
        double a2=p2-.25*ma*sin(.5*x)-4*c->A_retime*sin(2*x);
        double ba=phase+c->B_retime*sin(2*x);
        double b1=p1+2*c->B_retime*cos(2*x),b2=p2-4*c->B_retime*sin(2*x);
        double av=cos(aa),ad=-sin(aa),add=-cos(aa);
        if (c->kappa!=0) {
            double k=c->kappa,z=tanh(k*cos(aa)),den=tanh(k),d=1-z*z;
            av=z/den;ad=-k*sin(aa)*d/den;
            add=-k*d*(cos(aa)+2*k*z*sin(aa)*sin(aa))/den;
        }
        double sign=s==0?1:-1;unsigned j=2*s;
        result.q[j]=c->A_bias[s]+sign*c->A[s]*av;
        result.velocity[j]=sign*c->A[s]*ad*a1*w;
        result.acceleration[j]=sign*c->A[s]*(add*a1*a1*w*w+ad*(a2*w*w+a1*wd));
        result.q[j+1]=c->B_bias[s]+sign*c->B[s]*sin(ba);
        result.velocity[j+1]=sign*c->B[s]*cos(ba)*b1*w;
        result.acceleration[j+1]=sign*c->B[s]*(-sin(ba)*b1*b1*w*w+cos(ba)*(b2*w*w+b1*wd));
    }
    double r,rd,rdd;fin_quintic(ramp_elapsed_s,ramp_s,&r,&rd,&rdd);
    for (unsigned j=0;j<4;j++) {
        result.acceleration[j]=r*result.acceleration[j]+2*rd*result.velocity[j]+rdd*result.q[j];
        result.velocity[j]=r*result.velocity[j]+rd*result.q[j];result.q[j]*=r;
        if (!isfinite(result.q[j]) || !isfinite(result.velocity[j]) || !isfinite(result.acceleration[j])) return false;
    }
    *out=result;return true;
}

/* Both gaits retain the same phase clock. Blended velocity includes the blend
 * derivative; output acceleration includes both cross terms. A transition must
 * be audited against limits and later evaluated with transient CFD. */
static inline bool fin_gait_transition(const fin_gait_t *from,const fin_gait_t *to,
        double phase_cycles,double phase_hz,double phase_accel_hz_s,
        double elapsed_s,double duration_s,fin_joints_t *out) {
    if (!out || !isfinite(elapsed_s) || !isfinite(duration_s) || duration_s<=0) return false;
    fin_joints_t a,b,result;
    if (!fin_gait_evaluate(from,phase_cycles,phase_hz,phase_accel_hz_s,0,0,&a) ||
        !fin_gait_evaluate(to,phase_cycles,phase_hz,phase_accel_hz_s,0,0,&b)) return false;
    double r,rd,rdd;fin_quintic(elapsed_s,duration_s,&r,&rd,&rdd);
    for (unsigned j=0;j<4;j++) {
        result.q[j]=(1-r)*a.q[j]+r*b.q[j];
        result.velocity[j]=(1-r)*a.velocity[j]+r*b.velocity[j]+rd*(b.q[j]-a.q[j]);
        result.acceleration[j]=(1-r)*a.acceleration[j]+r*b.acceleration[j]+2*rd*(b.velocity[j]-a.velocity[j])+rdd*(b.q[j]-a.q[j]);
        if (!isfinite(result.q[j]) || !isfinite(result.velocity[j]) || !isfinite(result.acceleration[j])) return false;
    }
    *out=result;return true;
}

/* Use the left A1/B1 and right A2/B2 outputs from two independent prescriptions.
 * Both sides share the integrated frequency clock, while timing may differ. */
static inline bool fin_pair_evaluate(const fin_pair_gait_t *c,double phase_cycles,
        double phase_hz,double phase_accel_hz_s,double ramp_elapsed_s,double ramp_s,
        fin_joints_t *out) {
    if (!c || !out) return false;
    fin_joints_t left,right,result;
    if (!fin_gait_evaluate(&c->left,phase_cycles,phase_hz,phase_accel_hz_s,ramp_elapsed_s,ramp_s,&left) ||
        !fin_gait_evaluate(&c->right,phase_cycles,phase_hz,phase_accel_hz_s,ramp_elapsed_s,ramp_s,&right)) return false;
    for(unsigned j=0;j<4;j++) {
        const fin_joints_t *side=j<2?&left:&right;
        result.q[j]=side->q[j];result.velocity[j]=side->velocity[j];result.acceleration[j]=side->acceleration[j];
    }
    *out=result;return true;
}

static inline bool fin_pair_transition(const fin_pair_gait_t *from,const fin_pair_gait_t *to,
        double phase_cycles,double phase_hz,double phase_accel_hz_s,
        double elapsed_s,double duration_s,fin_joints_t *out) {
    if (!from || !to || !out) return false;
    fin_joints_t left,right,result;
    if (!fin_gait_transition(&from->left,&to->left,phase_cycles,phase_hz,phase_accel_hz_s,elapsed_s,duration_s,&left) ||
        !fin_gait_transition(&from->right,&to->right,phase_cycles,phase_hz,phase_accel_hz_s,elapsed_s,duration_s,&right)) return false;
    for(unsigned j=0;j<4;j++) {
        const fin_joints_t *side=j<2?&left:&right;
        result.q[j]=side->q[j];result.velocity[j]=side->velocity[j];result.acceleration[j]=side->acceleration[j];
    }
    *out=result;return true;
}

/* Declared research envelope; these are not measured actuator capabilities.
 * Reject a violating command; do not clip a CFD waveform into a different gait. */
static inline bool fin_research_envelope_with_limits(const fin_joints_t *q,const double limits_deg[4]) {
    if (!q || !limits_deg) return false;
    for (unsigned j=0;j<4;j++) {
        if (!isfinite(limits_deg[j]) || limits_deg[j]<=0 || limits_deg[j]>(j%2?60:90) ||
            !isfinite(q->q[j]) || !isfinite(q->velocity[j]) || !isfinite(q->acceleration[j]) ||
            fabs(q->q[j])>limits_deg[j]+1e-6 || fabs(q->velocity[j])>600+1e-6 || fabs(q->acceleration[j])>8000+1e-6) return false;
    }
    return true;
}
/* Preserve the original search envelope unless a checked campaign explicitly
 * supplies a wider envelope within the nominal A/B travel. */
static inline bool fin_research_envelope(const fin_joints_t *q) {
    const double limits[4]={60,45,60,45};
    return fin_research_envelope_with_limits(q,limits);
}
#endif
