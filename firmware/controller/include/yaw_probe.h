#pragma once
#include "motion_control.h"

/* Each trial is one contiguous, neutral-ended sequence. It is never a
 * normal gait, a stored polarity, or a reason to restart any actuator. */
#define YAW_PROBE_PROTOCOL "r66_probe_v1"
#define YAW_WINDOW_PROTOCOL "r66_window_v1"
#define YAW_PROBE_CYCLES 19
#define YAW_PROBE_LAGS 17
/* Not an index into q. K is the coupled action at 75% of the CFD command. */
#define YAW_AXIS_K 100u
#define YAW_K_DRIVE .75f
#define YAW_K_EQ_DEG (5.f*YAW_K_DRIVE)
#define YAW_K_DW (-.10f*YAW_K_DRIVE)
#define YAW_K_SETTLE_MS 7000u
#define YAW_K_MAX_HZ 1.50f
enum { YP_LONG,YP_SHORT,YP_NEUTRAL };
enum { YP_IDLE,YP_ARMED,YP_COLLECT,YP_ESTIMATE,YP_REJECT,YP_ABORT,YP_STABLE };
enum { YP_NONE,YP_SENSOR,YP_LIMIT,YP_TIMING,YP_INTEGRAL,YP_FREQUENCY,
       YP_SMALL,YP_FIT,YP_PAIR,YP_STOP,YP_TIMEOUT,YP_BASELINE,YP_SUPPORT,YP_PREDICTION };
enum { YP_DRIFT=1,YP_SPREAD=2,YP_DEPTH=4,YP_TILT=8,YP_SPEED=16,YP_SPAN=32 };
typedef struct {
    unsigned state,step,reason,axis,profile,baseline_mask;
    uint32_t session,revision,stop_revision,previous_session;
    uint64_t stopped_ms;
    float previous_response,paired_response;
    float response,bias,lag,train_rms,test_rms,min_hz,max_hz;
    float previous_lag,previous_bias,previous_hz,prediction_rms;
    float mean_hz,peak_tilt,peak_pitch,peak_depth,peak_speed,baseline_dps;
} yaw_probe_result_t;

/* The workspace stays private to the control task, not in the published
 * snapshot copied by each HTTP handler and logger. */
typedef struct {
    float x[YAW_PROBE_LAGS][YAW_PROBE_CYCLES],y[YAW_PROBE_CYCLES];
    float filtered[YAW_PROBE_LAGS],sum[YAW_PROBE_LAGS];
    float elapsed,turn,phase,heading,total,freq_time;
} yaw_probe_work_t;

static inline unsigned yaw_probe_count(unsigned profile)
{ return profile==YP_NEUTRAL?6u:profile==YP_SHORT?8u:YAW_PROBE_CYCLES; }

/* The two extra K beats give slow rate responses enough excitation.
 * A third opposing beat is followed by one braking beat, not a longer first turn. */
static inline bool yaw_k_extended(const yaw_probe_result_t *r)
{ return r->axis==YAW_AXIS_K && r->profile==YP_SHORT; }

static inline unsigned yaw_probe_length(const yaw_probe_result_t *r)
{ return yaw_k_extended(r)?10u:yaw_probe_count(r->profile); }

static inline bool yaw_probe_config(const motion_config_t *c)
{
    if(!c || !motion_config_valid(c) || !c->autonomous || !c->unified_bench_frame ||
       c->unified_identification_mode!=U_IDENTIFICATION_DEPTH || c->inertial_assist ||
       c->unified_yaw_disable_eq==c->unified_yaw_disable_dw ||
       c->unified_depth_kp<=0 || c->unified_frequency_max_hz<1 ||
       c->unified_frequency_max_hz>1.5f)return false;
    float neutral[UQ_COUNT];unified_seed(1,neutral);neutral[U_F]=1;
    for(unsigned j=0;j<UQ_COUNT;j++)if(c->unified_identification_gait[j]!=neutral[j])return false;
    return true;
}

static inline int yaw_probe_level(unsigned step)
{
    static const int8_t pattern[YAW_PROBE_CYCLES]={0,0,1,1,-1,-1,0,0,-1,-1,1,1,0,1,1,-1,-1,0,0};
    return step<YAW_PROBE_CYCLES?pattern[step]:0;
}

static inline int yaw_probe_command(const yaw_probe_result_t *r)
{
    if(!yaw_k_extended(r))return yaw_probe_level(r->step);
    return r->step<2?0:r->step<4?1:r->step<7?-1:r->step<8?1:0;
}

static inline float yaw_probe_tau(unsigned j)
{
    static const float seconds[YAW_PROBE_LAGS]={.12f,.28f,.50f,.78f,1.15f,.39f,.63f,.95f,
        .20f,.33f,.44f,.56f,.70f,.86f,1.05f,.16f,.24f};
    return seconds[j];
}

static inline bool yaw_probe_reverse(const yaw_probe_result_t *r)
{ return r->profile!=YP_NEUTRAL && (r->session&1u)!=0; }

static inline void yaw_probe_previous(yaw_probe_result_t *next,const yaw_probe_result_t *prior)
{
    if(prior->state!=YP_ESTIMATE || next->profile!=prior->profile ||
       next->profile==YP_NEUTRAL || next->axis!=prior->axis)return;
    next->previous_session=prior->session;next->previous_response=prior->response;
    next->previous_lag=prior->lag;next->previous_bias=prior->bias;next->previous_hz=prior->mean_hz;
}

static inline void yaw_probe_pair(yaw_probe_result_t *r)
{
    r->paired_response=0;
    if(r->state!=YP_ESTIMATE || !r->previous_session || r->previous_session+1!=r->session ||
       !isfinite(r->response) || !isfinite(r->previous_response) ||
       r->response*r->previous_response<=0)return;
    float lo=fminf(fabsf(r->response),fabsf(r->previous_response));
    float hi=fmaxf(fabsf(r->response),fabsf(r->previous_response));
    if(r->profile==YP_NEUTRAL)return;
    if(r->profile==YP_SHORT && !(lo>=6 && r->step==yaw_probe_length(r) && r->previous_lag>0 &&
       r->prediction_rms>=0 && r->prediction_rms<=.20f*fabsf(r->previous_response) &&
       fabsf(r->mean_hz-r->previous_hz)<=.05f))return;
    if(lo>=3 && hi<=60 && hi<=1.20f*lo)
        r->paired_response=.5f*(r->response+r->previous_response);
}

static inline bool yaw_probe_abort(yaw_probe_result_t *r,unsigned reason)
{
    r->state=YP_ABORT;r->reason=reason;r->response=r->paired_response=0;r->stop_revision=0;
    return false;
}

/* Predict all beats from the preceding run, without re-estimating
 * its bias, lag or gain from the new measurements. */
static inline bool yaw_probe_predict(yaw_probe_result_t *r,const yaw_probe_work_t *w)
{
    for(unsigned j=0;j<YAW_PROBE_LAGS;j++){
        if(yaw_probe_tau(j)!=r->previous_lag)continue;
        float err=0;
        for(unsigned i=0;i<yaw_probe_length(r);i++){
            float d=w->y[i]-r->previous_bias-r->previous_response*w->x[j][i];
            err+=d*d;
        }
        r->prediction_rms=sqrtf(err/yaw_probe_length(r));
        return r->prediction_rms<=.20f*fabsf(r->previous_response) &&
               fabsf(r->mean_hz-r->previous_hz)<=.05f;
    }
    return false;
}

/* The long run holds out its final pair and coast. The short run holds
 * out only the coast; it needs a second, independently predicted run. */
static inline void yaw_probe_fit(yaw_probe_result_t *r,const yaw_probe_work_t *w)
{
    const bool small_window=r->profile==YP_SHORT;
    const unsigned total=yaw_probe_length(r),n=small_window?total-2:13;
    float best=INFINITY,gain=0,bias=0;
    unsigned selected=0;
    r->state=YP_REJECT;r->reason=YP_FIT;r->response=0;
    if(r->profile==YP_NEUTRAL)return;
    /* Preserve the original five time constants for old EQ and DW trials. */
    for(unsigned j=0;j<(r->axis==YAW_AXIS_K?YAW_PROBE_LAGS:5);j++){
        float x=0,y=0,xx=0,xy=0;
        for(unsigned i=0;i<n;i++){
            float a=w->x[j][i],b=w->y[i];
            x+=a;y+=b;xx+=a*a;xy+=a*b;
        }
        float den=xx-x*x/n;
        if(den<1)continue;
        float g=(xy-x*y/n)/den,b=(y-g*x)/n,err=0;
        for(unsigned i=0;i<n;i++){
            float d=w->y[i]-b-g*w->x[j][i];err+=d*d;
        }
        if(err<best){selected=j;best=err;gain=g;bias=b;}
    }
    if(!isfinite(best) || !isfinite(gain) || !isfinite(bias))return;
    r->lag=yaw_probe_tau(selected);r->bias=bias;r->train_rms=sqrtf(best/n);
    float test=0;
    for(unsigned i=n;i<total;i++){
        float d=w->y[i]-bias-gain*w->x[selected][i];test+=d*d;
    }
    if(!isfinite(test))return;
    r->test_rms=sqrtf(test/(total-n));
    float mag=fabsf(gain);
    if(mag<(small_window?6:3) || mag>60){r->reason=YP_SMALL;return;}
    if(fabsf(bias)>.45f*mag || r->train_rms>.18f*mag || r->test_rms>.22f*mag)return;
    /* Last beat of each plateau, in actual input coordinates. A good
     * aggregate fit cannot excuse a single pair turning the wrong way. */
    static const unsigned pairs[3][2]={{3,5},{11,9},{14,16}};
    r->reason=YP_PAIR;
    float sign=copysignf(1,gain);
    for(unsigned i=0;i<(small_window?1u:3u);i++){
        unsigned p=pairs[i][yaw_probe_reverse(r)],m=pairs[i][!yaw_probe_reverse(r)];
        if(yaw_k_extended(r)){
            p=yaw_probe_reverse(r)?6:3;
            m=yaw_probe_reverse(r)?3:6;
        }
        float dx=w->x[selected][p]-w->x[selected][m];
        float dy=sign*(w->y[p]-w->y[m]);
        if(dx<.65f || dy<3 || sign*w->y[p]<.5f || sign*w->y[m]>-.5f ||
           dy<.65f*mag*dx || dy>1.35f*mag*dx)return;
    }
    if(small_window && r->previous_session && !yaw_probe_predict(r,w)){
        r->reason=YP_PREDICTION;return;
    }
    r->state=YP_ESTIMATE;r->reason=YP_NONE;r->response=gain;
}

/* Capture the actual failing comparisons before the text logger rounds
 * the peaks. For six neutral beats use the worst single-beat drift. */
static inline unsigned yaw_probe_baseline_mask(const yaw_probe_result_t *r,
                                                const yaw_probe_work_t *w,float drift)
{
    unsigned mask=0;
    if(!(fabsf(drift)<=3))mask|=YP_DRIFT;
    if(!(fabsf(w->y[0]-w->y[1])<=3))mask|=YP_SPREAD;
    if(!(r->peak_depth<=.04f))mask|=YP_DEPTH;
    if(!(r->peak_pitch<=15))mask|=YP_TILT;
    if(!(r->peak_speed<=.05f))mask|=YP_SPEED;
    if(r->profile==YP_NEUTRAL && !(r->max_hz-r->min_hz<=.15f))mask|=YP_SPAN;
    return mask;
}

/* Sample after motion_advance. Input is the interpolated command, not
 * measured servo position. No yaw feedback is applied during this trial. */
static inline bool yaw_probe_tick(yaw_probe_work_t *w,yaw_probe_result_t *r,
                                  motion_snapshot_t *s,float dt,bool fresh)
{
    unified_state_t *u=&s->unified;
    if(!fresh || !s->heading_valid || !s->depth_valid || s->depth_rejected ||
       !s->imu_valid || !isfinite(dt) || dt<=0 || dt>.020f ||
       (u->flags&(U_IMU_HELD|U_PWM_CLIPPED|U_DEPTH_HELD|U_MODEL_EXTRAPOLATED)))
        return yaw_probe_abort(r,YP_SENSOR);
    float heading=s->body_rpy_deg[2],rate=unified_heading_rate_dps(s->body_rpy_deg,s->body_rate_dps);
    /* The K depth and attitude safety envelope runs from the first tick.
     * Do not mix the initial depth transient with the support window. */
    /* Offset only the K observation and reversal boundary by 0.1 beat.
     * Never reset the oscillator or change legacy single-axis trials. */
    float phase=u->phase;
    if(r->axis==YAW_AXIS_K){
        phase-=2*MOTION_PI*.1f;
        if(phase<0)phase+=2*MOTION_PI;
    }
    if(r->axis==YAW_AXIS_K && r->state==YP_ARMED &&
       s->updated_ms-s->started_ms<(yaw_k_extended(r)?5000u:YAW_K_SETTLE_MS)){
        w->phase=phase;
        return true;
    }
    /* Keep the aggregate peak for old log readers, never gate on roll. */
    r->peak_pitch=fmaxf(r->peak_pitch,fabsf(s->body_rpy_deg[1]));
    r->peak_tilt=fmaxf(r->peak_tilt,fmaxf(fabsf(s->body_rpy_deg[0]),r->peak_pitch));
    r->peak_depth=fmaxf(r->peak_depth,fabsf(s->depth_error_m));
    r->peak_speed=fmaxf(r->peak_speed,fabsf(s->depth_rate_mps));
    if(!isfinite(heading) || !isfinite(rate) || !isfinite(s->yaw_error_deg) ||
       !isfinite(s->depth_error_m) || !isfinite(s->depth_rate_mps) ||
       fabsf(rate)>=249 || fabsf(s->body_rpy_deg[1])>=20 ||
       fabsf(s->yaw_error_deg)>60 || fabsf(s->depth_error_m)>.08f || fabsf(s->depth_rate_mps)>.10f)
        return yaw_probe_abort(r,YP_LIMIT);
    bool wrap=phase<w->phase;
    w->phase=phase;
    if(r->state==YP_ARMED){
        if(!wrap || u->ramp<1)return true;
        r->state=YP_COLLECT;w->heading=heading;u->probe_active=r->profile!=YP_NEUTRAL;
        r->min_hz=r->max_hz=u->q[U_F];
        return true;
    }
    if(r->state!=YP_COLLECT || r->profile>YP_NEUTRAL || r->step>=yaw_probe_length(r))
        return yaw_probe_abort(r,YP_TIMING);
    if((r->profile==YP_NEUTRAL || r->step<2) && (u->q[U_EQ]!=0 || u->q[U_DW]!=0))
        return yaw_probe_abort(r,YP_LIMIT);
    float cmd=r->axis==YAW_AXIS_K?u->q[U_EQ]/YAW_K_EQ_DEG:
        u->q[yaw_axis(&s->config)]/yaw_unit(&s->config);
    if(r->axis==YAW_AXIS_K && (!isfinite(u->q[U_DW]) ||
       fabsf(u->q[U_DW]-YAW_K_DW*cmd)>1.e-5f || u->q[U_W]!=0))
        return yaw_probe_abort(r,YP_LIMIT);
    if(!isfinite(cmd) || fabsf(cmd)>1.001f || !isfinite(u->q[U_F]) ||
       (u->flags&U_FORCE_LIMITED))return yaw_probe_abort(r,YP_LIMIT);
    r->min_hz=fminf(r->min_hz,u->q[U_F]);r->max_hz=fmaxf(r->max_hz,u->q[U_F]);
    float max_hz=r->axis==YAW_AXIS_K?YAW_K_MAX_HZ:1.20f;
    if(r->min_hz<.80f || r->max_hz>max_hz || r->max_hz-r->min_hz>.25f)
        return yaw_probe_abort(r,YP_FREQUENCY);
    w->elapsed+=dt;w->turn+=rate*dt;
    w->total+=dt;w->freq_time+=u->q[U_F]*dt;
    r->mean_hz=unified_clip(w->freq_time/w->total,r->min_hz,r->max_hz);
    for(unsigned j=0;j<YAW_PROBE_LAGS;j++){
        w->filtered[j]+=(cmd-w->filtered[j])*dt/(yaw_probe_tau(j)+dt);
        w->sum[j]+=w->filtered[j]*dt;
    }
    if(!wrap)return true;
    if(w->elapsed<(r->axis==YAW_AXIS_K?.64f:.80f) || w->elapsed>1.30f)
        return yaw_probe_abort(r,YP_TIMING);
    float delta=remainderf(heading-w->heading,360);
    if(fabsf(delta-w->turn)>3)return yaw_probe_abort(r,YP_INTEGRAL);
    w->y[r->step]=delta/w->elapsed;
    for(unsigned j=0;j<YAW_PROBE_LAGS;j++){
        w->x[j][r->step]=w->sum[j]/w->elapsed;w->sum[j]=0;
    }
    w->heading=heading;w->elapsed=w->turn=0;
    ++r->step;
    /* Keep the two most recent all-neutral beats. Never drive before 7 s. */
    if(yaw_k_extended(r) && r->step==2 && s->updated_ms-s->started_ms<YAW_K_SETTLE_MS){
        w->y[0]=w->y[1];
        r->step=1;
        return true;
    }
    if(r->step==2){
        r->baseline_dps=.5f*(w->y[0]+w->y[1]);
        if(r->profile==YP_SHORT){
            r->baseline_mask=yaw_probe_baseline_mask(r,w,r->baseline_dps);
            if(r->baseline_mask){r->state=YP_REJECT;r->reason=YP_BASELINE;return true;}
        }
    }
    if(r->profile==YP_NEUTRAL){
        if(r->step==yaw_probe_count(YP_NEUTRAL)){
            float max_rate=0;
            for(unsigned i=0;i<r->step;i++)max_rate=fmaxf(max_rate,fabsf(w->y[i]));
            r->baseline_mask=yaw_probe_baseline_mask(r,w,max_rate);
            r->state=r->baseline_mask?YP_REJECT:YP_STABLE;
            r->reason=(r->baseline_mask&(YP_DEPTH|YP_TILT|YP_SPEED|YP_SPAN))?YP_SUPPORT:
                      r->baseline_mask?YP_BASELINE:YP_NONE;
        }
        return true;
    }
    u->probe_level=r->step<yaw_probe_length(r)?
        (yaw_probe_reverse(r)?-1:1)*yaw_probe_command(r):0;
    if(r->step==yaw_probe_length(r))yaw_probe_fit(r,w);
    return true;
}
