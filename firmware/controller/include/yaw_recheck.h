#pragma once

/* A single opt-in check at zero forward demand. The signed local response must
 * already be known. This never estimates a new polarity or writes trim. */
enum {YQ_IDLE, YQ_WAIT, YQ_RUN, YQ_SETTLE, YQ_PASS, YQ_FAIL};
enum {YF_NONE,YF_INPUT,YF_WINDOW,YF_BOUNDS,YF_RESPONSE,YF_TIMEOUT,YF_REPEAT,YF_GEAR};
typedef struct {
    unsigned state,step,quiet,reason;
    float input[6],output[6],ratio,span,lagged,integral,elapsed,drive;
    bool usable;
} yaw_recheck_t;

static inline void yaw_recheck_interrupt(yaw_recheck_t *t,unsigned reason)
{
    if(t->state==YQ_RUN || t->state==YQ_SETTLE ||
       (t->state==YQ_WAIT && (reason==YF_TIMEOUT || reason==YF_GEAR)) || reason==YF_REPEAT){
        t->state=YQ_FAIL;t->reason=reason;
    }
    t->quiet=0;t->usable=false;
    t->lagged=t->integral=0;
}

static inline void yaw_recheck_time(yaw_recheck_t *t,float dt)
{
    if(t->state<YQ_WAIT || t->state>YQ_SETTLE)return;
    t->elapsed+=dt;
    float max_s=t->state==YQ_WAIT?30:t->state==YQ_RUN?18:6;
    if(t->elapsed>max_s)yaw_recheck_interrupt(t,YF_TIMEOUT);
}

/* Two cycles per plateau, + - + - - +. The heading and rate feedback stay
 * active. Measure the response to the interpolated input, not this offset. */
static inline float yaw_recheck_drive(const yaw_recheck_t *t,float gain)
{
    if(t->state!=YQ_RUN || t->step>=12)return 0;
    float amplitude=fminf(4,.45f*fabsf(gain));
    unsigned j=t->step/2;
    return j==0 || j==2 || j==5?amplitude:-amplitude;
}

static inline bool yaw_recheck_pairs(yaw_recheck_t *t)
{
    float lo=2,hi=0,sum=0;
    for(unsigned i=0;i<3;i++){
        unsigned pos=i==2?5:2*i,neg=i==2?4:2*i+1;
        float dx=t->input[pos]-t->input[neg],dy=t->output[pos]-t->output[neg];
        if(dx<2 || dy<1.5f || t->output[pos]<.25f || t->output[neg]>-.25f)return false;
        float ratio=dy/dx;
        if(!isfinite(ratio) || ratio<.30f || ratio>2.0f)return false;
        lo=fminf(lo,ratio);hi=fmaxf(hi,ratio);sum+=ratio;
    }
    if(hi>2*lo)return false;
    t->ratio=sum/3;
    return true;
}

static inline bool yaw_recheck_cycle(yaw_recheck_t *t,float input,float rate,float error,float dt)
{
    if(!t->usable || !isfinite(input) || !isfinite(rate) || !isfinite(error) ||
       !isfinite(dt) || dt<.60f || dt>1.40f){
        yaw_recheck_interrupt(t,YF_WINDOW);return false;
    }
    if(t->state==YQ_RUN){
        if(t->step>=12){yaw_recheck_interrupt(t,YF_WINDOW);return false;}
        unsigned j=t->step/2;
        t->span+=dt;
        t->input[j]+=input*dt;
        t->output[j]+=rate*dt;
        if(t->step%2){
            t->input[j]/=t->span;
            t->output[j]/=t->span;
            t->span=0;
        }
        if(++t->step==12){
            if(!yaw_recheck_pairs(t))yaw_recheck_interrupt(t,YF_RESPONSE);
            else t->state=YQ_SETTLE;
            t->quiet=0;t->elapsed=0;
        }
        return false;
    }
    if(t->state!=YQ_WAIT && t->state!=YQ_SETTLE)return false;
    if(fabsf(error)>5 || fabsf(rate)>1.5f)t->quiet=0;
    else if(++t->quiet==2){
        t->quiet=0;t->elapsed=0;
        if(t->state==YQ_WAIT)t->state=YQ_RUN;
        else {t->state=YQ_PASS;return true;}
    }
    return false;
}
