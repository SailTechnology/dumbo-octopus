#pragma once
/* V1 #16: one front end drives both the fin demand and the S2 winch.
 * The winch is open-loop. Position below is a command, never encoder feedback. */
#define WRIST_SURFACE_M .20f
#define WRIST_SWEEP_DEG 42.f
#define WRIST_FIN_ONLY_M .15f
#define WRIST_REARM_M .22f
#define WRIST_REARM_MS 400u

typedef enum {
    WR_READY, WR_PREPARE, WR_CLOSE, WR_HOLD, WR_OPEN, WR_RECOVER
} wrist_stage_t;

/* Time fractions use the configured (fastest) cycle as the unit. */
typedef struct {
    float amplitude, close;
} wrist_pull_t;

typedef struct {
    wrist_stage_t stage;
    wrist_pull_t pull;
    float elapsed, start_error, position, recovery_s, settle_s;
    float trend_mps;
    float stroke_hz;
    bool fin_only, deadline_closed;
    uint64_t deep_since_ms, deep_last_ms;
    uint64_t observed_ms;
    unsigned burst;
} wrist_front_t;

static inline unsigned wrist_pulse_us(const water_task_t *t,float position)
{
    /* PTK endpoints live in the servo; do not apply another travel map. */
    unsigned travel=(unsigned)lroundf(2000.f*unified_clip(position,0,1));
    /* Preserve the open endpoint unambiguously through integer quantization. */
    if((t->grasp_c4 || t->c5) && position>0 && travel==0)travel=1;
    return t->wrist_reverse ? 2500u-travel : 500u+travel;
}

static inline float wrist_cosine(float phase)
{ return .5f-.5f*cosf(MOTION_PI*unified_clip(phase,0,1)); }

static inline wrist_pull_t wrist_request(const water_task_t *t,const motion_snapshot_t *m)
{
    const float v=m->depth_rate_mps, e=m->depth_error_m;
    const float fast=.01f*t->wrist_close_pct, hold=.01f*t->wrist_hold_pct;
    const float slow=t->wrist_variable?fmaxf(fast,fminf(2*fast,.75f*(1-fast-hold))):fast;
    const float up=fmaxf(-v,0);
    float lookahead=fmaxf(1.4f,.25f+(slow+hold)/t->wrist_hz);
    float remaining=e-lookahead*up;
    if(m->depth_rejected || remaining<=.02f || (!t->wrist_variable && up>.05f))
        return (wrist_pull_t){0};
    float balance=m->config.unified_net_weight_n+m->unified.depth_integral_force;
    float reserve=fmaxf(0,water_effort(t->max_hz)-balance);
    float level=water_wrist_aggression(t);
    float gate=t->wrist_variable?.8f-.007f*level:(250.f-level)/250.f;
    float extra=t->depth_kp*e+t->depth_kd*v-gate*reserve;
    if(extra<=0)return (wrist_pull_t){0};
    float fade=unified_clip((remaining-.02f)/.07f,0,1);
    float cap=.01f*t->wrist_amp_pct;
    if(!t->wrist_variable)
        return (wrist_pull_t){fade*fminf(cap,sqrtf(extra/.070f)),fast};

    /* 70 mN is the fin command scale, not measured wrist force. The old
     * 5 cm/s veto is now a half-response speed, so a distant goal stays active. */
    float rise=up/.05f;
    float drive=(extra/(extra+.070f))/(1+rise*rise);
    return (wrist_pull_t){cap*fade*sqrtf(drive),slow-(slow-fast)*drive*fade};
}

/* A pull can produce a short rise followed by a rebound. Use the pressure
 * trend as well as the instantaneous rate before scheduling another pull. */
static inline void wrist_observe(wrist_front_t *a,const motion_snapshot_t *m)
{
    if(m->depth_rejected || m->depth_sample_ms<=a->observed_ms)return;
    float dt=.001f*(m->depth_sample_ms-a->observed_ms);
    float gain=(!a->observed_ms || dt>.45f)?1.f:dt/(.55f+dt);
    a->trend_mps+=gain*(m->depth_rate_mps-a->trend_mps);
    a->observed_ms=m->depth_sample_ms;
}

static inline wrist_pull_t wrist_assist_request(const wrist_front_t *a,const water_task_t *t,
        const motion_snapshot_t *m)
{
    if(t->c5){
        /* Leave enough distance for a complete stroke. Never shorten travel
         * in response to a pressure reading mid-stroke. */
        float up=fmaxf(0,-a->trend_mps);
        float left=m->depth_error_m-WRIST_FIN_ONLY_M;
        if(a->fin_only || !m->depth_valid || m->depth_rejected || left<=0 ||
           left<=up/fmaxf(.2f,.5f*t->wrist_hz))return (wrist_pull_t){0};
        return (wrist_pull_t){1,.01f*t->wrist_close_pct};
    }
    wrist_pull_t pull=wrist_request(t,m);
    if(!pull.amplitude)return pull;
    float level=.01f*water_wrist_aggression(t);
    float up=fmaxf(0,-a->trend_mps);
    float left=m->depth_error_m-fmaxf(1.4f,1.f/t->wrist_hz)*up;
    if(left<=.05f || up>=.025f+.025f*level)return (wrist_pull_t){0};
    if(t->wrist_variable){
        /* Reduce the impulse near target without shortening the return. */
        float fade=unified_clip((left-.05f)/.12f,0,1);
        pull.amplitude*=sqrtf(fade);
        if(pull.amplitude<.001f*t->wrist_amp_pct)return (wrist_pull_t){0};
    }
    return pull;
}

static inline float wrist_full_hz(const wrist_front_t *a,const water_task_t *t,const motion_snapshot_t *m)
{
    float left=fmaxf(0,m->depth_error_m-WRIST_FIN_ONLY_M);
    float drive=left/(left+.15f+.8f*fmaxf(0,-a->trend_mps));
    return fmaxf(.2f,t->wrist_hz*(.5f+.5f*drive));
}

static inline void wrist_front_step(wrist_front_t *a,water_result_t *r,
        const motion_snapshot_t *m,float dt)
{
    const water_task_t *t=&r->task;
    a->elapsed+=dt;
    if(a->stage==WR_RECOVER && a->elapsed>=a->recovery_s){
        a->stage=WR_READY;
        a->elapsed=0;
    }
    if(a->stage==WR_READY || a->stage==WR_PREPARE){
        wrist_pull_t pull=r->network?wrist_assist_request(a,t,m):wrist_request(t,m);
        if(pull.amplitude<.001f){
            a->stage=WR_READY;
            a->elapsed=0;
            a->burst=0;
        }else if(a->stage==WR_READY){
            a->stage=WR_PREPARE;
            a->elapsed=0;
        }else if(a->elapsed>=.20f){
            a->pull=pull;
            a->stroke_hz=t->c5?wrist_full_hz(a,t,m):t->wrist_hz;
            if(t->wrist_variable){
                float cycle=1+(pull.close-.01f*t->wrist_close_pct);
                r->wrist_close_ms=(unsigned)lroundf(1000.f*pull.close/a->stroke_hz);
                r->wrist_cycle_ms=(unsigned)lroundf(1000.f*cycle/a->stroke_hz);
                r->wrist_stroke_pct=roundf(1000.f*pull.amplitude)*.1f;
            }
            a->start_error=m->depth_error_m;
            a->stage=WR_CLOSE;
            a->elapsed=0;
        }
    }
    /* W480 locks the whole cycle at launch; only legacy variable pulls
     * stretch the contraction relative to the hold and return. */
    if(a->stage>=WR_CLOSE && a->stage<=WR_OPEN){
        float u=a->elapsed*(t->c5?a->stroke_hz:t->wrist_hz);
        float close=a->pull.close,release=close+.01f*t->wrist_hold_pct;
        float cycle=1+(close-.01f*t->wrist_close_pct);
        if(u>=cycle-1e-6f){
            ++r->wrist_strokes;
            ++a->burst;
            a->stage=WR_RECOVER;
            a->elapsed=0;
            a->position=0;
            float beat=1.f/m->unified.q[U_F];
            a->recovery_s=t->wrist_variable?.5f*beat:beat;
            /* Reassess after a finite rest, not a latched 'no lift' state. */
            if(a->start_error-m->depth_error_m<.005f || a->burst>=3){
                a->recovery_s=fmaxf(a->recovery_s,2.f/t->wrist_hz);
                a->burst=0;
            }
            /* At low speed in the approach zone, leave complete fin beats
             * for trim after the return wake. Repeated tiny pulls otherwise
             * prevent the depth estimator from ever seeing two clean beats. */
            if(t->wrist_variable && fabsf(m->depth_error_m)<.09f && fabsf(m->depth_rate_mps)<.02f)
                a->recovery_s=fmaxf(a->recovery_s,5*beat);
            a->settle_s=t->wrist_variable?fminf(beat,a->recovery_s):a->recovery_s;
            if(r->network){
                float level=.01f*water_wrist_aggression(t);
                /* Slow cycles need a proportionally longer observation
                 * window. Do not shorten it for a fast winch. */
                float rest=(1.65f-level)*fmaxf(1,1.f/t->wrist_hz);
                if(m->depth_error_m<.15f)rest=fmaxf(rest,4*beat);
                a->recovery_s=fmaxf(a->recovery_s,rest);
                a->settle_s=fminf(beat,a->recovery_s);
            }
        }else if(u<close){
            a->stage=WR_CLOSE;
            a->position=a->pull.amplitude*wrist_cosine(u/close);
        }else if(u<release){
            a->stage=WR_HOLD;
            a->position=a->pull.amplitude;
        }else{
            a->stage=WR_OPEN;
            a->position=a->pull.amplitude*(1-wrist_cosine((u-release)/(cycle-release)));
        }
    }
    static const char *const phase[]={"ready","prepare","close","hold","open","recover"};
    r->wrist_phase=a->fin_only && a->stage==WR_READY?"fin":phase[a->stage];
    r->wrist_pwm_us=wrist_pulse_us(t,a->position);
}

/* Use the PWM start clock, not placement time or the per-stroke phase. */
static inline void wrist_assist_update(wrist_front_t *a,water_result_t *r,
        const motion_snapshot_t *m,uint64_t now,float dt)
{
    if(r->network)wrist_observe(a,m);
    if(r->task.c5){
        /* Re-arm on distinct pressure conversions, never on servo ticks.
         * No separate gait-narrowing stage before a new stroke. */
        uint64_t stamp=m->depth_sample_ms;
        bool fresh=m->depth_valid && !m->depth_rejected && stamp && now>=stamp && now-stamp<=210;
        if(m->depth_valid && !m->depth_rejected && m->depth_error_m<=WRIST_FIN_ONLY_M)
            a->fin_only=true;
        if(!fresh || !a->fin_only || a->deadline_closed || a->stage!=WR_READY ||
           m->depth_error_m<WRIST_REARM_M || stamp<a->deep_last_ms || stamp>a->deep_last_ms+210){
            a->deep_since_ms=a->deep_last_ms=0;
        }
        if(fresh && a->fin_only && !a->deadline_closed && a->stage==WR_READY &&
           m->depth_error_m>=WRIST_REARM_M && stamp>a->deep_last_ms){
            if(!a->deep_since_ms)a->deep_since_ms=stamp;
            a->deep_last_ms=stamp;
            if(stamp-a->deep_since_ms>=WRIST_REARM_MS){
                a->fin_only=false;
                a->deep_since_ms=a->deep_last_ms=0;
            }
        }
    }
    uint64_t origin=r->task.route_kind?r->route_since_ms:m->started_ms;
    if(now<origin || now-origin<1000u*r->task.wrist_delay_s){
        r->wrist_phase="delay";
        r->wrist_pwm_us=wrist_pulse_us(&r->task,0);
        return;
    }
    /* Check at dispatch, using the frequency this stroke will actually use.
     * Reserve 50 ms for tick quantization. Never defer a stop to finish a pull. */
    if(r->task.c5 && r->task.stop_at_end && a->stage==WR_PREPARE && a->elapsed+dt>=.20f){
        float finish_ms=(float)(now-m->started_ms)+1000.f/wrist_full_hz(a,&r->task,m);
        if(finish_ms+50.f>=1000.f*r->task.run_s)a->deadline_closed=a->fin_only=true;
    }
    if(r->task.c5 && (now<m->depth_sample_ms || now-m->depth_sample_ms>210) &&
       (a->stage==WR_READY || a->stage==WR_PREPARE)){
        a->stage=WR_READY;
        a->elapsed=0;
        r->wrist_phase=a->fin_only?"fin":"ready";
        r->wrist_pwm_us=C5_OPEN_US;
        return;
    }
    wrist_front_step(a,r,m,dt);
}

static inline bool wrist_transient(const wrist_front_t *a,const water_task_t *t)
{
    if(!t->wrist_variable)return a->stage!=WR_READY;
    if(a->stage==WR_RECOVER)return a->elapsed<a->settle_s;
    return a->stage>=WR_CLOSE && a->stage<=WR_OPEN;
}

/* Share a quarter of the incremental lift request during the power stroke.
 * This is a demand split, not a force estimate or a second depth integrator. */
static inline float wrist_fin_demand(const wrist_front_t *a,const water_task_t *t,
        float target,float balance)
{
    if(a->stage!=WR_CLOSE || target<=balance)return target;
    float u=a->elapsed*(t->c5?a->stroke_hz:t->wrist_hz)/a->pull.close;
    float speed=sinf(MOTION_PI*u)*a->pull.amplitude;
    if(t->wrist_variable)speed*=.01f*t->wrist_close_pct/a->pull.close;
    return target-.25f*speed*speed*(target-balance);
}
