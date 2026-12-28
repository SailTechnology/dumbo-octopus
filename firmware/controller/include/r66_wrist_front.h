#pragma once
/* V1 #16: one front end drives both the fin demand and the S2 winch.
 * The winch is open-loop. Position below is a command, never encoder feedback. */
#define WRIST_SURFACE_M .20f
#define WRIST_SWEEP_DEG 42.f

typedef enum {
    WR_READY, WR_PREPARE, WR_CLOSE, WR_HOLD, WR_OPEN, WR_RECOVER
} wrist_stage_t;

typedef struct {
    wrist_stage_t stage;
    float elapsed, amplitude, start_error, position, recovery_s;
    unsigned burst;
} wrist_front_t;

static inline unsigned wrist_pulse_us(const water_task_t *t,float position)
{
    /* PTK endpoints live in the servo; do not apply another travel map. */
    unsigned travel=(unsigned)lroundf(2000.f*unified_clip(position,0,1));
    return t->wrist_reverse ? 2500u-travel : 500u+travel;
}

static inline float wrist_cosine(float phase)
{ return .5f-.5f*cosf(MOTION_PI*unified_clip(phase,0,1)); }

static inline float wrist_requested_amplitude(const water_task_t *t,const motion_snapshot_t *m)
{
    const float v=m->depth_rate_mps, e=m->depth_error_m;
    float lookahead=fmaxf(1.4f,.25f+.01f*(t->wrist_close_pct+t->wrist_hold_pct)/t->wrist_hz);
    float remaining=e+lookahead*fminf(v,0);
    if(m->depth_rejected || remaining<=.02f || v<-.05f)return 0;
    float balance=m->config.unified_net_weight_n+m->unified.depth_integral_force;
    float reserve=fmaxf(0,water_effort(t->max_hz)-balance);
    float extra=t->depth_kp*e+t->depth_kd*v-.8f*reserve;
    if(extra<=0)return 0;
    /* Blend out near the stopping distance. Never require a measured wrist force. */
    float amplitude=fminf(.01f*t->wrist_amp_pct,sqrtf(extra/.070f));
    return amplitude*unified_clip((remaining-.02f)/.07f,0,1);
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
        float amplitude=wrist_requested_amplitude(t,m);
        if(amplitude<.001f){
            a->stage=WR_READY;
            a->elapsed=0;
            a->burst=0;
        }else if(a->stage==WR_READY){
            a->stage=WR_PREPARE;
            a->elapsed=0;
        }else if(a->elapsed>=.20f){
            a->amplitude=amplitude;
            a->start_error=m->depth_error_m;
            a->stage=WR_CLOSE;
            a->elapsed=0;
        }
    }
    /* Latch the amplitude for a complete pull and release, including when
     * a single pressure sample drops out. Only a hard fault interrupts it. */
    if(a->stage>=WR_CLOSE && a->stage<=WR_OPEN){
        float u=a->elapsed*t->wrist_hz;
        float close=.01f*t->wrist_close_pct,release=close+.01f*t->wrist_hold_pct;
        if(u>=1.f-1e-6f){
            ++r->wrist_strokes;
            ++a->burst;
            a->stage=WR_RECOVER;
            a->elapsed=0;
            a->position=0;
            a->recovery_s=1.f/m->unified.q[U_F];
            /* Reassess after a finite rest, not a latched 'no lift' state. */
            if(a->start_error-m->depth_error_m<.005f || a->burst>=3){
                a->recovery_s=fmaxf(a->recovery_s,2.f/t->wrist_hz);
                a->burst=0;
            }
        }else if(u<close){
            a->stage=WR_CLOSE;
            a->position=a->amplitude*wrist_cosine(u/close);
        }else if(u<release){
            a->stage=WR_HOLD;
            a->position=a->amplitude;
        }else{
            a->stage=WR_OPEN;
            a->position=a->amplitude*(1-wrist_cosine((u-release)/(1-release)));
        }
    }
    static const char *const phase[]={"ready","prepare","close","hold","open","recover"};
    r->wrist_phase=phase[a->stage];
    r->wrist_pwm_us=wrist_pulse_us(t,a->position);
}

/* Share a quarter of the incremental lift request during the power stroke.
 * This is a demand split, not a force estimate or a second depth integrator. */
static inline float wrist_fin_demand(const wrist_front_t *a,const water_task_t *t,
        float target,float balance)
{
    if(a->stage!=WR_CLOSE || target<=balance)return target;
    float u=a->elapsed*t->wrist_hz*100.f/t->wrist_close_pct;
    float speed=sinf(MOTION_PI*u)*a->amplitude;
    return target-.25f*speed*speed*(target-balance);
}
