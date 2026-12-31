#pragma once
/* One pass, vertical only. The pressure trace identifies a stop, not the
 * object or its presence inside the wrist. No winch feedback is assumed. */

typedef enum {
    GR_SEEK, GR_TOUCH, GR_CLOSE, GR_SECURE, GR_LIFT, GR_ARRIVED,
    GR_RELEASE, GR_DONE, GR_MISSED
} grasp_stage_t;

typedef struct {
    grasp_stage_t stage;
    float start_m, contact_m, position, elapsed;
    uint64_t sample_ms, moving_ms, fast_ms, stable_ms;
} grasp_work_t;

static inline bool grasp_searching(const grasp_work_t *g)
{ return g->stage==GR_SEEK || g->stage==GR_TOUCH; }

static inline bool grasp_transient(const grasp_work_t *g)
{ return g->stage<=GR_SECURE || g->stage==GR_RELEASE; }

static inline void grasp_enter(grasp_work_t *g,grasp_stage_t stage)
{
    g->stage=stage;
    g->stable_ms=0;
    g->elapsed=0;
}

/* Only distinct accepted pressure conversions count toward either dwell.
 * A stationary placement, one bad sample or reaching the search limit
 * cannot latch a grab. The search never commands a stop at the object. */
static inline void grasp_pressure(grasp_work_t *g,const water_task_t *t,
        const motion_snapshot_t *m,float release)
{
    uint64_t stamp=m->depth_sample_ms;
    if(m->depth_rejected || stamp>g->sample_ms+210){
        g->stable_ms=0;
        g->moving_ms=g->fast_ms=0;
        if(g->stage==GR_TOUCH)grasp_enter(g,GR_SEEK);
        if(m->depth_rejected)return;
    }
    if(stamp<=g->sample_ms)return;
    g->sample_ms=stamp;
    float d=m->depth_m,v=m->depth_rate_mps;
    if(grasp_searching(g)){
        /* Require a real approach and a low-speed entry. Once inside the
         * candidate interval, allow oscillatory pressure noise but bound
         * both the excursion and the net drift over the full dwell. */
        if(g->stage==GR_SEEK){
            if(v>=.001f*t->grasp_down_mm_s)g->moving_ms=stamp;
            /* In a slow approach, cutting thrust on a small speed ripple
             * can itself produce a stop. Require stronger braking there. */
            if(v>=.002f*t->grasp_stop_mm_s)g->fast_ms=stamp;
            if(t->grasp_dwell_ms<300 && (!g->fast_ms || stamp-g->fast_ms>t->grasp_recent_ms)
               && v>.0005f*t->grasp_stop_mm_s)return;
            if(!g->moving_ms || stamp-g->moving_ms>t->grasp_recent_ms ||
               d-g->start_m<.01f*t->grasp_min_cm || fabsf(v)>.001f*t->grasp_stop_mm_s)return;
            grasp_enter(g,GR_TOUCH);
            g->contact_m=d;
            g->stable_ms=stamp;
            return;
        }
        float drift=fabsf(d-g->contact_m);
        /* On short dwells, resume the approach if still descending faster
         * than half the entry threshold. Drifting freely can mimic contact. */
        bool descending=t->grasp_dwell_ms<300 && v>.0005f*t->grasp_stop_mm_s;
        if(d-g->start_m<.01f*t->grasp_min_cm || drift>.001f*t->grasp_band_mm || fabsf(v)>.001f*t->grasp_break_mm_s ||
           (stamp-g->stable_ms>=t->grasp_dwell_ms && (descending || drift>.001f*t->grasp_drift_mm))){
            grasp_enter(g,GR_SEEK);
        }else if(stamp-g->stable_ms>=t->grasp_dwell_ms){
            grasp_enter(g,d>=release+.01f*t->grasp_margin_cm?GR_CLOSE:GR_MISSED);
        }
    }else if(g->stage==GR_LIFT && !t->grasp_auto_release){
        if(fabsf(d-release)>.02f || fabsf(v)>.015f)g->stable_ms=0;
        else if(!g->stable_ms)g->stable_ms=stamp;
        else if(stamp-g->stable_ms>=1000){
            grasp_enter(g,GR_ARRIVED);
        }
    }
}

/* Closing only. Integrate a trapezoidal speed profile with 10% ramp-up,
 * 30% cruise and 60% braking. Area at unit peak is 0.65. The endpoints
 * have zero speed and peak speed stays below a same-duration half cosine. */
static inline float grasp_close_position(float phase)
{
    if(phase<=0.f)return 0.f;
    if(phase>=1.f)return 1.f;
    if(phase<.10f)return phase*phase/(2.f*.10f*.65f);
    if(phase<.40f)return (phase-.05f)/.65f;
    float left=1.f-phase;
    return 1.f-left*left/(2.f*.60f*.65f);
}

static inline void grasp_step(grasp_work_t *g,water_result_t *r,motion_snapshot_t *m,
                              uint64_t now,float dt)
{
    const water_task_t *t=&r->task;
    const float release=t->grasp_release_cm/100.f,stroke=.001f*t->grasp_close_ms;
    if(!g->sample_ms)g->start_m=m->depth_m;
    float limit=g->start_m+.01f*t->grasp_travel_cm;
    g->elapsed+=dt;
    if(grasp_searching(g) && (now-m->started_ms>=60000 || m->depth_m>=limit))
        grasp_enter(g,GR_MISSED);
    /* Depth increases downwards. Use the first fresh sample at or above
     * the release height, including a crossing between pressure frames. */
    if(g->stage==GR_LIFT && t->grasp_auto_release){
        uint64_t stamp=m->depth_sample_ms;
        if(m->depth_valid && !m->depth_rejected && stamp>g->sample_ms &&
           stamp<=now && now-stamp<=210 && isfinite(m->depth_m) && isfinite(m->depth_rate_mps)){
            g->sample_ms=stamp;
            if(m->depth_m<=release)grasp_enter(g,GR_RELEASE);
        }
    }else grasp_pressure(g,t,m,release);
    if(g->stage==GR_CLOSE){
        g->position=grasp_close_position(g->elapsed/stroke);
        if(g->elapsed>=stroke){
            g->position=1;
            r->wrist_strokes=1;
            grasp_enter(g,GR_SECURE);
        }
    }else if(g->stage==GR_SECURE && g->elapsed>=.5f){
        grasp_enter(g,GR_LIFT);
    }else if(g->stage==GR_RELEASE){
        g->position=1-wrist_cosine(g->elapsed/stroke);
        if(g->elapsed>=stroke){
            g->position=0;
            grasp_enter(g,GR_DONE);
        }
    }
    m->depth_target_m=grasp_searching(g)?limit:g->stage<=GR_SECURE?g->contact_m:release;
    /* Only the lift setpoint leads the release mark. Keep the measured
     * crossing threshold and the post-release hold at the requested depth. */
    if(g->stage==GR_LIFT && t->grasp_auto_release && t->grasp_lead_cm)
        m->depth_target_m=(t->grasp_release_cm-t->grasp_lead_cm)/100.f;
    m->depth_error_m=m->depth_m-m->depth_target_m;
    static const char *const names[]={"seek","touch","grasp","secure","lift","arrived","release","done","missed"};
    r->wrist_phase=names[g->stage];
    r->grasp_cue=g->stage==GR_RELEASE;
    r->wrist_pwm_us=wrist_pulse_us(t,g->position);
}
