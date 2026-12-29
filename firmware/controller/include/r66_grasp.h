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
    uint64_t sample_ms, moving_ms, stable_ms;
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
        g->moving_ms=0;
        if(g->stage==GR_TOUCH)grasp_enter(g,GR_SEEK);
        if(m->depth_rejected)return;
    }
    if(stamp<=g->sample_ms)return;
    g->sample_ms=stamp;
    float d=m->depth_m,v=m->depth_rate_mps;
    if(grasp_searching(g)){
        if(v>=.012f)g->moving_ms=stamp;
        bool stopped=g->moving_ms && stamp-g->moving_ms<=1500 &&
            d-g->start_m>=.03f && fabsf(v)<=.006f;
        if(g->stage==GR_TOUCH && (!stopped || fabsf(d-g->contact_m)>.004f)){
            grasp_enter(g,GR_SEEK);
        }else if(g->stage==GR_SEEK && stopped){
            grasp_enter(g,GR_TOUCH);
            g->contact_m=d;
            g->stable_ms=stamp;
        }else if(g->stage==GR_TOUCH && stamp-g->stable_ms>=450){
            grasp_enter(g,d>=release+.03f?GR_CLOSE:GR_MISSED);
        }
    }else if(g->stage==GR_LIFT){
        if(fabsf(d-release)>.02f || fabsf(v)>.015f)g->stable_ms=0;
        else if(!g->stable_ms)g->stable_ms=stamp;
        else if(stamp-g->stable_ms>=1000)
            grasp_enter(g,t->grasp_auto_release?GR_RELEASE:GR_ARRIVED);
    }
}

static inline void grasp_step(grasp_work_t *g,water_result_t *r,motion_snapshot_t *m,
                              uint64_t now,float dt)
{
    const water_task_t *t=&r->task;
    const float release=.01f*t->grasp_release_cm,stroke=.001f*t->grasp_close_ms;
    if(!g->sample_ms)g->start_m=m->depth_m;
    float limit=g->start_m+.01f*t->grasp_travel_cm;
    g->elapsed+=dt;
    if(grasp_searching(g) && (now-m->started_ms>=60000 || m->depth_m>=limit))
        grasp_enter(g,GR_MISSED);
    grasp_pressure(g,t,m,release);
    if(g->stage==GR_CLOSE){
        g->position=wrist_cosine(g->elapsed/stroke);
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
    m->depth_error_m=m->depth_m-m->depth_target_m;
    static const char *const names[]={"seek","touch","grasp","secure","lift","arrived","release","done","missed"};
    r->wrist_phase=names[g->stage];
    r->wrist_pwm_us=wrist_pulse_us(t,g->position);
}
