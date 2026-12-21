#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define WATER_MANEUVER_ID "r66-maneuver-v1"
#define WATER_FAST_ID "r66-fast-v1"

/* One immutable RAM snapshot per run. Angles are requested half-strokes,
 * before differential yaw. Hard geometric and electrical limits stay local. */
#define WATER_TASK_FIELDS(X) \
    X(wait_s,1,60) X(run_s,3,120) \
    X(min_hz,.8f,1.5f) X(start_hz,.8f,1.5f) X(max_hz,.8f,1.5f) \
    X(a_deg,25,45) X(b_deg,20,40) \
    X(depth_kp,0,3) X(depth_ki,0,1) X(depth_kd,0,4) \
    X(yaw_kp,0,.2f) X(yaw_kd,0,.15f) X(yaw_pct,1,100) X(forward_pct,0,100)

typedef struct {
    bool enabled;
    bool log_enabled;
    int ballast_g; /* -1 = unrecorded; not the net weight prior */
#define TASK_FIELD(k,lo,hi) float k;
    WATER_TASK_FIELDS(TASK_FIELD)
#undef TASK_FIELD
    bool maneuver; /* Optional, off unless explicitly requested for #15 or #16. */
    bool fast_stroke; /* Per-upload opt-in; no persistence or automatic upgrade. */
    float stroke_ratio, lift_ratio;
} water_task_t;

typedef struct {
    uint32_t plan_id, revision, session;
    unsigned id, wrist, weight_mn, w4_extra_um;
    water_task_t task;
} water_plan_t;

static inline bool water_log_samples(const water_task_t *task,uint32_t owner,uint32_t session)
{
    return !task->enabled || task->log_enabled || !owner || owner!=session;
}

static inline bool water_task_valid(const water_task_t *t)
{
#define CHECK_TASK_FIELD(k,lo,hi) if(!isfinite(t->k) || t->k<(lo) || t->k>(hi))return false;
    WATER_TASK_FIELDS(CHECK_TASK_FIELD)
#undef CHECK_TASK_FIELD
    bool timing=t->fast_stroke?(t->maneuver && t->log_enabled &&
            t->stroke_ratio>=1 && t->stroke_ratio<=2 && t->lift_ratio>=1 && t->lift_ratio<=1.8f):
            t->stroke_ratio==0 && t->lift_ratio==0;
    return t->enabled && timing &&
        t->ballast_g>=-1 && t->ballast_g<=5000 &&
        t->wait_s==floorf(t->wait_s) && t->run_s==floorf(t->run_s) &&
        t->min_hz<=t->start_hz && t->start_hz<=t->max_hz && t->depth_kp>0;
}
