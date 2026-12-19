#pragma once
#include <stdbool.h>
#include <math.h>

/* One immutable RAM snapshot per run. Angles are requested half-strokes,
 * before differential yaw. Hard geometric and electrical limits stay local. */
#define WATER_TASK_FIELDS(X) \
    X(wait_s,1,60) X(run_s,3,120) \
    X(min_hz,.8f,1.5f) X(start_hz,.8f,1.5f) X(max_hz,.8f,1.5f) \
    X(a_deg,25,45) X(b_deg,20,40) \
    X(depth_kp,0,3) X(depth_ki,0,1) X(depth_kd,0,4) \
    X(yaw_kp,0,.2f) X(yaw_kd,0,.15f) X(yaw_pct,1,100) X(forward_pct,1,100)

typedef struct {
    bool enabled;
#define TASK_FIELD(k,lo,hi) float k;
    WATER_TASK_FIELDS(TASK_FIELD)
#undef TASK_FIELD
} water_task_t;

static inline bool water_task_valid(const water_task_t *t)
{
#define CHECK_TASK_FIELD(k,lo,hi) if(!isfinite(t->k) || t->k<(lo) || t->k>(hi))return false;
    WATER_TASK_FIELDS(CHECK_TASK_FIELD)
#undef CHECK_TASK_FIELD
    return t->enabled && t->wait_s==floorf(t->wait_s) && t->run_s==floorf(t->run_s) &&
        t->min_hz<=t->start_hz && t->start_hz<=t->max_hz && t->depth_kp>0;
}
