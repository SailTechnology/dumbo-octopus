#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define WATER_CONTROLLER_ID "r66-pilot9-adaptive-v1"
#define WATER_MANEUVER_ID "r66-maneuver-v1"
#define WATER_FAST_ID "r66-fast-v1"
#define WATER_WRIST_ASSIST_ID "r66-wrist-v2"
#define WATER_WRIST_AGGRESSION_ID "r66-wrist-aggression-v1"
#define WATER_WRIST_DELAY_ID "r66-wrist-delay-v1"
#define WATER_WRIST_VARIABLE_ID "r66-wrist-variable-v1"
#define WATER_WRIST_GRASP_ID "r66-wrist-grasp-v3"

/* Grasp v3: field, minimum, maximum, default. All wire fields are integers. */
#define GRASP_CONTACT_FIELDS(X) \
    X(grasp_min_cm,1,30,3) \
    X(grasp_recent_ms,300,5000,1500) \
    X(grasp_down_mm_s,3,100,16) \
    X(grasp_stop_mm_s,1,30,14) \
    X(grasp_dwell_ms,100,3000,100) \
    X(grasp_band_mm,1,20,5) \
    X(grasp_drift_mm,1,15,4) \
    X(grasp_break_mm_s,3,80,20) \
    X(grasp_margin_cm,1,30,3)

/* One immutable RAM snapshot per run. Angles are requested half-strokes,
 * before differential yaw. Hard geometric and electrical limits stay local. */
#define WATER_TASK_FIELDS(X) \
    X(wait_s,1,60) X(run_s,3,120) \
    X(min_hz,.2f,1.5f) X(start_hz,.8f,1.5f) X(max_hz,.8f,1.5f) \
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
    bool wrist_variable; /* Wrist assist only; lock duration and amplitude per stroke. */
    bool wrist_grasp;
    float stroke_ratio, lift_ratio;
    bool wrist_assist, wrist_reverse; /* S2: true = 2500 us open, 500 us closed; false swaps them. */
    bool wrist_aggression_set;
    uint8_t wrist_aggression;
    uint8_t wrist_delay_s; /* Initial fin-only interval for assist, 1 to 15 seconds. */
    float wrist_hz, wrist_close_pct, wrist_hold_pct, wrist_amp_pct;
    bool grasp_auto_release;
    unsigned grasp_release_cm, grasp_close_ms, grasp_travel_cm;
#define CONTACT_MEMBER(k,lo,hi,def) uint16_t k;
    GRASP_CONTACT_FIELDS(CONTACT_MEMBER)
#undef CONTACT_MEMBER
} water_task_t;

static inline void grasp_contact_defaults(water_task_t *t)
{
#define CONTACT_DEFAULT(k,lo,hi,def) t->k=def;
    GRASP_CONTACT_FIELDS(CONTACT_DEFAULT)
#undef CONTACT_DEFAULT
}

static inline bool water_wrist_active(const water_task_t *t)
{ return t->wrist_assist || t->wrist_grasp; }

/* Absence retains the 1.7.0 gate. An explicit zero is conservative, not off. */
static inline unsigned water_wrist_aggression(const water_task_t *t)
{ return t->wrist_aggression_set?t->wrist_aggression:50u; }

typedef struct {
    uint32_t plan_id, revision, session;
    unsigned id, wrist, weight_mn, w4_extra_um;
    water_task_t task;
} water_plan_t;

static inline bool water_log_samples(const water_task_t *task,uint32_t owner,uint32_t session)
{
    return !task->enabled || task->log_enabled || !owner || owner!=session;
}

/* Keep wire values at 0.01 Hz precision for exact station readback. */
static inline double water_wrist_hz_rounded(double hz)
{ return round(100*hz)/100; }

static inline bool water_wrist_pct_valid(float pct,float lo,float hi)
{ return pct>=lo && pct<=hi && pct==floorf(pct); }

static inline bool water_task_valid(const water_task_t *t)
{
#define CHECK_TASK_FIELD(k,lo,hi) if(!isfinite(t->k) || t->k<(lo) || t->k>(hi))return false;
    WATER_TASK_FIELDS(CHECK_TASK_FIELD)
#undef CHECK_TASK_FIELD
    if(t->wrist_assist?(t->wrist_delay_s<1 || t->wrist_delay_s>15):t->wrist_delay_s!=0)return false;
    if(t->wrist_aggression_set?(!t->wrist_assist || t->wrist_aggression>100):t->wrist_aggression!=0)return false;
#define CONTACT_VALID(k,lo,hi,def) if(t->wrist_grasp ? (t->k<lo || t->k>hi) : t->k!=0)return false;
    GRASP_CONTACT_FIELDS(CONTACT_VALID)
#undef CONTACT_VALID
    if(t->wrist_grasp){
        if(t->grasp_min_cm>=t->grasp_travel_cm || t->grasp_stop_mm_s>=t->grasp_down_mm_s ||
           t->grasp_stop_mm_s>t->grasp_break_mm_s || t->grasp_drift_mm>t->grasp_band_mm)return false;
        if(t->wrist_assist || t->wrist_reverse || t->maneuver || t->fast_stroke ||
           t->forward_pct!=0 || t->b_deg!=40 ||
           t->grasp_release_cm<10 || t->grasp_release_cm>100 ||
           t->grasp_close_ms<1000 || t->grasp_close_ms>6000 ||
           t->grasp_travel_cm<10 || t->grasp_travel_cm>200)return false;
    }else if(t->grasp_auto_release || t->grasp_release_cm || t->grasp_close_ms || t->grasp_travel_cm)return false;
    if(t->wrist_assist){
        if(t->maneuver || t->fast_stroke || !(t->wrist_hz>=.2f && t->wrist_hz<=1.5f) ||
           t->wrist_hz!=roundf(100*t->wrist_hz)/100 ||
           !water_wrist_pct_valid(t->wrist_close_pct,10,70) ||
           !water_wrist_pct_valid(t->wrist_hold_pct,0,30) ||
           !water_wrist_pct_valid(t->wrist_amp_pct,1,100) ||
           t->wrist_close_pct+t->wrist_hold_pct>90)return false;
    }else if(t->wrist_variable || (!t->wrist_grasp && t->wrist_reverse) ||
             t->wrist_hz!=0 || t->wrist_close_pct!=0 || t->wrist_hold_pct!=0 || t->wrist_amp_pct!=0)return false;
    bool timing=t->fast_stroke?(t->maneuver && t->log_enabled &&
            t->stroke_ratio>=1 && t->stroke_ratio<=2 && t->lift_ratio>=1 && t->lift_ratio<=1.8f):
            t->stroke_ratio==0 && t->lift_ratio==0;
    return t->enabled && timing &&
        t->ballast_g>=-1 && t->ballast_g<=5000 &&
        t->wait_s==floorf(t->wait_s) && t->run_s==floorf(t->run_s) &&
        t->min_hz<=t->start_hz && t->start_hz<=t->max_hz && t->depth_kp>0;
}
