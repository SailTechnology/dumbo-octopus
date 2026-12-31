#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define WATER_CONTROLLER_ID "r66-pilot9-adaptive-v1"
#define WATER_ROUTE_ID "w480-route-v1"
enum { ROUTE_NONE, ROUTE_DIVE_RISE, ROUTE_CRUISE };
#define WATER_C5_ID "r66-c5-w480-v1"
/* Fixed-open geometry and policy identity: docs/r66_c5_w480_gate.json. */
#define C5_REFERENCE_ID "geometric_center_v1"
#define C5_REFERENCE_SHA256 "bc0776bfa7cc9f8187e1ddb3b5a8b1ba69b5c9920017d4b7ff29164b02f87797"
#define C5_GEOMETRY_SHA256 "7bc7d002696dd812acb4e2891694b3c958106447829c40b76e7ef93cf0e128a4"
#define C5_MOTION_SHA256 "73cb390683133e29518b44cb1e2a759cb1e4b245bf13df02c2a7e094541cd3f3"
#define C5_OPEN_US 500u
#define C5_MAX_DEG 54.9f
#define C5_RATE_DPS (60.f/.066f)
#if defined(ESP_PLATFORM) && !defined(BOARD_PROFILE_N8R8)
#define WATER_C5_SUPPORTED 0
#else
#define WATER_C5_SUPPORTED 1
#endif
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
    X(a_deg,25,C5_MAX_DEG) X(b_deg,20,C5_MAX_DEG) \
    X(depth_kp,0,3) X(depth_ki,0,1) X(depth_kd,0,4) \
    X(yaw_kp,0,.2f) X(yaw_kd,0,.15f) X(yaw_pct,1,100) X(forward_pct,0,100)

typedef struct {
    bool enabled;
    bool log_enabled;
    bool c5;
    uint8_t c5_beta_pct;
    bool stop_at_end;
    uint8_t route_kind;
    float route_cm[4],route_yaw[4]; /* absolute water depths, relative launch headings */
    bool w480_delay_set; /* Preserve the wire shape of earlier 1 s plans. */
    int ballast_g; /* -1 = unrecorded; not the net weight prior */
#define TASK_FIELD(k,lo,hi) float k;
    WATER_TASK_FIELDS(TASK_FIELD)
#undef TASK_FIELD
    bool maneuver; /* Optional, off unless explicitly requested for #15 or #16. */
    bool fast_stroke; /* Per-upload opt-in; no persistence or automatic upgrade. */
    bool wrist_variable; /* Wrist assist only; lock duration and amplitude per stroke. */
    bool wrist_grasp;
    /* C4 uses binary endpoint commands and its own decoded stroke domain. */
    bool grasp_c4;
    uint8_t grasp_beta_pct;
    float stroke_ratio, lift_ratio;
    bool wrist_assist, wrist_reverse; /* S2: true = 2500 us open, 500 us closed; false swaps them. */
    bool wrist_aggression_set;
    uint8_t wrist_aggression;
    uint8_t wrist_delay_s; /* Initial fin-only interval for assist, 1 to 15 seconds. */
    float wrist_hz, wrist_close_pct, wrist_hold_pct, wrist_amp_pct;
    bool grasp_auto_release;
    uint8_t grasp_lead_cm; /* Only while lifting towards automatic release. */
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

/* This profile has no travel, direction, duty-cycle or aggression inputs. */
static inline void water_full_stroke(water_task_t *t,float hz)
{
    t->wrist_assist=t->wrist_variable=true;
    t->wrist_delay_s=1;
    t->wrist_hz=hz;
    t->wrist_close_pct=32;
    t->wrist_hold_pct=10;
    t->wrist_amp_pct=100;
}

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
    if(t->grasp_lead_cm && (!t->wrist_grasp || !t->grasp_auto_release ||
       t->grasp_lead_cm>10 || t->grasp_lead_cm+5u>t->grasp_release_cm))return false;
    if(t->grasp_c4){
        if(!WATER_C5_SUPPORTED || !t->wrist_grasp || !t->log_enabled ||
           t->grasp_beta_pct>100 || t->a_deg!=42 || t->min_hz!=.2f || t->max_hz!=1.5f)return false;
    }else if(t->grasp_beta_pct)return false;
    if(t->route_kind){
        bool cycle=t->route_kind==ROUTE_DIVE_RISE;
        if(!t->c5 || (!cycle && t->route_kind!=ROUTE_CRUISE) || cycle!=t->wrist_assist ||
           (cycle && !t->w480_delay_set) || (!cycle && t->forward_pct<1))return false;
        for(unsigned i=0;i<(cycle?4u:1u);i++){
            float d=t->route_cm[i],y=t->route_yaw[i];
            if(!water_wrist_pct_valid(d,10,200) || !water_wrist_pct_valid(y,-180,180))return false;
            if(i && (i%2?t->route_cm[i-1]-d:d-t->route_cm[i-1])<=15)return false;
        }
    }
    if(t->w480_delay_set && !(t->c5 && t->wrist_assist))return false;
    if(t->c5){
        if(!WATER_C5_SUPPORTED || !t->log_enabled || t->c5_beta_pct>100 || t->wrist_grasp ||
           t->fast_stroke || t->maneuver || t->a_deg<30 || t->b_deg<30)return false;
        if(t->wrist_assist && (!t->wrist_variable || t->wrist_reverse || t->wrist_aggression_set ||
           (!t->route_kind && t->forward_pct!=0) || (!t->w480_delay_set && t->wrist_delay_s!=1) || t->wrist_hz>1 || t->wrist_close_pct!=32 ||
           t->wrist_hold_pct!=10 || t->wrist_amp_pct!=100))return false;
    }else if(t->stop_at_end || t->c5_beta_pct || t->a_deg>45 || t->b_deg>40)return false;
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
