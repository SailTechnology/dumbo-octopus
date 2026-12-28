#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    POOL_TRIAL_IDLE,
    POOL_TRIAL_WAIT_PLACEMENT,
    POOL_TRIAL_RUNNING,
    POOL_TRIAL_COMPLETE,
    POOL_TRIAL_FAILED,
    POOL_TRIAL_CANCELLED,
    POOL_TRIAL_CENTERING
} pool_trial_state_t;

typedef enum {
    POOL_TRIAL_STAGE_NONE,
    POOL_TRIAL_STAGE_CAPTURED,
    POOL_TRIAL_STAGE_HOLD_INITIAL,
    POOL_TRIAL_STAGE_DESCEND,
    POOL_TRIAL_STAGE_HOLD_LOW,
    POOL_TRIAL_STAGE_ASCEND,
    POOL_TRIAL_STAGE_HOLD_HIGH,
    POOL_TRIAL_STAGE_FORWARD,
    POOL_TRIAL_STAGE_FINISHED
} pool_trial_stage_t;

typedef struct {
    pool_trial_state_t state;
    pool_trial_stage_t stage;
    uint8_t trial_id;
    uint64_t armed_us;
    uint64_t stage_start_us;
    uint64_t last_update_us;
    float reference_m;
    float target_m;
    float goal_m;
    float velocity_mps;
    float hold_s;
    bool manual_stop_only;
    float surface_target_m; /* Zero keeps the existing placement-depth hold. */
    uint32_t placement_ms;
    float travel_m;
    float speed_mps;
    float accel_mps2;
    const char *reason;
} pool_trial_sequence_t;

#define POOL_TRIAL_PLACEMENT_WAIT_S 20.0f
#define POOL_TRIAL_CENTER_MS 2000u
#define POOL_TRIAL_ARM_TIMEOUT_US 180000000ULL
#define POOL_TRIAL_DEFAULT_HOLD_S 60.0f
#define POOL_TRIAL_YAW_PROBE 5u
#define POOL_TRIAL_SHORT_PROBE 6u
#define POOL_TRIAL_NEUTRAL 7u
#define POOL_TRIAL_YAW_TIMEOUT_S 30.0f
#define POOL_TRIAL_WINDOW_TIMEOUT_S 12.0f

static inline bool pool_trial_probe(unsigned id)
{ return id==POOL_TRIAL_YAW_PROBE || id==POOL_TRIAL_SHORT_PROBE || id==POOL_TRIAL_NEUTRAL; }
#define POOL_TRIAL_DEPTH_HOLD_S 10.0f
#define POOL_TRIAL_FORWARD_S 60.0f
#define POOL_TRIAL_FORWARD_LEVELS 2u
#define POOL_TRIAL_FORWARD_LEVEL_DURATION_US 30000000ULL
#define POOL_TRIAL_FORWARD_MODEL_SIGN -1.0f
#define POOL_TRIAL_DEFAULT_TRAVEL_M 0.30f
#define POOL_TRIAL_CALIBRATION_TRAVEL_M 0.05f
#define POOL_TRIAL_CALIBRATION_HOLD_S 5.0f
#define POOL_TRIAL_DEFAULT_SPEED_MPS 0.03f
#define POOL_TRIAL_DEFAULT_ACCEL_MPS2 0.015f
#define POOL_TRIAL_PITCH_LIMIT_DEG 25.0f
#define POOL_TRIAL_HOLD_DEPTH_LIMIT_M 0.10f
#define POOL_TRIAL_VERTICAL_MARGIN_M 0.10f

static inline float pool_trial_depth_limit_m(uint8_t trial_id)
{
    return trial_id == 2 ? POOL_TRIAL_DEFAULT_TRAVEL_M + POOL_TRIAL_VERTICAL_MARGIN_M :
                           POOL_TRIAL_HOLD_DEPTH_LIMIT_M;
}
static inline float pool_trial_travel_m(const pool_trial_sequence_t *s)
{
    return s->trial_id == 4 ? POOL_TRIAL_CALIBRATION_TRAVEL_M : s->travel_m;
}

static inline unsigned pool_trial_forward_level(uint64_t elapsed_us)
{
    return elapsed_us < POOL_TRIAL_FORWARD_LEVEL_DURATION_US ? 0u : 1u;
}

static inline float pool_trial_forward_model_force(float forward_n,bool bench_frame)
{
    /* The legacy pool-only fix must not invert a corrected force lookup twice. */
    return bench_frame ? forward_n : POOL_TRIAL_FORWARD_MODEL_SIGN * forward_n;
}

static inline bool pool_trial_depth_gains_valid(float kp, float ki, float kd)
{
    return isfinite(kp) && isfinite(ki) && isfinite(kd) && fabsf(kp) >= 1.0e-3f;
}

static inline bool pool_trial_begin(pool_trial_sequence_t *s, uint8_t trial_id,
                                    uint64_t now_us, float hold_s,
                                    float travel_m, float speed_mps,
                                    float accel_mps2)
{
    if (!s || trial_id < 1 || trial_id > POOL_TRIAL_NEUTRAL || !isfinite(hold_s) ||
        !isfinite(travel_m) || !isfinite(speed_mps) || !isfinite(accel_mps2) ||
        hold_s < 1.0f || hold_s > 120.0f || travel_m < 0.05f || travel_m > 0.50f ||
        speed_mps < 0.005f || speed_mps > 0.05f || accel_mps2 < 0.002f || accel_mps2 > 0.04f)
        return false;
    *s = (pool_trial_sequence_t){
        .state = POOL_TRIAL_WAIT_PLACEMENT,
        .trial_id = trial_id,
        .armed_us = now_us,
        .last_update_us = now_us,
        .hold_s = hold_s,
        .placement_ms = (uint32_t)(POOL_TRIAL_PLACEMENT_WAIT_S*1000),
        .travel_m = travel_m,
        .speed_mps = speed_mps,
        .accel_mps2 = accel_mps2,
        .reason = "waiting_for_placement"
    };
    return true;
}

static inline void pool_trial_fail(pool_trial_sequence_t *s, const char *reason)
{
    if (!s || (s->state != POOL_TRIAL_WAIT_PLACEMENT && s->state != POOL_TRIAL_RUNNING)) return;
    s->state = POOL_TRIAL_FAILED;
    s->reason = reason ? reason : "trial_failed";
}

static inline void pool_trial_cancel(pool_trial_sequence_t *s)
{
    if (!s || (s->state != POOL_TRIAL_WAIT_PLACEMENT && s->state != POOL_TRIAL_RUNNING)) return;
    s->state = POOL_TRIAL_CANCELLED;
    s->reason = "manual_stop";
}

static inline void pool_trial_set_stage(pool_trial_sequence_t *s, pool_trial_stage_t stage,
                                        uint64_t now_us, float target_m)
{
    s->stage = stage;
    s->stage_start_us = now_us;
    s->last_update_us = now_us;
    s->target_m = s->goal_m = target_m;
    s->velocity_mps = 0.0f;
}

static inline bool pool_trial_hold_done(const pool_trial_sequence_t *s, uint64_t now_us)
{
    float duration = s->hold_s;
    if (s->trial_id == 2) duration = POOL_TRIAL_DEPTH_HOLD_S;
    else if (s->trial_id == 3) duration = POOL_TRIAL_FORWARD_S;
    else if (s->trial_id == 4) duration = POOL_TRIAL_CALIBRATION_HOLD_S;
    return now_us >= s->stage_start_us &&
        (double)(now_us - s->stage_start_us) >= (double)duration * 1000000.0;
}

static inline float pool_trial_ramp(pool_trial_sequence_t *s, float dt)
{
    float distance = s->goal_m - s->target_m;
    if (fabsf(distance) <= 1.0e-5f) {
        s->target_m = s->goal_m;
        float dv = s->accel_mps2 * dt;
        if (s->velocity_mps > dv) s->velocity_mps -= dv;
        else if (s->velocity_mps < -dv) s->velocity_mps += dv;
        else s->velocity_mps = 0.0f;
        return s->target_m;
    }
    float sign = distance > 0.0f ? 1.0f : -1.0f;
    float stopping_speed = sqrtf(fmaxf(0.0f, 2.0f * s->accel_mps2 * fabsf(distance)));
    float desired_speed = sign * fminf(s->speed_mps, stopping_speed);
    float dv = s->accel_mps2 * dt;
    if (s->velocity_mps < desired_speed) s->velocity_mps = fminf(desired_speed, s->velocity_mps + dv);
    else s->velocity_mps = fmaxf(desired_speed, s->velocity_mps - dv);
    float next = s->target_m + s->velocity_mps * dt;
    if ((sign > 0.0f && next >= s->goal_m) || (sign < 0.0f && next <= s->goal_m)) {
        s->target_m = s->goal_m;
    } else {
        s->target_m = next;
    }
    return s->target_m;
}

/* Depth is positive downward. The generated reference is acceleration-limited. */
static inline pool_trial_state_t pool_trial_update(pool_trial_sequence_t *s,
                                                   uint64_t now_us, bool depth_valid,
                                                   float depth_m, float *target_out)
{
    if (!s || !target_out) return POOL_TRIAL_FAILED;
    *target_out = s->target_m;
    if (s->state != POOL_TRIAL_WAIT_PLACEMENT && s->state != POOL_TRIAL_RUNNING) return s->state;
    if (now_us < s->last_update_us) {
        pool_trial_fail(s, "board_clock_reversed");
        return s->state;
    }
    if (s->state == POOL_TRIAL_WAIT_PLACEMENT) {
        uint64_t wait_us=(uint64_t)s->placement_ms*1000;
        if (now_us - s->armed_us < wait_us) {
            *target_out=0.0f;
            return s->state;
        }
        if (now_us - s->armed_us > POOL_TRIAL_ARM_TIMEOUT_US) {
            pool_trial_fail(s, "placement_timeout");
            return s->state;
        }
        if (!depth_valid || !isfinite(depth_m)) {
            pool_trial_fail(s, "depth_invalid_after_placement");
            return s->state;
        }
        s->reference_m = depth_m;
        s->state = POOL_TRIAL_RUNNING;
        s->reason = "running";
        pool_trial_set_stage(s, (s->trial_id == 1 || pool_trial_probe(s->trial_id)) ? POOL_TRIAL_STAGE_HOLD_HIGH :
                                 (s->trial_id == 2 || s->trial_id == 4) ? POOL_TRIAL_STAGE_HOLD_INITIAL :
                                 POOL_TRIAL_STAGE_FORWARD, now_us,
                             s->surface_target_m>0 ? s->surface_target_m : s->reference_m);
        *target_out = s->target_m;
        return s->state;
    }
    if (!depth_valid || !isfinite(depth_m)) {
        pool_trial_fail(s, "depth_invalid");
        return s->state;
    }

    float dt = (float)(now_us - s->last_update_us) * 1.0e-6f;
    s->last_update_us = now_us;
    if (!(dt >= 0.0f && dt <= 0.25f)) {
        pool_trial_fail(s, "control_deadline_missed");
        return s->state;
    }
    switch (s->stage) {
    case POOL_TRIAL_STAGE_HOLD_HIGH:
        if(pool_trial_probe(s->trial_id) && now_us-s->stage_start_us>=(uint64_t)(
           (s->trial_id==POOL_TRIAL_YAW_PROBE?POOL_TRIAL_YAW_TIMEOUT_S:POOL_TRIAL_WINDOW_TIMEOUT_S)*1000000))
            pool_trial_fail(s,"yaw_probe_timeout");
        if (s->trial_id == 1 && s->manual_stop_only) {
            if (pool_trial_hold_done(s, now_us)) s->reason = "duration_reached_manual_stop";
        } else if ((s->trial_id == 1 || s->trial_id == 2 || s->trial_id == 4) && pool_trial_hold_done(s, now_us)) {
            s->state = POOL_TRIAL_COMPLETE;
            s->stage = POOL_TRIAL_STAGE_FINISHED;
            s->reason = "complete";
        }
        break;
    case POOL_TRIAL_STAGE_HOLD_INITIAL:
        if (pool_trial_hold_done(s, now_us)) {
            s->stage = POOL_TRIAL_STAGE_DESCEND;
            s->stage_start_us = s->last_update_us = now_us;
            s->goal_m = s->reference_m + pool_trial_travel_m(s);
            s->velocity_mps = 0.0f;
        }
        break;
    case POOL_TRIAL_STAGE_DESCEND:
        s->target_m = pool_trial_ramp(s, dt);
        if (fabsf(s->target_m - s->goal_m) <= 1.0e-5f && fabsf(s->velocity_mps) <= 1.0e-6f) {
            pool_trial_set_stage(s, POOL_TRIAL_STAGE_HOLD_LOW, now_us,
                                 s->reference_m + pool_trial_travel_m(s));
        }
        break;
    case POOL_TRIAL_STAGE_HOLD_LOW:
        if (pool_trial_hold_done(s, now_us)) {
            s->stage = POOL_TRIAL_STAGE_ASCEND;
            s->stage_start_us = s->last_update_us = now_us;
            s->goal_m = s->reference_m;
            s->velocity_mps = 0.0f;
        }
        break;
    case POOL_TRIAL_STAGE_ASCEND:
        s->target_m = pool_trial_ramp(s, dt);
        if (fabsf(s->target_m - s->goal_m) <= 1.0e-5f && fabsf(s->velocity_mps) <= 1.0e-6f) {
            pool_trial_set_stage(s, POOL_TRIAL_STAGE_HOLD_HIGH, now_us, s->reference_m);
        }
        break;
    case POOL_TRIAL_STAGE_FORWARD:
        if (pool_trial_hold_done(s, now_us)) {
            s->state = POOL_TRIAL_COMPLETE;
            s->stage = POOL_TRIAL_STAGE_FINISHED;
            s->reason = "complete";
        }
        break;
    default:
        pool_trial_fail(s, "invalid_stage");
        break;
    }
    *target_out = s->target_m;
    return s->state;
}
