#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define SERVO_GUARD_CHANNELS 5
#define SERVO_GUARD_SAMPLE_MAX_MS 350U
#define SERVO_GUARD_IDLE_MAX_MS 800U
#define SERVO_GUARD_START_GRACE_MS 300U
#define BATTERY_CELL_WARNING_V 3.8f
#define BATTERY_CELL_SHUTDOWN_V 3.65f

static inline unsigned servo_battery_level(float first, float second)
{
    if (!isfinite(first) || !isfinite(second) || first < 1 || second < 1 || first > 5 || second > 5) return 0;
    float minimum = fminf(first, second);
    return minimum <= BATTERY_CELL_SHUTDOWN_V ? 2 : minimum <= BATTERY_CELL_WARNING_V ? 1 : 0;
}

/* Unloaded commissioning limits, not measured motor stall-current ratings.
 * This guard stops signals; the PCB has no controlled servo supply disconnect. */
typedef struct {
    bool valid;
    uint64_t updated_ms;
    float current_a, bus_v;
} servo_guard_sample_t;

typedef struct {
    bool enabled, latched;
    unsigned fault_channel, trips, active_mask;
    const char *reason;
    uint32_t hold_ms;
    uint64_t started_ms, over_since_ms[5], last_sample_ms[5];
    float limit_a[5];
} servo_current_guard_t;

static inline void servo_current_guard_init(servo_current_guard_t *guard)
{
    *guard = (servo_current_guard_t){.enabled = true, .fault_channel = 5, .reason = "none", .hold_ms = 200};
    for (unsigned i = 0; i < 5; ++i) guard->limit_a[i] = 5.0f;
}

static inline float servo_current_guard_hard_limit(const servo_current_guard_t *guard, unsigned i)
{
    return guard->limit_a[i];
}

static inline const char *servo_current_guard_sample_fault(const servo_guard_sample_t *sample,
                                                          uint64_t now, unsigned max_age)
{
    if (!sample->valid || !isfinite(sample->current_a) || !isfinite(sample->bus_v)) return "current_sensor_error";
    if (!sample->updated_ms || now < sample->updated_ms || now - sample->updated_ms > max_age) return "current_sensor_stale";
    return NULL;
}

static inline bool servo_current_guard_trip(servo_current_guard_t *guard, unsigned i, const char *reason)
{
    if (!guard->latched) ++guard->trips;
    guard->latched = true;
    guard->fault_channel = i;
    guard->reason = reason;
    return false;
}

static inline bool servo_current_guard_ready(servo_current_guard_t *guard,
    const servo_guard_sample_t samples[5], uint64_t now, unsigned mask)
{
    if (!guard->enabled) return true;
    if (guard->latched) return false;
    for (unsigned i = 0; i < 5; ++i) {
        if (!(mask & (1U << i))) continue;
        const char *reason = servo_current_guard_sample_fault(&samples[i], now, SERVO_GUARD_IDLE_MAX_MS);
        if (reason) continue;
        if (fabsf(samples[i].current_a) >= guard->limit_a[i])
            return servo_current_guard_trip(guard, i, "overcurrent_before_start");
    }
    return true;
}

static inline void servo_current_guard_begin(servo_current_guard_t *guard, uint64_t now, unsigned mask)
{
    guard->started_ms = now;
    guard->active_mask = mask;
    for (unsigned i = 0; i < 5; ++i) guard->over_since_ms[i] = guard->last_sample_ms[i] = 0;
}

static inline bool servo_current_guard_step(servo_current_guard_t *guard,
    const servo_guard_sample_t samples[5], uint64_t now)
{
    if (!guard->enabled) return true;
    if (guard->latched) return false;
    for (unsigned i = 0; i < 5; ++i) {
        if (!(guard->active_mask & (1U << i))) continue;
        const servo_guard_sample_t *sample = &samples[i];
        unsigned max_age = now - guard->started_ms < SERVO_GUARD_START_GRACE_MS
            ? SERVO_GUARD_IDLE_MAX_MS : SERVO_GUARD_SAMPLE_MAX_MS;
        const char *reason = servo_current_guard_sample_fault(sample, now, max_age);
        if (reason) continue;
        float current = fabsf(sample->current_a);
        if (current >= servo_current_guard_hard_limit(guard, i))
            return servo_current_guard_trip(guard, i, "hard_overcurrent");
        /* Require fresh, distinct acquisition timestamps for the hold timer. */
        if (sample->updated_ms == guard->last_sample_ms[i]) continue;
        guard->last_sample_ms[i] = sample->updated_ms;
        if (current < guard->limit_a[i]) guard->over_since_ms[i] = 0;
        else if (!guard->over_since_ms[i]) guard->over_since_ms[i] = sample->updated_ms;
        else if (sample->updated_ms - guard->over_since_ms[i] >= guard->hold_ms)
            return servo_current_guard_trip(guard, i, "sustained_overcurrent");
    }
    return true;
}
