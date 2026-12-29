#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define BATTERY_CELL_WARNING_V 3.8f
#define BATTERY_CELL_SHUTDOWN_V 3.65f

static inline unsigned servo_battery_level(float first, float second)
{
    if (!isfinite(first) || !isfinite(second) || first < 1 || second < 1 || first > 5 || second > 5) return 0;
    float minimum = fminf(first, second);
    return minimum <= BATTERY_CELL_SHUTDOWN_V ? 2 : minimum <= BATTERY_CELL_WARNING_V ? 1 : 0;
}

/* Keep legacy protocol fields for readback. Only low cell voltage latches
 * a fault. Current is measured independently by the power monitor. */
typedef struct {
    bool enabled, latched;
    unsigned fault_channel, trips;
    const char *reason;
    uint32_t hold_ms;
    float limit_a[5];
} servo_current_guard_t;

static inline void servo_current_guard_init(servo_current_guard_t *guard)
{
    *guard = (servo_current_guard_t){.enabled = true, .fault_channel = 5, .reason = "none", .hold_ms = 200};
    for (unsigned i = 0; i < 5; ++i) guard->limit_a[i] = 5.0f;
}
