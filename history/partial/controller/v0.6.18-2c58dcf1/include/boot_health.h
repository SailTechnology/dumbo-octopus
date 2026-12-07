#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct { uint64_t healthy_since_ms; bool tracking; } boot_health_t;
static inline bool boot_health_ready(boot_health_t *state, uint64_t now, bool healthy)
{
    if (!healthy) { state->tracking = false; return false; }
    if (!state->tracking) { state->tracking = true; state->healthy_since_ms = now; }
    return now >= state->healthy_since_ms && now - state->healthy_since_ms >= 5000;
}
