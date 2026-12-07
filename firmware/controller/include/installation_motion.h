#pragma once
#include <string.h>
#include "parameter_types.h"
/* Trial start cannot replace hardware calibration with a stale preset. */
static inline void installation_motion_preserve(motion_config_t *trial, const motion_config_t *installed)
{
    memcpy(trial->channel, installed->channel, sizeof(trial->channel));
    memcpy(trial->direction, installed->direction, sizeof(trial->direction));
    memcpy(trial->center_us, installed->center_us, sizeof(trial->center_us));
    memcpy(trial->trim_us, installed->trim_us, sizeof(trial->trim_us));
    memcpy(trial->min_us, installed->min_us, sizeof(trial->min_us));
    memcpy(trial->max_us, installed->max_us, sizeof(trial->max_us));
    memcpy(trial->pwm_half_span_us, installed->pwm_half_span_us, sizeof(trial->pwm_half_span_us));
    trial->flap_total_deg = installed->flap_total_deg;
}
