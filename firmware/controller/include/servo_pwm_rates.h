#pragma once
#include <stdbool.h>

/* Fixed at 200 Hz by the user's 2026-12-14 hardware configuration. */
#define SERVO_PWM_DEFAULT_HZ 200U
#define SERVO_PWM_MAX_HZ 200U

static const unsigned servo_pwm_rates_hz[] = {SERVO_PWM_DEFAULT_HZ};

static inline bool servo_pwm_rate_supported(unsigned hz)
{
    return hz == SERVO_PWM_DEFAULT_HZ;
}
