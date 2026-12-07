#pragma once
#include <stdbool.h>

#define SERVO_PWM_DEFAULT_HZ 50U
#define SERVO_PWM_MAX_HZ 200U

static const unsigned servo_pwm_rates_hz[] = {SERVO_PWM_DEFAULT_HZ, 100U, SERVO_PWM_MAX_HZ};

static inline bool servo_pwm_rate_supported(unsigned hz)
{
    for (unsigned i = 0; i < sizeof(servo_pwm_rates_hz) / sizeof(servo_pwm_rates_hz[0]); ++i)
        if (servo_pwm_rates_hz[i] == hz) return true;
    return false;
}
