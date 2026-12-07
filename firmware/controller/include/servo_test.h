#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Bench bring-up: only the fifth physical connector, S4 / GPIO8. */
#define SERVO_TEST_INDEX 4
#define SERVO_TEST_MIN_US 1400
#define SERVO_TEST_MAX_US 1600
#define SERVO_TEST_CENTER_US 1500
#define SERVO_TEST_MAX_LEASE_MS 1500
#define SERVO_TEST_CURRENT_LIMIT_A 0.60f

typedef struct {
    bool ready, enabled, locked_out, policy_selftest_passed;
    uint16_t pulse_us, target_us;
    uint32_t accepted_commands, stops;
    uint64_t updated_ms, deadline_ms, session_deadline_ms;
    float bus_v, current_a;
    const char *reason;
    esp_err_t last_error;
} servo_test_snapshot_t;

esp_err_t servo_test_start(void);
esp_err_t servo_test_command(bool enable, unsigned int pulse_us, unsigned int lease_ms);
void servo_test_stop(const char *reason);
void servo_test_lock_out(bool locked);
void servo_test_get(servo_test_snapshot_t *snapshot);
