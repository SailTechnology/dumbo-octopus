#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "servo_current_guard.h"
#include "motion_control.h"
#include "yaw_probe.h"
#include "r66_water.h"
#include "servo_program.h"
#include "pool_trial_sequence.h"

/* S4 remains the default for legacy clients and idle current sampling. */
#define SERVO_TEST_INDEX 4
#define SERVO_TEST_MIN_US 0
#define SERVO_TEST_MAX_US 4096
#define SERVO_TEST_CENTER_US 1500
#define SERVO_TEST_MAX_LEASE_MS 1500
/* Legacy S4 targets retain their original range. Five-servo commissioning is bounded separately. */
#define SERVO_GROUP_MIN_US 0
#define SERVO_GROUP_MAX_US 4096
#define SERVO_SUPPLY_SHUTDOWN_V 7.2f

typedef struct {
    bool ready, enabled, locked_out, policy_selftest_passed;
    uint8_t servo;
    uint16_t pwm_frequency_hz;
    uint16_t pulse_us, target_us;
    uint32_t accepted_commands, stops;
    uint64_t updated_ms, deadline_ms, session_deadline_ms;
    float bus_v, current_a;
    const char *reason;
    esp_err_t last_error;
} servo_test_snapshot_t;

typedef struct {
    bool captured, output_active, adc_valid;
    uint8_t servo;
    uint32_t adc_raw, adc_pin_mv;
    uint64_t at_ms, sample_ms;
    float pack_v, current_a, bus_v;
} servo_supply_fault_t;

typedef struct {
    bool ready, enabled, group_active, test_active;
    uint32_t test_elapsed_ms;
    bool low_battery, shutdown_requested, battery_valid, external_supply_mode, supply_valid;
    float pack_v, cell_v[2];
    uint16_t pulse_us[5];
    uint64_t updated_ms, deadline_ms;
    uint32_t accepted_commands;
    servo_current_guard_t protection;
    servo_supply_fault_t supply_fault;
} servo_group_snapshot_t;

typedef struct {
    uint64_t ms, sample_ms;
    uint32_t session, samples;
    int raw[2];
    bool valid[2], input, midpoint, external, guard, warning_only;
    float cell_v[2];
} servo_water_power_fault_t;

typedef struct {
    pool_trial_sequence_t sequence;
    float forward_force_n[POOL_TRIAL_FORWARD_LEVELS];
    bool depth_control_enabled;
    yaw_probe_result_t yaw_probe;
    water_result_t water;
    water_plan_t pending;
    unsigned water_pressure_hz;
    uint64_t rest_until_ms;
    servo_water_power_fault_t power_fault;
} servo_pool_trial_snapshot_t;

esp_err_t servo_test_start(void);
/* Recursive core transaction boundary: typed dispatcher and driver APIs share
 * one owner lock, so revision validation cannot race a protection/OTA stop. */
bool servo_control_enter(void);
void servo_control_leave(void);
/* Call while holding servo_control_enter() to keep this gate stable. */
bool servo_installation_idle(void);
esp_err_t servo_test_command(bool enable, unsigned int pulse_us, unsigned int lease_ms);
esp_err_t servo_test_command_channel(unsigned int index, bool enable, unsigned int pulse_us, unsigned int lease_ms);
esp_err_t servo_test_set_channel(unsigned int index, unsigned int pulse_us);
esp_err_t servo_parameters_apply_save(const motion_config_t *config, uint32_t revision);
esp_err_t servo_test_stop(const char *reason);
void servo_test_lock_out(bool locked);
void servo_test_get(servo_test_snapshot_t *snapshot);
void servo_group_get(servo_group_snapshot_t *snapshot);
esp_err_t servo_group_command(bool enable, const uint16_t pulse_us[5], unsigned int lease_ms);
esp_err_t servo_group_test_start(void);
esp_err_t servo_group_configure(const float limits[5], unsigned int hold_ms);
esp_err_t servo_group_reset_fault(void);
esp_err_t servo_group_set_current_protection(bool enabled);
esp_err_t servo_group_set_external_supply(bool enabled);
esp_err_t servo_group_set_pwm_frequency(unsigned int hz);

void servo_motion_get(motion_snapshot_t *snapshot);
esp_err_t servo_motion_start(const motion_config_t *config);
esp_err_t servo_pool_trial_start(uint8_t trial_id, const motion_config_t *config,
                                 const float forward_force_n[POOL_TRIAL_FORWARD_LEVELS]);
void servo_pool_trial_get(servo_pool_trial_snapshot_t *snapshot);
esp_err_t servo_water_upload(const water_plan_t *plan);
esp_err_t servo_water_launch(uint32_t plan_id,uint32_t revision,uint32_t session);
esp_err_t servo_water_task_start(unsigned id,unsigned wrist,unsigned weight_mn,unsigned w4_extra_um,
                                 uint32_t revision,uint32_t session,const water_task_t *task);
esp_err_t servo_water_start(unsigned id,unsigned wrist,unsigned weight_mn,unsigned w4_extra_um,
                            uint32_t revision,uint32_t session);
esp_err_t servo_motion_refresh(uint32_t session_id);
esp_err_t servo_motion_set_frequency(uint32_t session_id, float target_hz);
esp_err_t servo_pool_frequency(uint32_t session_id, uint32_t revision, uint64_t sample_ms, float target_hz);

void servo_program_get(servo_program_snapshot_t *snapshot);
esp_err_t servo_air_direction(unsigned int servo, uint32_t revision, uint32_t parameter_revision);
esp_err_t servo_program_start(unsigned int servo, const servo_program_config_t *config,
                              double half_period_up_s, double half_period_down_s,
                              double hold_a_s, double hold_b_s, uint32_t expected_revision);
esp_err_t servo_program_set_speed(uint32_t session_id, uint32_t expected_revision,
                                  double half_period_up_s, double half_period_down_s,
                                  double hold_a_s, double hold_b_s);

/* Exclusive, bounded ownership for the S4 UART bench transaction. */
esp_err_t servo_test_claim_gpio8(void);
esp_err_t servo_test_release_gpio8(void);
esp_err_t servo_test_claim_channel(unsigned int index);
esp_err_t servo_test_release_channel(unsigned int index);

esp_err_t servo_imu_mount_save(const float angles[3]);

/* Endstop calibration alone uses a short lease and additional current stop. */
esp_err_t servo_probe_command(unsigned int index, bool enable, unsigned int pulse_us, unsigned int lease_ms, float contact_a);

esp_err_t servo_parameters_apply(const motion_config_t *config,uint32_t revision);
esp_err_t servo_parameters_save(uint32_t revision);
