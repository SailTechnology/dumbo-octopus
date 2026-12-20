#pragma once
/* Transport-independent actuator command contract. No JSON, sockets or timers. */
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "motion_control.h"
#include "pool_trial_sequence.h"
#include "water_task.h"
#include "servo_program.h"

#define CONTROL_RECEIPTS 16
#define CONTROL_ID_BYTES 33
typedef enum {
#define CONTROL_COMMAND(symbol,name,route,action) CONTROL_##symbol,
#include "control_catalog.inc"
#undef CONTROL_COMMAND
    CONTROL_OP_COUNT
} control_op_t;

typedef struct {
    control_op_t op;
    char id[CONTROL_ID_BYTES];
    uint8_t digest[32];
    uint32_t expected_revision;
    union {
        struct { uint32_t servo,pulse_us,lease_ms; bool probe; float contact_a; } servo;
        struct {uint32_t servo,revision,parameter_revision;} air;
        uint16_t pulses[5];
        struct {uint32_t servo,revision; double seconds,seconds_down,hold_a,hold_b; servo_program_config_t config;} sweep;
        struct {uint32_t session,revision; double value,value_down,hold_a,hold_b;} update;
        struct {uint32_t session,revision; uint64_t sample_ms; double hz;} pool;
        struct {uint8_t trial_id; motion_config_t config; float forward_force_n[POOL_TRIAL_FORWARD_LEVELS];
                uint32_t wrist, weight_mn, w4_extra_um, revision, session, plan_id;
                water_task_t task;} pool_trial;
        struct {motion_config_t config; uint32_t revision; bool save_nvs;} parameters;
        struct {float limits[5]; uint32_t hold_ms;} guard;
        float mount[3];
        bool enabled;
        uint32_t number;
    } args;
} control_command_t;

typedef struct {
    char id[CONTROL_ID_BYTES];
    control_op_t op;
    esp_err_t error;
    const char *result;
    const char *phase;
    uint32_t revision;
    bool duplicate;
} control_receipt_t;

typedef struct {
    uint32_t revision,accepted,rejected,duplicates;
    const char *mode;
    bool ready,pwm_enabled,locked_out;
    control_receipt_t last;
} control_snapshot_t;

/* Caller-owned copies; the core serializes validation, effect and receipt. */
esp_err_t control_execute(const control_command_t *command,control_receipt_t *receipt);
void control_get(control_snapshot_t *snapshot);
const char *control_op_name(control_op_t op);
/* Internal protection/UART/OTA transitions call this while owning servo lock. */
void control_invalidate_locked(void);
