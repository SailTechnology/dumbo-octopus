#pragma once
#include "esp_err.h"
#include "esp_http_server.h"
#include "optical_calibration.h"
#include <stddef.h>

#define OPTICAL_EYE_COUNT 2
#define OPTICAL_FRAME_CAPACITY 2048
#define OPTICAL_FRAME_INTERNAL_CAPACITY 512
#define OPTICAL_FRAME_BATCH 128
#define OPTICAL_FRAME_BINARY_BATCH 512
#define OPTICAL_EYE_I2C_FAST_HZ 400000
#define OPTICAL_EYE_I2C_SAFE_HZ 100000
/* Complete four-channel frames per eye; also the target SPS of each quadrant.
 * This is a scheduling target, not a measured rate or an angle bandwidth. */
#define OPTICAL_EYE_TARGET_FRAME_HZ 250
#define OPTICAL_EYE_CHANNEL_PERIOD_US (1000000 / (4 * OPTICAL_EYE_TARGET_FRAME_HZ))

typedef enum {
    EYE_DARK = 1, EYE_FLAT, EYE_POINT, EYE_FIT, EYE_POINTS_CLEAR,
    EYE_SAVE, EYE_RELOAD, EYE_RESET, EYE_CANCEL, EYE_RESCAN, EYE_SAMPLER
} optical_command_kind_t;
typedef struct {
    optical_command_kind_t kind;
    unsigned eye;
    double x_deg, y_deg;
    uint32_t id;
    bool direct, timer_wait, irq_wait, paced;
    bool pool_setup; /* Internal arm handshake; never accepted from HTTP. */
} optical_command_t;

typedef struct {
    uint32_t seq;
    uint8_t eye;
    uint8_t counter[4];
    int32_t raw[4]; /* ADC CH0..CH3; converted only by optical_measure. */
    int64_t read_us[4]; /* observed I2C completion, NOT simultaneous exposure times */
} optical_frame_t;

typedef struct {
    uint32_t count, max_us;
    uint64_t total_us;
} optical_io_timing_t;

typedef struct {
    uint8_t address, registers[4];
    bool online, saved, dirty;
    esp_err_t last_error, nvs_error;
    uint32_t frames, io_errors, crc_errors, sequence_errors, timeouts, reconnects;
    uint32_t i2c_timeouts, conversion_timeouts;
    uint32_t bus_wait_timeouts, dropped_sweeps;
    uint32_t not_ready_reads, missed_channel_slots, frame_overruns;
    uint32_t interval_gt_4500_us[4], interval_gt_8000_us[4];
    uint32_t register_audits, audit_deferrals;
    int64_t max_start_late_us;
    uint32_t i2c_hz, i2c_target_hz, i2c_fallbacks;
    uint32_t io_calls, io_success_over_10ms;
    int64_t io_success_max_us, last_io_duration_us;
    optical_io_timing_t read_timing, mux_start_timing;
    const char *io_slowest_stage;
    int io_slowest_channel;
    int64_t last_fault_us;
    esp_err_t last_fault_error;
    const char *last_fault_stage;
    int last_fault_channel, last_fault_register;
    int64_t updated_us;
    double frame_hz, channel_skew_ms;
    optical_frame_t frame;
    optical_calibration_t calibration;
    unsigned point_count, capture_count;
    double capture_seconds;
    optical_command_kind_t capture_kind;
    uint32_t command_id;
    const char *message;
} optical_eye_status_t;

typedef struct {
    bool started, paused;
    bool direct_available, direct_enabled, direct_timer_wait, direct_irq_wait, paced;
    uint32_t sampler_command_id, direct_fallbacks;
    const char *sampler_result;
    uint32_t boot_id, frame_capacity;
    uint32_t wake_late_100us, wake_late_1ms;
    int64_t wake_max_late_us;
    optical_eye_status_t eyes[OPTICAL_EYE_COUNT];
} optical_snapshot_t;

esp_err_t optical_eye_start(void);
void optical_eye_get(optical_snapshot_t *out);
uint32_t optical_eye_boot_id(void);
esp_err_t optical_eye_command(optical_command_t *command);
/* Snapshot the oldest available frames after cursor. lost reports overwritten frames. */
size_t optical_eye_frames(uint32_t after, optical_frame_t *out, size_t limit,
                          uint32_t *oldest, uint32_t *latest, uint32_t *lost);
esp_err_t optical_eye_http_register(httpd_handle_t server);
