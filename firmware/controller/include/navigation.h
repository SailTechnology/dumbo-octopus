#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t version;
    double accel_matrix[9], gyro_matrix[9], accel_bias_mps2[3];
    double timebase_scale_at_calibration, calibration_temperature_c;
    char source_device_id[13];
} navigation_intrinsics_t;

typedef struct {
    const char *state;
    bool sensor_ready;
    bool calibrated;
    bool calibrating;
    bool recording;
    bool numerical_selftest_passed;
    bool gyro_aaf_enabled;
    bool accel_aaf_enabled;
    bool hardware_lpf_enabled;
    bool imu_quiet;
    bool accel_calibrating;
    bool accel_calibrated_saved;
    uint8_t accel_face_mask;
    int8_t accel_face_current;
    float accel_face_seconds;
    int accel_calibration_error;
    bool temperature_high_resolution;
    bool startup_window_tracking;
    bool timebase_ready;
    bool timebase_applied;
    bool timebase_selftest_passed;
    double timebase_estimated_scale;
    double timebase_applied_scale;
    double record_timebase_scale;
    double timebase_observed_hz;
    double timebase_residual_rms_us;
    double timebase_residual_max_us;
    double timebase_window_s;
    bool intrinsics_active, intrinsics_saved, intrinsics_selftest_passed;
    int intrinsics_last_error;
    uint32_t intrinsics_update_seq;
    double intrinsics_pair_benchmark_us, diagonal_benchmark_us;
    navigation_intrinsics_t intrinsics;
    double record_gyro_matrix[9];
    uint32_t temperature_read_errors;
    uint64_t updated_ms;
    uint64_t sensor_time_us;
    uint64_t calibration_reference_time_us;
    uint32_t samples;
    uint32_t invalid_frames;
    uint32_t spi_errors;
    uint32_t timing_errors;
    uint32_t saturation_events;
    uint32_t record_count;
    uint32_t max_processing_us;
    uint64_t total_processing_us;
    uint32_t processing_count;
    uint64_t record_processing_us;
    uint32_t record_processing_count;
    uint32_t record_max_processing_us;
    uint32_t stack_min_free_bytes;
    uint32_t irq_count;
    uint32_t spi_transactions;
    uint16_t fifo_high_water_frames;
    uint8_t filter_registers[4];
    uint8_t config_registers[3];
    int driver_error;
    float calibration_seconds;
    float elapsed_seconds;
    float dt_us;
    float temperature_c;
    float calibration_temperature_c;
    float calibration_window_seconds;
    double accel_mps2[3];
    double raw_accel_mps2[3];
    double accel_bias_mps2[3];
    double accel_scale[3];
    double accel_calibration_poses[6][3];
    double accel_calibration_temperature_c;
    double gyro_rps[3];
    double raw_gyro_rps[3];
    double attitude_quaternion[4];
    double ins_quaternion[4];
    double euler_deg[3];
    double gyro_bias_rps[3];
    double applied_gyro_bias_rps[3];
    double calibration_accel_mean_mps2[3];
    double initial_alignment_quaternion[4];
    double record_start_accel_mps2[3];
    double record_start_gyro_rps[3];
    double gyro_std_rps[3];
    double accel_std_mps2[3];
    double velocity_mps[3];
    double position_m[3];
    double unaided_position_m[3];
    double unaided_velocity_mps[3];
    double tilt_aided_position_m[3];
    double tilt_aided_velocity_mps[3];
    double linear_accel_mps2[3];
    double gravity_mps2;
    uint32_t motion_epoch;
    bool motion_ins_valid, motion_window_ready;
    double motion_mean_az, motion_vz, motion_z, motion_elapsed_s;
} navigation_snapshot_t;

typedef struct {
    uint64_t time_us;
    float accel[3], raw_gyro[3], quaternion[4], navigation_quaternion[4], velocity[3], position[3], unaided_position[3], tilt_aided_position[3], raw_accel[3], temperature, applied_gyro_bias[3];
    uint32_t dt_us;
} navigation_record_t;

typedef enum {NAV_CALIBRATE = 1, NAV_RECORD = 2, NAV_STOP = 3, NAV_ACCEL_CALIBRATE = 4} navigation_command_t;

// Independent, continuously populated, read-only stream. Reading never starts,
// stops or overwrites the explicit 60 s navigation recording.
#define NAVIGATION_STREAM_CAPACITY 4096
#define NAVIGATION_STREAM_BATCH 512
#define NAV_FRAME_TIMEBASE_READY 1u
#define NAV_FRAME_SATURATED 2u
#define NAV_FRAME_ACCEL_CALIBRATED 4u
#define NAV_FRAME_INTRINSICS_ACTIVE 8u
#define NAV_FRAME_IMU_QUIET 16u
typedef struct {
    uint64_t seq, sensor_time_us, board_time_us, fifo_read_us;
    uint32_t clock_epoch, calibration_revision, dt_us, flags;
    double timebase_scale;
    float timebase_rms_us;
    float accel_mps2[3], gyro_rps[3], raw_accel_mps2[3], raw_gyro_rps[3];
    float attitude_quaternion[4];
} navigation_frame_t;
typedef struct {
    uint64_t oldest_seq, latest_seq, lost, board_now_us;
    uint32_t board_boot_id, clock_epoch;
    bool available, sensor_ready;
} navigation_stream_info_t;

uint32_t navigation_board_boot_id(void);
size_t navigation_frames(uint64_t after, bool tail, navigation_frame_t *out, size_t limit,
                         navigation_stream_info_t *info);
esp_err_t navigation_http_register(httpd_handle_t server);

#define NAVIGATION_TIMEBASE_TRACE_CAPACITY 121
typedef struct {
    uint32_t generation, count, sample_count, copy_cost_us;
    uint64_t published_host_us;
    bool ready;
    double estimated_scale, residual_rms_us, residual_max_us, window_s;
    float temperature_c;
    uint64_t sensor_us[NAVIGATION_TIMEBASE_TRACE_CAPACITY];
    uint64_t host_us[NAVIGATION_TIMEBASE_TRACE_CAPACITY];
    uint64_t processed_host_us[NAVIGATION_TIMEBASE_TRACE_CAPACITY];
} navigation_timebase_trace_t;

esp_err_t navigation_start(void);
void navigation_get(navigation_snapshot_t *snapshot);
uint32_t navigation_motion_reset(void);
void navigation_motion_stop(void);
void navigation_get_timebase_trace(navigation_timebase_trace_t *trace);
esp_err_t navigation_command(navigation_command_t command);
esp_err_t navigation_export_begin(const navigation_record_t **records, size_t *count);
void navigation_export_end(void);
/* Exclusive loan of the idle legacy recorder arena; never destroys an existing recording. */
bool navigation_pool_borrow(void **arena,size_t *bytes);
size_t navigation_pool_bytes(void);
void navigation_pool_release(void);
void navigation_device_id(char result[13]);
esp_err_t navigation_intrinsics_validate(const navigation_intrinsics_t *model);
// NULL clears only the optional full model; legacy six-face NVS is retained.
esp_err_t navigation_intrinsics_update(const navigation_intrinsics_t *model);

#ifdef __cplusplus
}
#endif
