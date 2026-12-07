#include "movement_log.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "board_config.h"
#include "debug_console.h"
#include "peripheral_probe.h"
#include "status_led.h"
#include "status_led_policy.h"
#include "status_led_test_http.h"
#include "power_monitor.h"
#include "navigation.h"
#include "servo_test.h"
#include "servo_program_http.h"
#include "servo_profile.h"
#include "motion_http.h"
#include "ptk_readonly.h"
#include "ota_update.h"
#include "optical_eye.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"

#if __has_include("wifi_credentials.local.h")
#include "wifi_credentials.local.h"
#else
#define DUMBO_WIFI_SSID ""
#define DUMBO_WIFI_PASSWORD ""
#endif

_Static_assert(sizeof(DUMBO_WIFI_SSID) <= 33, "Wi-Fi SSID is too long");
_Static_assert(sizeof(DUMBO_WIFI_PASSWORD) <= 65, "Wi-Fi password is too long");

#define LOG_CAPACITY 8192
static const char *TAG = "wireless";
static char s_logs[LOG_CAPACITY];
static size_t s_log_next;
static size_t s_log_length;
static portMUX_TYPE s_log_lock = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_previous_vprintf;
static bool s_capturing;
static esp_netif_t *s_station;
static esp_timer_handle_t s_reconnect_timer;
static httpd_handle_t s_server;
static portMUX_TYPE s_network_stats_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_wifi_disconnects;
static unsigned s_last_wifi_reason;

static int capture_vprintf(const char *format, va_list args)
{
    char line[256];
    va_list copy;
    va_copy(copy, args);
    int length = vsnprintf(line, sizeof(line), format, copy);
    va_end(copy);
    if (length > 0) {
        size_t count = (size_t)length < sizeof(line) ? (size_t)length : sizeof(line) - 1;
        portENTER_CRITICAL(&s_log_lock);
        for (size_t i = 0; i < count; ++i) {
            s_logs[s_log_next] = line[i];
            s_log_next = (s_log_next + 1) % LOG_CAPACITY;
        }
        s_log_length = s_log_length + count < LOG_CAPACITY ? s_log_length + count : LOG_CAPACITY;
        portEXIT_CRITICAL(&s_log_lock);
    }
    return s_previous_vprintf ? s_previous_vprintf(format, args) : vprintf(format, args);
}

void debug_console_capture_logs(void)
{
    if (!s_capturing) {
        s_capturing = true;
        s_previous_vprintf = esp_log_set_vprintf(capture_vprintf);
    }
}

static esp_err_t index_get(httpd_req_t *req)
{
    extern const unsigned char start[] asm("_binary_index_html_start");
    extern const unsigned char end[] asm("_binary_index_html_end");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)start, end - start - 1);
}

static void add_vector(cJSON *parent, const char *key, const double *values, unsigned int count)
{
    cJSON *array = cJSON_AddArrayToObject(parent, key);
    for (unsigned int i = 0; array && i < count; ++i) cJSON_AddItemToArray(array, cJSON_CreateNumber(values[i]));
}

static void add_matrix(cJSON *parent, const char *key, const double values[9])
{
    cJSON *rows = cJSON_AddArrayToObject(parent, key);
    for (unsigned int i = 0; rows && i < 3; ++i) {
        cJSON *row = cJSON_CreateDoubleArray(values+3*i, 3);
        if (row) cJSON_AddItemToArray(rows, row);
    }
}

static void add_measurements(cJSON *status)
{
    power_snapshot_t power;
    power_monitor_get(&power);
    const uint64_t now = esp_timer_get_time() / 1000;
    cJSON *p = cJSON_AddObjectToObject(status, "power");
    if (!p) return;
    cJSON_AddNumberToObject(p, "updated_ms", power.updated_ms);
    cJSON_AddNumberToObject(p, "age_ms", now - power.updated_ms);
    cJSON_AddNumberToObject(p, "samples", power.samples);
    cJSON_AddNumberToObject(p, "ina_updated_ms", power.ina_updated_ms);
    cJSON_AddNumberToObject(p, "ina_samples", power.ina_samples);
    cJSON_AddNumberToObject(p, "ina_poll_ms", power.ina_poll_ms);
    cJSON_AddNumberToObject(p, "servo_guard_poll_ms", 100);
    cJSON_AddNumberToObject(p, "errors", power.errors);

    cJSON_AddNumberToObject(p, "i2c_read_retries", power.i2c_read_retries);
    cJSON_AddBoolToObject(p, "fresh", power.samples && now - power.updated_ms < 500);
    cJSON_AddBoolToObject(p, "adc_efuse_calibrated", power.adc_efuse_calibrated);
    cJSON_AddFalseToObject(p, "end_to_end_calibration_verified");
    cJSON_AddStringToObject(p, "pack_calibration", "single_point_ac276ed30abc_7.912V");
    cJSON_AddNumberToObject(p, "pack_calibration_factor", BOARD_BATTERY_PACK_CALIBRATION);
    cJSON_AddBoolToObject(p, "voltage_input_detected", power.battery_input_present);
    cJSON_AddBoolToObject(p, "midpoint_connected", power.midpoint_connected);
    if (power.adc_valid[0]) cJSON_AddNumberToObject(p, "pack_v", power.pack_v);
    else cJSON_AddNullToObject(p, "pack_v");
    if (power.adc_valid[1]) cJSON_AddNumberToObject(p, "midpoint_v", power.midpoint_v);
    else cJSON_AddNullToObject(p, "midpoint_v");
    if (power.midpoint_connected && power.battery_input_present) cJSON_AddNumberToObject(p, "upper_cell_v", power.upper_cell_v);
    else cJSON_AddNullToObject(p, "upper_cell_v");
    cJSON *raw = cJSON_AddArrayToObject(p, "adc_raw");
    cJSON *mv = cJSON_AddArrayToObject(p, "adc_pin_mv");
    cJSON *configs = cJSON_AddArrayToObject(p, "ina_config");
    for (unsigned int i = 0; i < 2; ++i) {
        if (raw) cJSON_AddItemToArray(raw, cJSON_CreateNumber(power.adc_raw[i]));
        if (mv) cJSON_AddItemToArray(mv, cJSON_CreateNumber(power.adc_pin_mv[i]));
        if (configs) cJSON_AddItemToArray(configs, cJSON_CreateNumber(power.ina_config[i]));
    }
    cJSON *channels = cJSON_AddArrayToObject(p, "channels");
    for (unsigned int i = 0; channels && i < 5; ++i) {
        const power_channel_t *ch = &power.channels[i];
        cJSON *item = cJSON_CreateObject();
        if (!item) break;
        cJSON_AddItemToArray(channels, item);
        cJSON_AddNumberToObject(item, "servo", i);
        cJSON_AddNumberToObject(item, "ina_address", i < 3 ? 0x40 : 0x41);
        cJSON_AddNumberToObject(item, "ina_channel", i < 3 ? i + 1 : i - 2);
        cJSON_AddStringToObject(item, "error", esp_err_to_name(ch->error));
        cJSON_AddNumberToObject(item, "updated_ms", ch->updated_ms);
        cJSON_AddNumberToObject(item, "age_ms", now >= ch->updated_ms ? now - ch->updated_ms : 0);
        cJSON_AddBoolToObject(item, "valid", power.samples && ch->error == ESP_OK &&
                            now >= ch->updated_ms && now - ch->updated_ms < 500);
        cJSON_AddNumberToObject(item, "raw_shunt", ch->raw_shunt);
        cJSON_AddNumberToObject(item, "raw_bus", ch->raw_bus);
        if (power.samples && ch->error == ESP_OK) {
            cJSON_AddNumberToObject(item, "bus_v", ch->bus_v);
            cJSON_AddNumberToObject(item, "shunt_mv", ch->shunt_mv);
            cJSON_AddNumberToObject(item, "current_a", ch->current_a);
        } else {
            cJSON_AddNullToObject(item, "bus_v");
            cJSON_AddNullToObject(item, "shunt_mv");
            cJSON_AddNullToObject(item, "current_a");
        }
    }
    navigation_snapshot_t nav;
    navigation_get(&nav);
    const uint64_t nav_age = esp_timer_get_time() / 1000 - nav.updated_ms;
    const double applied_scale = nav.timebase_applied_scale > 0 ? nav.timebase_applied_scale : 1;
    cJSON *n = cJSON_AddObjectToObject(status, "navigation");
    if (!n) return;
    cJSON_AddStringToObject(n, "state", nav.state);
    cJSON_AddStringToObject(n, "attitude_filter", "VQF (MIT), 6D; no absolute heading");
    cJSON_AddStringToObject(n, "position_method", "Float64 endpoint gyro/coning strapdown with causal VQF-estimated bias and fixed initial alignment; no direct inclination correction; no automatic ZUPT");
    cJSON_AddStringToObject(n, "startup_alignment_method", "Consistent gravity magnitude and tilt from the same 30-31s stationary mean; recent window refreshed until recording starts");
    cJSON_AddStringToObject(n, "comparison_method", "Unaided gyro strapdown with fixed startup bias");
    cJSON_AddStringToObject(n, "secondary_comparison_method", "VQF 6D direct inclination-aided integration; can suppress true sustained acceleration");
    cJSON_AddFalseToObject(n, "automatic_rest_bias_during_recording");
    cJSON_AddFalseToObject(n, "centimeter_accuracy_verified");
    cJSON_AddFalseToObject(n, "automatic_zupt_enabled");
    cJSON_AddBoolToObject(n, "accelerometer_six_face_calibrated", nav.accel_calibrated_saved);
    cJSON_AddBoolToObject(n, "accel_calibrating", nav.accel_calibrating);
    cJSON_AddNumberToObject(n, "accel_face_mask", nav.accel_face_mask);
    cJSON_AddNumberToObject(n, "accel_face_current", nav.accel_face_current);
    cJSON_AddNumberToObject(n, "accel_face_seconds", nav.accel_face_seconds);
    cJSON_AddNumberToObject(n, "accel_calibration_error", nav.accel_calibration_error);
    cJSON_AddNumberToObject(n, "accel_calibration_temperature_c", nav.accel_calibration_temperature_c);
    add_vector(n, "accel_bias_mps2", nav.accel_bias_mps2, 3);
    add_vector(n, "accel_scale", nav.accel_scale, 3);
    cJSON *poses = cJSON_AddArrayToObject(n, "accel_calibration_poses");
    for (unsigned int face = 0; poses && face < 6; ++face) {
        cJSON *pose = cJSON_CreateArray();
        if (!pose) break;
        cJSON_AddItemToArray(poses, pose);
        for (unsigned int axis = 0; axis < 3; ++axis) cJSON_AddItemToArray(pose, cJSON_CreateNumber(nav.accel_calibration_poses[face][axis]));
    }
    cJSON_AddNumberToObject(n, "odr_hz", 800);
    cJSON_AddNumberToObject(n, "inclination_correction_hz", 400 / applied_scale);
    cJSON_AddNumberToObject(n, "euler_update_hz", 50 / applied_scale);
    cJSON_AddStringToObject(n, "integration", "endpoint navigation-frame acceleration; linear acceleration integration; gyro coning correction");
    cJSON_AddNumberToObject(n, "bandwidth_hz", 100);
    cJSON_AddNumberToObject(n, "record_duration_s", 60);
    cJSON_AddNumberToObject(n, "spi_hz", 8000000);
    cJSON_AddBoolToObject(n, "gyro_aaf_enabled", nav.gyro_aaf_enabled);
    cJSON_AddBoolToObject(n, "accel_aaf_enabled", nav.accel_aaf_enabled);
    cJSON_AddBoolToObject(n, "hardware_lpf_enabled", nav.hardware_lpf_enabled);
    cJSON_AddStringToObject(n, "attitude_precision", "float32 VQF estimator with float64 IIR; independent float64 navigation quaternion and INS accumulators");
    cJSON_AddNumberToObject(n, "record_csv_columns", 40);
    cJSON *intr = cJSON_AddObjectToObject(n, "intrinsics");
    if (intr) {
        cJSON_AddBoolToObject(intr, "active", nav.intrinsics_active);
        cJSON_AddBoolToObject(intr, "saved", nav.intrinsics_saved);
        cJSON_AddBoolToObject(intr, "selftest_passed", nav.intrinsics_selftest_passed);
        cJSON_AddNumberToObject(intr, "last_error", nav.intrinsics_last_error);
        cJSON_AddNumberToObject(intr, "update_seq", nav.intrinsics_update_seq);
        cJSON_AddNumberToObject(intr, "pair_benchmark_us", nav.intrinsics_pair_benchmark_us);
        cJSON_AddNumberToObject(intr, "diagonal_benchmark_us", nav.diagonal_benchmark_us);
        cJSON_AddStringToObject(intr, "benchmark_scope", "boot software microbenchmark; not navigation WCET or physical motion validation");
        cJSON_AddStringToObject(intr, "frame", nav.intrinsics_active ? "shared upper-triangular accel canonical frame" : "legacy six-face accelerometer / raw gyro frame");
        if (nav.intrinsics_active) {
            add_matrix(intr, "accel_matrix", nav.intrinsics.accel_matrix);
            add_matrix(intr, "gyro_matrix", nav.intrinsics.gyro_matrix);
            add_vector(intr, "raw_accel_bias_mps2", nav.intrinsics.accel_bias_mps2, 3);
            cJSON_AddNumberToObject(intr, "calibration_temperature_c", nav.intrinsics.calibration_temperature_c);
            cJSON_AddNumberToObject(intr, "timebase_scale_at_calibration", nav.intrinsics.timebase_scale_at_calibration);
            cJSON_AddStringToObject(intr, "source_device_id", nav.intrinsics.source_device_id);
        }
    }
    add_matrix(n, "record_gyro_matrix", nav.record_gyro_matrix);
    cJSON_AddBoolToObject(n, "timebase_ready", nav.timebase_ready);
    cJSON_AddBoolToObject(n, "timebase_applied", nav.timebase_applied);
    cJSON_AddBoolToObject(n, "timebase_selftest_passed", nav.timebase_selftest_passed);
    cJSON_AddNumberToObject(n, "observed_rate_hz", nav.timebase_observed_hz);
    cJSON_AddNumberToObject(n, "timebase_estimated_scale", nav.timebase_estimated_scale);
    cJSON_AddNumberToObject(n, "timebase_applied_scale", nav.timebase_applied_scale);
    cJSON_AddNumberToObject(n, "record_timebase_scale", nav.record_timebase_scale);
    cJSON_AddNumberToObject(n, "timebase_residual_rms_us", nav.timebase_residual_rms_us);
    cJSON_AddNumberToObject(n, "timebase_residual_max_us", nav.timebase_residual_max_us);
    cJSON_AddNumberToObject(n, "timebase_window_s", nav.timebase_window_s);
    cJSON_AddStringToObject(n, "csv_time_basis", "ESP32-relative corrected time_s/dt_us; raw sensor time retained in raw_time_s/raw_dt_us");
#ifdef CONFIG_COMPILER_OPTIMIZATION_PERF
    cJSON_AddStringToObject(n, "compiler_optimization", "O2");
#else
    cJSON_AddStringToObject(n, "compiler_optimization", "other");
#endif
    cJSON *filter_regs = cJSON_AddArrayToObject(n, "filter_registers");
    for (unsigned int i = 0; filter_regs && i < 4; ++i) cJSON_AddItemToArray(filter_regs, cJSON_CreateNumber(nav.filter_registers[i]));
    cJSON *config_regs = cJSON_AddArrayToObject(n, "config_registers");
    for (unsigned int i = 0; config_regs && i < 3; ++i) cJSON_AddItemToArray(config_regs, cJSON_CreateNumber(nav.config_registers[i]));
    cJSON_AddNumberToObject(n, "accel_range_g", 2);
    cJSON_AddNumberToObject(n, "gyro_range_dps", 250);
    cJSON_AddNumberToObject(n, "updated_ms", nav.updated_ms);
    cJSON_AddNumberToObject(n, "age_ms", nav_age);
    cJSON_AddBoolToObject(n, "sensor_ready", nav.sensor_ready);
    cJSON_AddBoolToObject(n, "fresh", nav.sensor_ready && nav_age < 200);
    cJSON_AddBoolToObject(n, "calibrated", nav.calibrated);
    cJSON_AddBoolToObject(n, "calibrating", nav.calibrating);
    cJSON_AddBoolToObject(n, "recording", nav.recording);
    cJSON_AddBoolToObject(n, "imu_quiet", nav.imu_quiet);
    cJSON_AddBoolToObject(n, "numerical_selftest_passed", nav.numerical_selftest_passed);
    cJSON_AddNumberToObject(n, "samples", nav.samples);
    cJSON_AddNumberToObject(n, "spi_errors", nav.spi_errors);
    cJSON_AddNumberToObject(n, "invalid_frames", nav.invalid_frames);
    cJSON_AddNumberToObject(n, "timing_errors", nav.timing_errors);
    cJSON_AddNumberToObject(n, "saturation_events", nav.saturation_events);
    cJSON_AddNumberToObject(n, "driver_error", nav.driver_error);
    cJSON_AddNumberToObject(n, "record_count", nav.record_count);
    cJSON_AddNumberToObject(n, "calibration_seconds", nav.calibration_seconds);
    cJSON_AddBoolToObject(n, "startup_window_tracking", nav.startup_window_tracking);
    cJSON_AddNumberToObject(n, "calibration_window_seconds", nav.calibration_window_seconds);
    cJSON_AddNumberToObject(n, "calibration_reference_age_s", nav.calibration_reference_time_us ? (nav.sensor_time_us - nav.calibration_reference_time_us)*1e-6*nav.timebase_applied_scale : -1);
    cJSON_AddNumberToObject(n, "calibration_temperature_c", nav.calibration_temperature_c);
    cJSON_AddNumberToObject(n, "elapsed_seconds", nav.elapsed_seconds);
    cJSON_AddNumberToObject(n, "last_dt_us", nav.dt_us);
    cJSON_AddNumberToObject(n, "integration_period_us", nav.dt_us*nav.timebase_applied_scale);
    cJSON_AddNumberToObject(n, "max_processing_us", nav.max_processing_us);
    cJSON_AddNumberToObject(n, "mean_processing_us", nav.processing_count ? (double)nav.total_processing_us / nav.processing_count : 0);
    cJSON_AddNumberToObject(n, "record_mean_processing_us", nav.record_processing_count ? (double)nav.record_processing_us / nav.record_processing_count : 0);
    cJSON_AddNumberToObject(n, "record_max_processing_us", nav.record_max_processing_us);
    cJSON_AddNumberToObject(n, "record_processing_count", nav.record_processing_count);
    cJSON_AddNumberToObject(n, "stack_min_free_bytes", nav.stack_min_free_bytes);
    cJSON_AddNumberToObject(n, "irq_count", nav.irq_count);
    cJSON_AddNumberToObject(n, "spi_transactions", nav.spi_transactions);
    cJSON_AddNumberToObject(n, "fifo_high_water_frames", nav.fifo_high_water_frames);
    cJSON_AddNumberToObject(n, "temperature_c", nav.temperature_c);
    cJSON_AddBoolToObject(n, "temperature_high_resolution", nav.temperature_high_resolution);
    cJSON_AddNumberToObject(n, "temperature_read_errors", nav.temperature_read_errors);
    cJSON_AddNumberToObject(n, "gravity_mps2", nav.gravity_mps2);
    add_vector(n, "accel_mps2", nav.accel_mps2, 3);
    add_vector(n, "raw_accel_mps2", nav.raw_accel_mps2, 3);
    add_vector(n, "gyro_rps", nav.gyro_rps, 3);
    add_vector(n, "raw_gyro_rps", nav.raw_gyro_rps, 3);
    add_vector(n, "quaternion_wxyz", nav.attitude_quaternion, 4);
    add_vector(n, "ins_quaternion_wxyz", nav.ins_quaternion, 4);
    add_vector(n, "roll_pitch_yaw_deg", nav.euler_deg, 3);
    add_vector(n, "startup_gyro_bias_rps", nav.gyro_bias_rps, 3);
    add_vector(n, "applied_gyro_bias_rps", nav.applied_gyro_bias_rps, 3);
    add_vector(n, "calibration_accel_mean_mps2", nav.calibration_accel_mean_mps2, 3);
    add_vector(n, "initial_alignment_quaternion_wxyz", nav.initial_alignment_quaternion, 4);
    add_vector(n, "record_start_accel_mps2", nav.record_start_accel_mps2, 3);
    add_vector(n, "record_start_gyro_rps", nav.record_start_gyro_rps, 3);
    add_vector(n, "gyro_std_rps", nav.gyro_std_rps, 3);
    add_vector(n, "accel_std_mps2", nav.accel_std_mps2, 3);
    add_vector(n, "velocity_mps", nav.velocity_mps, 3);
    add_vector(n, "position_m", nav.position_m, 3);
    add_vector(n, "unaided_position_m", nav.unaided_position_m, 3);
    add_vector(n, "unaided_velocity_mps", nav.unaided_velocity_mps, 3);
    add_vector(n, "tilt_aided_position_m", nav.tilt_aided_position_m, 3);
    add_vector(n, "tilt_aided_velocity_mps", nav.tilt_aided_velocity_mps, 3);
    add_vector(n, "linear_accel_mps2", nav.linear_accel_mps2, 3);
}

static void serial_commands(void *argument)
{
    char line[40];
    size_t length = 0;
    while (true) {
        char input;
        if (usb_serial_jtag_read_bytes(&input, 1, pdMS_TO_TICKS(100)) != 1) continue;
        if (input == '\r' || input == '\n') {
            line[length] = 0;
            length = 0;
            if (!strcmp(line, "status")) {
                cJSON *status = cJSON_CreateObject();
                if (status) {
                    cJSON_AddStringToObject(status, "version", esp_app_get_description()->version);
                    add_measurements(status);
                    char *body = cJSON_PrintUnformatted(status);
                    if (body) { printf("\nBOARD_SNAPSHOT %s\n", body); free(body); }
                    cJSON_Delete(status);
                }
            } else if (line[0]) {
                navigation_command_t command = !strcmp(line, "calibrate") ? NAV_CALIBRATE : !strcmp(line, "record") ? NAV_RECORD : !strcmp(line, "stop") ? NAV_STOP : 0;
                esp_err_t err = command ? navigation_command(command) : ESP_ERR_INVALID_ARG;
                ESP_LOGI(TAG, "Measurement command '%s': %s", line, esp_err_to_name(err));
            }
        } else if (length < sizeof(line) - 1) line[length++] = input;
        else length = 0;
    }
}

static esp_err_t low_latency_socket(httpd_handle_t server, int socket)
{
    int enabled = 1;
    return setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)) == 0 ? ESP_OK : ESP_FAIL;
}

static esp_err_t imu_fast_get(httpd_req_t *req)
{
    navigation_snapshot_t n;
    navigation_get(&n);
    char body[1280];
    uint64_t age = esp_timer_get_time() / 1000 - n.updated_ms;
    int length = snprintf(body, sizeof(body),
        "{\"seq\":%lu,\"updated_ms\":%llu,\"age_ms\":%llu,\"fresh\":%s,\"odr_hz\":800,\"rpy\":[%.5f,%.5f,%.5f],\"q\":[%.8f,%.8f,%.8f,%.8f],\"p\":[%.6f,%.6f,%.6f],\"v\":[%.6f,%.6f,%.6f],"
        "\"sensor_time_us\":%llu,\"sensor_timebase_scale\":%.9f,\"sensor_timebase_applied\":%s,"
        "\"gyro_rps\":[%.8f,%.8f,%.8f],\"accel_mps2\":[%.8f,%.8f,%.8f]}",
        (unsigned long)n.samples, (unsigned long long)n.updated_ms, (unsigned long long)age,
        n.sensor_ready && age < 200 ? "true" : "false", n.euler_deg[0], n.euler_deg[1], n.euler_deg[2],
        n.attitude_quaternion[0], n.attitude_quaternion[1], n.attitude_quaternion[2], n.attitude_quaternion[3],
        n.position_m[0], n.position_m[1], n.position_m[2], n.velocity_mps[0], n.velocity_mps[1], n.velocity_mps[2],
        (unsigned long long)n.sensor_time_us, n.timebase_applied_scale, n.timebase_applied ? "true" : "false",
        n.gyro_rps[0], n.gyro_rps[1], n.gyro_rps[2], n.accel_mps2[0], n.accel_mps2[1], n.accel_mps2[2]);
    if (length < 0 || length >= sizeof(body)) return ESP_FAIL;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, length);
}

static esp_err_t timebase_trace_get(httpd_req_t *req)
{
    navigation_timebase_trace_t trace;
    navigation_get_timebase_trace(&trace);
    const size_t capacity = 12288;
    char *body = malloc(capacity);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No trace response buffer");
    char device[13];
    navigation_device_id(device);
    int length = snprintf(body, capacity,
        "{\"device_id\":\"%s\",\"version\":\"%s\",\"generation\":%lu,\"count\":%lu,"
        "\"sample_count\":%lu,\"published_host_us\":%llu,\"copy_cost_us\":%lu,\"http_stack_min_free_bytes\":%u,"
        "\"ready\":%s,\"estimated_scale\":%.17g,\"residual_rms_us\":%.17g,"
        "\"residual_max_us\":%.17g,\"window_s\":%.17g,\"temperature_c\":%.7g,"
        "\"point_spacing_sensor_us\":250000,\"trace_schema\":2,"
        "\"point_columns\":[\"sensor_nominal_us\",\"esp_fifo_read_completion_us\",\"esp_frame_processing_us\"],"
        "\"reference\":\"relative clocks; FIFO transfer completion, not analog aperture or SI calibration\",\"points\":[",
        device, esp_app_get_description()->version, (unsigned long)trace.generation,
        (unsigned long)trace.count, (unsigned long)trace.sample_count,
        (unsigned long long)trace.published_host_us, (unsigned long)trace.copy_cost_us,
        (unsigned int)uxTaskGetStackHighWaterMark(NULL),
        trace.ready ? "true" : "false", trace.estimated_scale, trace.residual_rms_us,
        trace.residual_max_us, trace.window_s, (double)trace.temperature_c);
    if (length < 0 || (size_t)length >= capacity || trace.count > NAVIGATION_TIMEBASE_TRACE_CAPACITY) {
        free(body); return ESP_FAIL;
    }
    size_t used = length;
    for (unsigned int i = 0; i < trace.count; ++i) {
        length = snprintf(body + used, capacity - used, "%s[%llu,%llu,%llu]", i ? "," : "",
            (unsigned long long)trace.sensor_us[i], (unsigned long long)trace.host_us[i],
            (unsigned long long)trace.processed_host_us[i]);
        if (length < 0 || (size_t)length >= capacity - used) { free(body); return ESP_FAIL; }
        used += length;
    }
    length = snprintf(body + used, capacity - used, "]}");
    if (length < 0 || (size_t)length >= capacity - used) { free(body); return ESP_FAIL; }
    used += length;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_send(req, body, used);
    free(body);
    return result;
}

static esp_err_t nav_post(httpd_req_t *req)
{
    servo_test_snapshot_t servo; servo_test_get(&servo);
    if (ota_update_is_busy() || servo.enabled) {
        httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_sendstr(req, "Stop servo test or OTA first");
    }
    char type[48] = {0}, body[128];
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strncmp(type, "application/json", 16) || req->content_len <= 0 || req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use application/json with action=calibrate,record,stop");
    size_t received = 0;
    while (received < req->content_len) {
        int length = httpd_req_recv(req, body + received, req->content_len - received);
        if (length <= 0) return ESP_FAIL;
        received += length;
    }
    body[received] = 0;
    cJSON *json = cJSON_Parse(body);
    const char *action = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, "action"));
    navigation_command_t command = action && !strcmp(action, "calibrate") ? NAV_CALIBRATE : action && !strcmp(action, "record") ? NAV_RECORD : action && !strcmp(action, "stop") ? NAV_STOP : action && !strcmp(action, "accel_calibrate") ? NAV_ACCEL_CALIBRATE : 0;
    esp_err_t err = command ? navigation_command(command) : ESP_ERR_INVALID_ARG;
    cJSON_Delete(json);
    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) { httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_sendstr(req, "{\"accepted\":false,\"reason\":\"Check sensor, calibration, recording or export state\"}"); }
    return httpd_resp_sendstr(req, "{\"accepted\":true}");
}

static bool read_finite_number(cJSON *object, const char *key, double *value)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble)) return false;
    *value = item->valuedouble; return true;
}

static esp_err_t servo_post(httpd_req_t *req)
{
    char type[48] = {0}, body[192];
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strncmp(type, "application/json", 16) || req->content_len <= 0 || req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use bounded JSON");
    size_t received = 0;
    while (received < req->content_len) {
        int n = httpd_req_recv(req, body + received, req->content_len - received);
        if (n <= 0) return ESP_FAIL;
        received += n;
    }
    body[received] = 0;
    cJSON *json = cJSON_ParseWithOpts(body, NULL, true);
    const char *action = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, "action"));
    double index = -1, pulse = 1500, lease = 0, contact = 0;
    bool probe=cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(json,"probe"));
    bool stop = action && !strcmp(action, "stop");
    bool enable = action && !strcmp(action, "enable");
    bool move = action && !strcmp(action, "move");
    bool valid = cJSON_IsObject(json) && (stop || enable || move) &&
        read_finite_number(json, "servo", &index) && index == floor(index) && index >= 0 && index < 5;
    if (!stop) valid = valid && read_finite_number(json, "pulse_us", &pulse) &&
        pulse == floor(pulse) && pulse >= SERVO_TEST_MIN_US && pulse <= SERVO_TEST_MAX_US;
    if(probe)valid=valid && read_finite_number(json,"lease_ms",&lease) && lease==floor(lease) && lease>=200 && lease<=3000 &&
        read_finite_number(json,"contact_current_a",&contact);
    movement_log_audit("servo_request",json,valid?ESP_OK:ESP_ERR_INVALID_ARG);
    cJSON_Delete(json);
    if (!valid) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "S0..S4; pulse 0..4096us; manual stop, no lease");
    esp_err_t err = ESP_OK;
    if (stop) servo_test_stop("manual");
    else if(probe)err=servo_probe_command((unsigned int)index,enable,(unsigned int)pulse,(unsigned int)lease,(float)contact);
    else err = servo_test_command_channel((unsigned int)index, enable, (unsigned int)pulse, (unsigned int)lease);
    char log_detail[96];snprintf(log_detail,sizeof(log_detail),"S%u pwm=%u action=%s",(unsigned)index,(unsigned)pulse,stop?"stop":enable?"enable":"move");
    movement_log_event("servo_result",log_detail,err);
    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        servo_test_snapshot_t failed; servo_test_get(&failed);
        char error_body[192];
        snprintf(error_body, sizeof(error_body), "{\"accepted\":false,\"error\":\"%s\",\"reason\":\"%s\"}",
                 esp_err_to_name(err), failed.reason);
        return httpd_resp_sendstr(req, error_body);
    }
    if (stop) {
        cJSON *reply=cJSON_CreateObject();
        cJSON_AddBoolToObject(reply,"accepted",true);
        cJSON_AddItemToObject(reply,"servo_program",servo_program_json());
        char *text=cJSON_PrintUnformatted(reply);cJSON_Delete(reply);
        if(!text)return ESP_ERR_NO_MEM;
        esp_err_t sent=httpd_resp_sendstr(req,text);cJSON_free(text);return sent;
    }
    return httpd_resp_sendstr(req, "{\"accepted\":true}");
}

static bool read_finite_array(cJSON *array, double *values, unsigned int count)
{
    if (!cJSON_IsArray(array) || cJSON_GetArraySize(array) != count) return false;
    for (unsigned int i = 0; i < count; ++i) {
        cJSON *item = cJSON_GetArrayItem(array, i);
        if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble)) return false;
        values[i] = item->valuedouble;
    }
    return true;
}

static bool read_matrix(cJSON *object, const char *key, double matrix[9])
{
    cJSON *rows = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsArray(rows) || cJSON_GetArraySize(rows) != 3) return false;
    for (unsigned int i = 0; i < 3; ++i)
        if (!read_finite_array(cJSON_GetArrayItem(rows, i), matrix+3*i, 3)) return false;
    return true;
}

static cJSON *servo_group_json(void)
{
    servo_group_snapshot_t group; servo_group_get(&group);
    servo_test_snapshot_t legacy; servo_test_get(&legacy);
    power_snapshot_t power; power_monitor_get(&power);
    uint64_t now = esp_timer_get_time() / 1000;
    char device[13]; navigation_device_id(device);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "device_id", device);
    cJSON_AddBoolToObject(root, "ready", group.ready);
    cJSON_AddBoolToObject(root, "enabled", group.enabled);
    cJSON_AddBoolToObject(root, "group_active", group.group_active);
    cJSON_AddNumberToObject(root, "pwm_frequency_hz", legacy.pwm_frequency_hz);
    cJSON_AddStringToObject(root, "reason", legacy.reason);
    cJSON_AddStringToObject(root, "last_error", esp_err_to_name(legacy.last_error));
    cJSON_AddNumberToObject(root, "accepted_commands", group.accepted_commands);
    cJSON_AddNumberToObject(root, "remaining_ms", group.deadline_ms > now ? group.deadline_ms - now : 0);
    cJSON_AddNumberToObject(root, "min_pulse_us", SERVO_GROUP_MIN_US);
    cJSON_AddNumberToObject(root, "max_pulse_us", SERVO_GROUP_MAX_US);
    cJSON_AddNumberToObject(root, "max_lease_ms", 0);
    cJSON_AddBoolToObject(root, "lease_required", false);
    cJSON_AddBoolToObject(root, "low_battery", group.low_battery);
    cJSON_AddBoolToObject(root, "battery_valid", group.battery_valid);
    cJSON_AddBoolToObject(root, "shutdown_requested", group.shutdown_requested);
    cJSON_AddStringToObject(root, "power_mode", group.external_supply_mode ? "external_supply" : "battery");
    cJSON_AddBoolToObject(root, "supply_valid", group.supply_valid);
    cJSON_AddNullToObject(root, "supply_shutdown_v");
    cJSON_AddFalseToObject(root, "voltage_shutdown_enabled");
    if (group.supply_fault.captured) {
        cJSON *fault=cJSON_AddObjectToObject(root,"supply_fault");
        cJSON_AddNumberToObject(fault,"pack_v",group.supply_fault.pack_v);
        cJSON_AddNumberToObject(fault,"adc_raw",group.supply_fault.adc_raw);
        cJSON_AddNumberToObject(fault,"adc_pin_mv",group.supply_fault.adc_pin_mv);
        cJSON_AddBoolToObject(fault,"adc_valid",group.supply_fault.adc_valid);
        cJSON_AddNumberToObject(fault,"at_ms",group.supply_fault.at_ms);
        cJSON_AddNumberToObject(fault,"sample_ms",group.supply_fault.sample_ms);
        cJSON_AddBoolToObject(fault,"output_active",group.supply_fault.output_active);
        cJSON_AddNumberToObject(fault,"servo",group.supply_fault.servo);
        cJSON_AddNumberToObject(fault,"current_a",group.supply_fault.current_a);
        cJSON_AddNumberToObject(fault,"bus_v",group.supply_fault.bus_v);
    } else cJSON_AddNullToObject(root,"supply_fault");
    cJSON_AddNumberToObject(root, "pack_v", group.pack_v);
    cJSON_AddNumberToObject(root, "cell1_v", group.cell_v[0]);
    cJSON_AddNumberToObject(root, "cell2_v", group.cell_v[1]);
    cJSON_AddNumberToObject(root, "cell_warning_v", BATTERY_CELL_WARNING_V);
    cJSON_AddNumberToObject(root, "cell_shutdown_v", BATTERY_CELL_SHUTDOWN_V);
    cJSON_AddStringToObject(root, "shutdown_mode", "voltage monitoring only; no voltage shutdown");
    cJSON_AddFalseToObject(root, "power_cut_available");
    cJSON *protection = cJSON_AddObjectToObject(root, "protection");
    cJSON_AddBoolToObject(protection, "enabled", group.protection.enabled);
    cJSON_AddFalseToObject(protection, "sensor_fault_stop_enabled");
    cJSON_AddBoolToObject(protection, "latched", group.protection.latched);
    cJSON_AddStringToObject(protection, "reason", group.protection.reason);
    cJSON_AddNumberToObject(protection, "fault_channel", group.protection.fault_channel);
    cJSON_AddNumberToObject(protection, "trips", group.protection.trips);
    cJSON_AddNumberToObject(protection, "hold_ms", group.protection.hold_ms);
    cJSON_AddNumberToObject(protection, "sample_max_age_ms", SERVO_GUARD_SAMPLE_MAX_MS);
    cJSON *limits = cJSON_AddArrayToObject(protection, "current_limit_a");
    cJSON *hard = cJSON_AddArrayToObject(protection, "hard_limit_a");
    cJSON *channels = cJSON_AddArrayToObject(root, "channels");
    for (unsigned i = 0; i < 5; ++i) {
        cJSON_AddItemToArray(limits, cJSON_CreateNumber(group.protection.limit_a[i]));
        cJSON_AddItemToArray(hard, cJSON_CreateNumber(servo_current_guard_hard_limit(&group.protection, i)));
        cJSON *channel = cJSON_CreateObject(); cJSON_AddItemToArray(channels, channel);
        cJSON_AddNumberToObject(channel, "servo", i);
        cJSON_AddNumberToObject(channel, "gpio", i + 4);
        cJSON_AddNumberToObject(channel, "pulse_us", group.pulse_us[i]);
        cJSON_AddNumberToObject(channel, "current_a", power.channels[i].current_a);
        cJSON_AddNumberToObject(channel, "bus_v", power.channels[i].bus_v);
        cJSON_AddNumberToObject(channel, "age_ms", now >= power.channels[i].updated_ms ? now - power.channels[i].updated_ms : 999999);
        cJSON_AddStringToObject(channel, "error", esp_err_to_name(power.channels[i].error));
    }
    return root;
}

static esp_err_t servos_get(httpd_req_t *req)
{
    cJSON *root = servo_group_json();
    char *body = cJSON_PrintUnformatted(root); cJSON_Delete(root);
    if (!body) return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t error = httpd_resp_sendstr(req, body); cJSON_free(body); return error;
}

static esp_err_t servos_post(httpd_req_t *req)
{
    char type[48] = {0}, body[512];
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strncmp(type, "application/json", 16) || req->content_len <= 0 || req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use bounded JSON");
    size_t received = 0;
    while (received < req->content_len) {
        int count = httpd_req_recv(req, body + received, req->content_len - received);
        if (count <= 0) return ESP_FAIL;
        received += count;
    }
    body[received] = 0;
    cJSON *json = cJSON_ParseWithOpts(body, NULL, true);
    const char *action = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, "action"));
    esp_err_t error = ESP_ERR_INVALID_ARG;
    if (cJSON_IsObject(json) && action) {
        if (!strcmp(action, "stop")) { servo_test_stop("manual_group_stop"); error = ESP_OK; }
        else if (!strcmp(action, "reset_fault")) error = servo_group_reset_fault();
        else if (!strcmp(action, "current_protection")) {
            cJSON *enabled=cJSON_GetObjectItemCaseSensitive(json,"enabled");
            if(cJSON_IsBool(enabled))error=servo_group_set_current_protection(cJSON_IsTrue(enabled));
        }
        else if (!strcmp(action, "pwm_frequency")) {
            double hz=0;
            if(read_finite_number(json,"frequency_hz",&hz) && (hz==50 || hz==200))
                error=servo_group_set_pwm_frequency((unsigned)hz);
        }
        else if (!strcmp(action, "power_mode")) {
            const char *mode=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json,"mode"));
            if(mode && (!strcmp(mode,"battery") || !strcmp(mode,"external_supply")))
                error=servo_group_set_external_supply(!strcmp(mode,"external_supply"));
        }
        else if (!strcmp(action, "configure")) {
            double values[5], hold = 0; float limits[5];
            if (read_finite_array(cJSON_GetObjectItemCaseSensitive(json, "current_limit_a"), values, 5) &&
                read_finite_number(json, "hold_ms", &hold) && hold == floor(hold) && hold >= 50 && hold <= 500) {
                for (unsigned i = 0; i < 5; ++i) limits[i] = values[i];
                error = servo_group_configure(limits, (unsigned)hold);
            }
        } else if (!strcmp(action, "enable") || !strcmp(action, "move")) {
            double values[5], lease = 0; uint16_t pulses[5]; bool valid = true;
            if (read_finite_array(cJSON_GetObjectItemCaseSensitive(json, "pulse_us"), values, 5)) {
                for (unsigned i = 0; i < 5; ++i) {
                    if (values[i] != floor(values[i]) || values[i] < SERVO_GROUP_MIN_US || values[i] > SERVO_GROUP_MAX_US) valid = false;
                    pulses[i] = valid ? (uint16_t)values[i] : 0;
                }
                if (valid) error = servo_group_command(!strcmp(action, "enable"), pulses, (unsigned)lease);
            }
        }
    }
    movement_log_audit("servos",json,error);
    cJSON_Delete(json);
    cJSON *result = servo_group_json();
    cJSON_AddBoolToObject(result, "accepted", error == ESP_OK);
    cJSON_AddStringToObject(result, "error", esp_err_to_name(error));
    char *output = cJSON_PrintUnformatted(result); cJSON_Delete(result);
    if (!output) return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req, "application/json");
    if (error != ESP_OK) httpd_resp_set_status(req, error == ESP_ERR_INVALID_ARG ? "400 Bad Request" : "409 Conflict");
    esp_err_t sent = httpd_resp_sendstr(req, output); cJSON_free(output); return sent;
}

static esp_err_t intrinsics_post(httpd_req_t *req)
{
    if (ota_update_is_busy()) {
        httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_sendstr(req, "OTA in progress");
    }
    char body[2048], type[48] = {0};
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strncmp(type, "application/json", 16) || req->content_len <= 0 || req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use bounded JSON");
    size_t received = 0;
    while (received < req->content_len) {
        int length = httpd_req_recv(req, body+received, req->content_len-received);
        if (length <= 0) return ESP_FAIL;
        received += length;
    }
    body[received] = 0;
    cJSON *json = cJSON_ParseWithOpts(body, NULL, true);
    const char *action = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, "action"));
    const bool clear = action && !strcmp(action, "clear");
    const bool install = action && !strcmp(action, "install");
    const bool validate = action && !strcmp(action, "validate");
    navigation_intrinsics_t model = {0}; double version;
    cJSON *p = cJSON_GetObjectItemCaseSensitive(json, "model");
    const char *frame = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(p, "frame"));
    const char *clock = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(p, "time_reference"));
    const char *device = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(p, "source_device_id"));
    bool parsed = cJSON_IsObject(json) && (clear || install || validate);
    if (!clear) {
        parsed = parsed && frame && !strcmp(frame, "accel_upper_triangular_v1") &&
            clock && !strcmp(clock, "esp32_relative") && device && strlen(device) == 12 &&
            read_finite_number(p, "version", &version) && version == 1 &&
            read_matrix(p, "accel_matrix", model.accel_matrix) && read_matrix(p, "gyro_matrix", model.gyro_matrix) &&
            read_finite_array(cJSON_GetObjectItemCaseSensitive(p, "raw_accel_bias_mps2"), model.accel_bias_mps2, 3) &&
            read_finite_number(p, "timebase_scale_at_calibration", &model.timebase_scale_at_calibration) &&
            read_finite_number(p, "calibration_temperature_c", &model.calibration_temperature_c);
        if (parsed) { model.version = 1; memcpy(model.source_device_id, device, 13); }
    }
    cJSON_Delete(json);
    httpd_resp_set_type(req, "application/json");
    if (!parsed || (!clear && navigation_intrinsics_validate(&model) != ESP_OK)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"accepted\":false,\"reason\":\"Invalid model, frame, time reference or source device\"}");
    }
    if (validate) return httpd_resp_sendstr(req, "{\"valid\":true,\"applied\":false}");
    const esp_err_t err = navigation_intrinsics_update(clear ? NULL : &model);
    if (err != ESP_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "{\"accepted\":false,\"reason\":\"Stop calibration, recording or export first\"}");
    }
    httpd_resp_set_status(req, "202 Accepted");
    return httpd_resp_sendstr(req, "{\"accepted\":true,\"completion\":\"Check navigation.intrinsics.update_seq and last_error\"}");
}

typedef struct {
    httpd_req_t *request;
    const navigation_record_t *rows;
    size_t count;
    double time_scale;
    double gyro_matrix[9];
    char chunk[8192];
} nav_csv_job_t;

static void nav_csv_worker(void *argument)
{
    nav_csv_job_t *job = argument;
    httpd_req_t *req = job->request;
    const navigation_record_t *rows = job->rows;
    const size_t count = job->count;
    const int socket = httpd_req_to_sockfd(req);
    /* Coalesce chunk headers/trailers for this bulk transfer only. */
    int nodelay = 0;
    setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=inertial_record.csv");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr_chunk(req, "time_s,ax_mps2,ay_mps2,az_mps2,gx_rps,gy_rps,gz_rps,qw,qx,qy,qz,vx_mps,vy_mps,vz_mps,px_m,py_m,pz_m,unaided_px_m,unaided_py_m,unaided_pz_m,tilt_aided_px_m,tilt_aided_py_m,tilt_aided_pz_m,nav_qw,nav_qx,nav_qy,nav_qz,raw_ax_mps2,raw_ay_mps2,raw_az_mps2,temperature_c,applied_bgx_rps,applied_bgy_rps,applied_bgz_rps,dt_us,raw_time_s,raw_dt_us,raw_gx_rps,raw_gy_rps,raw_gz_rps\n");
    char *chunk = job->chunk;
    const size_t capacity = sizeof(job->chunk);
    size_t used = 0;
    for (size_t i = 0; err == ESP_OK && i < count; ++i) {
        const navigation_record_t *r = &rows[i];
        double gyro[3];
        for (unsigned int axis = 0; axis < 3; ++axis)
            gyro[axis] = job->gyro_matrix[3*axis]*r->raw_gyro[0] + job->gyro_matrix[3*axis+1]*r->raw_gyro[1] + job->gyro_matrix[3*axis+2]*r->raw_gyro[2];
        int n = snprintf(chunk + used, capacity - used,
                         "%.6f,%.7g,%.7g,%.7g,%.9g,%.9g,%.9g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.7g,%.7g,%.7g,%.5f,%.9g,%.9g,%.9g,%.9f,%.6f,%lu,%.9g,%.9g,%.9g\n",
                         r->time_us * 1e-6 * job->time_scale, r->accel[0], r->accel[1], r->accel[2], gyro[0], gyro[1], gyro[2],
                         r->quaternion[0], r->quaternion[1], r->quaternion[2], r->quaternion[3],
                         r->velocity[0], r->velocity[1], r->velocity[2], r->position[0], r->position[1], r->position[2],
                         r->unaided_position[0], r->unaided_position[1], r->unaided_position[2],
                         r->tilt_aided_position[0], r->tilt_aided_position[1], r->tilt_aided_position[2],
                         r->navigation_quaternion[0], r->navigation_quaternion[1], r->navigation_quaternion[2], r->navigation_quaternion[3],
                         r->raw_accel[0], r->raw_accel[1], r->raw_accel[2],
                         r->temperature, r->applied_gyro_bias[0], r->applied_gyro_bias[1], r->applied_gyro_bias[2], r->dt_us * job->time_scale,
                         r->time_us * 1e-6, (unsigned long)r->dt_us, r->raw_gyro[0], r->raw_gyro[1], r->raw_gyro[2]);
        if (n < 0 || (size_t)n >= capacity - used) { err = ESP_FAIL; break; }
        used += n;
        if (used > capacity - 768 || i + 1 == count) {
            err = httpd_resp_send_chunk(req, chunk, used);
            used = 0;
        }
    }
    if (err == ESP_OK) err = httpd_resp_send_chunk(req, NULL, 0);
    nodelay = 1;
    setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    navigation_export_end();
    httpd_req_async_handler_complete(req);
    if (err != ESP_OK) ESP_LOGW(TAG, "CSV export interrupted: %s", esp_err_to_name(err));
    free(job);
    vTaskDelete(NULL);
}

static esp_err_t nav_csv(httpd_req_t *req)
{
    const navigation_record_t *rows;
    size_t count;
    if (navigation_export_begin(&rows, &count) != ESP_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "Stop recording before exporting; at least one record is required");
    }
    nav_csv_job_t *job = calloc(1, sizeof(*job));
    if (!job) {
        navigation_export_end();
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    esp_err_t err = httpd_req_async_handler_begin(req, &job->request);
    if (err != ESP_OK) {
        free(job);
        navigation_export_end();
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to start export");
    }
    job->rows = rows;
    job->count = count;
    navigation_snapshot_t snapshot;
    navigation_get(&snapshot);
    job->time_scale = snapshot.record_timebase_scale;
    memcpy(job->gyro_matrix, snapshot.record_gyro_matrix, sizeof(job->gyro_matrix));
    /* Keep CSV formatting away from the navigation core and HTTP request loop. */
    if (xTaskCreatePinnedToCore(nav_csv_worker, "csv_export", 6144, job, 3, NULL, 0) != pdPASS) {
        httpd_req_async_handler_complete(job->request);
        free(job);
        navigation_export_end();
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to start export worker");
    }
    return ESP_OK;
}

static const char *reset_reason_name(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_POWERON: return "power_on";
    case ESP_RST_EXT: return "external_reset";
    case ESP_RST_SW: return "software_restart";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt_watchdog";
    case ESP_RST_TASK_WDT: return "task_watchdog";
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_PWR_GLITCH: return "power_glitch";
    case ESP_RST_CPU_LOCKUP: return "cpu_lockup";
    case ESP_RST_USB: return "usb_reset";
    default: return "other";
    }
}

static esp_err_t status_get(httpd_req_t *req)
{
    uint32_t flash_bytes = 0;
    esp_flash_get_size(NULL, &flash_bytes);
    esp_netif_ip_info_t ip = {0};
    esp_netif_get_ip_info(s_station, &ip);
    char address[16];
    snprintf(address, sizeof(address), IPSTR, IP2STR(&ip.ip));
    wifi_ap_record_t access_point = {0};
    bool associated = esp_wifi_sta_get_ap_info(&access_point) == ESP_OK;
    cJSON *status = cJSON_CreateObject();
    if (!status) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    cJSON_AddStringToObject(status, "board", BOARD_NAME);
    cJSON_AddStringToObject(status, "version", esp_app_get_description()->version);
    char device_id[13]; navigation_device_id(device_id);
    cJSON_AddStringToObject(status, "device_id", device_id);
    cJSON_AddStringToObject(status, "idf", esp_get_idf_version());
    cJSON_AddStringToObject(status, "ip", address);
    cJSON_AddNumberToObject(status, "uptime_ms", esp_timer_get_time() / 1000);
    cJSON_AddNumberToObject(status, "reset_reason", esp_reset_reason());
    cJSON_AddStringToObject(status, "reset_reason_name", reset_reason_name(esp_reset_reason()));
    portENTER_CRITICAL(&s_network_stats_lock);
    uint32_t disconnects = s_wifi_disconnects;
    unsigned wifi_reason = s_last_wifi_reason;
    portEXIT_CRITICAL(&s_network_stats_lock);
    cJSON_AddNumberToObject(status, "wifi_disconnects", disconnects);
    cJSON_AddNumberToObject(status, "last_wifi_disconnect_reason", wifi_reason);
    cJSON_AddNumberToObject(status, "internal_heap_min_bytes", heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    cJSON_AddNumberToObject(status, "flash_bytes", flash_bytes);
    cJSON_AddNumberToObject(status, "psram_bytes", esp_psram_is_initialized() ? esp_psram_get_size() : 0);
    cJSON_AddNumberToObject(status, "internal_heap_bytes", heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    cJSON_AddBoolToObject(status, "wifi_connected", associated && ip.ip.addr != 0);
    wifi_ps_type_t power_save;
    if (esp_wifi_get_ps(&power_save) == ESP_OK) cJSON_AddBoolToObject(status, "wifi_power_save_enabled", power_save != WIFI_PS_NONE);
    if (associated) {
        cJSON_AddNumberToObject(status, "rssi_dbm", access_point.rssi);
    } else {
        cJSON_AddNullToObject(status, "rssi_dbm");
    }
    servo_test_snapshot_t servo; servo_test_get(&servo);
    cJSON_AddBoolToObject(status, "servo_pwm_enabled", servo.enabled);
    cJSON *test = cJSON_AddObjectToObject(status, "servo_test");
    cJSON_AddBoolToObject(test, "ready", servo.ready);
    cJSON_AddBoolToObject(test, "enabled", servo.enabled);
    cJSON_AddBoolToObject(test, "locked_out", servo.locked_out);
    cJSON_AddBoolToObject(test, "policy_selftest_passed", servo.policy_selftest_passed);
    cJSON_AddNumberToObject(test, "servo", servo.servo);
    cJSON_AddNumberToObject(test, "gpio", servo.servo + 4);
    cJSON_AddNumberToObject(test, "frequency_hz", servo.pwm_frequency_hz);
    cJSON_AddNumberToObject(test, "pulse_us", servo.pulse_us);
    cJSON_AddNumberToObject(test, "target_us", servo.target_us);
    cJSON_AddNumberToObject(test, "min_pulse_us", SERVO_TEST_MIN_US);
    cJSON_AddNumberToObject(test, "max_pulse_us", SERVO_TEST_MAX_US);
    cJSON_AddNumberToObject(test, "max_lease_ms", 0);
    cJSON_AddBoolToObject(test, "lease_required", false);
    const uint64_t servo_now = esp_timer_get_time() / 1000;
    cJSON_AddNumberToObject(test, "remaining_ms", servo.deadline_ms > servo_now ? servo.deadline_ms - servo_now : 0);
    cJSON_AddNumberToObject(test, "accepted_commands", servo.accepted_commands);
    cJSON_AddNumberToObject(test, "stops", servo.stops);
    servo_group_snapshot_t group; servo_group_get(&group);
    cJSON_AddNumberToObject(test, "current_limit_a", group.protection.limit_a[servo.servo]);
    cJSON_AddBoolToObject(test, "software_electrical_limits", group.protection.enabled);
    cJSON_AddBoolToObject(test, "group_active", group.group_active);
    cJSON_AddItemToObject(status, "servo_group", servo_group_json());
    cJSON_AddTrueToObject(test, "direct_target_updates");
    cJSON_AddTrueToObject(test, "all_channel_direct_target_updates");
    cJSON_AddTrueToObject(test, "profile_storage_supported");
    cJSON_AddTrueToObject(test, "endstop_probe_supported");
    cJSON_AddNumberToObject(test, "probe_startup_grace_ms", 350);
    cJSON_AddNumberToObject(test, "probe_max_lease_ms", 3000);
    cJSON_AddStringToObject(test, "reason", servo.reason);
    cJSON_AddStringToObject(test, "last_error", esp_err_to_name(servo.last_error));
    status_led_snapshot_t leds;
    status_led_get(&leds);
    cJSON *led_status = cJSON_AddObjectToObject(status, "status_leds");
    if (!led_status) {
        cJSON_Delete(status);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    cJSON_AddStringToObject(led_status, "state", leds.state);
    cJSON_AddStringToObject(led_status, "battery_state", leds.battery_state?leds.battery_state:"battery_unknown");
    cJSON_AddStringToObject(led_status, "onboard_role", "battery");
    cJSON_AddStringToObject(led_status, "external_role", "movement");
    cJSON_AddNumberToObject(led_status, "movement_policy_version", MOVEMENT_LED_POLICY_VERSION);
    cJSON *small=cJSON_AddArrayToObject(led_status,"onboard_rgb");
    cJSON *large=cJSON_AddArrayToObject(led_status,"external_rgb");
    for(unsigned i=0;i<3;i++) {
        cJSON_AddItemToArray(small,cJSON_CreateNumber(leds.onboard_rgb[i]));
        cJSON_AddItemToArray(large,cJSON_CreateNumber(leds.external_rgb[i]));
    }
    cJSON_AddBoolToObject(led_status, "enabled", BOARD_STATUS_LEDS_ENABLED);
    cJSON_AddNumberToObject(led_status, "onboard_gpio", BOARD_ONBOARD_LED_GPIO);
    cJSON_AddNumberToObject(led_status, "external_gpio", BOARD_EXTERNAL_LED_GPIO);
    cJSON_AddNumberToObject(led_status, "max_brightness", BOARD_STATUS_LED_MAX_BRIGHTNESS);
    cJSON_AddNumberToObject(led_status, "brightness_percent", BOARD_STATUS_LEDS_ENABLED ? BOARD_STATUS_LED_MAX_BRIGHTNESS * 100 / 255 : 0);
    cJSON_AddStringToObject(led_status, "onboard_color_order", "RGB");
    cJSON_AddStringToObject(led_status, "external_color_order", "GRB");
    cJSON_AddBoolToObject(led_status, "onboard_driver_ready", leds.onboard_driver_ready);
    cJSON_AddBoolToObject(led_status, "external_driver_ready", leds.external_driver_ready);
    cJSON_AddNumberToObject(led_status, "frames_sent", leds.frames_sent);
    cJSON_AddNumberToObject(led_status, "transmit_errors", leds.transmit_errors);
    peripheral_probe_result_t probe;
    peripheral_probe_get(&probe);
    cJSON *peripherals = cJSON_AddObjectToObject(status, "peripherals");
    if (!peripherals) {
        cJSON_Delete(status);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    cJSON_AddBoolToObject(peripherals, "complete", probe.complete);
    cJSON_AddNumberToObject(peripherals, "checked_at_ms", probe.checked_at_ms);
    cJSON_AddNumberToObject(peripherals, "checks_requested", PERIPHERAL_ID_CHECK_COUNT);
    cJSON_AddStringToObject(peripherals, "i2c_bus_error", esp_err_to_name(probe.i2c_bus_error));
    cJSON_AddNumberToObject(peripherals, "sda_idle", probe.sda_idle);
    cJSON_AddNumberToObject(peripherals, "scl_idle", probe.scl_idle);
    cJSON *addresses = cJSON_AddArrayToObject(peripherals, "i2c_addresses");
    for (unsigned int i = 0; addresses && i < probe.i2c_address_count; ++i) {
        cJSON_AddItemToArray(addresses, cJSON_CreateNumber(probe.i2c_addresses[i]));
    }
    const peripheral_id_result_t *devices[] = {&probe.imu, &probe.ina[0], &probe.ina[1]};
    const char *names[] = {"icm45686", "ina3221_0x40", "ina3221_0x41"};
    for (unsigned int i = 0; i < 3; ++i) {
        cJSON *item = cJSON_AddObjectToObject(peripherals, names[i]);
        if (!item) {
            cJSON_Delete(status);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        }
        const peripheral_id_result_t *device = devices[i];
        cJSON_AddNumberToObject(item, "manufacturer_id", device->manufacturer_id);
        cJSON_AddNumberToObject(item, "device_id", device->device_id);
        cJSON_AddNumberToObject(item, "reads_attempted", device->reads_attempted);
        cJSON_AddNumberToObject(item, "matching_reads", device->matching_reads);
        cJSON_AddStringToObject(item, "error", esp_err_to_name(device->error));
        cJSON_AddBoolToObject(item, "id_verified", probe.complete && device->error == ESP_OK && device->matching_reads == PERIPHERAL_ID_CHECK_COUNT);
        if (i > 0) {
            cJSON_AddBoolToObject(item, "address_ack", device->address_ack);
        }
    }
    add_measurements(status);
    char *body = cJSON_PrintUnformatted(status);
    cJSON_Delete(status);
    if (!body) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_sendstr(req, body);
    cJSON_free(body);
    return result;
}

static esp_err_t logs_get(httpd_req_t *req)
{
    char *snapshot = malloc(LOG_CAPACITY + 1);
    if (!snapshot) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    portENTER_CRITICAL(&s_log_lock);
    size_t length = s_log_length;
    size_t first = (s_log_next + LOG_CAPACITY - length) % LOG_CAPACITY;
    size_t part = length < LOG_CAPACITY - first ? length : LOG_CAPACITY - first;
    memcpy(snapshot, s_logs + first, part);
    memcpy(snapshot + part, s_logs, length - part);
    portEXIT_CRITICAL(&s_log_lock);
    snapshot[length] = '\0';
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_send(req, snapshot, length);
    free(snapshot);
    return result;
}

static void reconnect(void *argument)
{
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Reconnect request: %s", esp_err_to_name(err));
        esp_timer_start_once(s_reconnect_timer, 3000000);
    }
}

static void on_network_event(void *argument, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        reconnect(NULL);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        status_led_network_changed(false);
        const wifi_event_sta_disconnected_t *event = data;
        portENTER_CRITICAL(&s_network_stats_lock);
        ++s_wifi_disconnects; s_last_wifi_reason = event->reason;
        portEXIT_CRITICAL(&s_network_stats_lock);
        ESP_LOGW(TAG, "Hotspot disconnected (reason=%u); retry in 3s", event->reason);
        esp_timer_start_once(s_reconnect_timer, 3000000);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        status_led_network_changed(true);
        const ip_event_got_ip_t *event = data;
        esp_timer_stop(s_reconnect_timer);
        ESP_LOGI(TAG, "Wi-Fi ready. Console: http://" IPSTR "/", IP2STR(&event->ip_info.ip));
    }
}

esp_err_t debug_console_start(void)
{
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 4096, .rx_buffer_size = 256};
    if (usb_serial_jtag_driver_install(&usb) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        xTaskCreate(serial_commands, "measurement_cli", 6144, NULL, 2, NULL);
    }
    if (DUMBO_WIFI_SSID[0] == '\0') {
        ESP_LOGW(TAG, "Local Wi-Fi credentials are not configured");
        return ESP_ERR_NOT_FOUND;
    }
    /* Preserve NVS on an initialization error; never silently erase settings. */
    ESP_RETURN_ON_ERROR(nvs_flash_init(), TAG, "NVS initialization");
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "Network initialization");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "Event loop initialization");
    s_station = esp_netif_create_default_wifi_sta();
    if (!s_station) {
        return ESP_ERR_NO_MEM;
    }
    ESP_RETURN_ON_ERROR(esp_netif_set_hostname(s_station, "dumbo-controller"), TAG, "Set hostname");
    wifi_init_config_t initialization = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&initialization), TAG, "Wi-Fi initialization");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi RAM configuration");
    const esp_timer_create_args_t timer = {.callback = reconnect, .name = "wifi_reconnect"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&timer, &s_reconnect_timer), TAG, "Reconnect timer");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_network_event, NULL), TAG, "Wi-Fi events");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_network_event, NULL), TAG, "IP events");
    wifi_config_t wifi = {0};
    memcpy(wifi.sta.ssid, DUMBO_WIFI_SSID, sizeof(DUMBO_WIFI_SSID) - 1);
    memcpy(wifi.sta.password, DUMBO_WIFI_PASSWORD, sizeof(DUMBO_WIFI_PASSWORD) - 1);
    wifi.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wifi.sta.pmf_cfg.capable = true;
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "Station mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wifi), TAG, "Hotspot configuration");
    /* Bench telemetry prioritizes latency; revisit power saving for autonomous mode. */
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "Low latency telemetry");

    httpd_config_t server = HTTPD_DEFAULT_CONFIG();
    server.max_open_sockets = 5;
    server.max_uri_handlers = 48;
    server.open_fn = low_latency_socket;
    server.lru_purge_enable = true;
    server.recv_wait_timeout = 3;
    server.send_wait_timeout = 3;
    server.stack_size = 16384; /* Motion POST + response + math/JSON call depth. */
    ESP_RETURN_ON_ERROR(httpd_start(&s_server, &server), TAG, "Web server");
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_get},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get},
        {.uri = "/api/logs", .method = HTTP_GET, .handler = logs_get},
        {.uri = "/api/nav", .method = HTTP_POST, .handler = nav_post},
        {.uri = "/api/nav/intrinsics", .method = HTTP_POST, .handler = intrinsics_post},
        {.uri = "/api/nav.csv", .method = HTTP_GET, .handler = nav_csv},
        {.uri = "/api/imu", .method = HTTP_GET, .handler = imu_fast_get},
        {.uri = "/api/imu/timebase", .method = HTTP_GET, .handler = timebase_trace_get},
        {.uri = "/api/servo", .method = HTTP_POST, .handler = servo_post},
        {.uri = "/api/servos", .method = HTTP_GET, .handler = servos_get},
        {.uri = "/api/servos", .method = HTTP_POST, .handler = servos_post},
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_server, &routes[i]), TAG, "Web route");
    }
    ESP_RETURN_ON_ERROR(ota_update_register(s_server), TAG, "OTA routes");
    ESP_RETURN_ON_ERROR(navigation_http_register(s_server), TAG, "IMU stream route");
    ESP_RETURN_ON_ERROR(optical_eye_http_register(s_server), TAG, "Optical eye routes");
    ESP_RETURN_ON_ERROR(movement_log_register(s_server), TAG, "Movement log routes");
    ESP_RETURN_ON_ERROR(motion_http_register(s_server), TAG, "Motion routes");
    ESP_RETURN_ON_ERROR(servo_program_http_register(s_server), TAG, "Servo program routes");
    ESP_RETURN_ON_ERROR(servo_profile_register(s_server), TAG, "Servo profile routes");
    ESP_RETURN_ON_ERROR(status_led_test_http_register(s_server), TAG, "LED test routes");
    ESP_RETURN_ON_ERROR(ptk_readonly_register(s_server), TAG, "PTK read-only routes");
    ESP_LOGI(TAG, "Joining configured 2.4 GHz hotspot; control does not wait for Wi-Fi");
    return esp_wifi_start();
}
