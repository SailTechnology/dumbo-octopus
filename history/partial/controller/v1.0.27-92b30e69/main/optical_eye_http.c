#include "optical_eye.h"
#include "eye_clock.h"
#include "ads122c04_protocol.h"
#include "board_i2c.h"
#include "esp_heap_caps.h"
#include "navigation.h"
#include "servo_test.h"
#include "ota_update.h"
#include "cJSON.h"
#include "esp_timer.h"
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *eye_error_name(esp_err_t err)
{
    return err == BOARD_I2C_ERR_BUSY ? "BOARD_I2C_ERR_BUSY" : esp_err_to_name(err);
}

static void doubles(cJSON *object, const char *key, const double *data, unsigned count)
{
    cJSON *array = cJSON_AddArrayToObject(object, key);
    for (unsigned i=0; i<count; ++i) cJSON_AddItemToArray(array, cJSON_CreateNumber(data[i]));
}

static esp_err_t send_json(httpd_req_t *req, cJSON *object)
{
    char *body = object ? cJSON_PrintUnformatted(object) : NULL;
    cJSON_Delete(object);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, body); free(body); return err;
}

static void add_frame(cJSON *json, const optical_frame_t *frame)
{
    cJSON_AddNumberToObject(json, "seq", frame->seq);
    cJSON_AddNumberToObject(json, "eye", frame->eye);
    cJSON *raw = cJSON_AddArrayToObject(json, "raw_ch");
    cJSON *time = cJSON_AddArrayToObject(json, "read_us_ch");
    cJSON *counter = cJSON_AddArrayToObject(json, "counter_ch");
    for (unsigned ch=0; ch<4; ++ch) {
        cJSON_AddItemToArray(raw, cJSON_CreateNumber(frame->raw[ch]));
        cJSON_AddItemToArray(time, cJSON_CreateNumber(frame->read_us[ch]));
        cJSON_AddItemToArray(counter, cJSON_CreateNumber(frame->counter[ch]));
    }
}

static void add_io_timing(cJSON *eye, const char *key, const optical_io_timing_t *timing)
{
    cJSON *info = cJSON_AddObjectToObject(eye, key);
    cJSON_AddNumberToObject(info, "count", timing->count);
    cJSON_AddNumberToObject(info, "total_us", (double)timing->total_us);
    cJSON_AddNumberToObject(info, "max_us", timing->max_us);
}

static esp_err_t eyes_get(httpd_req_t *req)
{
    optical_snapshot_t *state = malloc(sizeof(*state));
    if (!state) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    optical_eye_get(state);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "schema", 1);
    cJSON_AddNumberToObject(root, "boot_id", state->boot_id);
    cJSON_AddNumberToObject(root, "board_boot_id", navigation_board_boot_id());
    cJSON_AddStringToObject(root, "timebase", "esp_timer_us");
    cJSON_AddStringToObject(root, "timestamp_kind", "adc_channel_read_completion");
    cJSON_AddNumberToObject(root, "target_frame_hz_per_eye", OPTICAL_EYE_TARGET_FRAME_HZ);
    cJSON_AddNumberToObject(root, "frame_capacity", state->frame_capacity);
    cJSON_AddNumberToObject(root, "frame_batch_max", OPTICAL_FRAME_BATCH);
    cJSON_AddNumberToObject(root, "binary_frame_batch_max", OPTICAL_FRAME_BINARY_BATCH);
    cJSON_AddStringToObject(root, "sampling_policy", "fixed_epoch_ring_single_shot_pair_counter");
    cJSON *sampler = cJSON_AddObjectToObject(root, "sampler");
    cJSON_AddBoolToObject(sampler, "direct_available", state->direct_available);
    cJSON_AddBoolToObject(sampler, "direct_enabled", state->direct_enabled);
    cJSON_AddBoolToObject(sampler, "timer_wait", state->direct_timer_wait);
    cJSON_AddBoolToObject(sampler, "irq_wait", state->direct_irq_wait);
    cJSON_AddBoolToObject(sampler, "paced", state->paced);
    eye_clock_stats_t clock_stats; eye_clock_get_stats(&clock_stats);
    cJSON *clock=cJSON_AddObjectToObject(root,"hardware_clock");
    cJSON_AddNumberToObject(clock,"visits",clock_stats.visits);
    cJSON_AddNumberToObject(clock,"missed_left",clock_stats.missed[0]);
    cJSON_AddNumberToObject(clock,"missed_right",clock_stats.missed[1]);
    cJSON_AddNumberToObject(clock,"stale",clock_stats.stale);
    cJSON_AddNumberToObject(clock,"counter_errors",clock_stats.counter_errors);
    cJSON_AddNumberToObject(clock,"queue_overflows",clock_stats.queue_overflows);
    cJSON_AddNumberToObject(clock,"aux_reads",clock_stats.aux_reads);
    cJSON_AddNumberToObject(clock,"max_tick_late_us",clock_stats.max_tick_late_us);
    cJSON_AddNumberToObject(clock,"max_tick_gap_us",clock_stats.max_tick_gap_us);
    cJSON_AddNumberToObject(clock,"isr_us",(double)clock_stats.isr_us);
    cJSON_AddNumberToObject(clock,"fault",clock_stats.fault);
    cJSON_AddNumberToObject(clock,"fault_stage",clock_stats.last_stage);
    cJSON_AddNumberToObject(clock,"fault_flags",clock_stats.last_flags);
    cJSON_AddNumberToObject(sampler, "command_id", state->sampler_command_id);
    cJSON_AddNumberToObject(sampler, "direct_fallbacks", state->direct_fallbacks);
    cJSON_AddStringToObject(sampler, "result", state->sampler_result ? state->sampler_result : "standard");
    cJSON *wake = cJSON_AddObjectToObject(root, "scheduler_wake");
    cJSON_AddNumberToObject(wake, "late_100us", state->wake_late_100us);
    cJSON_AddNumberToObject(wake, "late_1ms", state->wake_late_1ms);
    cJSON_AddNumberToObject(wake, "max_late_us", state->wake_max_late_us);
    cJSON_AddBoolToObject(root, "crc_enabled", ADS122_CRC_ENABLED);
    cJSON_AddBoolToObject(root, "counter_enabled", true);
    cJSON_AddNumberToObject(root, "rdata_bytes", ADS122_RDATA_BYTES);
    cJSON_AddNumberToObject(root, "rreg_bytes", ADS122_RREG_BYTES);
    cJSON_AddBoolToObject(root, "started", state->started);
    cJSON_AddBoolToObject(root, "paused", state->paused);
    cJSON_AddNumberToObject(root, "i2c_hz", state->eyes[0].i2c_hz);
    cJSON_AddNumberToObject(root, "i2c_default_hz", OPTICAL_EYE_I2C_FAST_HZ);
    cJSON_AddStringToObject(root, "i2c_policy", "per_eye_400k_with_sticky_100k_fallback");
    board_i2c_snapshot_t bus; board_i2c_get(&bus);
    cJSON *arb=cJSON_AddObjectToObject(root,"bus_arbitration");
    cJSON_AddStringToObject(arb,"policy","priority_inheritance_mutex");
    cJSON_AddNumberToObject(arb,"calls",bus.calls);
    cJSON_AddNumberToObject(arb,"lock_timeouts",bus.lock_timeouts);
    cJSON_AddNumberToObject(arb,"transfer_timeouts",bus.transfer_timeouts);
    cJSON_AddNumberToObject(arb,"transfer_errors",bus.transfer_errors);
    cJSON_AddNumberToObject(arb,"max_wait_ms",bus.max_wait_us*.001);
    cJSON_AddNumberToObject(arb,"max_transfer_ms",bus.max_transfer_us*.001);
    cJSON_AddNumberToObject(arb,"optical_direct_calls",bus.optical_direct_calls);
    cJSON_AddNumberToObject(arb,"optical_direct_errors",bus.optical_direct_errors);
    cJSON_AddNumberToObject(arb,"optical_direct_max_us",bus.optical_direct_max_us);
    cJSON_AddNumberToObject(arb,"optical_direct_total_us",(double)bus.optical_direct_total_us);
    cJSON_AddNumberToObject(arb,"optical_direct_last_fault_flags",bus.optical_direct_last_fault_flags);
    cJSON_AddNumberToObject(arb,"optical_direct_hardware_timeouts",bus.optical_direct_hardware_timeouts);
    cJSON_AddNumberToObject(arb,"optical_direct_deadlines",bus.optical_direct_deadlines);
    cJSON_AddNumberToObject(arb,"optical_direct_read_retries",bus.optical_direct_read_retries);
    cJSON_AddNumberToObject(arb,"optical_direct_irq_calls",bus.optical_direct_irq_calls);
    cJSON_AddNumberToObject(arb,"optical_direct_irq_events",bus.optical_direct_irq_events);
    cJSON_AddNumberToObject(arb,"optical_chained_reads",bus.optical_chained_reads);
    cJSON_AddNumberToObject(arb,"optical_chained_starts",bus.optical_chained_starts);
    cJSON_AddNumberToObject(arb,"optical_direct_missed_irqs",bus.optical_direct_missed_irqs);
    cJSON_AddNumberToObject(arb,"optical_direct_blocked_us",(double)bus.optical_direct_blocked_us);
    cJSON_AddNumberToObject(arb,"optical_direct_last_command_done_mask",bus.optical_direct_last_command_done_mask);
    cJSON_AddStringToObject(arb,"optical_direct_init_error",eye_error_name(bus.optical_direct_init_error));
    cJSON_AddNumberToObject(arb,"last_fault_address",bus.last_fault_address);
    cJSON_AddNumberToObject(arb,"last_fault_ms",bus.last_fault_us*.001);
    cJSON_AddStringToObject(arb,"last_error",eye_error_name(bus.last_error));
    cJSON_AddNumberToObject(arb,"fault_sda",bus.fault_sda);
    cJSON_AddNumberToObject(arb,"fault_scl",bus.fault_scl);
    cJSON_AddNumberToObject(root, "nominal_avdd_v", 2.8);
    cJSON_AddStringToObject(root, "mode", "steady_light_calibration");
    cJSON *eyes = cJSON_AddArrayToObject(root, "eyes");
    int64_t now = esp_timer_get_time();
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
        optical_eye_status_t *s = &state->eyes[i];
        /* Derived UI values are computed from the same raw frame/calibration
         * snapshot without charging the 2,000-conversion/s I2C task. */
        optical_measurement_t measurement = {0};
        if (s->updated_us) optical_measure(&s->calibration, s->frame.raw, &measurement);
        const optical_measurement_t *m = &measurement;
        cJSON *eye = cJSON_CreateObject(); cJSON_AddItemToArray(eyes, eye);
        cJSON *late_4500 = cJSON_AddArrayToObject(eye, "interval_gt_4500_us");
        cJSON *late_8000 = cJSON_AddArrayToObject(eye, "interval_gt_8000_us");
        for (unsigned ch = 0; late_4500 && late_8000 && ch < 4; ++ch) {
            cJSON_AddItemToArray(late_4500, cJSON_CreateNumber(s->interval_gt_4500_us[ch]));
            cJSON_AddItemToArray(late_8000, cJSON_CreateNumber(s->interval_gt_8000_us[ch]));
        }
        bool fresh = !state->paused && s->online && s->last_error==ESP_OK &&
            s->updated_us && now-s->updated_us < 250000;
        bool usable = fresh && s->channel_skew_ms<=100;
        cJSON_AddNumberToObject(eye, "address", s->address);
        cJSON_AddBoolToObject(eye, "online", s->online); cJSON_AddBoolToObject(eye, "fresh", fresh);
        cJSON_AddNumberToObject(eye, "age_ms", s->updated_us ? (now-s->updated_us)*.001 : -1);
        cJSON_AddNumberToObject(eye, "frames", s->frames); cJSON_AddNumberToObject(eye, "frame_hz", fresh ? s->frame_hz : 0);
        cJSON_AddNumberToObject(eye, "channel_skew_ms", s->channel_skew_ms);
        cJSON_AddStringToObject(eye, "last_error", eye_error_name(s->last_error));
        cJSON_AddNumberToObject(eye, "io_errors", s->io_errors); cJSON_AddNumberToObject(eye, "crc_errors", s->crc_errors);
        cJSON_AddNumberToObject(eye, "sequence_errors", s->sequence_errors); cJSON_AddNumberToObject(eye, "timeouts", s->timeouts);
        cJSON_AddNumberToObject(eye, "reconnects", s->reconnects);
        cJSON_AddNumberToObject(eye, "i2c_timeouts", s->i2c_timeouts);
        cJSON_AddNumberToObject(eye, "bus_wait_timeouts", s->bus_wait_timeouts);
        cJSON_AddNumberToObject(eye, "dropped_sweeps", s->dropped_sweeps);
        cJSON_AddNumberToObject(eye, "not_ready_reads", s->not_ready_reads);
        cJSON_AddNumberToObject(eye, "missed_channel_slots", s->missed_channel_slots);
        cJSON_AddNumberToObject(eye, "frame_overruns", s->frame_overruns);
        cJSON_AddNumberToObject(eye, "register_audits", s->register_audits);
        cJSON_AddNumberToObject(eye, "audit_deferrals", s->audit_deferrals);
        cJSON_AddNumberToObject(eye, "max_start_late_ms", s->max_start_late_us * .001);
        cJSON_AddNumberToObject(eye, "i2c_hz", s->i2c_hz);
        cJSON_AddNumberToObject(eye, "i2c_target_hz", s->i2c_target_hz);
        cJSON_AddNumberToObject(eye, "i2c_fallbacks", s->i2c_fallbacks);
        cJSON_AddNumberToObject(eye, "conversion_timeouts", s->conversion_timeouts);
        cJSON_AddNumberToObject(eye, "io_calls", s->io_calls);
        cJSON_AddNumberToObject(eye, "io_success_over_10ms", s->io_success_over_10ms);
        cJSON_AddNumberToObject(eye, "io_success_max_ms", s->io_success_max_us * .001);
        cJSON_AddNumberToObject(eye, "last_io_duration_ms", s->last_io_duration_us * .001);
        add_io_timing(eye, "read_timing", &s->read_timing);
        add_io_timing(eye, "mux_start_timing", &s->mux_start_timing);
        cJSON_AddStringToObject(eye, "io_slowest_stage", s->io_slowest_stage ? s->io_slowest_stage : "none");
        cJSON_AddNumberToObject(eye, "io_slowest_channel", s->io_slowest_channel);
        cJSON_AddNumberToObject(eye, "last_fault_ms", s->last_fault_us * .001);
        cJSON_AddStringToObject(eye, "last_fault_error", eye_error_name(s->last_fault_error));
        cJSON_AddStringToObject(eye, "last_fault_stage", s->last_fault_stage ? s->last_fault_stage : "none");
        cJSON_AddNumberToObject(eye, "last_fault_channel", s->last_fault_channel);
        cJSON_AddNumberToObject(eye, "last_fault_register", s->last_fault_register);
        double registers[4]; for (int r=0; r<4; ++r) registers[r] = s->registers[r];
        doubles(eye, "registers", registers, 4);
        add_frame(cJSON_AddObjectToObject(eye, "frame"), &s->frame);
        doubles(eye, "voltage_abcd", m->voltage, 4); doubles(eye, "signal_abcd", m->signal, 4);
        cJSON_AddNumberToObject(eye, "sum_v", m->sum);
        cJSON_AddBoolToObject(eye, "near_rail", m->near_rail);
        cJSON_AddBoolToObject(eye, "light_valid", usable && m->light_valid);
        cJSON_AddBoolToObject(eye, "angle_valid", usable && m->angle_valid);
        if (usable && m->light_valid) { cJSON_AddNumberToObject(eye, "u", m->u); cJSON_AddNumberToObject(eye, "v", m->v); }
        else { cJSON_AddNullToObject(eye, "u"); cJSON_AddNullToObject(eye, "v"); }
        if (usable && m->angle_valid) {
            cJSON_AddNumberToObject(eye, "x_deg", m->x_deg); cJSON_AddNumberToObject(eye, "y_deg", m->y_deg);
            doubles(eye, "bearing_eye", m->bearing, 3);
        } else { cJSON_AddNullToObject(eye, "x_deg"); cJSON_AddNullToObject(eye, "y_deg"); cJSON_AddNullToObject(eye, "bearing_eye"); }
        cJSON *cal = cJSON_AddObjectToObject(eye, "calibration");
        cJSON_AddNumberToObject(cal, "version", s->calibration.version); cJSON_AddNumberToObject(cal, "mapping", s->calibration.mapping);
        cJSON_AddBoolToObject(cal, "dark_valid", s->calibration.flags & OPTICAL_DARK_VALID);
        cJSON_AddBoolToObject(cal, "flat_valid", s->calibration.flags & OPTICAL_FLAT_VALID);
        cJSON_AddBoolToObject(cal, "angle_valid", s->calibration.flags & OPTICAL_ANGLE_VALID);
        cJSON_AddBoolToObject(cal, "saved", s->saved); cJSON_AddBoolToObject(cal, "dirty", s->dirty);
        cJSON_AddStringToObject(cal, "nvs_error", esp_err_to_name(s->nvs_error));
        doubles(cal, "dark_abcd", s->calibration.dark, 4); doubles(cal, "noise_abcd", s->calibration.noise, 4);
        doubles(cal, "gain_abcd", s->calibration.gain, 4);
        doubles(cal, "tan_x", s->calibration.tangent[0], 3); doubles(cal, "tan_y", s->calibration.tangent[1], 3);
        cJSON *hull = cJSON_AddArrayToObject(cal, "hull_uv");
        for (unsigned n=0; n<s->calibration.hull_count; ++n) cJSON_AddItemToArray(hull, cJSON_CreateDoubleArray(s->calibration.hull[n], 2));
        cJSON_AddNumberToObject(cal, "fit_rms_deg", s->calibration.fit_rms_deg);
        cJSON_AddNumberToObject(cal, "fit_max_deg", s->calibration.fit_max_deg);
        cJSON_AddNumberToObject(cal, "point_count", s->point_count);
        cJSON_AddNumberToObject(cal, "capture_kind", s->capture_kind);
        cJSON_AddNumberToObject(cal, "capture_count", s->capture_count);
        cJSON_AddNumberToObject(cal, "capture_seconds", s->capture_seconds);
        cJSON_AddNumberToObject(cal, "command_id", s->command_id);
        cJSON_AddStringToObject(cal, "message", s->message ? s->message : "starting");
    }
    free(state); return send_json(req, root);
}

static esp_err_t eyes_post(httpd_req_t *req)
{
    char type[48] = {0}, body[256];
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strncmp(type, "application/json", 16) || req->content_len <= 0 || req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use application/json");
    size_t received = 0;
    while (received < req->content_len) {
        int n = httpd_req_recv(req, body+received, req->content_len-received);
        if (n <= 0) return ESP_FAIL;
        received += n;
    }
    body[received] = 0;
    cJSON *json = cJSON_ParseWithOpts(body, NULL, true);
    const char *action = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, "action"));
    const char *names[] = {"dark", "flat", "point", "fit", "points_clear", "save", "reload", "reset", "cancel", "rescan"};
    optical_command_t cmd = {0};
    for (unsigned i=0; action && i<sizeof(names)/sizeof(names[0]); ++i) if (!strcmp(action,names[i])) cmd.kind = i+1;
    cJSON *index = cJSON_GetObjectItemCaseSensitive(json, "eye");
    bool valid = cmd.kind && cJSON_IsNumber(index) && (index->valuedouble == 0 || index->valuedouble == 1);
    if (valid) cmd.eye = index->valueint;
    if (cmd.kind == EYE_POINT) {
        cJSON *x = cJSON_GetObjectItemCaseSensitive(json, "x_deg"), *y = cJSON_GetObjectItemCaseSensitive(json, "y_deg");
        valid &= cJSON_IsNumber(x) && cJSON_IsNumber(y);
        if (valid) { cmd.x_deg = x->valuedouble; cmd.y_deg = y->valuedouble; }
    }
    if (action && !strcmp(action, "sampler")) {
        const cJSON *direct = cJSON_GetObjectItemCaseSensitive(json, "direct");
        const cJSON *timer_wait = cJSON_GetObjectItemCaseSensitive(json, "timer_wait");
        const cJSON *irq_wait = cJSON_GetObjectItemCaseSensitive(json, "irq_wait");
        const cJSON *paced = cJSON_GetObjectItemCaseSensitive(json, "paced");
        const cJSON *boot = cJSON_GetObjectItemCaseSensitive(json, "boot_id");
        const char *id = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, "device_id"));
        char device[13];
        navigation_device_id(device);
        const uint32_t board_boot = navigation_board_boot_id();
        valid = cJSON_IsBool(direct) && id && !strcmp(id, device) &&
                board_boot && cJSON_IsNumber(boot) && boot->valuedouble == board_boot;
        cmd.kind = EYE_SAMPLER;
        cmd.direct = cJSON_IsTrue(direct);
        valid = valid && (!timer_wait || cJSON_IsBool(timer_wait));
        cmd.timer_wait = cJSON_IsTrue(timer_wait);
        valid = valid && (!irq_wait || cJSON_IsBool(irq_wait));
        cmd.irq_wait = cJSON_IsTrue(irq_wait);
        cmd.paced = cJSON_IsTrue(paced);
        valid = valid && (!paced || cJSON_IsBool(paced)) && (!cmd.paced || (cmd.direct && cmd.irq_wait && !cmd.timer_wait));
    }
    cJSON_Delete(json);
    if (!valid || !isfinite(cmd.x_deg) || !isfinite(cmd.y_deg) || fabs(cmd.x_deg)>60 || fabs(cmd.y_deg)>60)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid action, eye, or angles (maximum +/-60 degrees)");
    navigation_snapshot_t *nav = malloc(sizeof(*nav));
    if (!nav) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    navigation_get(nav);
    servo_test_snapshot_t servo; servo_test_get(&servo);
    bool busy = ota_update_is_busy() || servo.enabled || nav->recording || nav->calibrating || nav->accel_calibrating;
    free(nav);
    if (busy && cmd.kind != EYE_CANCEL) {
        httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_sendstr(req, "Stop servo/IMU calibration/recording/OTA first");
    }
    esp_err_t err = optical_eye_command(&cmd);
    if (err != ESP_OK) { httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_sendstr(req, "Eye task unavailable or command pending"); }
    cJSON *reply = cJSON_CreateObject(); cJSON_AddBoolToObject(reply, "accepted", true);
    cJSON_AddNumberToObject(reply, "command_id", cmd.id); return send_json(req, reply);
}

enum { EYE_WIRE_HEADER_BYTES = 40, EYE_WIRE_ROW_BYTES = 37 };
_Static_assert(EYE_WIRE_HEADER_BYTES % _Alignof(optical_frame_t) == 0, "optical binary row alignment");
_Static_assert(EYE_WIRE_ROW_BYTES <= sizeof(optical_frame_t), "optical binary record must fit in place");
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "optical binary format requires little endian");

static void eye_wire_u16(uint8_t *out, uint16_t value) { memcpy(out, &value, sizeof(value)); }
static void eye_wire_u32(uint8_t *out, uint32_t value) { memcpy(out, &value, sizeof(value)); }

static esp_err_t frames_binary_get(httpd_req_t *req, uint32_t after, size_t limit)
{
    const uint32_t memory = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    uint8_t *body = heap_caps_malloc(EYE_WIRE_HEADER_BYTES + limit * sizeof(optical_frame_t), memory);
    if (!body && limit > OPTICAL_FRAME_BATCH) {
        limit = OPTICAL_FRAME_BATCH;
        body = heap_caps_malloc(EYE_WIRE_HEADER_BYTES + limit * sizeof(optical_frame_t), memory);
    }
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");

    optical_frame_t *frames = (optical_frame_t *)(body + EYE_WIRE_HEADER_BYTES);
    uint32_t oldest, latest, lost;
    const size_t count = optical_eye_frames(after, frames, limit, &oldest, &latest, &lost);
    const uint32_t first = count ? frames[0].seq : 0;
    memset(body, 0, EYE_WIRE_HEADER_BYTES);
    memcpy(body, "EYE1", 4);
    eye_wire_u16(body + 4, EYE_WIRE_HEADER_BYTES);
    eye_wire_u16(body + 6, EYE_WIRE_ROW_BYTES);
    eye_wire_u16(body + 8, count);
    eye_wire_u16(body + 10, after > latest);
    eye_wire_u32(body + 12, optical_eye_boot_id());
    eye_wire_u32(body + 16, navigation_board_boot_id());
    eye_wire_u32(body + 20, first);
    eye_wire_u32(body + 24, oldest);
    eye_wire_u32(body + 28, latest);
    eye_wire_u32(body + 32, lost);

    for (size_t i = 0; i < count; ++i) {
        /* Copy before writing into the same buffer at the shorter stride. */
        const optical_frame_t f = frames[i];
        uint8_t *row = body + EYE_WIRE_HEADER_BYTES + i * EYE_WIRE_ROW_BYTES;
        if (f.seq != first + i) {
            free(body);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Noncontiguous optical sequence");
        }
        memcpy(row, &f.read_us[0], sizeof(f.read_us[0]));
        for (unsigned ch = 1; ch < 4; ++ch) {
            const int64_t offset = f.read_us[ch] - f.read_us[0];
            if (offset < 1 || offset > UINT32_MAX) {
                free(body);
                return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Optical interval outside wire range");
            }
            eye_wire_u32(row + 8 + 4 * (ch - 1), (uint32_t)offset);
        }
        for (unsigned ch = 0; ch < 4; ++ch) {
            const uint32_t raw = (uint32_t)f.raw[ch];
            for (unsigned byte = 0; byte < 3; ++byte) row[20 + 3 * ch + byte] = raw >> (8 * byte);
        }
        memcpy(row + 32, f.counter, sizeof(f.counter));
        row[36] = f.eye;
    }
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send(req, (const char *)body, EYE_WIRE_HEADER_BYTES + count * EYE_WIRE_ROW_BYTES);
    free(body);
    return err;
}

static esp_err_t frames_get(httpd_req_t *req)
{
    char query[80] = {0}, cursor[16] = "0", limit_text[8] = "64", format[10] = "json", *end;
    if (httpd_req_get_url_query_len(req) >= sizeof(query)) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Query too long");
    httpd_req_get_url_query_str(req, query, sizeof(query));
    httpd_query_key_value(query, "after", cursor, sizeof(cursor));
    httpd_query_key_value(query, "limit", limit_text, sizeof(limit_text));
    httpd_query_key_value(query, "format", format, sizeof(format));
    const bool binary = !strcmp(format, "binary");
    errno = 0; unsigned long long number = strtoull(cursor, &end, 10);
    if (errno || !cursor[0] || *end || cursor[0]=='-' || number>UINT32_MAX) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid cursor");
    uint32_t after = number;
    errno = 0; unsigned long limit = strtoul(limit_text, &end, 10);
    if (errno || !limit_text[0] || *end || limit < 1 ||
        limit > (binary ? OPTICAL_FRAME_BINARY_BATCH : OPTICAL_FRAME_BATCH))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid limit");
    if (binary) return frames_binary_get(req, after, limit);
    optical_frame_t *frames = malloc(limit*sizeof(*frames));
    if (!frames) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    uint32_t oldest, latest, lost;
    size_t count = optical_eye_frames(after, frames, limit, &oldest, &latest, &lost);
    /* Preserve schema 1 and integer timestamps. One buffer avoids thousands
     * of small internal-heap allocations per batch. */
    size_t capacity = 384 + count*224;
    char *body = malloc(capacity);
    if (!body) { free(frames); return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory"); }
    int n = snprintf(body, capacity,
        "{\"schema\":1,\"boot_id\":%" PRIu32 ",\"board_boot_id\":%" PRIu32
        ",\"timebase\":\"esp_timer_us\",\"timestamp_kind\":\"adc_channel_read_completion\","
        "\"fixed_latency_calibrated\":false,\"oldest_seq\":%" PRIu32 ",\"latest_seq\":%" PRIu32
        ",\"lost\":%" PRIu32 ",\"cursor_ahead\":%s,\"frames\":[",
        optical_eye_boot_id(), navigation_board_boot_id(), oldest, latest, lost, after>latest?"true":"false");
    size_t used = 0;
    if (n < 0 || (size_t)n >= capacity) goto too_long;
    used = (size_t)n;
    for (size_t i=0; i<count; ++i) {
        const optical_frame_t *f=&frames[i];
        n = snprintf(body+used, capacity-used,
            "%s{\"seq\":%" PRIu32 ",\"eye\":%u,\"raw_ch\":[%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32
            "],\"read_us_ch\":[%" PRId64 ",%" PRId64 ",%" PRId64 ",%" PRId64
            "],\"counter_ch\":[%u,%u,%u,%u]}",
            i?",":"", f->seq, (unsigned)f->eye, f->raw[0], f->raw[1], f->raw[2], f->raw[3],
            f->read_us[0], f->read_us[1], f->read_us[2], f->read_us[3],
            (unsigned)f->counter[0], (unsigned)f->counter[1], (unsigned)f->counter[2], (unsigned)f->counter[3]);
        if (n < 0 || (size_t)n >= capacity-used) goto too_long;
        used += (size_t)n;
    }
    if (used+2>capacity) goto too_long;
    memcpy(body+used, "]}", 2);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send(req, body, used+2);
    free(body); free(frames); return err;
too_long:
    free(body); free(frames);
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Frame serialization failed");
}

esp_err_t optical_eye_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[] = {
        {.uri="/api/eyes", .method=HTTP_GET, .handler=eyes_get},
        {.uri="/api/eyes", .method=HTTP_POST, .handler=eyes_post},
        {.uri="/api/eyes/frames", .method=HTTP_GET, .handler=frames_get},
    };
    for (unsigned i=0; i<sizeof(routes)/sizeof(routes[0]); ++i) {
        esp_err_t err = httpd_register_uri_handler(server, &routes[i]);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}
