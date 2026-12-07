#include "optical_eye.h"
#include "ads122c04_protocol.h"
#include "board_i2c.h"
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
    cJSON_AddStringToObject(root, "sampling_policy", "fixed_epoch_ring_single_shot_pair_counter");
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

static esp_err_t frames_get(httpd_req_t *req)
{
    char query[80] = {0}, cursor[16] = "0", limit_text[8] = "64", *end;
    if (httpd_req_get_url_query_len(req) >= sizeof(query)) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Query too long");
    httpd_req_get_url_query_str(req, query, sizeof(query));
    httpd_query_key_value(query, "after", cursor, sizeof(cursor));
    httpd_query_key_value(query, "limit", limit_text, sizeof(limit_text));
    errno = 0; unsigned long long number = strtoull(cursor, &end, 10);
    if (errno || !cursor[0] || *end || cursor[0]=='-' || number>UINT32_MAX) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid cursor");
    uint32_t after = number;
    errno = 0; unsigned long limit = strtoul(limit_text, &end, 10);
    if (errno || !limit_text[0] || *end || limit<1 || limit>OPTICAL_FRAME_BATCH) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid limit");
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
