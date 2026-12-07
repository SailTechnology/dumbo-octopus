#include "optical_eye.h"
#include "ads122c04_protocol.h"
#include "board_i2c.h"
#include "ota_update.h"
#include "esp_heap_caps.h"
#include "pool_sample.h"
#include "power_monitor.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Two ADCs share a fixed 1 ms ring. Each visit reads the previous single
 * shot, then submits WREG + repeated-START + START/SYNC in one driver call.
 * The diagnostic build uses the hardware data counter without wire CRC.
 * The remaining interval is lent to one register audit or one INA read. */
#define EYE_IO_TIMEOUT_MS 50
#define EYE_READY_TIMEOUT_US 25000
#define EYE_RETRY_US 2000000
#define EYE_CAPTURE_US 3000000
#define EYE_CAPTURE_MIN_FRAMES 64
/* TI Table 12: 1065 clocks at 2.048 MHz, <=542 us at -4% clock.
 * Counter, not this nominal wait, decides whether a result is new. */
#define EYE_CONVERSION_WAIT_US 550
/* RDATA latches only after address + command clocks (at least 40 us at
 * 400 kHz). This is a service deadline, never a sample timestamp. */
#define EYE_RDATA_LEAD_US 40
#define EYE_RDATA_EARLY_PROBE_US 480
#define EYE_COUNTER_RETRY_US 250
#define EYE_SCHEDULER_IDLE_US 20000
#define EYE_AUX_BORROW_US 225
#define EYE_AUX_LATE_LIMIT_US 25
#define EYE_AUX_REFILL_US 5500

static const char *TAG = "optical_eye";
static const char *keys[] = {"eye44_v1", "eye45_v1"};
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static optical_snapshot_t s_snapshot;
static optical_frame_t *s_frames;
static uint32_t s_frame_capacity;
static uint32_t s_frame_seq, s_command_seq;
static QueueHandle_t s_commands;
static esp_timer_handle_t s_wake_timer;
static TaskHandle_t s_sampler_task;
static bool s_ota_paused;
static unsigned s_audit_eye;
static int64_t s_last_borrow_us;

typedef struct {
    i2c_master_dev_handle_t device;
    optical_eye_status_t status;
    optical_frame_t pending_frame; /* Published only after a complete sweep. */
    optical_point_t points[OPTICAL_POINTS_MAX];
    uint8_t counter;
    bool counter_valid, mux_checked, conservative_wait;
    unsigned audit_mask;
    uint32_t audit_budget_us;
    bool waiting;
    unsigned channel, received_mask;
    int64_t next_us, slot_us, started_us;
    int64_t retry_us, rate_us, verify_us, capture_start_us;
    uint32_t rate_frames;
    const char *io_stage;
    int io_channel, io_register;
    double mean[6], m2[6], x_deg, y_deg;
} eye_context_t;
static eye_context_t s_eyes[OPTICAL_EYE_COUNT];

static unsigned channel_period(const eye_context_t *e)
{
    return e->status.i2c_hz<=OPTICAL_EYE_I2C_SAFE_HZ ?
        4*OPTICAL_EYE_CHANNEL_PERIOD_US : OPTICAL_EYE_CHANNEL_PERIOD_US;
}

static unsigned eye_phase(const eye_context_t *e)
{
    /* Leave a single useful idle interval at the end of the pair. */
    return e->pending_frame.eye * channel_period(e)*2/5;
}

static void align_slot(eye_context_t *e, int64_t now)
{
    unsigned period=channel_period(e);
    int64_t slot=now/period*period+eye_phase(e);
    e->slot_us=e->next_us=slot>now ? slot : slot+period;
}

void optical_eye_get(optical_snapshot_t *out)
{
    portENTER_CRITICAL(&s_lock); *out = s_snapshot; portEXIT_CRITICAL(&s_lock);
}

uint32_t optical_eye_boot_id(void)
{
    portENTER_CRITICAL(&s_lock);
    uint32_t id = s_snapshot.boot_id;
    portEXIT_CRITICAL(&s_lock);
    return id;
}

/* Copy whole rows under short locks. Holding a cross-core critical section
 * across an 8 KiB PSRAM copy would block the sampler and I2C interrupts. */
size_t optical_eye_frames(uint32_t after, optical_frame_t *out, size_t limit,
                          uint32_t *oldest, uint32_t *latest, uint32_t *lost)
{
    if (limit > OPTICAL_FRAME_BATCH) limit = OPTICAL_FRAME_BATCH;
    portENTER_CRITICAL(&s_lock);
    *latest = s_frame_seq;
    *oldest = s_frame_seq ? (s_frame_seq > s_frame_capacity ? s_frame_seq - s_frame_capacity + 1 : 1) : 0;
    *lost = *oldest && after < *oldest - 1 ? *oldest - 1 - after : 0;
    portEXIT_CRITICAL(&s_lock);
    if (after >= *latest) return 0;
    uint32_t seq = after < *oldest ? *oldest : after + 1;
    size_t count = 0;
    while (count < limit) {
        portENTER_CRITICAL(&s_lock);
        uint32_t oldest_now = s_frame_seq > s_frame_capacity ? s_frame_seq - s_frame_capacity + 1 : 1;
        if (seq < oldest_now) {
            if (count) { portEXIT_CRITICAL(&s_lock); break; }
            seq = *oldest = oldest_now;
            *latest = s_frame_seq;
            *lost = seq - 1 - after;
        }
        out[count++] = s_frames[(seq-1) % s_frame_capacity];
        portEXIT_CRITICAL(&s_lock);
        if (seq++ == *latest) break;
    }
    return count;
}

esp_err_t optical_eye_command(optical_command_t *command)
{
    if (!command || command->eye >= OPTICAL_EYE_COUNT || command->kind < EYE_DARK || command->kind > EYE_RESCAN ||
        !isfinite(command->x_deg) || !isfinite(command->y_deg) || fabs(command->x_deg) > 60 || fabs(command->y_deg) > 60)
        return ESP_ERR_INVALID_ARG;
    if (!s_commands || ota_update_is_busy()) return ESP_ERR_INVALID_STATE;
    /* Called by the one HTTP server task. Queue has bounded backpressure. */
    command->id = ++s_command_seq;
    return xQueueSend(s_commands, command, 0) == pdTRUE ? ESP_OK : ESP_ERR_INVALID_STATE;
}

static esp_err_t record_io(eye_context_t *eye, esp_err_t err, int64_t started)
{
    optical_eye_status_t *s = &eye->status;
    s->last_io_duration_us = esp_timer_get_time() - started;
    ++s->io_calls;
    if (err == ESP_OK) {
        if (s->last_io_duration_us > 10000) ++s->io_success_over_10ms;
        if (s->last_io_duration_us > s->io_success_max_us) {
            s->io_success_max_us = s->last_io_duration_us;
            s->io_slowest_stage = eye->io_stage;
            s->io_slowest_channel = eye->io_channel;
        }
    }
    return err;
}

static esp_err_t send_command(eye_context_t *eye, uint8_t command)
{
    eye->io_stage = command == ADS122_RESET ? "reset" : "start";
    eye->io_register = -1;
    int64_t started = esp_timer_get_time();
    esp_err_t err = board_i2c_transmit(eye->device, eye->status.address, &command, 1, EYE_IO_TIMEOUT_MS);
    return record_io(eye, err, started);
}

static esp_err_t write_register(eye_context_t *eye, unsigned reg, uint8_t value)
{
    eye->io_stage = "write_register"; eye->io_register = (int)reg;
    const uint8_t data[] = {ADS122_WREG(reg), value};
    int64_t started = esp_timer_get_time();
    esp_err_t err = board_i2c_transmit(eye->device, eye->status.address, data, sizeof(data), EYE_IO_TIMEOUT_MS);
    return record_io(eye, err, started);
}

static esp_err_t read_register(eye_context_t *eye, unsigned reg, uint8_t *value)
{
    eye->io_stage = "read_register"; eye->io_register = (int)reg;
    uint8_t command = ADS122_RREG(reg), data[ADS122_RREG_BYTES];
    int64_t started = esp_timer_get_time();
    esp_err_t err = board_i2c_transmit_receive(eye->device, eye->status.address, &command, 1, data, sizeof(data), EYE_IO_TIMEOUT_MS);
    record_io(eye, err, started);
    if (err != ESP_OK) return err;
#if ADS122_CRC_ENABLED
    if (!ads122_crc_ok(data, 1)) { ++eye->status.crc_errors; return ESP_ERR_INVALID_CRC; }
#endif
    *value = data[0]; return ESP_OK;
}

static esp_err_t verify_registers(eye_context_t *eye, unsigned ch)
{
    const uint8_t expected[] = {ADS122_REG0(ch), ADS122_REG1, ADS122_REG2, ADS122_REG3};
    for (unsigned r = 0; r < 4; ++r) {
        uint8_t actual;
        esp_err_t err = read_register(eye, r, &actual);
        if (err != ESP_OK) return err;
        eye->status.registers[r] = actual;
        if ((r == 2 ? actual & 0x7f : actual) != expected[r]) return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

static void capture_abort(eye_context_t *eye, const char *reason)
{
    if (eye->status.capture_kind) { eye->status.capture_kind = 0; eye->status.message = reason; }
}

static void fault(eye_context_t *eye, esp_err_t err)
{
    eye->waiting = false; eye->channel = eye->received_mask = 0;
    align_slot(eye,esp_timer_get_time());
    eye->status.last_fault_us = esp_timer_get_time();
    eye->status.last_fault_error = err;
    eye->status.last_fault_stage = eye->io_stage;
    eye->status.last_fault_channel = eye->io_channel;
    eye->status.last_fault_register = eye->io_register;
    if(pool_sample_live())pool_sample_eye_io(eye->pending_frame.eye,eye->status.last_fault_us,err,
            eye->io_stage,eye->io_channel,eye->io_register);
    if (err == BOARD_I2C_ERR_BUSY) {
        /* No transfer occurred. Discard this sweep without slowing or resetting
         * the ADC. A pending conversion may have completed during the wait. */
        ++eye->status.bus_wait_timeouts;
        eye->status.last_error = err;
        eye->counter_valid = false;
        if (eye->next_us < eye->started_us + EYE_CONVERSION_WAIT_US)
            eye->next_us = eye->started_us + EYE_CONVERSION_WAIT_US;
        capture_abort(eye, "capture_failed_bus_wait");
        return;
    }
    eye->status.online = false; eye->status.last_error = err;
    eye->status.frame_hz = 0;
    eye->counter_valid = false;
    if (err == ESP_ERR_TIMEOUT) {
        ++eye->status.timeouts;
        if (eye->io_stage && !strcmp(eye->io_stage, "wait_counter")) ++eye->status.conversion_timeouts;
        else ++eye->status.i2c_timeouts;
    }
    else if (err != ESP_ERR_INVALID_CRC && err != ESP_ERR_INVALID_RESPONSE) ++eye->status.io_errors;
    if (eye->status.i2c_target_hz > OPTICAL_EYE_I2C_SAFE_HZ &&
        !(err == ESP_ERR_TIMEOUT && eye->io_stage && !strcmp(eye->io_stage, "wait_counter"))) {
        eye->status.i2c_target_hz = OPTICAL_EYE_I2C_SAFE_HZ;
        ++eye->status.i2c_fallbacks;
    }
    capture_abort(eye, "capture_failed_connection");
    eye->retry_us = esp_timer_get_time() + EYE_RETRY_US;
    ESP_LOGI(TAG, "0x%02x fault=%s stage=%s ch=%d reg=%d; retry in 2s",
             eye->status.address, esp_err_to_name(err), eye->io_stage ? eye->io_stage : "unknown",
             eye->io_channel, eye->io_register);
}

static esp_err_t configure_eye_bus(eye_context_t *eye)
{
    if (eye->device && eye->status.i2c_hz == eye->status.i2c_target_hz) return ESP_OK;
    /* The sampler is the sole owner of this handle; the completed transfer is
     * no longer using it. IDF serializes remove/add with other device traffic.
     * Allocation failure leaves a null handle which the reconnect loop retries. */
    if (eye->device) {
        esp_err_t err = board_i2c_remove_device(eye->device,eye->status.address);
        if (err != ESP_OK) return err;
        eye->device = NULL;
        eye->status.i2c_hz = 0;
    }
    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = eye->status.address,
        .scl_speed_hz = eye->status.i2c_target_hz,
    };
    esp_err_t err = board_i2c_add_device(&config, &eye->device);
    if (err == ESP_OK) eye->status.i2c_hz = eye->status.i2c_target_hz;
    return err;
}

static void connect_eye(eye_context_t *eye)
{
    esp_err_t err = configure_eye_bus(eye);
    if (err != ESP_OK) {
        eye->status.last_error = err;
        eye->retry_us = esp_timer_get_time() + EYE_RETRY_US;
        return;
    }
    eye->io_channel = eye->io_register = -1; eye->io_stage = "probe";
    err = board_i2c_probe(eye->status.address, EYE_IO_TIMEOUT_MS);
    if (err != ESP_OK) {
        eye->status.last_error = err;
        eye->retry_us = esp_timer_get_time() + EYE_RETRY_US;
        return;
    }
    /* Device-specific RESET; never reset the INA devices sharing the bus. */
    err = send_command(eye, ADS122_RESET);
    if (err == ESP_OK) err = write_register(eye, 0, ADS122_REG0(0));
    if (err == ESP_OK) err = write_register(eye, 1, ADS122_REG1);
    if (err == ESP_OK) err = write_register(eye, 3, ADS122_REG3);
    if (err == ESP_OK) err = write_register(eye, 2, ADS122_REG2);
    if (err == ESP_OK) err = verify_registers(eye, 0);
    if (err != ESP_OK) { fault(eye, err); return; }
    eye->counter = 0; eye->counter_valid = true;
    eye->audit_mask = 0x0f; eye->mux_checked = false; eye->audit_budget_us = 190;
    eye->waiting = false; eye->channel = eye->received_mask = 0;
    align_slot(eye,esp_timer_get_time());
    eye->status.online = true; eye->status.last_error = ESP_OK;
    if (!strcmp(eye->status.message, "ready") || !strcmp(eye->status.message, "rescan")) eye->status.message = "connected";
    eye->rate_us = eye->verify_us = esp_timer_get_time(); eye->rate_frames = eye->status.frames;
    ++eye->status.reconnects;
    ESP_LOGI(TAG, "ADS122C04 response at 0x%02x; I2C=%lu Hz, ADC counter=%s, CRC=%s, nominal AVDD 2.8 V",
             eye->status.address, (unsigned long)eye->status.i2c_hz,
             "enabled", ADS122_CRC_ENABLED ? "enabled" : "disabled");
}

static esp_err_t load_calibration(eye_context_t *eye, unsigned index)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("optical_cal", NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    optical_calibration_t candidate;
    size_t size = sizeof(candidate);
    err = nvs_get_blob(handle, keys[index], &candidate, &size);
    nvs_close(handle);
    if (err == ESP_OK && (size != sizeof(candidate) || !optical_calibration_valid(&candidate))) err = ESP_ERR_INVALID_RESPONSE;
    if (err == ESP_OK) {
        eye->status.calibration = candidate; eye->status.saved = true; eye->status.dirty = false;
        eye->status.point_count = 0;
    }
    return err;
}

static esp_err_t save_calibration(eye_context_t *eye, unsigned index)
{
    if (!(eye->status.calibration.flags & OPTICAL_DARK_VALID) || !optical_calibration_valid(&eye->status.calibration)) return ESP_ERR_INVALID_STATE;
    nvs_handle_t handle;
    esp_err_t err = nvs_open("optical_cal", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(handle, keys[index], &eye->status.calibration, sizeof(eye->status.calibration));
    if (err == ESP_OK) err = nvs_commit(handle);
    /* Read-back before reporting persistence. */
    optical_calibration_t readback;
    size_t size = sizeof(readback);
    if (err == ESP_OK) err = nvs_get_blob(handle, keys[index], &readback, &size);
    if (err == ESP_OK && (size != sizeof(readback) || memcmp(&readback, &eye->status.calibration, sizeof(readback)))) err = ESP_ERR_INVALID_RESPONSE;
    nvs_close(handle);
    if (err == ESP_OK) { eye->status.saved = true; eye->status.dirty = false; }
    return err;
}

static void process_command(const optical_command_t *cmd)
{
    eye_context_t *eye = &s_eyes[cmd->eye];
    optical_eye_status_t *s = &eye->status;
    s->command_id = cmd->id;
    if (ota_update_is_busy()) { s->message = "ota_busy"; return; }
    if (cmd->kind == EYE_CANCEL) { s->capture_kind = 0; s->message = "cancelled"; return; }
    if (s->capture_kind) { s->message = "capture_busy"; return; }
    switch (cmd->kind) {
    case EYE_DARK: case EYE_FLAT: case EYE_POINT:
        if (!s->online || !s->updated_us || esp_timer_get_time()-s->updated_us > 250000) { s->message = "eye_offline"; break; }
        if (cmd->kind != EYE_DARK && !(s->calibration.flags & OPTICAL_DARK_VALID)) { s->message = "need_dark"; break; }
        if (cmd->kind == EYE_POINT && s->point_count >= OPTICAL_POINTS_MAX) { s->message = "points_full"; break; }
        memset(eye->mean, 0, sizeof(eye->mean)); memset(eye->m2, 0, sizeof(eye->m2));
        s->capture_kind = cmd->kind; s->capture_count = 0; s->capture_seconds = 0;
        eye->capture_start_us = esp_timer_get_time(); eye->x_deg = cmd->x_deg; eye->y_deg = cmd->y_deg;
        s->message = "capturing"; break;
    case EYE_FIT:
        if (optical_calibrate_angles(&s->calibration, eye->points, s->point_count)) { s->dirty = true; s->message = "fit_ok"; }
        else s->message = "fit_failed";
        break;
    case EYE_POINTS_CLEAR: s->point_count = 0; s->message = "points_cleared"; break;
    case EYE_SAVE:
        s->nvs_error = save_calibration(eye, cmd->eye);
        s->message = s->nvs_error == ESP_OK ? "saved" : "save_failed"; break;
    case EYE_RELOAD:
        s->nvs_error = load_calibration(eye, cmd->eye);
        s->message = s->nvs_error == ESP_OK ? "loaded" : "load_failed"; break;
    case EYE_RESET:
        optical_calibration_default(&s->calibration); s->point_count = 0; s->dirty = true;
        s->message = "working_reset"; break;
    case EYE_RESCAN:
        s->online = false;
        eye->retry_us = 0; s->message = "rescan"; break;
    default: break;
    }
}

static void capture_frame(eye_context_t *eye, const optical_measurement_t *m)
{
    optical_eye_status_t *s = &eye->status;
    if (!s->capture_kind) return;
    /* Reject mixed frames straddling the user's click / lamp change. */
    if (s->frame.read_us[0] < eye->capture_start_us + 300000) return;
    if (m->near_rail || (s->capture_kind == EYE_POINT && !m->light_valid)) { capture_abort(eye, "capture_failed_signal"); return; }
    double sample[6]; memcpy(sample, m->voltage, sizeof(m->voltage)); sample[4] = m->u; sample[5] = m->v;
    unsigned count = ++s->capture_count;
    for (int i=0; i<6; ++i) {
        double d = sample[i]-eye->mean[i]; eye->mean[i] += d/count; eye->m2[i] += d*(sample[i]-eye->mean[i]);
    }
    s->capture_seconds = (s->updated_us-eye->capture_start_us-300000)*1e-6;
    if (s->capture_seconds < EYE_CAPTURE_US*1e-6) return;
    if (count < EYE_CAPTURE_MIN_FRAMES) { capture_abort(eye, "capture_failed_rate"); return; }
    double sd[6]; for (int i=0; i<6; ++i) sd[i] = sqrt(fmax(0,eye->m2[i]/(count-1)));
    bool ok = false;
    optical_command_kind_t kind = s->capture_kind;
    if (kind == EYE_DARK) ok = optical_calibrate_dark(&s->calibration, eye->mean, sd);
    else if (kind == EYE_FLAT) ok = optical_calibrate_flat(&s->calibration, eye->mean, sd);
    else {
        ok = sd[4] <= .01 && sd[5] <= .01;
        for (int q=0; q<4; ++q) ok &= sd[q] <= fmax(.005, .05*fabs(s->calibration.dark[q]-eye->mean[q]));
        if (ok) eye->points[s->point_count++] = (optical_point_t){eye->mean[4], eye->mean[5], eye->x_deg, eye->y_deg};
    }
    if (ok && kind != EYE_POINT) {
        s->point_count = 0; s->dirty = true;
    }
    s->message = !ok ? "capture_failed_stability" : kind == EYE_DARK ? "dark_ok" : kind == EYE_FLAT ? "flat_ok" : "point_ok";
    s->capture_kind = 0;
}

static esp_err_t start_channel(eye_context_t *eye, unsigned ch, int64_t *started)
{
    eye->io_channel = (int)ch; eye->io_register = 0; eye->io_stage = "mux_start_pair";
    const uint8_t mux[] = {ADS122_WREG(0), ADS122_REG0(ch)};
    const uint8_t start = ADS122_START;
    int64_t before = esp_timer_get_time();
    esp_err_t err = board_i2c_transmit_pair(eye->device, eye->status.address,
        mux, sizeof(mux), &start, 1, EYE_IO_TIMEOUT_MS);
    *started = esp_timer_get_time();
    return record_io(eye, err, before);
}

static esp_err_t read_data(eye_context_t *eye, uint8_t data[ADS122_RDATA_BYTES], int64_t *read_us)
{
    uint8_t command = ADS122_RDATA;
    eye->io_stage = "read_data"; eye->io_register = -1;
    int64_t io_started = esp_timer_get_time();
    esp_err_t err = board_i2c_transmit_receive(eye->device, eye->status.address, &command, 1, data, ADS122_RDATA_BYTES, EYE_IO_TIMEOUT_MS);
    *read_us = esp_timer_get_time();
    record_io(eye, err, io_started);
    if (err != ESP_OK) return err;
#if ADS122_CRC_ENABLED
    if (!ads122_crc_ok(data, 4)) { ++eye->status.crc_errors; return ESP_ERR_INVALID_CRC; }
#endif
    return ESP_OK;
}

static esp_err_t read_channel(eye_context_t *eye, unsigned ch, int64_t started, bool *ready)
{
    *ready = false;
    eye->io_channel = (int)ch;
    uint8_t data[ADS122_RDATA_BYTES]; int64_t read_us;
    esp_err_t err = read_data(eye, data, &read_us);
    if (err != ESP_OK) return err;
    if (!eye->counter_valid) return ESP_ERR_INVALID_STATE;
    uint8_t delta = (uint8_t)(data[0]-eye->counter);
    if (!delta) {
        /* RDATA can latch the previous conversion. Never relabel it with the
         * current MUX or advance the channel. TI section 8.5.4 allows this. */
        ++eye->status.not_ready_reads;
        eye->conservative_wait = true;
        if (read_us-started >= EYE_READY_TIMEOUT_US) {
            eye->io_stage = "wait_counter"; return ESP_ERR_TIMEOUT;
        }
        return ESP_OK;
    }
    if (delta != 1) { ++eye->status.sequence_errors; return ESP_ERR_INVALID_RESPONSE; }
    eye->counter = data[0]; eye->counter_valid = true;
    eye->pending_frame.raw[ch] = ads122_signed24(data+1);
    eye->pending_frame.counter[ch] = data[0]; eye->pending_frame.read_us[ch] = read_us;
    *ready = true;
    return ESP_OK;
}

static void publish(void)
{
    portENTER_CRITICAL(&s_lock);
    s_snapshot.paused = s_ota_paused;
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) s_snapshot.eyes[i] = s_eyes[i].status;
    portEXIT_CRITICAL(&s_lock);
}

static void publish_eye(const eye_context_t *e)
{
    portENTER_CRITICAL(&s_lock);
    s_snapshot.eyes[e->pending_frame.eye] = e->status;
    portEXIT_CRITICAL(&s_lock);
}

static void finish_frame(eye_context_t *e)
{
    optical_eye_status_t *s = &e->status;
    if (e->received_mask != 0x0f) return;
    /* Do not publish the startup sweep until all four MUX positions have
     * been audited. Later audits are distributed, not a blocking burst. */
    if (!e->mux_checked) { ++s->dropped_sweeps; return; }
    s->last_error = ESP_OK;
    if (s->updated_us && e->pending_frame.read_us[3]-s->updated_us > 5 * OPTICAL_EYE_CHANNEL_PERIOD_US)
        ++s->frame_overruns;
    s->frame = e->pending_frame;
    s->updated_us = s->frame.read_us[3]; ++s->frames;
    s->channel_skew_ms = (s->frame.read_us[3]-s->frame.read_us[0])*.001;
    if (s->updated_us-e->rate_us >= 1000000) {
        s->frame_hz = (s->frames-e->rate_frames)*1e6/(s->updated_us-e->rate_us);
        e->rate_frames = s->frames; e->rate_us = s->updated_us;
    }
    portENTER_CRITICAL(&s_lock);
    s->frame.seq = ++s_frame_seq;
    s_frames[(s_frame_seq-1)%s_frame_capacity] = s->frame;
    portEXIT_CRITICAL(&s_lock);
    if (pool_sample_live()) pool_sample_eye(&s->frame,&s->calibration);
    if (s->capture_kind) {
        if (s->channel_skew_ms > 100) capture_abort(e, "capture_failed_rate");
        else {
            optical_measurement_t measurement;
            optical_measure(&s->calibration, s->frame.raw, &measurement);
            capture_frame(e, &measurement);
        }
    }
}

static void next_slot(eye_context_t *e)
{
    e->slot_us += channel_period(e);
    e->next_us = e->slot_us;
    /* On a late ring only, try RDATA a little earlier. The ADC latches a
     * complete result, and a repeat counter never advances the MUX. One
     * repeat selects the worst-case guard for this eye until reboot. */
    unsigned guard = e->conservative_wait ?
        EYE_CONVERSION_WAIT_US - EYE_RDATA_LEAD_US : EYE_RDATA_EARLY_PROBE_US;
    int64_t ready = e->started_us + guard;
    if (e->next_us < ready) e->next_us = ready;
}

static void service_eye(eye_context_t *e)
{
    esp_err_t err;
    int64_t now = esp_timer_get_time(), late = now-e->slot_us;
    if (late > e->status.max_start_late_us) e->status.max_start_late_us = late;
    unsigned period = channel_period(e);
    if (late >= period) {
        uint32_t missed = (uint32_t)(late/period);
        e->status.missed_channel_slots += missed;
        e->slot_us += (int64_t)missed*period;
    }
    if (!e->waiting) {
        if (!e->counter_valid) {
            /* Discard any in-flight pre-pause sample; use only its counter. */
            uint8_t data[6]; int64_t read_us;
            e->io_channel = -1;
            err = read_data(e, data, &read_us);
            if (err != ESP_OK) goto failed;
            e->counter = data[0]; e->counter_valid = true;
        }
        e->channel = e->received_mask = 0;
        err = start_channel(e, 0, &e->started_us);
        if (err != ESP_OK) goto failed;
        e->waiting = true; next_slot(e); return;
    }
    bool ready;
    err = read_channel(e, e->channel, e->started_us, &ready);
    if (err != ESP_OK) goto failed;
    if (!ready) {
        /* Do not change the MUX or issue START after a repeated counter. */
        e->next_us = esp_timer_get_time() + EYE_COUNTER_RETRY_US;
        return;
    }
    e->received_mask |= 1U << e->channel;
    unsigned next_ch = (e->channel + 1) % 4;
    err = start_channel(e, next_ch, &e->started_us);
    if (err != ESP_OK) goto failed;
    e->channel = next_ch;
    if (!next_ch) {
        finish_frame(e); e->received_mask = 0; publish_eye(e);
    }
    next_slot(e);
    return;
failed:
    ++e->status.dropped_sweeps; fault(e, err); publish_eye(e);
}

static bool audit_step(int64_t deadline)
{
    for (unsigned n=0; n<OPTICAL_EYE_COUNT; ++n) {
        unsigned i=(s_audit_eye+n)%OPTICAL_EYE_COUNT;
        eye_context_t *e=&s_eyes[i];
        if (!e->status.online || !e->waiting) continue;
        int64_t now=esp_timer_get_time();
        if (!e->audit_mask && now-e->verify_us >= 1000000) e->audit_mask=0x7f;
        unsigned bit=e->channel, reg=0;
        if (!(e->audit_mask & (1U<<bit))) {
            for (bit=4; bit<7 && !(e->audit_mask & (1U<<bit)); ++bit) {}
            if (bit==7) continue;
            reg=bit-3;
        }
        /* A persistent overload must not suppress configuration checks forever.
         * Forced checks after 2 s can visibly miss slots; never hide that cost. */
        if (deadline-now < e->audit_budget_us && now-e->verify_us < 2000000) {
            ++e->status.audit_deferrals; continue;
        }
        uint8_t value=0;
        e->io_channel=(int)e->channel;
        esp_err_t err=read_register(e,reg,&value);
        uint32_t elapsed=(uint32_t)(esp_timer_get_time()-now);
        if (err==ESP_OK && elapsed+20>e->audit_budget_us) e->audit_budget_us=elapsed+20;
        const uint8_t expected[]={ADS122_REG0(e->channel),ADS122_REG1,ADS122_REG2,ADS122_REG3};
        if (err==ESP_OK && (reg==2 ? value&0x7f : value)!=expected[reg]) err=ESP_ERR_INVALID_RESPONSE;
        if (err!=ESP_OK) { ++e->status.dropped_sweeps; fault(e,err); }
        else {
            e->status.registers[reg]=value; ++e->status.register_audits;
            e->audit_mask &= ~(1U<<bit);
            if (!e->audit_mask) { e->verify_us=esp_timer_get_time(); e->mux_checked=true; }
        }
        s_audit_eye=(i+1)%OPTICAL_EYE_COUNT; publish_eye(e); return true;
    }
    return false;
}

/* One event per call keeps the two converters independent and is also the
 * offline test seam. Conversion waiting never owns I2C or spins the CPU. */
static int64_t scheduler_step(void)
{
    optical_command_t command;
    if (xQueueReceive(s_commands, &command, 0) == pdTRUE) { process_command(&command); publish(); }
    if (ota_update_is_busy()) {
        if (!s_ota_paused) for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
            eye_context_t *e = &s_eyes[i];
            if (e->waiting || e->received_mask) ++e->status.dropped_sweeps;
            e->waiting = false; e->channel = e->received_mask = 0;
            e->counter_valid = e->mux_checked = false; e->audit_mask = 0x0f;
            e->status.frame_hz = 0;
            if (e->status.online) e->status.last_error = ESP_ERR_INVALID_STATE;
            capture_abort(e, "ota_busy");
        }
        s_ota_paused = true; publish();
        bool powered = power_monitor_bus_step(esp_timer_get_time()+1000);
        return esp_timer_get_time() + (powered ? 1000 : EYE_SCHEDULER_IDLE_US);
    }
    if (s_ota_paused) {
        for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
            eye_context_t *e = &s_eyes[i];
            align_slot(e,esp_timer_get_time());
            if (e->next_us < e->started_us + EYE_CONVERSION_WAIT_US)
                e->next_us = e->started_us + EYE_CONVERSION_WAIT_US;
        }
        s_ota_paused = false;
        publish();
    }
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
        eye_context_t *e = &s_eyes[i];
        if (!e->status.online && esp_timer_get_time() >= e->retry_us) { connect_eye(e); publish(); }
    }
    eye_context_t *next = NULL;
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i)
        if (s_eyes[i].status.online && (!next || s_eyes[i].next_us < next->next_us)) next = &s_eyes[i];
    if (next && next->next_us <= esp_timer_get_time()) service_eye(next);
    int64_t wake = esp_timer_get_time() + EYE_SCHEDULER_IDLE_US;
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
        int64_t due = s_eyes[i].status.online ? s_eyes[i].next_us : s_eyes[i].retry_us;
        if (due < wake) wake = due;
    }
    /* Sparse auxiliary reads may shift the next service by a bounded amount.
     * Keep later slots on the same epoch, with real ADC readiness as a floor. */
    int64_t now = esp_timer_get_time();
    bool borrow = wake+EYE_AUX_LATE_LIMIT_US>=now && now-s_last_borrow_us>=EYE_AUX_REFILL_US;
    int64_t aux_deadline = borrow ? wake+EYE_AUX_BORROW_US : wake;
    bool serviced = power_monitor_bus_step(aux_deadline);
    if (!serviced) serviced = audit_step(aux_deadline);
    if (serviced) {
        int64_t done=esp_timer_get_time();
        if (done>wake) s_last_borrow_us=done;
        if (wake-done>1000) wake=done+1000;
    }
    return wake;
}

static void sampler_wake(void *unused)
{
    (void)unused;
    if (s_sampler_task) xTaskNotifyGive(s_sampler_task);
}

static void sampler_wait(int64_t deadline)
{
    if (deadline <= esp_timer_get_time()) return;
    (void)esp_timer_stop(s_wake_timer);
    (void)ulTaskNotifyTake(pdTRUE, 0);
    int64_t delay = deadline-esp_timer_get_time();
    if (delay <= 0) return;
    if (esp_timer_start_once(s_wake_timer, (uint64_t)delay) == ESP_OK)
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    else vTaskDelay(1); /* A timer error reduces real throughput, never fakes samples. */
}

static void optical_task(void *unused)
{
    (void)unused;
    s_sampler_task = xTaskGetCurrentTaskHandle();
    while (true) sampler_wait(scheduler_step());
}

esp_err_t optical_eye_start(void)
{
    if (s_commands) return ESP_ERR_INVALID_STATE;
    if (!board_i2c_bus()) return ESP_ERR_INVALID_STATE;
    s_frame_capacity = OPTICAL_FRAME_CAPACITY;
    s_frames = heap_caps_calloc(s_frame_capacity, sizeof(*s_frames), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_frames) {
        s_frame_capacity = OPTICAL_FRAME_INTERNAL_CAPACITY;
        s_frames = calloc(s_frame_capacity, sizeof(*s_frames));
    }
    if (!s_frames) return ESP_ERR_NO_MEM;
    s_commands = xQueueCreate(1, sizeof(optical_command_t));
    if (!s_commands) { free(s_frames); s_frames = NULL; return ESP_ERR_NO_MEM; }
    const esp_timer_create_args_t timer = {.callback = sampler_wake, .name = "eye_sample"};
    esp_err_t timer_error = esp_timer_create(&timer, &s_wake_timer);
    if (timer_error != ESP_OK) {
        vQueueDelete(s_commands); s_commands = NULL; free(s_frames); s_frames = NULL;
        return timer_error;
    }
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
        eye_context_t *eye = &s_eyes[i];
        eye->status.address = 0x44+i; eye->status.frame.eye = i;
        eye->pending_frame.eye = i;
        eye->status.last_error = ESP_ERR_NOT_FOUND; eye->status.message = "ready";
        eye->status.last_fault_channel = eye->status.last_fault_register = -1;
        optical_calibration_default(&eye->status.calibration);
        eye->status.nvs_error = load_calibration(eye, i);
        eye->status.i2c_target_hz = OPTICAL_EYE_I2C_FAST_HZ;
        esp_err_t err = configure_eye_bus(eye);
        if (err != ESP_OK) eye->status.last_error = err;
    }
    s_snapshot.boot_id = esp_random();
    s_snapshot.frame_capacity = s_frame_capacity;
    publish();
    if (xTaskCreatePinnedToCore(optical_task, "optical_eye", 8192, NULL, 5, NULL, 0) != pdPASS) {
        for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) if (s_eyes[i].device) { board_i2c_remove_device(s_eyes[i].device,s_eyes[i].status.address); s_eyes[i].device = NULL; }
        esp_timer_delete(s_wake_timer); s_wake_timer = NULL;
        vQueueDelete(s_commands); s_commands = NULL; free(s_frames); s_frames = NULL;
        return ESP_ERR_NO_MEM;
    }
    portENTER_CRITICAL(&s_lock); s_snapshot.started = true; portEXIT_CRITICAL(&s_lock);
    return ESP_OK; /* Unplugged optional eyes do not fail IMU/OTA startup. */
}
