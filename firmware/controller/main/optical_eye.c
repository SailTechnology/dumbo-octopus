#include "optical_eye.h"
#include "ads122c04_protocol.h"
#include "board_i2c.h"
#include "eye_clock.h"
#include "ota_update.h"
#include "esp_heap_caps.h"
#include "navigation.h"
#include "pool_sample.h"
#include "optical_link.h"
#include "power_monitor.h"
#include "sample_timer.h"
#include "servo_test.h"
#include "driver/gptimer.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "freertos/queue.h"
#include "cpu_load.h"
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
#define EYE_COUNTER_RETRY_US 250
#define EYE_SCHEDULER_IDLE_US 20000
#define EYE_AUX_BORROW_US 225
#define EYE_AUX_LATE_LIMIT_US 25
#define EYE_AUX_REFILL_US 5500
#define EYE_TASK_PRIORITY 5
#define EYE_DIRECT_PRIORITY 9
#define EYE_DIRECT_BUSY_LIMIT_US 2400
#define EYE_DIRECT_SPIN_MAX_US 350
#define EYE_DIRECT_YIELD_US 70
#define EYE_DIRECT_CATCHUP_US 3000

static const char *TAG = "optical_eye";
static const char *keys[] = {"eye44_v1", "eye45_v1"};
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static optical_snapshot_t s_snapshot;
static optical_frame_t *s_frames;
static uint32_t s_frame_capacity;
static uint32_t s_frame_seq, s_command_seq;
static QueueHandle_t s_commands;
static sample_timer_t s_wake_timer;
static gptimer_handle_t s_direct_timer;
static bool s_direct_alarm_failed;
static bool s_ota_paused;
static bool s_direct_enabled;
static bool s_direct_timer_wait;
static bool s_direct_irq_wait;
static bool s_paced;
static uint32_t s_paced_missed[2];
static int64_t s_direct_busy_since;
static int64_t s_direct_check_due;
static bool s_check_power, s_check_imu;
static uint32_t s_sampler_command_id, s_direct_fallbacks;
static const char *s_sampler_result = "standard";
static unsigned s_audit_eye;
static int64_t s_last_borrow_us;
/* Owned by this worker only. A nonzero generation includes ADC restoration;
 * a frozen record cannot release its arena until restoration is acknowledged. */
static uint32_t s_link_generation;
static uint8_t s_link_eye, s_link_channel, s_link_counter, s_link_audit;
static bool s_link_touched, s_link_running;
static int64_t s_link_next_us, s_link_last_us, s_link_audit_us, s_link_publish_us;

typedef struct {
    i2c_master_dev_handle_t device;
    optical_eye_status_t status;
    optical_frame_t pending_frame; /* Published only after a complete sweep. */
    optical_point_t points[OPTICAL_POINTS_MAX];
    uint8_t counter;
    bool counter_valid, mux_checked;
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
    unsigned period = channel_period(e);
    /* Give both high-speed visits the same bus margin. The standard path
     * keeps a longer idle interval for slower auxiliary reads. */
    return e->pending_frame.eye * (s_direct_enabled ? period / 2 : period * 2 / 5);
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
    if (limit > OPTICAL_FRAME_BINARY_BATCH) limit = OPTICAL_FRAME_BINARY_BATCH;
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
    if (!command || command->eye >= OPTICAL_EYE_COUNT || command->kind < EYE_DARK || command->kind > EYE_SAMPLER ||
        !isfinite(command->x_deg) || !isfinite(command->y_deg) || fabs(command->x_deg) > 60 || fabs(command->y_deg) > 60)
        return ESP_ERR_INVALID_ARG;
    if (!s_commands || ota_update_is_busy() || optical_link_busy()) return ESP_ERR_INVALID_STATE;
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

static void record_sample_io(optical_io_timing_t *timing, uint32_t elapsed_us)
{
    ++timing->count;
    timing->total_us += elapsed_us;
    if (elapsed_us > timing->max_us) timing->max_us = elapsed_us;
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
    esp_err_t err = s_paced ? eye_clock_aux_read(eye->status.address,command,data,sizeof(data),
                                reg==0 ? (int)eye->channel : -1) : s_direct_enabled ?
        board_i2c_direct_read(eye->status.address, command, data, sizeof(data)) :
        board_i2c_transmit_receive(eye->device, eye->status.address, &command, 1, data, sizeof(data), EYE_IO_TIMEOUT_MS);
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
    if (!s_direct_enabled && eye->status.i2c_target_hz > OPTICAL_EYE_I2C_SAFE_HZ &&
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

static bool IRAM_ATTR direct_alarm(gptimer_handle_t timer,
                                  const gptimer_alarm_event_data_t *event, void *task)
{
    (void)timer;
    (void)event;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &woken);
    return woken == pdTRUE;
}

static esp_err_t start_direct_timer(void)
{
    if (s_direct_timer) return ESP_OK;
    /* Register from the optical worker so this alarm also runs on core 1. */
    const gptimer_config_t config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
        .intr_priority = 2,
    };
    const gptimer_event_callbacks_t callbacks = {.on_alarm = direct_alarm};
    gptimer_handle_t timer;
    esp_err_t err = gptimer_new_timer(&config, &timer);
    if (err != ESP_OK) return err;
    err = gptimer_register_event_callbacks(timer, &callbacks, xTaskGetCurrentTaskHandle());
    if (err == ESP_OK) err = gptimer_enable(timer);
    if (err == ESP_OK) {
        err = gptimer_start(timer);
        if (err != ESP_OK) gptimer_disable(timer);
    }
    if (err == ESP_OK) s_direct_timer = timer;
    else gptimer_del_timer(timer);
    return err;
}

static void set_direct_sampler(bool enabled)
{
    if (!enabled && s_paced) {
        eye_clock_stop();
        s_paced=false;
        const int64_t now=esp_timer_get_time();
        for (unsigned i=0;i<2;++i) {
            eye_context_t *e=&s_eyes[i];
            e->waiting=e->counter_valid=e->mux_checked=false;
            e->channel=e->received_mask=0; e->audit_mask=0x0f;
            align_slot(e,now);
            e->next_us+=channel_period(e); /* Allow the last hardware single shot to finish. */
        }
    }
    s_direct_enabled = enabled;
    if (!enabled) s_direct_timer_wait = false;
    if (!enabled) { (void)board_i2c_optical_irq_wait(false); s_direct_irq_wait = false; }
    s_direct_alarm_failed = false;
    s_direct_busy_since = 0;
    if (enabled) {
        power_snapshot_t power;
        navigation_snapshot_t nav;
        power_monitor_get(&power);
        navigation_get(&nav);
        s_check_power = power.samples != 0;
        s_check_imu = nav.samples != 0 && nav.sensor_ready;
        s_direct_check_due = esp_timer_get_time() + 100000;
    }
    vTaskPrioritySet(NULL, enabled ? EYE_DIRECT_PRIORITY : EYE_TASK_PRIORITY);
}

static const char *direct_load_fault(void)
{
    const int64_t now = esp_timer_get_time();
    if (!s_direct_enabled || now < s_direct_check_due) return NULL;
    s_direct_check_due = now + 100000;
    if (s_check_power) {
        power_snapshot_t power;
        power_monitor_get(&power);
        if (!power_monitor_currently_healthy(&power, esp_timer_get_time() / 1000))
            return "power_stale_standard_restored";
    }
    if (s_check_imu) {
        navigation_snapshot_t nav;
        navigation_get(&nav);
        const uint64_t ms = esp_timer_get_time() / 1000;
        if (!nav.sensor_ready || nav.updated_ms > ms || ms - nav.updated_ms >= 200)
            return "imu_stale_standard_restored";
    }
    servo_test_snapshot_t servo;
    servo_test_get(&servo);
    const uint64_t ms = esp_timer_get_time() / 1000;
    if (servo.ready && (servo.updated_ms > ms || ms - servo.updated_ms >= 20))
        return "servo_heartbeat_stale_standard_restored";
    return NULL;
}

static void sampler_command(const optical_command_t *cmd)
{
    s_sampler_command_id = cmd->id;
    if (!cmd->direct) {
        set_direct_sampler(false);
        s_sampler_result = "standard";
        return;
    }
    if (s_paced && cmd->paced) { s_sampler_result="hardware_clock"; return; }
    if (s_paced) set_direct_sampler(false);
    if (!board_i2c_optical_direct_available() || !ota_update_boot_confirmed() || (pool_sample_live() && !cmd->pool_setup)) {
        s_sampler_result = "unavailable_or_busy";
        return;
    }
    for (unsigned i = 0; i < OPTICAL_EYE_COUNT; ++i) {
        const optical_eye_status_t *s = &s_eyes[i].status;
        if (!s->online || s->i2c_hz != OPTICAL_EYE_I2C_FAST_HZ || s->capture_kind) {
            s_sampler_result = "need_both_eyes_at_400khz";
            return;
        }
        if (cmd->paced && (!s_eyes[i].waiting || !s_eyes[i].counter_valid || !s_eyes[i].mux_checked ||
            !cmd->irq_wait || cmd->timer_wait || ADS122_CRC_ENABLED)) {
            s_sampler_result="need_valid_eye_sequences";
            return;
        }
    }
    if (!s_direct_enabled) {
        if (!cmd->paced && start_direct_timer() != ESP_OK) {
            s_sampler_result = "direct_timer_unavailable";
            return;
        }
        set_direct_sampler(true);
        const int64_t now = esp_timer_get_time();
        for (unsigned i = 0; i < OPTICAL_EYE_COUNT; ++i) {
            eye_context_t *e = &s_eyes[i];
            align_slot(e, now);
            const int64_t ready = e->started_us + EYE_CONVERSION_WAIT_US - EYE_RDATA_LEAD_US;
            if (e->waiting && e->next_us < ready) e->next_us = ready;
        }
    }
    if (board_i2c_optical_irq_wait(cmd->irq_wait) != ESP_OK) {
        set_direct_sampler(false);
        s_sampler_result = "irq_wait_unavailable";
        return;
    }
    s_direct_irq_wait = cmd->irq_wait;
    s_direct_timer_wait = cmd->timer_wait;
    s_sampler_result = "direct";
    if (cmd->paced) {
        uint8_t channel[2],counter[2];
        int64_t ready=0;
        for (unsigned i=0;i<2;++i) {
            channel[i]=s_eyes[i].channel; counter[i]=s_eyes[i].counter;
            if (ready<s_eyes[i].started_us+EYE_CONVERSION_WAIT_US) ready=s_eyes[i].started_us+EYE_CONVERSION_WAIT_US;
        }
        if (eye_clock_start(channel,counter,ready)!=ESP_OK) {
            set_direct_sampler(false);
            s_sampler_result="hardware_clock_unavailable";
            return;
        }
        s_paced_missed[0]=s_paced_missed[1]=0;
        s_paced=true;
        s_sampler_result="hardware_clock";
    }
}

static void process_command(const optical_command_t *cmd)
{
    /* A queued request can predate a concurrent link start. Check again on
     * the sole ADC owner before any calibration/NVS or sampler operation. */
    if (optical_link_busy()) {
        s_eyes[cmd->eye].status.message = "optical_link_busy";
        s_sampler_result = "optical_link_busy";
        return;
    }
    if (cmd->kind == EYE_SAMPLER) {
        if (!ota_update_is_busy()) sampler_command(cmd);
        return;
    }
    if (s_paced) { set_direct_sampler(false); s_sampler_result="command_standard_restored"; }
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

static void wait_for_direct_alarm(int64_t deadline_us)
{
    if (deadline_us <= esp_timer_get_time()) return;
    (void)ulTaskNotifyTake(pdTRUE, 0);
    uint64_t count;
    if (gptimer_get_raw_count(s_direct_timer, &count) == ESP_OK) {
        /* Capture the remaining time after reading the timer. A preemption
         * before that read must not shift the absolute deadline into the future.
         * The clocks are sampled sequentially, so this alarm may be slightly
         * early; scheduler_step still checks the actual sampling deadline. */
        int64_t remaining = deadline_us - esp_timer_get_time();
        if (remaining <= 0) return;
        if (remaining < 8) remaining = 8;
        const gptimer_alarm_config_t alarm = {.alarm_count = count + (uint64_t)remaining};
        if (gptimer_set_alarm_action(s_direct_timer, &alarm) == ESP_OK) {
            /* Also handle preemption while arming. Never wait a tick timeout
             * for an alarm whose service deadline has already passed. */
            if (esp_timer_get_time() >= deadline_us) {
                gptimer_set_alarm_action(s_direct_timer, NULL);
                return;
            }
            uint64_t armed_count;
            if (gptimer_get_raw_count(s_direct_timer, &armed_count) == ESP_OK) {
                if (armed_count >= alarm.alarm_count) {
                    gptimer_set_alarm_action(s_direct_timer, NULL);
                    return;
                }
                if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((remaining + 999) / 1000 + 2))) return;
            }
        }
        gptimer_set_alarm_action(s_direct_timer, NULL);
    }
    /* A missing alarm must return to the standard scheduler. */
    s_direct_alarm_failed = true;
}

static esp_err_t start_channel(eye_context_t *eye, unsigned ch, int64_t *started)
{
    eye->io_channel = (int)ch; eye->io_register = 0; eye->io_stage = "mux_start_pair";
    const uint8_t mux[] = {ADS122_WREG(0), ADS122_REG0(ch)};
    const uint8_t start = ADS122_START;
    int64_t before = esp_timer_get_time();
    esp_err_t err = s_direct_enabled ?
        board_i2c_optical_direct_start_timed(eye->status.address, mux[1], started) :
        board_i2c_transmit_pair(eye->device, eye->status.address,
                                mux, sizeof(mux), &start, 1, EYE_IO_TIMEOUT_MS);
    const int64_t returned = esp_timer_get_time();
    if (!s_direct_enabled) *started = returned;
    if (err == ESP_OK) record_sample_io(&eye->status.mux_start_timing, returned-before);
    return record_io(eye, err, before);
}

static esp_err_t read_data(eye_context_t *eye, uint8_t data[ADS122_RDATA_BYTES], int64_t *read_us)
{
    uint8_t command = ADS122_RDATA;
    eye->io_stage = "read_data"; eye->io_register = -1;
    int64_t io_started = esp_timer_get_time();
    esp_err_t err = s_direct_enabled ?
        board_i2c_direct_read_timed(eye->status.address, command, data, ADS122_RDATA_BYTES, read_us) :
        board_i2c_transmit_receive(eye->device, eye->status.address, &command, 1,
                                   data, ADS122_RDATA_BYTES, EYE_IO_TIMEOUT_MS);
    const int64_t returned = esp_timer_get_time();
    if (!s_direct_enabled) *read_us = returned;
    record_io(eye, err, io_started);
    if (err != ESP_OK) return err;
    record_sample_io(&eye->status.read_timing, returned-io_started);
#if ADS122_CRC_ENABLED
    if (!ads122_crc_ok(data, 4)) { ++eye->status.crc_errors; return ESP_ERR_INVALID_CRC; }
#endif
    return ESP_OK;
}

static esp_err_t accept_channel(eye_context_t *eye, unsigned ch, int64_t started,
    const uint8_t *data, int64_t read_us, bool *ready)
{
    *ready = false;
    if (!eye->counter_valid) return ESP_ERR_INVALID_STATE;
    uint8_t delta = (uint8_t)(data[0]-eye->counter);
    if (!delta) {
        /* RDATA can latch the previous conversion. Never relabel it with the
         * current MUX or advance the channel. TI section 8.5.4 allows this. */
        ++eye->status.not_ready_reads;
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

static esp_err_t read_channel(eye_context_t *eye, unsigned ch, int64_t started, bool *ready)
{
    uint8_t data[ADS122_RDATA_BYTES];
    int64_t read_us;
    *ready = false;
    eye->io_channel = (int)ch;
    esp_err_t err = read_data(eye,data,&read_us);
    if (err != ESP_OK) return err;
    return accept_channel(eye,ch,started,data,read_us,ready);
}

static esp_err_t read_and_start_next(eye_context_t *eye, unsigned next_ch, bool *ready)
{
    board_i2c_eye_visit_t visit;
    const int64_t before = esp_timer_get_time();
    *ready = false;
    eye->io_register = -1;
    eye->io_channel = (int)eye->channel;
    eye->io_stage = "read_data";
    esp_err_t err = board_i2c_optical_visit(eye->status.address,eye->counter,
        ADS122_REG0(next_ch),&visit);
    if (visit.read_us) record_sample_io(&eye->status.read_timing,visit.read_us-before);
    if (visit.start_submitted) {
        eye->io_stage = "mux_start_pair";
        eye->io_register = 0;
        eye->io_channel = (int)next_ch;
    }
    record_io(eye,err,before);
    if (err != ESP_OK) return err;
    if (!visit.read_us || (visit.start_submitted && visit.started_us <= visit.read_us))
        return ESP_ERR_INVALID_RESPONSE;
    err = accept_channel(eye,eye->channel,eye->started_us,visit.data,visit.read_us,ready);
    if (err != ESP_OK || !*ready) return err;
    if (!visit.start_submitted) return ESP_ERR_INVALID_RESPONSE;
    record_sample_io(&eye->status.mux_start_timing,visit.started_us-visit.read_us);
    eye->started_us = visit.started_us;
    return ESP_OK;
}

static void publish(void)
{
    portENTER_CRITICAL(&s_lock);
    s_snapshot.paused = s_ota_paused || s_link_generation != 0;
    s_snapshot.direct_enabled = s_direct_enabled;
    s_snapshot.direct_timer_wait = s_direct_timer_wait;
    s_snapshot.direct_irq_wait = s_direct_irq_wait;
    s_snapshot.paced = s_paced;
    s_snapshot.sampler_command_id = s_sampler_command_id;
    s_snapshot.direct_fallbacks = s_direct_fallbacks;
    s_snapshot.sampler_result = s_sampler_result;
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
    if (s->updated_us) {
        if (e->pending_frame.read_us[3]-s->updated_us > 5 * OPTICAL_EYE_CHANNEL_PERIOD_US)
            ++s->frame_overruns;
        for (unsigned ch = 0; ch < 4; ++ch) {
            const int64_t interval = e->pending_frame.read_us[ch] - s->frame.read_us[ch];
            if (interval > 4500) ++s->interval_gt_4500_us[ch];
            if (interval > 8000) ++s->interval_gt_8000_us[ch];
        }
    }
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
    /* Budget for the slowest oscillator before reading. Also verify the
     * ADC counter so a repeated result never advances the MUX. */
    int64_t ready = e->started_us + EYE_CONVERSION_WAIT_US - EYE_RDATA_LEAD_US;
    if (e->next_us < ready) e->next_us = ready;
}

static void service_eye(eye_context_t *e)
{
    esp_err_t err;
    int64_t now = esp_timer_get_time(), late = now-e->slot_us;
    if (late > e->status.max_start_late_us) e->status.max_start_late_us = late;
    unsigned period = channel_period(e);
    /* Short delays can be recovered using slack after a real conversion.
     * Bound the accumulated delay so an overload still reports missed slots. */
    const int64_t catchup = s_direct_enabled ? EYE_DIRECT_CATCHUP_US : 0;
    if (late >= period + catchup) {
        uint32_t missed = (uint32_t)((late-catchup)/period);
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
    unsigned next_ch = (e->channel + 1) % 4;
    bool chained = s_direct_irq_wait && !ADS122_CRC_ENABLED && e->counter_valid;
    err = chained ? read_and_start_next(e,next_ch,&ready)
                  : read_channel(e,e->channel,e->started_us,&ready);
    if (err != ESP_OK) goto failed;
    if (!ready) {
        /* Do not change the MUX or issue START after a repeated counter. */
        e->next_us = esp_timer_get_time() + EYE_COUNTER_RETRY_US;
        return;
    }
    e->received_mask |= 1U << e->channel;
    if (!chained) {
        err = start_channel(e, next_ch, &e->started_us);
        if (err != ESP_OK) goto failed;
    }
    e->channel = next_ch;
    if (!next_ch) {
        finish_frame(e); e->received_mask = 0; publish_eye(e);
    }
    next_slot(e);
    return;
failed:
    if (s_direct_enabled) {
        ++e->status.dropped_sweeps;
        fault(e, err);
        /* Check the same 400 kHz path through IDF once before lowering SCL. */
        e->retry_us = esp_timer_get_time() + 20000;
        set_direct_sampler(false);
        ++s_direct_fallbacks;
        s_sampler_result = "direct_fault_standard_restored";
        publish();
        return;
    }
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
        if (err==ESP_OK) {
            unsigned budget = elapsed+20;
            e->audit_budget_us = budget >= e->audit_budget_us ? budget :
                e->audit_budget_us-(e->audit_budget_us-budget+3)/4;
        }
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
static int64_t service_paced(void)
{
    eye_clock_sample_t rows[12];
    eye_clock_stats_t stats;
    size_t n=eye_clock_drain(rows,12,&stats);
    for (unsigned i=0;i<2;++i) {
        s_eyes[i].status.missed_channel_slots+=stats.missed[i]-s_paced_missed[i];
        s_paced_missed[i]=stats.missed[i];
    }
    for (size_t i=0;i<n;++i) {
        const eye_clock_sample_t *row=&rows[i];
        eye_context_t *e=&s_eyes[row->eye];
        bool ready=false;
        if (row->channel!=e->channel || row->read_us<=row->launch_us || row->started_us<=row->read_us ||
            accept_channel(e,e->channel,e->started_us,row->data,row->read_us,&ready)!=ESP_OK || !ready)
            goto bad;
        record_sample_io(&e->status.read_timing,row->read_us-row->launch_us);
        record_sample_io(&e->status.mux_start_timing,row->started_us-row->read_us);
        e->received_mask |= 1U<<e->channel;
        e->channel=(e->channel+1)&3;
        e->started_us=row->started_us;
        if (!e->channel) { finish_frame(e); e->received_mask=0; publish_eye(e); }
    }
    if (stats.fault) goto bad;
    int64_t now=esp_timer_get_time();
    /* The interrupt scheduler puts this single register read in an idle bus
     * interval, while optical acquisitions continue even when this task waits. */
    if (!power_monitor_bus_step(now+2000,true)) audit_step(now+2000);
    return esp_timer_get_time()+1000;
bad:
    set_direct_sampler(false);
    ++s_direct_fallbacks;
    s_sampler_result="hardware_clock_fault_standard_restored";
    publish();
    return esp_timer_get_time();
}

static void link_discard_sweeps(void)
{
    for (unsigned i=0;i<OPTICAL_EYE_COUNT;++i) {
        eye_context_t *e=&s_eyes[i];
        if (e->waiting || e->received_mask) ++e->status.dropped_sweeps;
        e->waiting=e->counter_valid=e->mux_checked=false;
        e->channel=e->received_mask=0; e->audit_mask=0x0f;
        e->status.frame_hz=0;
        align_slot(e,esp_timer_get_time());
        /* Let an old single conversion finish before taking a baseline. */
        e->next_us+=EYE_CONVERSION_WAIT_US;
    }
}

static esp_err_t link_configure(void)
{
    eye_context_t *e=&s_eyes[s_link_eye];
    if (!board_i2c_optical_direct_available() || !e->status.online ||
        e->status.i2c_hz!=OPTICAL_EYE_I2C_FAST_HZ) return ESP_ERR_INVALID_STATE;
    for (unsigned i=0;i<OPTICAL_EYE_COUNT;++i)
        if (s_eyes[i].status.capture_kind) return ESP_ERR_INVALID_STATE;
    esp_err_t err=start_direct_timer();
    if (err!=ESP_OK) return err;
    err=board_i2c_optical_irq_wait(true);
    if (err!=ESP_OK) return err;
    s_link_touched=true; /* Even a failed write requires verified recovery. */
    err=send_command(e,ADS122_RESET);
    if (err==ESP_OK) err=write_register(e,0,ADS122_REG0(s_link_channel));
    if (err==ESP_OK) err=write_register(e,3,ADS122_REG3);
    if (err==ESP_OK) err=write_register(e,2,ADS122_REG2);
    if (err==ESP_OK) err=write_register(e,1,ADS122_REG1_CONTINUOUS);
    if (err==ESP_OK) err=send_command(e,ADS122_START);
    const uint8_t expected[]={ADS122_REG0(s_link_channel),ADS122_REG1_CONTINUOUS,ADS122_REG2,ADS122_REG3};
    for (unsigned r=0;err==ESP_OK && r<4;++r) {
        uint8_t value=0;
        err=read_register(e,r,&value);
        if (err==ESP_OK && (r==2?value&0x7f:value)!=expected[r]) err=ESP_ERR_INVALID_RESPONSE;
        if (err==ESP_OK) e->status.registers[r]=value;
    }
    if (err==ESP_OK) {
        s_link_counter=0;
        s_link_last_us=s_link_next_us=esp_timer_get_time();
        s_link_audit_us=s_link_last_us+1000000;
        s_link_audit=0;
        s_link_publish_us=s_link_last_us;
        s_link_running=true;
        vTaskPrioritySet(NULL,EYE_DIRECT_PRIORITY);
        e->status.message="optical_link_continuous";
        s_sampler_result="optical_link_continuous";
    }
    return err;
}

static bool link_restore(void)
{
    s_link_running=false;
    (void)board_i2c_optical_irq_wait(false);
    vTaskPrioritySet(NULL,EYE_TASK_PRIORITY);
    if (s_link_touched) {
        eye_context_t *e=&s_eyes[s_link_eye];
        e->status.online=false;
        connect_eye(e); /* RESET + all single-shot registers + real readback. */
        if (!e->status.online) {
            s_sampler_result="optical_link_restore_pending";
            publish();
            return false;
        }
    }
    link_discard_sweeps();
    const uint32_t generation=s_link_generation;
    s_link_generation=0; s_link_touched=false;
    s_sampler_result="optical_link_standard_restored";
    optical_link_sampler_ready(generation,false,"standard_restored");
    publish();
    return true;
}

/* Continuous fixed-MUX reads are never published as old four-quadrant frames.
 * RDATA completion is an observation time, not the ADC conversion aperture.
 * Counters are authoritative; duplicates are skipped and gaps stay visible. */
static int64_t link_step(void)
{
    eye_context_t *e=&s_eyes[s_link_eye];
    int64_t now=esp_timer_get_time();
    if (s_direct_alarm_failed) {
        optical_link_abort("continuous_timer_fault");
        return now;
    }
    if (now<s_link_next_us) return s_link_next_us;
    uint8_t data[ADS122_RDATA_BYTES]; int64_t read_us=0;
    e->io_stage="continuous_read"; e->io_channel=s_link_channel; e->io_register=-1;
    esp_err_t err=board_i2c_direct_read_timed(e->status.address,ADS122_RDATA,data,sizeof(data),&read_us);
    record_io(e,err,now);
#if ADS122_CRC_ENABLED
    if (err==ESP_OK && !ads122_crc_ok(data,4)) err=ESP_ERR_INVALID_CRC;
#endif
    if (err!=ESP_OK || read_us<=0) {
        e->status.last_error=err;
        optical_link_sampler_ready(s_link_generation,false,"continuous_i2c_fault");
        return esp_timer_get_time();
    }
    const uint8_t delta=(uint8_t)(data[0]-s_link_counter);
    if (delta) {
        const int32_t raw=ads122_signed24(data+1);
        uint8_t flags=0;
        if (delta!=1) { flags|=1; ++e->status.sequence_errors; }
        if (read_us<=s_link_last_us || read_us-s_link_last_us>2000) flags|=2;
        if (raw<=-8300000 || raw>=8300000) flags|=4;
        s_link_counter=data[0]; s_link_last_us=read_us;
        optical_link_raw(s_link_generation,read_us,raw,data[0],flags);
    } else if (read_us-s_link_last_us>EYE_READY_TIMEOUT_US) {
        optical_link_sampler_ready(s_link_generation,false,"continuous_counter_stalled");
        return esp_timer_get_time();
    }
    /* Keep current/power monitoring alive even when every sample slot is busy.
     * The extra bus time is reflected in sample timestamps/counter gaps. */
    if (read_us-s_last_borrow_us>=EYE_AUX_REFILL_US) {
        (void)power_monitor_bus_step(read_us+EYE_AUX_BORROW_US,true);
        s_last_borrow_us=esp_timer_get_time();
    }
    if (read_us>=s_link_audit_us) {
        const uint8_t expected[]={ADS122_REG0(s_link_channel),ADS122_REG1_CONTINUOUS,ADS122_REG2,ADS122_REG3};
        uint8_t value=0; unsigned r=s_link_audit;
        err=read_register(e,r,&value);
        if (err!=ESP_OK || (r==2?value&0x7f:value)!=expected[r]) {
            optical_link_sampler_ready(s_link_generation,false,"continuous_register_fault");
            return esp_timer_get_time();
        }
        e->status.registers[r]=value; ++e->status.register_audits;
        s_link_audit=(r+1)%4; s_link_audit_us=esp_timer_get_time()+250000;
    }
    if (read_us>=s_link_publish_us) { publish(); s_link_publish_us=read_us+50000; }
    s_link_next_us=now+250;
    /* Always yield after an overrun, rather than spin and starve the idle task. */
    if (s_link_next_us<esp_timer_get_time()+20) s_link_next_us=esp_timer_get_time()+20;
    return s_link_next_us;
}

static int64_t scheduler_step(void)
{
    optical_link_tick(esp_timer_get_time());
    if (ota_update_is_busy()) optical_link_abort("ota_busy");
    uint32_t generation; uint8_t eye,channel;
    bool requested=optical_link_sampling_request(&generation,&eye,&channel);
    if (s_link_generation && (!requested || generation!=s_link_generation)) {
        if (requested && generation!=s_link_generation) optical_link_abort("sampler_generation_changed");
        if (!link_restore()) {
            (void)power_monitor_bus_step(esp_timer_get_time()+1000,false);
            return esp_timer_get_time()+20000;
        }
        requested=optical_link_sampling_request(&generation,&eye,&channel);
    }
    if (requested && !s_link_generation) {
        if (eye>=OPTICAL_EYE_COUNT || channel>=4 || generation==0) {
            optical_link_abort("invalid_sampler_request");
            optical_link_sampler_ready(generation,false,"standard_restored");
        } else {
            s_link_generation=generation; s_link_eye=eye; s_link_channel=channel;
            set_direct_sampler(false); link_discard_sweeps();
            if (link_configure()!=ESP_OK) optical_link_sampler_ready(generation,false,"continuous_setup_failed");
            else optical_link_sampler_ready(generation,true,"continuous_ready");
            publish();
            return esp_timer_get_time();
        }
    }
    if (s_link_running) return link_step();
    optical_command_t command;
    if (xQueueReceive(s_commands, &command, 0) == pdTRUE) { process_command(&command); publish(); }
    if (ota_update_is_busy()) {
        if (s_direct_enabled) {
            set_direct_sampler(false);
            s_sampler_result = "ota_standard_restored";
        }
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
        bool powered = power_monitor_bus_step(esp_timer_get_time()+1000, false);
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
    const char *restore = s_direct_alarm_failed ? "direct_timer_standard_restored" : direct_load_fault();
    if (restore) {
        set_direct_sampler(false);
        ++s_direct_fallbacks;
        s_sampler_result = restore;
        publish();
    }
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) {
        eye_context_t *e = &s_eyes[i];
        if (!e->status.online) {
            if (s_direct_enabled) {
                set_direct_sampler(false);
                ++s_direct_fallbacks;
                s_sampler_result = "eye_offline_standard_restored";
                publish();
            }
            if (esp_timer_get_time() >= e->retry_us) { connect_eye(e); publish(); }
        }
    }
    if (s_paced) return service_paced();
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
    bool serviced = power_monitor_bus_step(aux_deadline, s_direct_enabled);
    if (!serviced) serviced = audit_step(aux_deadline);
    if (serviced) {
        int64_t done=esp_timer_get_time();
        if (done>wake) s_last_borrow_us=done;
        if (wake-done>1000) wake=done+1000;
    }
    return wake;
}

static void sampler_wait(int64_t deadline_us)
{
    if (s_link_running) { wait_for_direct_alarm(deadline_us); return; }
    if (s_paced) { vTaskDelay(pdMS_TO_TICKS(1)); return; }
    const int64_t now = esp_timer_get_time();
    if (s_direct_enabled) {
        if (s_direct_irq_wait) {
            /* Every I2C transaction already blocks for hardware completion.
             * The polling path's periodic forced yield would add a needless
             * 70 us after a deadline and make an otherwise feasible ring drift. */
            if (deadline_us <= now) return;
            if (s_direct_timer_wait) wait_for_direct_alarm(deadline_us);
            else esp_rom_delay_us((uint32_t)(deadline_us-now));
        } else {
        if (!s_direct_busy_since) s_direct_busy_since = now;
        int64_t remaining = deadline_us - now;
        if (!s_direct_timer_wait && now - s_direct_busy_since < EYE_DIRECT_BUSY_LIMIT_US &&
            remaining <= EYE_DIRECT_SPIN_MAX_US) {
            /* Short gaps use the CPU clock to avoid a task wake-up on every
             * eye visit. Still block regularly to give the idle task time. */
            if (remaining > 0) esp_rom_delay_us((uint32_t)remaining);
        } else {
            if (remaining < EYE_DIRECT_YIELD_US) deadline_us = now + EYE_DIRECT_YIELD_US;
            s_direct_busy_since = 0;
            wait_for_direct_alarm(deadline_us);
        }
        }
    } else {
        if (deadline_us <= now) return;
        sample_timer_wait(&s_wake_timer, deadline_us);
    }
    int64_t late_us = esp_timer_get_time()-deadline_us;
    if (late_us < 100) return;
    portENTER_CRITICAL(&s_lock);
    ++s_snapshot.wake_late_100us;
    if (late_us >= 1000) ++s_snapshot.wake_late_1ms;
    if (late_us > s_snapshot.wake_max_late_us) s_snapshot.wake_max_late_us = late_us;
    portEXIT_CRITICAL(&s_lock);
}

static void optical_task(void *unused)
{
    (void)unused;
    cpu_load_track_task(CPU_LOAD_OPTICAL);
    s_wake_timer.owner = xTaskGetCurrentTaskHandle();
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
    esp_err_t timer_error = sample_timer_create(&s_wake_timer, "eye_sample");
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
    s_snapshot.direct_available = board_i2c_optical_direct_available();
    publish();
    /* App startup allocates the I2C0 interrupt on this core too. Servo and
     * IMU workers retain higher priority. Wi-Fi and HTTP run on core 0. */
    if (xTaskCreatePinnedToCore(optical_task, "optical_eye", 8192, NULL, EYE_TASK_PRIORITY, NULL, 1) != pdPASS) {
        for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i) if (s_eyes[i].device) { board_i2c_remove_device(s_eyes[i].device,s_eyes[i].status.address); s_eyes[i].device = NULL; }
        esp_timer_delete(s_wake_timer.handle); s_wake_timer.handle = NULL;
        vQueueDelete(s_commands); s_commands = NULL; free(s_frames); s_frames = NULL;
        return ESP_ERR_NO_MEM;
    }
    portENTER_CRITICAL(&s_lock); s_snapshot.started = true; portEXIT_CRITICAL(&s_lock);
    return ESP_OK; /* Unplugged optional eyes do not fail IMU/OTA startup. */
}
