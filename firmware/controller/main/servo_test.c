#include <math.h>
#include "board_config.h"
#include "servo_test.h"
#include "power_monitor.h"
#include "navigation.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define PERIOD_US 20000U
#define DUTY_COUNTS 16384U
#define SESSION_MS 15000U
static const char *TAG = "servo_test";
static SemaphoreHandle_t s_mutex;
static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static servo_test_snapshot_t s_state = {.reason = "starting"};
static servo_test_snapshot_t s_snapshot = {.reason = "starting"};

/* The module mutex already serializes set/update/stop. The IDF convenience
 * ledc_set_duty_and_update() additionally requires its fade service, which
 * is unnecessary for these fixed duties and software-limited target steps. */
static esp_err_t write_pulse(unsigned int pulse_us)
{
    const uint32_t duty = (pulse_us * DUTY_COUNTS + PERIOD_US / 2) / PERIOD_US;
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    return err;
}

static const char *power_fault(const power_snapshot_t *p, uint64_t now)
{
    const power_channel_t *ch = &p->channels[SERVO_TEST_INDEX];
    if (!p->samples || now < p->updated_ms || now - p->updated_ms >= 500 || ch->error != ESP_OK)
        return "power_stale";
    if (!isfinite(ch->bus_v) || ch->bus_v < 4.8f || ch->bus_v > 8.4f) return "voltage_range";
    if (!isfinite(ch->current_a) || fabsf(ch->current_a) >= SERVO_TEST_CURRENT_LIMIT_A) return "overcurrent";
    return NULL;
}

static bool policy_selftest(void)
{
    power_snapshot_t p = {.samples = 1, .updated_ms = 1000};
    p.channels[4].bus_v = 6; p.channels[4].current_a = .02f;
    if (power_fault(&p, 1000) || power_fault(&p, 1499)) return false;
    if (!power_fault(&p, 1500) || !power_fault(&p, 999)) return false;
    p.channels[4].bus_v = 4.6f;
    if (!power_fault(&p, 1000)) return false;
    p.channels[4].bus_v = 8.5f;
    if (!power_fault(&p, 1000)) return false;
    p.channels[4].bus_v = 6; p.channels[4].current_a = .60f;
    if (!power_fault(&p, 1000)) return false;
    p.channels[4].current_a = -.60f;
    if (!power_fault(&p, 1000)) return false;
    p.channels[4].current_a = NAN;
    if (!power_fault(&p, 1000)) return false;
    p.channels[4].current_a = 0; p.channels[4].error = ESP_FAIL;
    if (!power_fault(&p, 1000)) return false;
    return true;
}

static void publish(void)
{
    s_state.updated_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_snapshot_lock);
    s_snapshot = s_state;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_test_get(servo_test_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

/* All LEDC writes are serialized by this module's mutex. */
static void stop_locked(const char *reason)
{
    esp_err_t err = s_state.ready ? ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0) : ESP_OK;
    if (s_state.enabled) {
        ++s_state.stops;
        ESP_LOGI(TAG, "S4 PWM stopped: %s", reason);
    }
    s_state.enabled = false;
    s_state.deadline_ms = 0;
    s_state.session_deadline_ms = 0;
    s_state.reason = reason;
    s_state.last_error = err;
}

void servo_test_stop(const char *reason)
{
    if (!s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    stop_locked(reason);
    publish();
    xSemaphoreGive(s_mutex);
}

void servo_test_lock_out(bool locked)
{
    if (!s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state.locked_out = locked;
    if (locked) stop_locked("ota");
    publish();
    xSemaphoreGive(s_mutex);
}

esp_err_t servo_test_command(bool enable, unsigned int pulse_us, unsigned int lease_ms)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    if (pulse_us < SERVO_TEST_MIN_US || pulse_us > SERVO_TEST_MAX_US ||
        lease_ms < 100 || lease_ms > SERVO_TEST_MAX_LEASE_MS ||
        (enable && pulse_us != SERVO_TEST_CENTER_US)) return ESP_ERR_INVALID_ARG;
    power_snapshot_t power; power_monitor_get(&power);
    navigation_snapshot_t nav; navigation_get(&nav);
    const uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const char *fault = power_fault(&power, now);
    esp_err_t err = ESP_OK;
    if (!s_state.ready || s_state.locked_out || nav.recording || nav.calibrating || nav.accel_calibrating)
        err = ESP_ERR_INVALID_STATE;
    else if (fault) {
        stop_locked(fault);
        err = ESP_ERR_INVALID_STATE;
    } else if (enable) {
        if (s_state.enabled) err = ESP_ERR_INVALID_STATE;
        else {
            err = write_pulse(SERVO_TEST_CENTER_US);
            if (err == ESP_OK) {
                s_state.enabled = true;
                s_state.pulse_us = s_state.target_us = SERVO_TEST_CENTER_US;
                s_state.session_deadline_ms = now + SESSION_MS;
            }
            else stop_locked("driver_error");
        }
    } else if (!s_state.enabled || now >= s_state.deadline_ms || now >= s_state.session_deadline_ms) {
        if (s_state.enabled) stop_locked("timeout");
        err = ESP_ERR_INVALID_STATE;
    }
    if (err == ESP_OK) {
        s_state.target_us = pulse_us;
        s_state.deadline_ms = now + lease_ms;
        if (s_state.deadline_ms > s_state.session_deadline_ms) s_state.deadline_ms = s_state.session_deadline_ms;
        s_state.reason = "active";
        ++s_state.accepted_commands;
    }
    s_state.last_error = err;
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

static void servo_task(void *argument)
{
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        power_snapshot_t power; power_monitor_get(&power);
        const uint64_t now = esp_timer_get_time() / 1000;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        s_state.bus_v = power.channels[SERVO_TEST_INDEX].bus_v;
        s_state.current_a = power.channels[SERVO_TEST_INDEX].current_a;
        if (s_state.enabled) {
            const char *fault = power_fault(&power, now);
            if (fault) stop_locked(fault);
            else if (now >= s_state.deadline_ms || now >= s_state.session_deadline_ms) stop_locked("timeout");
            else if (s_state.pulse_us != s_state.target_us) {
                /* One microsecond per 10 ms: 100 us/s commanded slew. */
                uint16_t next = s_state.pulse_us + (s_state.target_us > s_state.pulse_us ? 1 : -1);
                esp_err_t err = write_pulse(next);
                if (err == ESP_OK) s_state.pulse_us = next;
                else { stop_locked("driver_error"); s_state.last_error = err; }
            }
        }
        publish();
        xSemaphoreGive(s_mutex);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

esp_err_t servo_test_start(void)
{
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) return ESP_ERR_NO_MEM;
    s_state.policy_selftest_passed = policy_selftest();
    if (!s_state.policy_selftest_passed) return ESP_FAIL;
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_USE_APB_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    const ledc_channel_config_t channel = {
        .gpio_num = BOARD_SERVO4_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE, .duty = 0, .hpoint = 0,
    };
    if (err == ESP_OK) err = ledc_channel_config(&channel);
    /* Exercise the real update path at zero duty before declaring readiness. */
    if (err == ESP_OK) err = write_pulse(0);
    if (err != ESP_OK) { s_state.last_error = err; s_state.reason = "init_failed"; publish(); return err; }
    s_state.ready = true;
    stop_locked("disabled");
    publish();
    if (xTaskCreatePinnedToCore(servo_task, "servo_test", 4096, NULL, 4, NULL, 0) != pdPASS) {
        s_state.ready = false; s_state.last_error = ESP_ERR_NO_MEM; publish(); return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "S4 ready, initially LOW; 50Hz, 1400..1600us, 100us/s, lease<=1500ms, 0.60A bench stop");
    return ESP_OK;
}
