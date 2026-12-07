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
static const char *TAG = "servo_test";
static SemaphoreHandle_t s_mutex;
static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static servo_test_snapshot_t s_state = {.reason = "starting"};
static servo_test_snapshot_t s_snapshot = {.reason = "starting"};
static bool s_gpio8_claimed;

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

static bool policy_selftest(void)
{
    return SERVO_TEST_MIN_US == 0 && SERVO_TEST_MAX_US == 4096 &&
           SERVO_TEST_CENTER_US == 1500 && SERVO_TEST_MAX_LEASE_MS == 1500;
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
    esp_err_t err = s_state.ready && !s_gpio8_claimed ? ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0) : ESP_OK;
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
    s_state.locked_out = locked || s_gpio8_claimed;
    if (locked) stop_locked("ota");
    publish();
    xSemaphoreGive(s_mutex);
}

esp_err_t servo_test_claim_gpio8(void)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (s_state.ready && !s_state.enabled && !s_state.locked_out && !s_gpio8_claimed) {
        stop_locked("ptk_readonly");
        s_gpio8_claimed=true;
        s_state.locked_out=true;
        err=ESP_OK;
        publish();
    }
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_test_release_gpio8(void)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    if (!s_gpio8_claimed) { xSemaphoreGive(s_mutex); return ESP_ERR_INVALID_STATE; }
    const ledc_channel_config_t channel={
        .gpio_num=BOARD_SERVO4_GPIO,.speed_mode=LEDC_LOW_SPEED_MODE,
        .channel=LEDC_CHANNEL_0,.timer_sel=LEDC_TIMER_0,
        .intr_type=LEDC_INTR_DISABLE,.duty=0,.hpoint=0,
    };
    esp_err_t err=ledc_channel_config(&channel);
    s_gpio8_claimed=false;
    s_state.locked_out=false;
    if (err==ESP_OK) stop_locked("ptk_finished");
    else {
        gpio_set_level(BOARD_SERVO4_GPIO,0);
        gpio_set_direction(BOARD_SERVO4_GPIO,GPIO_MODE_OUTPUT);
        s_state.ready=false; s_state.reason="ptk_restore_failed"; s_state.last_error=err;
    }
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_test_command(bool enable, unsigned int pulse_us, unsigned int lease_ms)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    if (pulse_us > SERVO_TEST_MAX_US || lease_ms < 100 || lease_ms > SERVO_TEST_MAX_LEASE_MS)
        return ESP_ERR_INVALID_ARG;
    navigation_snapshot_t nav; navigation_get(&nav);
    const uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (!s_state.ready || s_state.locked_out || nav.recording || nav.calibrating || nav.accel_calibrating)
        err = ESP_ERR_INVALID_STATE;
    else if ((enable && s_state.enabled) || (!enable && (!s_state.enabled || now >= s_state.deadline_ms)))
        err = ESP_ERR_INVALID_STATE;
    if (err == ESP_OK) {
        err = write_pulse(pulse_us);
        if (err == ESP_OK) {
            s_state.enabled = true;
            s_state.pulse_us = s_state.target_us = pulse_us;
            s_state.deadline_ms = now + lease_ms;
            s_state.session_deadline_ms = 0;
            s_state.reason = "active";
            ++s_state.accepted_commands;
        } else stop_locked("driver_error");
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
        if (s_state.enabled && now >= s_state.deadline_ms) stop_locked("connection_timeout");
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
    ESP_LOGI(TAG, "S4 ready, initially LOW; 50Hz, 0..4096us direct target; electrical protection external");
    return ESP_OK;
}
