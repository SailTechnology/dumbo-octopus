#include <math.h>
#include "board_config.h"
#include "servo_test.h"
#include "power_monitor.h"
#include "navigation.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define PERIOD_US 20000U
#define DUTY_COUNTS 16384U
static const char *TAG = "servo_test";
static SemaphoreHandle_t s_mutex;
static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static servo_test_snapshot_t s_state = {.reason = "starting", .servo = 4};
static servo_test_snapshot_t s_snapshot = {.reason = "starting", .servo = 4};
static bool s_gpio8_claimed;
static unsigned s_claimed_index = 4;
static bool s_ota_locked;
static servo_group_snapshot_t s_group, s_group_snapshot;
static motion_snapshot_t s_motion = {.reason="idle"}, s_motion_snapshot = {.reason="idle"};
static uint32_t s_motion_sequence;
static const int s_pins[5] = {BOARD_SERVO0_GPIO, BOARD_SERVO1_GPIO, BOARD_SERVO2_GPIO,
                              BOARD_SERVO3_GPIO, BOARD_SERVO4_GPIO};
/* Preserve channel zero for the existing S4 UART/LEDC restoration path. */
static const ledc_channel_t s_channels[5] = {LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
                                           LEDC_CHANNEL_4, LEDC_CHANNEL_0};

/* The module mutex already serializes set/update/stop. The IDF convenience
 * ledc_set_duty_and_update() additionally requires its fade service, which
 * is unnecessary for these fixed duties and software-limited target steps. */
static esp_err_t write_channel(unsigned int index, unsigned int pulse_us)
{
    const uint32_t duty = (pulse_us * DUTY_COUNTS + PERIOD_US / 2) / PERIOD_US;
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, s_channels[index], duty);
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, s_channels[index]);
    return err;
}

static esp_err_t write_pulse(unsigned int pulse_us) { return write_channel(4, pulse_us); }

static void guard_samples(const power_snapshot_t *power, servo_guard_sample_t samples[5])
{
    for (unsigned i = 0; i < 5; ++i) samples[i] = (servo_guard_sample_t){
        .valid = power->samples && power->channels[i].error == ESP_OK,
        .updated_ms = power->channels[i].updated_ms,
        .current_a = power->channels[i].current_a, .bus_v = power->channels[i].bus_v};
}

static bool battery_fresh(const power_snapshot_t *power, uint64_t now)
{
    return power->samples && power->adc_valid[0] && power->adc_valid[1] &&
        power->battery_input_present && power->midpoint_connected &&
        now >= power->updated_ms && now - power->updated_ms <= 500;
}

static bool supply_fresh(const power_snapshot_t *power, uint64_t now)
{
    return power->samples && power->adc_valid[0] && power->battery_input_present &&
        isfinite(power->pack_v) && now >= power->updated_ms && now - power->updated_ms <= 500;
}

static bool battery_ready(const power_snapshot_t *power, uint64_t now)
{
    if (s_group.external_supply_mode) {
        if (!supply_fresh(power,now)) {
            s_group.supply_fault=(servo_supply_fault_t){.captured=true,.output_active=s_state.enabled,.servo=s_state.servo,.adc_valid=power->adc_valid[0],.adc_raw=power->adc_raw[0],.adc_pin_mv=power->adc_pin_mv[0],.at_ms=now,.sample_ms=power->updated_ms,.pack_v=power->pack_v,.current_a=power->channels[s_state.servo].current_a,.bus_v=power->channels[s_state.servo].bus_v};
            return servo_current_guard_trip(&s_group.protection, 5, "supply_sensor_error");
        }
        if (power->pack_v <= SERVO_SUPPLY_SHUTDOWN_V) {
            s_group.supply_fault=(servo_supply_fault_t){.captured=true,.output_active=s_state.enabled,.servo=s_state.servo,.adc_valid=power->adc_valid[0],.adc_raw=power->adc_raw[0],.adc_pin_mv=power->adc_pin_mv[0],.at_ms=now,.sample_ms=power->updated_ms,.pack_v=power->pack_v,.current_a=power->channels[s_state.servo].current_a,.bus_v=power->channels[s_state.servo].bus_v};
            return servo_current_guard_trip(&s_group.protection, 5, "supply_undervoltage");
        }
        return true;
    }
    if (!battery_fresh(power, now))
        return servo_current_guard_trip(&s_group.protection, 5, "battery_sensor_error");
    if (servo_battery_level(power->midpoint_v, power->upper_cell_v) == 2)
        return servo_current_guard_trip(&s_group.protection, 5, "battery_shutdown");
    return true;
}

static bool policy_selftest(void)
{
    return SERVO_TEST_MIN_US == 0 && SERVO_TEST_MAX_US == 4096 &&
           SERVO_TEST_CENTER_US == 1500 && SERVO_TEST_MAX_LEASE_MS == 1500;
}

static void publish(void)
{
    s_state.updated_ms = esp_timer_get_time() / 1000;
    s_group.ready = s_state.ready;
    s_group.enabled = s_state.enabled;
    s_group.updated_ms = s_state.updated_ms;
    s_group.deadline_ms = s_state.deadline_ms;
    portENTER_CRITICAL(&s_snapshot_lock);
    s_snapshot = s_state;
    s_group_snapshot = s_group;
    s_motion_snapshot = s_motion;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_motion_get(motion_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_motion_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_group_get(servo_group_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_group_snapshot;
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
    esp_err_t err = ESP_OK;
    if (s_state.ready) for (unsigned i = 0; i < 5; ++i) {
        if (i == s_claimed_index && s_gpio8_claimed) continue;
        esp_err_t step = ledc_stop(LEDC_LOW_SPEED_MODE, s_channels[i], 0);
        if (step != ESP_OK) err = step;
    }
    if (s_state.enabled) {
        ++s_state.stops;
        ESP_LOGI(TAG, "S4 PWM stopped: %s", reason);
    }
    if (s_motion.active) { s_motion.active=false; s_motion.reason=reason; }
    s_state.enabled = false;
    s_group.group_active = false;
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
    s_ota_locked = locked;
    s_state.locked_out = locked || s_gpio8_claimed || s_group.protection.latched;
    if (locked) stop_locked("ota");
    publish();
    xSemaphoreGive(s_mutex);
}

esp_err_t servo_test_claim_channel(unsigned int index)
{
    if (index >= 5) return ESP_ERR_INVALID_ARG;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (s_state.ready && !s_state.enabled && !s_state.locked_out && !s_gpio8_claimed) {
        stop_locked("ptk_readonly");
        s_gpio8_claimed=true;
        s_claimed_index=index;
        s_state.locked_out=true;
        err=ESP_OK;
        publish();
    }
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_test_release_channel(unsigned int index)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    if (!s_gpio8_claimed || index != s_claimed_index) { xSemaphoreGive(s_mutex); return ESP_ERR_INVALID_STATE; }
    const ledc_channel_config_t channel={
        .gpio_num=s_pins[index],.speed_mode=LEDC_LOW_SPEED_MODE,
        .channel=s_channels[index],.timer_sel=LEDC_TIMER_0,
        .intr_type=LEDC_INTR_DISABLE,.duty=0,.hpoint=0,
    };
    esp_err_t err=ledc_channel_config(&channel);
    s_gpio8_claimed=false;
    s_state.locked_out=s_ota_locked || s_group.protection.latched;
    if (err==ESP_OK) stop_locked("ptk_finished");
    else {
        gpio_set_level(s_pins[index],0);
        gpio_set_direction(s_pins[index],GPIO_MODE_OUTPUT);
        s_state.ready=false; s_state.reason="ptk_restore_failed"; s_state.last_error=err;
    }
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_test_claim_gpio8(void) { return servo_test_claim_channel(4); }
esp_err_t servo_test_release_gpio8(void) { return servo_test_release_channel(4); }

esp_err_t servo_test_command(bool enable, unsigned int pulse_us, unsigned int lease_ms)
{ return servo_test_command_channel(4, enable, pulse_us, lease_ms); }

esp_err_t servo_test_command_channel(unsigned int index, bool enable, unsigned int pulse_us, unsigned int lease_ms)
{
    (void)lease_ms;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    if (index >= 5 || pulse_us > SERVO_TEST_MAX_US)
        return ESP_ERR_INVALID_ARG;
    navigation_snapshot_t nav; navigation_get(&nav);
    power_snapshot_t power; power_monitor_get(&power);
    servo_guard_sample_t samples[5]; guard_samples(&power, samples);
    const uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (!s_state.ready || s_state.locked_out || s_group.group_active || nav.recording || nav.calibrating || nav.accel_calibrating)
        err = ESP_ERR_INVALID_STATE;
    else if ((enable && s_state.enabled) || (!enable && (!s_state.enabled || s_state.servo != index)))
        err = ESP_ERR_INVALID_STATE;
    if (err == ESP_OK) {
        if (enable && (!battery_ready(&power, now) || !servo_current_guard_ready(&s_group.protection, samples, now, 1U << index))) {
            s_state.locked_out = true;
            s_state.reason = s_group.protection.reason;
            err = ESP_ERR_INVALID_STATE;
        }
    }
    if (err == ESP_OK) {
        err = write_channel(index, pulse_us);
        if (err == ESP_OK) {
            s_state.enabled = true;
            s_state.servo = index;
            s_state.pulse_us = s_state.target_us = pulse_us;
            s_state.deadline_ms = 0; /* Manual stop; legacy lease argument is ignored. */
            s_state.session_deadline_ms = 0;
            s_state.reason = "active";
            s_group.pulse_us[index] = pulse_us;
            if (enable) servo_current_guard_begin(&s_group.protection, now, 1U << index);
            ++s_state.accepted_commands;
        } else stop_locked("driver_error");
    }
    s_state.last_error = err;
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_group_command(bool enable, const uint16_t pulses[5], unsigned int lease_ms)
{
    (void)lease_ms;
    if (!s_mutex || !pulses) return ESP_ERR_INVALID_ARG;
    for (unsigned i = 0; i < 5; ++i)
        if (pulses[i] > SERVO_GROUP_MAX_US) return ESP_ERR_INVALID_ARG;
    navigation_snapshot_t nav; navigation_get(&nav);
    power_snapshot_t power; power_monitor_get(&power);
    servo_guard_sample_t samples[5]; guard_samples(&power, samples);
    const uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (!s_state.ready || s_state.locked_out || s_motion.active || nav.recording || nav.calibrating || nav.accel_calibrating ||
        (enable && s_state.enabled) || (!enable && !s_group.group_active))
        err = ESP_ERR_INVALID_STATE;
    if (err == ESP_OK && enable && (!battery_ready(&power, now) || !servo_current_guard_ready(&s_group.protection, samples, now, 31))) {
        s_state.locked_out = true;
        s_state.reason = s_group.protection.reason;
        err = ESP_ERR_INVALID_STATE;
    }
    if (err == ESP_OK) {
        for (unsigned i = 0; i < 5 && err == ESP_OK; ++i) err = write_channel(i, pulses[i]);
        if (err == ESP_OK) {
            s_state.enabled = s_group.group_active = true;
            s_state.pulse_us = s_state.target_us = pulses[4];
            s_state.deadline_ms = 0;
            s_state.reason = "group_active";
            for (unsigned i = 0; i < 5; ++i) s_group.pulse_us[i] = pulses[i];
            if (enable) servo_current_guard_begin(&s_group.protection, now, 31);
            ++s_group.accepted_commands;
            ++s_state.accepted_commands;
        } else stop_locked("group_driver_error");
    }
    s_state.last_error = err;
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_group_configure(const float limits[5], unsigned int hold_ms)
{
    if (!s_mutex || !limits || hold_ms < 50 || hold_ms > 500) return ESP_ERR_INVALID_ARG;
    for (unsigned i = 0; i < 5; ++i)
        if (!isfinite(limits[i]) || limits[i] < .05f || limits[i] > 3.0f) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (!s_state.enabled && !s_state.locked_out) {
        for (unsigned i = 0; i < 5; ++i) s_group.protection.limit_a[i] = limits[i];
        s_group.protection.hold_ms = hold_ms;
        err = ESP_OK;
    }
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t servo_group_set_external_supply(bool enabled)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (!s_state.enabled && !s_gpio8_claimed && !s_ota_locked && !s_group.shutdown_requested) {
        s_group.external_supply_mode=enabled;
        err=ESP_OK;
    }
    publish(); xSemaphoreGive(s_mutex); return err;
}

esp_err_t servo_group_reset_fault(void)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    power_snapshot_t power; power_monitor_get(&power);
    servo_guard_sample_t samples[5]; guard_samples(&power, samples);
    uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    servo_current_guard_t candidate = s_group.protection;
    candidate.latched = false;
    unsigned mask = candidate.active_mask ? candidate.active_mask : 31;
    if (!s_state.enabled && !s_gpio8_claimed && !s_ota_locked &&
        (s_group.external_supply_mode ? (supply_fresh(&power,now) && power.pack_v > SERVO_SUPPLY_SHUTDOWN_V) :
         (battery_fresh(&power, now) && servo_battery_level(power.midpoint_v, power.upper_cell_v) != 2)) &&
        servo_current_guard_ready(&candidate, samples, now, mask)) {
        candidate.reason = "none";
        candidate.fault_channel = 5;
        s_group.protection = candidate;
        s_state.locked_out = false;
        s_state.reason = "fault_reset";
        err = ESP_OK;
    }
    publish();
    xSemaphoreGive(s_mutex);
    return err;
}

static bool motion_imu_fresh(const navigation_snapshot_t *nav, uint64_t now)
{
    return nav->sensor_ready && nav->samples && nav->driver_error == ESP_OK &&
        now >= nav->updated_ms && now-nav->updated_ms <= MOTION_IMU_MAX_MS &&
        !nav->calibrating && !nav->accel_calibrating;
}

esp_err_t servo_motion_start(const motion_config_t *config)
{
    if (!motion_config_valid(config)) return ESP_ERR_INVALID_ARG;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    power_snapshot_t power; power_monitor_get(&power);
    navigation_snapshot_t nav; navigation_get(&nav);
    servo_guard_sample_t samples[5]; guard_samples(&power,samples);
    uint64_t now=esp_timer_get_time()/1000;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (s_state.ready && !s_state.enabled && !s_state.locked_out && !s_gpio8_claimed &&
        !nav.recording && !nav.calibrating && !nav.accel_calibrating) {
        if (battery_ready(&power,now) && servo_current_guard_ready(&s_group.protection,samples,now,31)) {
            err=ESP_OK;
            for(unsigned i=0;i<5 && err==ESP_OK;i++)err=write_channel(i,config->center_us[i]);
            if(err==ESP_OK) {
                motion_begin(&s_motion,config,now,++s_motion_sequence);
                s_state.enabled=s_group.group_active=true;
                s_state.deadline_ms=s_motion.deadline_ms;
                s_state.reason="motion_running";
                for(unsigned i=0;i<5;i++)s_group.pulse_us[i]=config->center_us[i];
                s_state.pulse_us=s_state.target_us=config->center_us[4];
                servo_current_guard_begin(&s_group.protection,now,31);
                ++s_group.accepted_commands;
            } else stop_locked("motion_driver_error");
        } else {
            s_state.locked_out=true;
            s_state.reason=s_group.protection.reason;
        }
    }
    s_state.last_error=err; publish(); xSemaphoreGive(s_mutex); return err;
}

esp_err_t servo_motion_refresh(uint32_t session_id)
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(s_motion.active && s_state.enabled && !s_state.locked_out &&
       session_id==s_motion.session_id) {
        err=ESP_OK; /* Compatibility ACK; there is no renewal requirement. */
    }
    publish(); xSemaphoreGive(s_mutex); return err;
}

esp_err_t servo_motion_set_frequency(uint32_t session_id, float target_hz)
{
    if(!isfinite(target_hz) || target_hz<=0)return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(s_motion.active && s_state.enabled && !s_state.locked_out &&
       session_id==s_motion.session_id) {
        if(motion_set_frequency(&s_motion,target_hz))err=ESP_OK;
    }
    /* Deliberately does not renew the lease or write PWM from the HTTP task. */
    publish(); xSemaphoreGive(s_mutex); return err;
}

static void servo_task(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        power_snapshot_t power; power_monitor_get(&power);
        navigation_snapshot_t nav; navigation_get(&nav);
        const uint64_t now = esp_timer_get_time() / 1000;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        s_group.pack_v = power.pack_v;
        s_group.cell_v[0] = power.midpoint_v;
        s_group.cell_v[1] = power.upper_cell_v;
        s_group.battery_valid=battery_fresh(&power,now);
        s_group.supply_valid=supply_fresh(&power,now);
        if (s_group.external_supply_mode) {
            s_group.low_battery=s_group.supply_valid && power.pack_v <= 7.6f;
            if (s_state.enabled && (!s_group.supply_valid || power.pack_v <= SERVO_SUPPLY_SHUTDOWN_V)) {
                const char *reason=s_group.supply_valid?"supply_undervoltage":"supply_sensor_error";
                s_group.supply_fault=(servo_supply_fault_t){.captured=true,.output_active=true,.servo=s_state.servo,.adc_valid=power.adc_valid[0],.adc_raw=power.adc_raw[0],.adc_pin_mv=power.adc_pin_mv[0],.at_ms=now,.sample_ms=power.updated_ms,.pack_v=power.pack_v,.current_a=power.channels[s_state.servo].current_a,.bus_v=power.channels[s_state.servo].bus_v};
                servo_current_guard_trip(&s_group.protection,5,reason);
                stop_locked(reason); s_state.locked_out=true;
            }
        } else if (s_group.battery_valid) {
            unsigned battery_level = servo_battery_level(power.midpoint_v, power.upper_cell_v);
            s_group.low_battery = battery_level > 0;
            if (battery_level == 2) {
                s_group.shutdown_requested = true;
                servo_current_guard_trip(&s_group.protection, 5, "battery_shutdown");
                stop_locked("battery_shutdown");
                s_state.locked_out = true;
            }
        } else if (s_state.enabled) {
            servo_current_guard_trip(&s_group.protection, 5, "battery_sensor_error");
            stop_locked("battery_sensor_error");
            s_state.locked_out = true;
        }
        s_state.bus_v = power.channels[s_state.servo].bus_v;
        s_state.current_a = power.channels[s_state.servo].current_a;
        if (s_state.enabled) {
            servo_guard_sample_t samples[5]; guard_samples(&power, samples);
            if (!servo_current_guard_step(&s_group.protection, samples, now)) {
                stop_locked(s_group.protection.reason);
                s_state.locked_out = true;
            }
        }
        if (s_state.enabled && s_state.deadline_ms && now >= s_state.deadline_ms)
            stop_locked(s_motion.active && s_motion.config.autonomous ? "motion_complete" : "connection_timeout");
        if (s_motion.active && (nav.recording || nav.calibrating || nav.accel_calibrating)) stop_locked("motion_imu_busy");
        if (s_motion.active && now-s_motion.updated_ms>=20) {
            if (!motion_advance(&s_motion,now,motion_imu_fresh(&nav,now),nav.attitude_quaternion,nav.gyro_rps)) {
                stop_locked(s_motion.reason);
            } else {
                esp_err_t err=ESP_OK;
                for(unsigned i=0;i<5 && err==ESP_OK;i++) {
                    uint16_t pulse=(uint16_t)lroundf(s_motion.output_us[i]);
                    err=write_channel(i,pulse); s_group.pulse_us[i]=pulse;
                }
                if(err!=ESP_OK)stop_locked("motion_driver_error");
            }
        }
        publish();
        bool shutdown = s_group.shutdown_requested;
        xSemaphoreGive(s_mutex);
        if (shutdown) {
            ESP_LOGE(TAG, "Cell <=3.6V: stopping PWM, Wi-Fi and all CPU computation; deep sleep without wake sources");
            for (unsigned i = 0; i < 5; ++i) {
                gpio_reset_pin(s_pins[i]);
                gpio_set_level(s_pins[i], 0);
                gpio_set_direction(s_pins[i], GPIO_MODE_OUTPUT);
                gpio_hold_en(s_pins[i]);
            }
            gpio_deep_sleep_hold_en();
            esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
            esp_deep_sleep_start();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

esp_err_t servo_test_start(void)
{
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) return ESP_ERR_NO_MEM;
    servo_current_guard_init(&s_group.protection);
    s_motion.config=motion_defaults();
    s_state.policy_selftest_passed = policy_selftest();
    if (!s_state.policy_selftest_passed) return ESP_FAIL;
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_USE_APB_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    for (unsigned i = 0; i < 5 && err == ESP_OK; ++i) {
        const ledc_channel_config_t channel = {
            .gpio_num = s_pins[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_channels[i], .timer_sel = LEDC_TIMER_0,
            .intr_type = LEDC_INTR_DISABLE, .duty = 0, .hpoint = 0,
        };
        err = ledc_channel_config(&channel);
    }
    /* Exercise the real update path at zero duty before declaring readiness. */
    if (err == ESP_OK) err = write_pulse(0);
    if (err != ESP_OK) { s_state.last_error = err; s_state.reason = "init_failed"; publish(); return err; }
    s_state.ready = true;
    stop_locked("disabled");
    publish();
    if (xTaskCreatePinnedToCore(servo_task, "servo_test", 6144, NULL, 4, NULL, 0) != pdPASS) {
        s_state.ready = false; s_state.last_error = ESP_ERR_NO_MEM; publish(); return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "S0..S4 initially LOW; group 1400..1600us; per-channel current guard and lease enabled");
    return ESP_OK;
}
