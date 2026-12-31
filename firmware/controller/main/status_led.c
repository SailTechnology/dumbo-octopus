#include <string.h>

#include "board_config.h"
#include "peripheral_probe.h"
#include "status_led.h"
#include "status_led_policy.h"
#include "pool_sample.h"
#include "navigation.h"
#include "ota_update.h"
#include "servo_test.h"
#include "fin_bench.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

_Static_assert(BOARD_STATUS_LED_MAX_BRIGHTNESS >= 2 && BOARD_STATUS_LED_MAX_BRIGHTNESS <= 255,
               "Status LED brightness must fit in one byte");

typedef struct {
    rmt_channel_handle_t channel;
    rmt_encoder_handle_t encoder;
    rmt_symbol_word_t symbols[25];
    bool ready;
    bool rgb_order;
} status_pixel_t;

static const char *TAG = "status_led";
static status_pixel_t s_pixels[2];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static status_led_snapshot_t s_snapshot = {.state = "boot"};
static bool s_has_ip;
static bool s_ever_connected;
static bool s_task_ready;
static status_led_test_snapshot_t s_test = {
    .mode = STATUS_LED_TEST_RESTORE, .reason = "not_started"
};
static bool identity_ok(const peripheral_id_result_t *device);

static const char *test_busy_reason(void)
{
    if (pool_sample_live()) return "pool_sampling";
    if (ota_update_is_busy()) return "ota_busy";
    servo_test_snapshot_t servo;
    servo_test_get(&servo);
    servo_group_snapshot_t group;
    servo_group_get(&group);
    if (group.low_battery || group.protection.latched || group.shutdown_requested) return "power_protection";
    if (servo.enabled) return "servo_busy";
    if (movement_fault_reason(servo.reason)) return "motion_fault";
    peripheral_probe_result_t peripherals; peripheral_probe_get(&peripherals);
    if(peripherals.complete && (!identity_ok(&peripherals.imu) ||
       !identity_ok(&peripherals.ina[0]) || !identity_ok(&peripherals.ina[1])))return "peripheral_fault";
    navigation_snapshot_t nav;
    navigation_get(&nav);
    if (nav.recording || nav.calibrating || nav.accel_calibrating) return "imu_busy";
    return NULL;
}

void status_led_test_get(status_led_test_snapshot_t *snapshot)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_test;
    snapshot->driver_ready[0] = s_snapshot.onboard_driver_ready;
    snapshot->driver_ready[1] = s_snapshot.external_driver_ready;
    portEXIT_CRITICAL(&s_lock);
    snapshot->remaining_ms = snapshot->active && snapshot->deadline_us > now ?
        (uint32_t)((snapshot->deadline_us - now + 999) / 1000) : 0;
}

esp_err_t status_led_test_command(status_led_test_mode_t mode, unsigned peak,
                                  unsigned lease_ms)
{
    return status_led_test_command_profile(mode, peak, lease_ms, STATUS_LED_TEST_SLOW);
}

esp_err_t status_led_test_command_profile(status_led_test_mode_t mode, unsigned peak,
                                         unsigned lease_ms, status_led_test_profile_t profile)
{
    if (!status_led_test_profile_valid(profile)) return ESP_ERR_INVALID_ARG;
    if (mode != STATUS_LED_TEST_RESTORE &&
        !status_led_test_profile_parameters_valid(mode, peak, lease_ms, profile)) return ESP_ERR_INVALID_ARG;
    /* Restore remains available while OTA or another operation is running. */
    if (mode != STATUS_LED_TEST_RESTORE && test_busy_reason()) return ESP_ERR_INVALID_STATE;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    if (mode != STATUS_LED_TEST_RESTORE && (!s_task_ready ||
        !s_snapshot.onboard_driver_ready || !s_snapshot.external_driver_ready)) {
        portEXIT_CRITICAL(&s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    uint32_t id = s_test.command_id + 1;
    s_test = (status_led_test_snapshot_t){
        .active = mode != STATUS_LED_TEST_RESTORE, .mode = mode, .profile = profile,
        .peak = mode != STATUS_LED_TEST_RESTORE ? peak : 0,
        .command_id = id, .reason = mode == STATUS_LED_TEST_RESTORE ? "manual_restore" : "pending",
        .deadline_us = mode == STATUS_LED_TEST_RESTORE ? 0 : now + (int64_t)lease_ms * 1000,
    };
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

esp_err_t status_led_test_refresh(uint32_t command_id, unsigned peak, unsigned lease_ms)
{
    if (peak > STATUS_LED_TEST_MAX_PEAK || lease_ms < 1000 ||
        lease_ms > STATUS_LED_TEST_MAX_LEASE_MS) return ESP_ERR_INVALID_ARG;
    if (test_busy_reason()) return ESP_ERR_INVALID_STATE;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    if (!s_test.active || s_test.command_id != command_id || !s_task_ready ||
        !s_snapshot.onboard_driver_ready || !s_snapshot.external_driver_ready) {
        portEXIT_CRITICAL(&s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    if (s_test.peak != peak) {
        s_test.peak = peak;
        ++s_test.command_id;
        s_test.output_command_id = 0;
    }
    s_test.deadline_us = now + (int64_t)lease_ms * 1000;
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

void status_led_network_changed(bool has_ip)
{
    portENTER_CRITICAL(&s_lock);
    s_has_ip = has_ip;
    s_ever_connected |= has_ip;
    portEXIT_CRITICAL(&s_lock);
}

void status_led_get(status_led_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
}

static esp_err_t pixel_initialize(status_pixel_t *pixel, gpio_num_t pin)
{
    const rmt_tx_channel_config_t config = {
        .gpio_num = pin,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 20000000,
        .mem_block_symbols = 64,
        .trans_queue_depth = 1,
    };
    esp_err_t err = rmt_new_tx_channel(&config, &pixel->channel);
    if (err != ESP_OK) {
        return err;
    }
    const rmt_copy_encoder_config_t encoder = {};
    err = rmt_new_copy_encoder(&encoder, &pixel->encoder);
    if (err == ESP_OK) {
        err = rmt_enable(pixel->channel);
    }
    if (err != ESP_OK) {
        if (pixel->encoder) {
            rmt_del_encoder(pixel->encoder);
            pixel->encoder = NULL;
        }
        rmt_del_channel(pixel->channel);
        pixel->channel = NULL;
        return err;
    }
    pixel->ready = true;
    return ESP_OK;
}

static esp_err_t pixel_send(status_pixel_t *pixel, uint8_t red, uint8_t green, uint8_t blue)
{
    /* The onboard revision uses RGB; the external pixel uses GRB.
     * Confirmed by the user's green-outside/red-onboard observation.
     * One complete 800 kbit/s frame fits inside RMT memory. */
    const uint8_t grb[] = {pixel->rgb_order ? red : green,
                           pixel->rgb_order ? green : red, blue};
    const rmt_symbol_word_t zero = {.level0 = 1, .duration0 = 7, .level1 = 0, .duration1 = 18};
    const rmt_symbol_word_t one = {.level0 = 1, .duration0 = 16, .level1 = 0, .duration1 = 9};
    for (unsigned int byte = 0; byte < 3; ++byte) {
        for (unsigned int bit = 0; bit < 8; ++bit) {
            pixel->symbols[byte * 8 + bit] = (grb[byte] & (0x80 >> bit)) ? one : zero;
        }
    }
    /* 300 us LOW latch, including newer WS2812 variants. */
    pixel->symbols[24] = (rmt_symbol_word_t){.level0 = 0, .duration0 = 3000, .level1 = 0, .duration1 = 3000};
    const rmt_transmit_config_t tx = {.loop_count = 0, .flags.eot_level = 0};
    esp_err_t err = rmt_transmit(pixel->channel, pixel->encoder, pixel->symbols, sizeof(pixel->symbols), &tx);
    if (err == ESP_OK) {
        err = rmt_tx_wait_all_done(pixel->channel, 100);
    }
    if (err != ESP_OK) {
        /* Quiesce this channel before its source buffer can be reused. */
        rmt_disable(pixel->channel);
        pixel->ready = false;
    }
    return err;
}

static bool identity_ok(const peripheral_id_result_t *device)
{
    return device->error == ESP_OK && device->matching_reads == PERIPHERAL_ID_CHECK_COUNT;
}

static void status_task(void *argument)
{
    const char *previous_state = NULL;
    uint32_t frames = 0;
    uint32_t errors = 0;
    uint8_t previous_rgb[2][3] = {{255, 255, 255}, {255, 255, 255}};
    uint32_t previous_command = 0;
    uint32_t indicator_session = 0;
    uint64_t limited_until_ms = 0;
    while (true) {
        int64_t now_us = esp_timer_get_time();
        uint64_t now = now_us / 1000;
        status_led_test_snapshot_t test;
        status_led_test_get(&test);
        if (test.active) {
            const char *reason = test_busy_reason();
            if (!reason && status_led_test_lease_expired(test.deadline_us, now_us)) reason = "lease_expired";
            if (!reason && (!s_pixels[0].ready || !s_pixels[1].ready)) reason = "driver_error";
            portENTER_CRITICAL(&s_lock);
            if (s_test.command_id == test.command_id && s_test.active) {
                if (reason) {
                    s_test.active = false;
                    s_test.mode = STATUS_LED_TEST_RESTORE;
                    s_test.reason = reason;
                } else if (!s_test.phase_start_us) {
                    s_test.phase_start_us = now_us;
                    s_test.reason = "active";
                }
                test = s_test;
            }
            portEXIT_CRITICAL(&s_lock);
        }
        peripheral_probe_result_t peripherals;
        peripheral_probe_get(&peripherals);
        servo_group_snapshot_t group; servo_group_get(&group);
        servo_test_snapshot_t servo; servo_test_get(&servo);
        motion_snapshot_t motion; servo_motion_get(&motion);
        servo_pool_trial_snapshot_t pool_trial; servo_pool_trial_get(&pool_trial);
        if(!motion.active || motion.session_id!=indicator_session)limited_until_ms=0;
        indicator_session=motion.session_id;
        if(motion.active && motion.saturated)limited_until_ms=now+1000;
        portENTER_CRITICAL(&s_lock);
        bool connected=s_has_ip;
        portEXIT_CRITICAL(&s_lock);
        status_indicator_t battery=battery_indicator(group.battery_valid,connected,group.cell_v[0],group.cell_v[1],now,BOARD_STATUS_LED_MAX_BRIGHTNESS);
        bool fault=group.protection.latched || group.shutdown_requested ||
            pool_trial.sequence.state==POOL_TRIAL_FAILED ||
            (peripherals.complete && (!identity_ok(&peripherals.imu) || !identity_ok(&peripherals.ina[0]) || !identity_ok(&peripherals.ina[1]))) ||
            movement_fault_reason(servo.reason);
        const movement_status_t movement_status={.fault=fault,.ota=ota_update_is_busy(),.enabled=group.enabled,
            .generator=motion.active,.stabilize=motion.config.stabilize,.autonomous=motion.config.autonomous,
            .saturated=motion.active && now<limited_until_ms,.phase_rad=motion.phase_rad,
            .remaining_ms=motion.end_ms>now?motion.end_ms-now:0,.stop_reason=servo.reason};
        status_indicator_t movement=movement_indicator(&movement_status,now,BOARD_STATUS_LED_MAX_BRIGHTNESS);
        /* External pixel only. Fault, OTA and the battery indicator retain priority. */
        if(pool_trial.sequence.state==POOL_TRIAL_RUNNING && motion.active && group.enabled &&
           pool_trial.water.session==motion.session_id && pool_trial.water.task.wrist_grasp &&
           pool_trial.water.task.grasp_auto_release && pool_trial.water.grasp_cue &&
           !fault && !movement_status.ota){
            movement=(status_indicator_t){{BOARD_STATUS_LED_MAX_BRIGHTNESS,0,BOARD_STATUS_LED_MAX_BRIGHTNESS},"grasp_release"};
        }
        if(pool_trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT && !fault && !movement_status.ota) {
            movement=(status_indicator_t){{0,BOARD_STATUS_LED_MAX_BRIGHTNESS,BOARD_STATUS_LED_MAX_BRIGHTNESS},"pool_trial_wait_placement"};
        }
        uint64_t remaining=0;
        const char *capture_stop=group.low_battery?"battery_low":group.shutdown_requested?"power_shutdown":
            group.protection.latched?"protection_latched":fault?"hardware_fault":movement_status.ota?"ota_busy":
            group.enabled||servo.enabled?"pwm_active":test.active?"led_test":!s_pixels[1].ready?"led_unavailable":NULL;
        ps_phase_t phase=pool_sample_tick(now_us,capture_stop,&remaining);
        ps_run_t capture;pool_sample_summary(&capture);
        bool sample_display=phase!=PS_IDLE && !fault && !movement_status.ota && !group.enabled && !servo.enabled;
        if(sample_display)
            movement=sample_indicator(phase,remaining,now,BOARD_STATUS_LED_MAX_BRIGHTNESS);
        const char *state=movement.state;
        uint8_t red=movement.rgb[0],green=movement.rgb[1],blue=movement.rgb[2];
        if (test.active) {
            state = "optical_led_test";
            red = blue = 0;
            green = 0;
        }
        if (!previous_state || strcmp(previous_state, state) != 0) {
            ESP_LOGI(TAG, "state=%s (onboard GPIO21, external GPIO38)", state);
            previous_state = state;
        }
        for (unsigned int i = 0; i < 2; ++i) {
            if (!s_pixels[i].ready) {
                continue;
            }
            uint8_t level = test.active ? status_led_test_level(test.profile, test.mode, i, test.peak,
                                                              test.phase_start_us, now_us) : 0;
            bool on = level > 0;
            uint8_t rgb[3];
            memcpy(rgb,i==0?battery.rgb:movement.rgb,sizeof(rgb));
            if(test.active) {rgb[0]=rgb[2]=0;rgb[1]=level;}
            char bench_token[33];int bench_edge=-1;
            if(i==1 && !test.active && !fault && !movement_status.ota && !pool_sample_live())
                bench_edge=fin_bench_light(rgb,BOARD_STATUS_LED_MAX_BRIGHTNESS,bench_token);
            /* A steady color needs only one frame; keep the latched output.
             * Explicit optical-test commands still force their first frame. */
            if ((!test.active || test.command_id == previous_command) &&
                memcmp(rgb, previous_rgb[i], sizeof(rgb)) == 0) continue;
            esp_err_t err = pixel_send(&s_pixels[i], rgb[0], rgb[1], rgb[2]);
            if (err == ESP_OK) {
                ++frames;
                memcpy(previous_rgb[i], rgb, sizeof(rgb));
                int64_t emitted = esp_timer_get_time();
                if(bench_edge>=0)fin_bench_light_sent(bench_edge,bench_token,emitted);
                if(i==1 && sample_display && !test.active)
                    pool_sample_led_applied(capture.id,phase,emitted);
                portENTER_CRITICAL(&s_lock);
                if (test.command_id == s_test.command_id) {
                    if (s_test.updates[i] && s_test.emitted_on[i] != on) ++s_test.edges[i];
                    ++s_test.updates[i];
                    s_test.emitted_on[i] = on;
                    s_test.emitted_green[i] = rgb[1];
                    s_test.last_emit_us[i] = emitted;
                }
                portEXIT_CRITICAL(&s_lock);
            } else {
                ++errors;
                ESP_LOGE(TAG, "LED %u transmission failed: %s", i, esp_err_to_name(err));
            }
        }
        previous_command = test.command_id;
        const status_led_snapshot_t snapshot = {
            .state = state, .battery_state=test.active?"optical_led_test":battery.state,
            .onboard_rgb={previous_rgb[0][0],previous_rgb[0][1],previous_rgb[0][2]},
            .external_rgb={previous_rgb[1][0],previous_rgb[1][1],previous_rgb[1][2]},
            .onboard_driver_ready = s_pixels[0].ready,
            .external_driver_ready = s_pixels[1].ready,
            .frames_sent = frames,
            .transmit_errors = errors,
            .red = red, .green = green, .blue = blue,
        };
        portENTER_CRITICAL(&s_lock);
        s_snapshot = snapshot;
        if (test.command_id == s_test.command_id && s_pixels[0].ready && s_pixels[1].ready)
            s_test.output_command_id = test.command_id;
        portEXIT_CRITICAL(&s_lock);
        vTaskDelay(pdMS_TO_TICKS(test.active ? (test.profile == STATUS_LED_TEST_FAST ? 2 : 5) :
                                ps_live(phase) ? 10 : 50));
    }
}

esp_err_t status_led_start(void)
{
    const gpio_num_t pins[] = {BOARD_ONBOARD_LED_GPIO, BOARD_EXTERNAL_LED_GPIO};
    esp_err_t first_error = ESP_OK;
    for (unsigned int i = 0; i < 2; ++i) {
        s_pixels[i].rgb_order = i == 0;
        esp_err_t err = pixel_initialize(&s_pixels[i], pins[i]);
        if (err != ESP_OK) {
            if (first_error == ESP_OK) {
                first_error = err;
            }
            ESP_LOGE(TAG, "GPIO%d driver initialization: %s", pins[i], esp_err_to_name(err));
        }
    }
    if (!BOARD_STATUS_LEDS_ENABLED) {
        for (unsigned int i = 0; i < 2; ++i) {
            if (!s_pixels[i].ready) continue;
            esp_err_t err = pixel_send(&s_pixels[i], 0, 0, 0);
            if (err == ESP_OK) ++s_snapshot.frames_sent;
            else {
                ++s_snapshot.transmit_errors;
                if (first_error == ESP_OK) first_error = err;
            }
        }
        s_snapshot.state = "off";
        s_snapshot.onboard_driver_ready = s_pixels[0].ready;
        s_snapshot.external_driver_ready = s_pixels[1].ready;
        ESP_LOGI(TAG, "Both status LEDs disabled; black frames sent, no periodic LED task");
        return first_error;
    }
    if (xTaskCreate(status_task, "status_led", 6144, NULL, 1, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    portENTER_CRITICAL(&s_lock);
    s_task_ready = true;
    portEXIT_CRITICAL(&s_lock);
    return first_error;
}
