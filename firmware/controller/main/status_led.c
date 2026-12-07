#include <string.h>

#include "board_config.h"
#include "peripheral_probe.h"
#include "status_led.h"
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
    while (true) {
        uint64_t now = esp_timer_get_time() / 1000;
        bool connected;
        bool ever_connected;
        portENTER_CRITICAL(&s_lock);
        connected = s_has_ip;
        ever_connected = s_ever_connected;
        portEXIT_CRITICAL(&s_lock);
        peripheral_probe_result_t peripherals;
        peripheral_probe_get(&peripherals);
        uint8_t red = 0, green = 0, blue = 0;
        const char *state;
        if (now < 1500) {
            state = "boot";
            blue = BOARD_STATUS_LED_MAX_BRIGHTNESS;
        } else if (peripherals.complete && (!identity_ok(&peripherals.imu) || !identity_ok(&peripherals.ina[0]) || !identity_ok(&peripherals.ina[1]))) {
            state = "peripheral_fault";
            red = now % 1500 < 150 || (now % 1500 >= 300 && now % 1500 < 450) ? BOARD_STATUS_LED_MAX_BRIGHTNESS : 0;
        } else if (!peripherals.complete || !connected) {
            state = !peripherals.complete ? "checking" : ever_connected ? "wifi_lost" : "connecting";
            unsigned int phase = now % 2000;
            unsigned int triangle = phase < 1000 ? phase : 2000 - phase;
            uint8_t level = 2 + (BOARD_STATUS_LED_MAX_BRIGHTNESS - 2) * triangle / 1000;
            if (ever_connected && peripherals.complete) {
                level = now % 500 < 250 ? BOARD_STATUS_LED_MAX_BRIGHTNESS : 0;
            }
            red = green = level;
        } else {
            state = "ready";
            green = now % 2000 < 300 ? BOARD_STATUS_LED_MAX_BRIGHTNESS : 0;
        }
        if (!previous_state || strcmp(previous_state, state) != 0) {
            ESP_LOGI(TAG, "state=%s (onboard GPIO21, external GPIO38)", state);
            previous_state = state;
        }
        for (unsigned int i = 0; i < 2; ++i) {
            if (!s_pixels[i].ready) {
                continue;
            }
            esp_err_t err = pixel_send(&s_pixels[i], red, green, blue);
            if (err == ESP_OK) {
                ++frames;
            } else {
                ++errors;
                ESP_LOGE(TAG, "LED %u transmission failed: %s", i, esp_err_to_name(err));
            }
        }
        const status_led_snapshot_t snapshot = {
            .state = state,
            .onboard_driver_ready = s_pixels[0].ready,
            .external_driver_ready = s_pixels[1].ready,
            .frames_sent = frames,
            .transmit_errors = errors,
            .red = red, .green = green, .blue = blue,
        };
        portENTER_CRITICAL(&s_lock);
        s_snapshot = snapshot;
        portEXIT_CRITICAL(&s_lock);
        vTaskDelay(pdMS_TO_TICKS(50));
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
    if (xTaskCreate(status_task, "status_led", 3072, NULL, 1, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return first_error;
}
