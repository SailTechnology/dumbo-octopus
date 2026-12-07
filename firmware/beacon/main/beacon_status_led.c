#include <string.h>
#include "beacon_status_led.h"
#include "beacon_control.h"
#include "beacon_device.h"
#include "ota_update.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

_Static_assert(((1ULL << BEACON_STATUS_LED_GPIO) & BEACON_GPIO_MASK) == 0,
               "Status LED must not use a power-head gate GPIO");

static const char *TAG = "beacon_led";
static portMUX_TYPE s_led_mux = portMUX_INITIALIZER_UNLOCKED;
static beacon_status_led_snapshot_t s_status = {.state = "not_started"};
static rmt_channel_handle_t s_channel;
static rmt_encoder_handle_t s_encoder;
/* One task owns this persistent buffer; it waits for TX completion before reuse. */
static rmt_symbol_word_t s_symbols[25];

void beacon_status_led_get(beacon_status_led_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_led_mux);
    *snapshot = s_status;
    portEXIT_CRITICAL(&s_led_mux);
}

static void publish(const beacon_status_led_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_led_mux);
    s_status = *snapshot;
    portEXIT_CRITICAL(&s_led_mux);
}

static esp_err_t send_pixel(uint8_t red, uint8_t green, uint8_t blue)
{
    /* Reuse the controller's verified onboard RGB order, 20 MHz RMT timing
     * and 300 us latch. RMT transmits the entire pixel without CPU bit-banging. */
    const uint8_t rgb[] = {red, green, blue};
    const rmt_symbol_word_t zero = {.level0 = 1, .duration0 = 7, .level1 = 0, .duration1 = 18};
    const rmt_symbol_word_t one = {.level0 = 1, .duration0 = 16, .level1 = 0, .duration1 = 9};
    for (unsigned byte = 0; byte < 3; ++byte)
        for (unsigned bit = 0; bit < 8; ++bit)
            s_symbols[byte * 8 + bit] = rgb[byte] & (0x80 >> bit) ? one : zero;
    s_symbols[24] = (rmt_symbol_word_t){.level0 = 0, .duration0 = 3000, .level1 = 0, .duration1 = 3000};
    const rmt_transmit_config_t tx = {.loop_count = 0, .flags.eot_level = 0};
    esp_err_t err = rmt_transmit(s_channel, s_encoder, s_symbols, sizeof(s_symbols), &tx);
    if (err == ESP_OK) err = rmt_tx_wait_all_done(s_channel, 100);
    if (err != ESP_OK) {
        /* Do not reuse the source buffer after an incomplete transfer. */
        rmt_disable(s_channel);
    }
    return err;
}

static void status_task(void *argument)
{
    (void)argument;
    beacon_status_led_snapshot_t status;
    beacon_status_led_get(&status);
    bool ever_connected = false;
    const char *previous_state = NULL;
    while (true) {
        uint64_t now = (uint64_t)esp_timer_get_time() / 1000;
        bool connected = beacon_network_ready();
        ever_connected |= connected;
        beacon_snapshot_t outputs;
        beacon_control_snapshot(&outputs);
        uint8_t red = 0, green = 0, blue = 0;
        const uint8_t peak = BEACON_STATUS_LED_MAX_BRIGHTNESS;
        const char *state;
        if (ota_update_is_busy()) {
            state = "ota";
            red = blue = now % 250 < 125 ? peak : 0;
        } else if (now < 1500) {
            state = "boot";
            blue = peak;
        } else if (outputs.core.timing_fault || !beacon_control_healthy()) {
            state = "timer_fault";
            unsigned phase = now % 1500;
            red = phase < 150 || (phase >= 300 && phase < 450) ? peak : 0;
        } else if (outputs.core.optical_active) {
            state = outputs.core.optical_test ? "optical_test" : "optical_live";
            /* Offline transmission remains visible even without Wi-Fi. This
             * indicates the transmitter mode, never successful reception. */
            green = blue = now % 500 < 250 ? peak : 0;
        } else if (!connected) {
            state = ever_connected ? "wifi_lost" : "connecting";
            unsigned phase = now % 2000;
            unsigned triangle = phase < 1000 ? phase : 2000 - phase;
            uint8_t level = ever_connected ? (now % 500 < 250 ? peak : 0) :
                2 + (peak - 2) * triangle / 1000;
            red = green = level;
        } else if (!ota_update_boot_confirmed()) {
            state = "boot_check";
            blue = now % 1000 < 500 ? peak : 0;
        } else if (outputs.core.running || outputs.core.identifying) {
            state = outputs.core.identifying ? "identifying" : "modulation";
            green = blue = now % 1000 < 500 ? peak : 0;
        } else {
            state = "ready";
            green = now % 2000 < 300 ? peak : 0;
        }
        if (!status.driver_ready) state = "driver_fault";
        if (status.driver_ready &&
            (red != status.red || green != status.green || blue != status.blue)) {
            esp_err_t err = send_pixel(red, green, blue);
            status.last_error = err;
            if (err == ESP_OK) {
                ++status.frames_sent;
                status.red = red; status.green = green; status.blue = blue;
            } else {
                ++status.transmit_errors;
                status.driver_ready = false;
                state = "driver_fault";
                ESP_LOGE(TAG, "GPIO21 transmission: %s", esp_err_to_name(err));
            }
        }
        status.state = state;
        publish(&status);
        if (!previous_state || strcmp(previous_state, state)) {
            ESP_LOGI(TAG, "state=%s (onboard GPIO21, RGB)", state);
            previous_state = state;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

esp_err_t beacon_status_led_start(void)
{
    const rmt_tx_channel_config_t config = {
        .gpio_num = BEACON_STATUS_LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 20000000,
        .mem_block_symbols = 64,
        .trans_queue_depth = 1,
    };
    beacon_status_led_snapshot_t status = {.state = "boot"};
    esp_err_t err = rmt_new_tx_channel(&config, &s_channel);
    const rmt_copy_encoder_config_t encoder = {};
    if (err == ESP_OK) err = rmt_new_copy_encoder(&encoder, &s_encoder);
    if (err == ESP_OK) err = rmt_enable(s_channel);
    if (err == ESP_OK) err = send_pixel(0, 0, BEACON_STATUS_LED_MAX_BRIGHTNESS);
    if (err == ESP_OK) {
        status.driver_ready = true;
        status.frames_sent = 1;
        status.blue = BEACON_STATUS_LED_MAX_BRIGHTNESS;
        publish(&status);
        if (xTaskCreate(status_task, "beacon_led", 4096, NULL, 1, NULL) == pdPASS) return ESP_OK;
        err = ESP_ERR_NO_MEM;
    }
    if (s_channel) {
        rmt_disable(s_channel);
        rmt_del_channel(s_channel);
        s_channel = NULL;
    }
    if (s_encoder) {
        rmt_del_encoder(s_encoder);
        s_encoder = NULL;
    }
    status.state = "driver_fault";
    status.driver_ready = false;
    status.last_error = err;
    status.transmit_errors = 1;
    publish(&status);
    return err;
}
