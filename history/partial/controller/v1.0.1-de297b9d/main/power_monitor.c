#include <string.h>
#include "board_config.h"
#include "board_i2c.h"
#include "power_monitor.h"
#include "servo_test.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "power";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static power_snapshot_t s_snapshot;
static i2c_master_dev_handle_t s_ina[2];
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cal;
static uint32_t s_i2c_read_retries;
static const adc_channel_t s_adc_channels[] = {ADC_CHANNEL_0, ADC_CHANNEL_1};

void power_monitor_get(power_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
}

static esp_err_t read_word(i2c_master_dev_handle_t device, uint8_t reg, uint16_t *word)
{
    if (!device) return ESP_ERR_INVALID_STATE;
    uint8_t bytes[2];
    uint8_t address=device==s_ina[0]?0x40:0x41;
    esp_err_t err = board_i2c_transmit_receive(device, address, &reg, 1, bytes, 2, 50);
    if (err == ESP_ERR_TIMEOUT || err == BOARD_I2C_ERR_BUSY) {
        /* Retry only this read after a shared-bus timeout. Do not reuse old
         * current data or retry any actuator/parameter write. */
        ++s_i2c_read_retries;
        vTaskDelay(1);
        err = board_i2c_transmit_receive(device, address, &reg, 1, bytes, 2, 50);
    }
    if (err == ESP_OK) *word = ((uint16_t)bytes[0] << 8) | bytes[1];
    return err;
}

static void power_task(void *argument)
{
    power_snapshot_t data = {0};
    data.adc_ready = s_adc != NULL;
    data.adc_efuse_calibrated = s_cal != NULL;
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_ina_poll_ms = 0;
    bool was_enabled = false;
    while (true) {
        servo_test_snapshot_t servo;
        servo_test_get(&servo);
        /* Timed endstop probes retain 10 Hz and the existing 250 ms gate.
         * Ordinary motion uses 5 Hz; idle INA reads use 1 Hz. Battery ADC
         * and low-voltage decisions keep the existing 100 ms task cadence. */
        data.ina_poll_ms = !servo.enabled ? POWER_INA_IDLE_POLL_MS :
            servo.deadline_ms ? POWER_INA_PROBE_POLL_MS : POWER_INA_ACTIVE_POLL_MS;
        uint64_t now_ms = esp_timer_get_time() / 1000;
        bool full_ina = (servo.enabled && !was_enabled) || !data.ina_samples ||
            now_ms - last_ina_poll_ms >= data.ina_poll_ms;
        was_enabled = servo.enabled;
        for (unsigned int chip = 0; full_ina && chip < 2; ++chip) {
            /* No I2C traffic between scheduled INA polls. Old current samples
             * retain their acquisition time even when battery ADC is fresh. */
            esp_err_t config_error = read_word(s_ina[chip], 0x00, &data.ina_config[chip]);
            if (config_error == ESP_OK && data.ina_config[chip] != (chip == 0 ? 0x7327 : 0x6327)) config_error = ESP_ERR_INVALID_RESPONSE;
            if (config_error != ESP_OK) ++data.errors;
            unsigned int count = chip == 0 ? 3 : 2;
            for (unsigned int ch = 0; ch < count; ++ch) {
                power_channel_t *item = &data.channels[chip * 3 + ch];
                uint16_t shunt = 0, bus = 0;
                esp_err_t a = read_word(s_ina[chip], 1 + 2 * ch, &shunt);
                esp_err_t b = read_word(s_ina[chip], 2 + 2 * ch, &bus);
                item->updated_ms = esp_timer_get_time() / 1000;
                item->error = config_error != ESP_OK ? config_error : a != ESP_OK ? a : b;
                if (item->error == ESP_OK) {
                    item->raw_shunt = (int16_t)shunt;
                    item->raw_bus = (int16_t)bus;
                    /* TI SBOS576: signed 13 bits, stored left-aligned by 3 bits.
                     * LSB = 40 uV shunt, 8 mV bus. Preserve negative current. */
                    item->shunt_mv = (int16_t)shunt / 8 * 0.040f;
                    item->bus_v = (int16_t)bus / 8 * 0.008f;
                    item->current_a = item->shunt_mv * 0.001f / BOARD_CURRENT_SHUNT_OHMS;
                } else {
                    ++data.errors;
                }
            }
        }
        if (full_ina) {
            last_ina_poll_ms = now_ms;
            data.ina_updated_ms = esp_timer_get_time() / 1000;
            ++data.ina_samples;
        }
        for (unsigned int ch = 0; ch < 2; ++ch) {
            int sum = 0, mv = 0;
            esp_err_t err = s_adc ? ESP_OK : ESP_ERR_INVALID_STATE;
            for (unsigned int i = 0; s_adc && i < 64 && err == ESP_OK; ++i) {
                int raw;
                err = adc_oneshot_read(s_adc, s_adc_channels[ch], &raw);
                if (err == ESP_OK) sum += raw;
            }
            data.adc_raw[ch] = sum / 64;
            if (err == ESP_OK && s_cal) err = adc_cali_raw_to_voltage(s_cal, data.adc_raw[ch], &mv);
            /* Do not invent a raw/4095*3.3 transfer curve if eFuse calibration is absent.
             * ESP32-S3 12 dB attenuation is characterized over about 150..3100 mV. */
            data.adc_pin_mv[ch] = mv;
            data.adc_valid[ch] = err == ESP_OK && s_cal && mv >= 150 && mv <= 3100 && data.adc_raw[ch] < 4090;
            if (err != ESP_OK) ++data.errors;
        }
        data.pack_v = data.adc_pin_mv[0] * .001f * BOARD_BATTERY_PACK_DIVIDER * BOARD_BATTERY_PACK_CALIBRATION;
        data.midpoint_v = data.adc_pin_mv[1] * .001f * BOARD_BATTERY_MID_DIVIDER;
        data.battery_input_present = data.adc_valid[0] && data.pack_v > 1.0f;
        data.midpoint_connected = data.adc_valid[1] && data.midpoint_v > .5f && data.midpoint_v < data.pack_v;
        data.upper_cell_v = data.pack_v - data.midpoint_v;
        ++data.samples;
        data.i2c_read_retries = s_i2c_read_retries;
        data.updated_ms = esp_timer_get_time() / 1000;
        portENTER_CRITICAL(&s_lock);
        s_snapshot = data;
        portEXIT_CRITICAL(&s_lock);
        if (data.samples % 50 == 1) {
            ESP_LOGI(TAG, "pack=%.3fV mid=%.3fV ADC=%d/%d input=%d I=%.3f,%.3f,%.3f,%.3f,%.3fA errors=%lu",
                     data.pack_v, data.midpoint_v, data.adc_raw[0], data.adc_raw[1], data.battery_input_present,
                     data.channels[0].current_a, data.channels[1].current_a, data.channels[2].current_a,
                     data.channels[3].current_a, data.channels[4].current_a, (unsigned long)data.errors);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));
    }
}

esp_err_t power_monitor_start(void)
{
    esp_err_t first_error = board_i2c_init();
    if (first_error == ESP_OK) {
        for (unsigned int i = 0; i < 2; ++i) {
            const i2c_device_config_t config = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = i == 0 ? 0x40 : 0x41,
                .scl_speed_hz = 100000,
            };
            esp_err_t err = board_i2c_add_device(&config, &s_ina[i]);
            /* Four-sample average, 1.1 ms per shunt/bus conversion, continuous.
             * U3 CH3 is unwired and stays disabled. U1=0x7327, U3=0x6327. */
            const uint16_t configuration = i == 0 ? 0x7327 : 0x6327;
            const uint8_t message[] = {0, configuration >> 8, configuration & 0xff};
            if (err == ESP_OK) err = board_i2c_transmit(s_ina[i], 0x40+i, message, sizeof(message), 50);
            uint16_t actual = 0;
            if (err == ESP_OK) err = read_word(s_ina[i], 0, &actual);
            if (err == ESP_OK && actual != configuration) err = ESP_ERR_INVALID_RESPONSE;
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "INA %u configuration: %s", i, esp_err_to_name(err));
                if (first_error == ESP_OK) first_error = err;
            }
        }
    }
    const adc_oneshot_unit_init_cfg_t adc_config = {.unit_id = ADC_UNIT_1};
    esp_err_t err = adc_oneshot_new_unit(&adc_config, &s_adc);
    const adc_oneshot_chan_cfg_t channel = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    for (unsigned int i = 0; err == ESP_OK && i < 2; ++i) err = adc_oneshot_config_channel(s_adc, s_adc_channels[i], &channel);
    if (err != ESP_OK && first_error == ESP_OK) first_error = err;
    const adc_cali_curve_fitting_config_t cal_config = {
        .unit_id = ADC_UNIT_1, .chan = ADC_CHANNEL_0, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_cali_create_scheme_curve_fitting(&cal_config, &s_cal);
    if (err != ESP_OK) ESP_LOGW(TAG, "ADC eFuse calibration unavailable: %s; voltages invalid", esp_err_to_name(err));
    /* Current sensing preempts the priority-3 optical sampler. The board
     * wrapper supplies priority inheritance around the driver's semaphore. */
    if (xTaskCreate(power_task, "power_monitor", 4096, NULL, 4, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    return first_error;
}
