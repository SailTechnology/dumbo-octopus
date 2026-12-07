#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    float bus_v;
    float shunt_mv;
    float current_a;
    int16_t raw_shunt;
    int16_t raw_bus;
    esp_err_t error;
    uint64_t updated_ms;
} power_channel_t;

typedef struct {
    uint64_t updated_ms;
    uint32_t samples;
    uint32_t errors;
    uint32_t i2c_read_retries;
    uint64_t ina_updated_ms;
    uint32_t ina_samples, ina_poll_ms;
    bool adc_ready;
    bool adc_efuse_calibrated;
    bool battery_input_present;
    bool midpoint_connected;
    bool calibration_verified;
    int adc_raw[2];
    int adc_pin_mv[2];
    bool adc_valid[2];
    float pack_v;
    float midpoint_v;
    float upper_cell_v;
    uint16_t ina_config[2];
    power_channel_t channels[5];
} power_snapshot_t;

/* Cumulative errors stay visible as diagnostics. Boot readiness uses current
 * successful, timestamped reads so a recovered bus can become healthy again. */
static inline bool power_monitor_currently_healthy(const power_snapshot_t *power, uint64_t now)
{
    if (!power->samples || !power->adc_ready || !power->adc_efuse_calibrated ||
        now < power->updated_ms || now - power->updated_ms >= 500) return false;
    for (unsigned i = 0; i < 5; ++i)
        if (power->channels[i].error != ESP_OK || !power->channels[i].updated_ms ||
            now < power->channels[i].updated_ms || now - power->channels[i].updated_ms > 800) return false;
    return true;
}

esp_err_t power_monitor_start(void);
void power_monitor_get(power_snapshot_t *snapshot);
