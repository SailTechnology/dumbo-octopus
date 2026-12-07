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
} power_channel_t;

typedef struct {
    uint64_t updated_ms;
    uint32_t samples;
    uint32_t errors;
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

esp_err_t power_monitor_start(void);
void power_monitor_get(power_snapshot_t *snapshot);
