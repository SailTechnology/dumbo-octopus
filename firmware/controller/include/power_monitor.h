#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define POWER_INA_ACTIVE_POLL_MS 200U
#define POWER_INA_IDLE_POLL_MS 1000U
#define POWER_INA_PROBE_POLL_MS 100U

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
    uint32_t ina_i2c_hz[2], ina_i2c_fallbacks[2];
    uint32_t ina_slot_deferrals, ina_forced_reads, ina_max_read_us;
    uint32_t ina_last_scan_us;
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

/* Display/logging/boot health, not actuator protection. Slow idle polling must
 * not make healthy current channels blink invalid during every one-second gap. */
static inline unsigned power_monitor_current_max_age_ms(const power_snapshot_t *power)
{
    return power->ina_poll_ms == POWER_INA_IDLE_POLL_MS ? 1300U : 800U;
}

/* Cumulative errors stay visible as diagnostics. Boot readiness uses current
 * successful, timestamped reads so a recovered bus can become healthy again. */
static inline bool power_monitor_currently_healthy(const power_snapshot_t *power, uint64_t now)
{
    if (!power->samples || !power->adc_ready || !power->adc_efuse_calibrated ||
        now < power->updated_ms || now - power->updated_ms >= 500) return false;
    /* Boot/OTA readiness only. Active-current protection retains its own
     * stricter sample-age thresholds in servo_current_guard.h. */
    unsigned max_ina_age = power_monitor_current_max_age_ms(power);
    for (unsigned i = 0; i < 5; ++i)
        if (power->channels[i].error != ESP_OK || !power->channels[i].updated_ms ||
            now < power->channels[i].updated_ms || now - power->channels[i].updated_ms > max_ina_age) return false;
    return true;
}

esp_err_t power_monitor_start(void);
void power_monitor_get(power_snapshot_t *snapshot);
/* Sampler lends one idle slot to one INA register read. Battery ADC continues
 * on its own 100 ms task; loss of the sampler has a power-task fallback. */
bool power_monitor_bus_step(int64_t deadline_us, bool use_direct);
