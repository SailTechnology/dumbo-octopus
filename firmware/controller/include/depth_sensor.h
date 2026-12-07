#pragma once
#include "depth_i2c_protocol.h"
#include "esp_err.h"
#include "esp_http_server.h"
#include <stdbool.h>
#include <stdint.h>

#define DEPTH_MEDIUM_RATE_HZ 20u
#define DEPTH_FAST_RATE_HZ 50u
static inline bool depth_rate_supported(unsigned hz) {
  return hz == 5 || hz == 10 || hz == DEPTH_MEDIUM_RATE_HZ ||
         hz == DEPTH_FAST_RATE_HZ;
}

typedef struct {
  unsigned rate_hz;
  float rho;
  unsigned timeout_ms;
} depth_config_t;

typedef enum {
  DEPTH_STAGE_NONE = 0,
  DEPTH_STAGE_BUS_INIT,
  DEPTH_STAGE_DEVICE_PROBE,
  DEPTH_STAGE_DEVICE_ADD,
  DEPTH_STAGE_RESET,
  DEPTH_STAGE_PROM_READ,
  DEPTH_STAGE_PROM_CRC,
  DEPTH_STAGE_D1_CONVERT,
  DEPTH_STAGE_D1_READ,
  DEPTH_STAGE_D2_CONVERT,
  DEPTH_STAGE_D2_READ,
  DEPTH_STAGE_CALCULATE,
  DEPTH_STAGE_BUS_RECOVERY,
} depth_stage_t;

typedef struct {
  bool started, valid, zeroed, device_ack, prom_valid;
  uint64_t age_ms, sample_time_ms, sample_time_us, sample_interval_us;
  uint32_t missed_sample_slots;
  double measured_rate_hz;
  int32_t pressure_pa, temperature_centi_c;
  uint32_t surface_pa;
  uint16_t prom[7];
  uint8_t prom_crc_read, prom_crc_calculated;
  uint8_t i2c_address;
  uint32_t scl_hz;
  depth_model_t model;
  uint32_t i2c_errors, bus_resets, sample_count, consecutive_errors;
  uint32_t read_retries, recovered_reads, sensor_reinitializations;
  uint64_t max_sample_gap_us;
  bool recovering;
  uint64_t last_reply_ms;
  uint32_t last_period_ms, min_period_ms, max_period_ms;
  esp_err_t last_error;
  depth_stage_t last_error_stage, last_fault_stage;
  uint64_t last_fault_us;
  esp_err_t last_fault_error;
  int idle_sda, idle_scl;
  float rho, depth_m;
  depth_config_t config;
} depth_snapshot_t;

/* Start once. I2C_NUM_1 exclusively owns SDA=GPIO44 and SCL=GPIO43. */
esp_err_t depth_start(void);
esp_err_t depth_configure(const depth_config_t *config);
esp_err_t depth_zero(void);
void depth_snapshot(depth_snapshot_t *out);
const char *depth_stage_name(depth_stage_t stage);
esp_err_t depth_http_register(httpd_handle_t server);
