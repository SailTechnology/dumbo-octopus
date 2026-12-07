#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define PERIPHERAL_ID_CHECK_COUNT 16

typedef struct {
    esp_err_t error;
    uint16_t manufacturer_id;
    uint16_t device_id;
    uint8_t reads_attempted;
    uint8_t matching_reads;
    bool address_ack;
} peripheral_id_result_t;

typedef struct {
    bool complete;
    int64_t checked_at_ms;
    esp_err_t i2c_bus_error;
    int sda_idle;
    int scl_idle;
    uint8_t i2c_addresses[112];
    uint8_t i2c_address_count;
    peripheral_id_result_t imu;
    peripheral_id_result_t ina[2];
} peripheral_probe_result_t;

/* One startup check: read IDs only; never changes sensor mode or PWM outputs. */
void peripheral_probe_run(void);
void peripheral_probe_get(peripheral_probe_result_t *result);
