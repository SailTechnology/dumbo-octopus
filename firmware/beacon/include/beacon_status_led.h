#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define BEACON_STATUS_LED_GPIO 21
#define BEACON_STATUS_LED_MAX_BRIGHTNESS 102

typedef struct {
    const char *state;
    bool driver_ready;
    uint32_t frames_sent;
    uint32_t transmit_errors;
    uint8_t red, green, blue;
    esp_err_t last_error;
} beacon_status_led_snapshot_t;

esp_err_t beacon_status_led_start(void);
void beacon_status_led_get(beacon_status_led_snapshot_t *snapshot);
