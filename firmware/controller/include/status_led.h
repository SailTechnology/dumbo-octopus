#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    const char *state;
    bool onboard_driver_ready;
    bool external_driver_ready;
    uint32_t frames_sent;
    uint32_t transmit_errors;
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} status_led_snapshot_t;

esp_err_t status_led_start(void);
void status_led_network_changed(bool has_ip);
void status_led_get(status_led_snapshot_t *snapshot);
