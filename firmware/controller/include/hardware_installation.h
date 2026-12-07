#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "cJSON.h"

/* NaN means unknown. Arrays are indexed by physical eye, then x/y/z. */
typedef struct {
    unsigned left_eye;
    double rpy_deg[2][3];
    double position_mm[2][3];
} hardware_installation_t;
/* Caller serializes init/get/save with the same lock, including HTTP CAS. */
esp_err_t hardware_installation_load(void);
void hardware_installation_get(hardware_installation_t *out, uint32_t *revision, bool *saved, esp_err_t *load_error);
esp_err_t hardware_installation_save(const hardware_installation_t *eyes, uint32_t revision);
bool hardware_installation_decode(const cJSON *json, hardware_installation_t *out);
cJSON *hardware_installation_encode(const hardware_installation_t *eyes);
