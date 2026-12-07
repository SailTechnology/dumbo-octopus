#pragma once
#include "esp_err.h"
#include <stdbool.h>
esp_err_t imu_mount_load(void);
void imu_mount_get(float angles[3], bool *saved);
/* Caller must exclude all PWM starts while saving. */
esp_err_t imu_mount_save(const float angles[3]);
