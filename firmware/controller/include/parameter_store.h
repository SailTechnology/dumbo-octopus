#pragma once
#include "esp_err.h"
#include "motion_control.h"
esp_err_t parameter_store_load(motion_config_t *config);
esp_err_t parameter_store_save(const motion_config_t *config);
