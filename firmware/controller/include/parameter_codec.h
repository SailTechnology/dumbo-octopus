#pragma once
#include "cJSON.h"
#include "motion_control.h"
bool parameter_decode(const cJSON *object,motion_config_t *config);
cJSON *parameter_encode(const motion_config_t *config);
