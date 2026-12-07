#pragma once
#include "test_sdk.h"
#include "cJSON.h"
void movement_log_audit(const char *,const cJSON *,esp_err_t);
void movement_log_event(const char *,const char *,esp_err_t);
