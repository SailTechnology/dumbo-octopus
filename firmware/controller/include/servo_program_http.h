#pragma once
#include "cJSON.h"
#include "esp_http_server.h"
cJSON *servo_program_json(void);
esp_err_t servo_program_http_register(httpd_handle_t server);
