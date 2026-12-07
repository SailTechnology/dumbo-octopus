#pragma once
#include "esp_err.h"
#include "esp_http_server.h"
esp_err_t servo_profile_register(httpd_handle_t server);
esp_err_t servo_profile_save_frame(unsigned index, const char *frame_hex);
