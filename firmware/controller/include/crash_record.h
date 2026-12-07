#pragma once
#include "esp_http_server.h"

void crash_record_boot_init(void);
esp_err_t crash_record_http_register(httpd_handle_t server);
