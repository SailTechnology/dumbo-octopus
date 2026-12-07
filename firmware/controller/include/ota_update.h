#pragma once
#include <stdbool.h>
#include "esp_err.h"
#include "esp_http_server.h"

esp_err_t ota_update_register(httpd_handle_t server);
bool ota_update_is_busy(void);
bool ota_update_boot_confirmed(void);
esp_err_t ota_update_boot_init(void);
void ota_update_boot_check(bool peripherals_healthy);
