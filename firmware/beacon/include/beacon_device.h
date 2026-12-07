#pragma once
#include <stdbool.h>
#include "esp_err.h"
#include "esp_http_server.h"

void beacon_device_id(char output[13]);
bool beacon_network_ready(void);
esp_err_t beacon_network_start(void);
esp_err_t beacon_http_register(httpd_handle_t server);
