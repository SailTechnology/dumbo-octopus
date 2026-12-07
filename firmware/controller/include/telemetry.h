#pragma once
#include "esp_http_server.h"
esp_err_t telemetry_register(httpd_handle_t server);
esp_err_t discovery_udp_start(void);
int discovery_rssi(void);
