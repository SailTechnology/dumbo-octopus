#pragma once
#include "esp_http_server.h"

/* Explicit selected S0..S4 diagnostics, including user-authorized bounded write/restore
 * cycles at /api/ptk-write. Nothing runs on boot. */
esp_err_t ptk_readonly_register(httpd_handle_t server);
