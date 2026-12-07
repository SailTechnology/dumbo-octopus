#pragma once
#include "esp_http_server.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct { bool busy; uint32_t job_id; unsigned servo; const char *status; } ptk_job_snapshot_t;
void ptk_job_get_snapshot(ptk_job_snapshot_t *out);

/* Explicit selected S0..S4 diagnostics, including user-authorized bounded write/restore
 * cycles at /api/ptk-write. Nothing runs on boot. */
esp_err_t ptk_readonly_register(httpd_handle_t server);
