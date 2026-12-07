#pragma once

#include "esp_err.h"

/* Read-only network console. Does not start any actuator or sensor driver. */
void debug_console_capture_logs(void);
esp_err_t debug_console_start(void);
