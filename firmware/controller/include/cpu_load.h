#pragma once
#include "freertos/FreeRTOS.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CPU_LOAD_OPTICAL, CPU_LOAD_NAVIGATION, CPU_LOAD_CONTROL,
    CPU_LOAD_POWER, CPU_LOAD_DEPTH, CPU_LOAD_TASK_COUNT
} cpu_load_task_t;

/* Register only permanent workers, after any initialization that may exit. */
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
void cpu_load_track_task(cpu_load_task_t role);
#else
static inline void cpu_load_track_task(cpu_load_task_t role) { (void)role; }
#endif
esp_err_t cpu_load_http_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif
