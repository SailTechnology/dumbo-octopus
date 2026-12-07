#pragma once
#include "esp_err.h"
#include "esp_http_server.h"
#include "cJSON.h"
esp_err_t movement_log_start(void);
esp_err_t movement_log_register(httpd_handle_t server);
/* Timestamp is captured on the board. Details never contain credentials. */
void movement_log_event(const char *action,const char *detail,int result);
void movement_log_audit(const char *source,const cJSON *payload,int result);
