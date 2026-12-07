#pragma once
#include "esp_http_server.h"
#include "cJSON.h"
#include "control_command.h"
esp_err_t control_http_request(httpd_req_t *req,const char *route,control_receipt_t *receipt);
cJSON *control_status_json(void);
cJSON *control_receipt_json(const control_receipt_t *receipt);
esp_err_t control_http_register(httpd_handle_t server);
