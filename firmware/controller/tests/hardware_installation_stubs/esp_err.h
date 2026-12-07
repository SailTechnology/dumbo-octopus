#pragma once
typedef int esp_err_t;
enum {ESP_OK=0, ESP_FAIL=1, ESP_ERR_INVALID_ARG=2, ESP_ERR_INVALID_SIZE=3, ESP_ERR_NO_MEM=4, ESP_ERR_INVALID_STATE=5, ESP_ERR_NVS_NOT_FOUND=6};

const char *esp_err_to_name(esp_err_t);
