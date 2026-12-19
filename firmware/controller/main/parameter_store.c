#include "parameter_store.h"
#include "parameter_codec.h"
#include "nvs.h"
#include <stdlib.h>
#include <string.h>
/* Versioned JSON blob avoids ABI/padding coupling and supplies new-field defaults. */
esp_err_t parameter_store_load(motion_config_t *config) {
    nvs_handle_t h;esp_err_t e=nvs_open("motion_params",NVS_READONLY,&h);if(e!=ESP_OK)return e;
    size_t n=0;e=nvs_get_str(h,"schema1",NULL,&n);
    char *body=NULL;
    if(e==ESP_OK) {
        if(n<3||n>8192)e=ESP_ERR_INVALID_SIZE;
        else {body=malloc(n);if(!body)e=ESP_ERR_NO_MEM;}
    }
    if(e==ESP_OK)e=nvs_get_str(h,"schema1",body,&n);
    nvs_close(h);
    if(e==ESP_OK) {
        cJSON *o=cJSON_Parse(body);
        if(!parameter_decode(o,config))e=ESP_ERR_INVALID_ARG;
        else config->unified_yaw_recheck=false;
        cJSON_Delete(o);
    }
    free(body);return e;
}
esp_err_t parameter_store_save(const motion_config_t *config) {
    if(!config || config->unified_yaw_recheck)return ESP_ERR_INVALID_ARG;
    cJSON *o=parameter_encode(config);if(!o)return ESP_ERR_NO_MEM;
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return ESP_ERR_NO_MEM;
    nvs_handle_t h;esp_err_t e=nvs_open("motion_params",NVS_READWRITE,&h);
    if(e==ESP_OK) {
        e=nvs_set_str(h,"schema1",body);if(e==ESP_OK)e=nvs_commit(h);
        size_t n=strlen(body)+1;char *check=malloc(n);
        if(!check)e=ESP_ERR_NO_MEM;
        if(e==ESP_OK)e=nvs_get_str(h,"schema1",check,&n);
        if(e==ESP_OK && strcmp(body,check))e=ESP_FAIL;
        free(check);nvs_close(h);
    }
    cJSON_free(body);return e;
}
