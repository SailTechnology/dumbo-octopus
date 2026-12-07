#include "hardware_installation_http.h"
#include "hardware_installation.h"
#include "navigation.h"
#include "servo_test.h"
#include "control_command.h"
#include "pool_sample.h"
#include "optical_link.h"
#include "ota_update.h"
#include <math.h>
#include <string.h>

static esp_err_t respond(httpd_req_t *req, esp_err_t error)
{
    hardware_installation_t value;
    uint32_t revision; bool saved; esp_err_t load_error;
    hardware_installation_get(&value, &revision, &saved, &load_error);
    char device[13]; navigation_device_id(device);
    cJSON *o=cJSON_CreateObject();
    if(!o)return ESP_ERR_NO_MEM;
    cJSON_AddStringToObject(o,"device_id",device);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddNumberToObject(o,"schema_version",1);
    cJSON_AddNumberToObject(o,"revision",revision);
    cJSON_AddBoolToObject(o,"saved",saved);
    cJSON_AddStringToObject(o,"load_error",esp_err_to_name(load_error));
    cJSON_AddBoolToObject(o,"accepted",error==ESP_OK);
    cJSON_AddStringToObject(o,"error",esp_err_to_name(error));
    cJSON *eyes=hardware_installation_encode(&value);
    if(!eyes){cJSON_Delete(o);return ESP_ERR_NO_MEM;}
    cJSON_AddItemToObject(o,"eyes",eyes);
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);
    if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");
    httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(error!=ESP_OK)httpd_resp_set_status(req,error==ESP_ERR_INVALID_ARG?"400 Bad Request":"409 Conflict");
    esp_err_t result=httpd_resp_sendstr(req,body);cJSON_free(body);return result;
}

static esp_err_t get(httpd_req_t *req){return respond(req,ESP_OK);}

static bool unsigned_value(const cJSON *v, uint32_t *out)
{
    if(!cJSON_IsNumber(v) || !isfinite(v->valuedouble) || v->valuedouble<0 ||
       v->valuedouble>UINT32_MAX || floor(v->valuedouble)!=v->valuedouble)return false;
    *out=(uint32_t)v->valuedouble;return true;
}

static esp_err_t post(httpd_req_t *req)
{
    if(req->content_len<=0 || req->content_len>=2048)return respond(req,ESP_ERR_INVALID_ARG);
    char body[2048];size_t received=0;
    while(received<(size_t)req->content_len){
        int n=httpd_req_recv(req,body+received,req->content_len-received);
        if(n<=0)return respond(req,ESP_ERR_INVALID_ARG);
        received+=(size_t)n;
    }
    body[received]=0;
    const char *end=NULL;
    cJSON *o=cJSON_ParseWithLengthOpts(body,received+1,&end,true);
    esp_err_t error=ESP_ERR_INVALID_ARG;
    hardware_installation_t value; uint32_t boot, revision;
    if(!cJSON_IsObject(o))goto done;
    unsigned count=0;
    for(cJSON *v=o->child;v;v=v->next){
        if(!v->string || (strcmp(v->string,"device_id") && strcmp(v->string,"boot_id") &&
           strcmp(v->string,"revision") && strcmp(v->string,"eyes")))goto done;
        for(cJSON *prior=o->child;prior!=v;prior=prior->next)
            if(!strcmp(v->string,prior->string))goto done;
        ++count;
    }
    if(count!=4)goto done;
    const cJSON *device=cJSON_GetObjectItemCaseSensitive(o,"device_id");
    char id[13];navigation_device_id(id);
    if(!cJSON_IsString(device) || !unsigned_value(cJSON_GetObjectItemCaseSensitive(o,"boot_id"),&boot) ||
       !unsigned_value(cJSON_GetObjectItemCaseSensitive(o,"revision"),&revision) ||
       !hardware_installation_decode(cJSON_GetObjectItemCaseSensitive(o,"eyes"),&value))goto done;
    error=ESP_ERR_INVALID_STATE;
    if(strcmp(device->valuestring,id) || boot!=navigation_board_boot_id())goto done;
    /* Same device/boot gate as the existing local parameter interface. The
       HTTP server serializes sampling/IMU requests; the servo mutex also
       excludes the asynchronous command worker while NVS is committed. */
    if(!servo_control_enter())goto done;
    navigation_snapshot_t nav;navigation_get(&nav);
    if(servo_installation_idle() && !pool_sample_live() && !optical_link_busy() &&
       !nav.recording && !nav.calibrating && !nav.accel_calibrating && !ota_update_is_busy())
        error=hardware_installation_save(&value,revision);
    servo_control_leave();
done:
    cJSON_Delete(o);return respond(req,error);
}

esp_err_t hardware_installation_http_register(httpd_handle_t server)
{
    /* Even an invalid stored schema keeps GET available for diagnostics. */
    (void)hardware_installation_load();
    const httpd_uri_t routes[]={
        {.uri="/api/installation",.method=HTTP_GET,.handler=get},
        {.uri="/api/installation",.method=HTTP_POST,.handler=post}};
    for(unsigned i=0;i<sizeof(routes)/sizeof(routes[0]);i++){
        esp_err_t error=httpd_register_uri_handler(server,&routes[i]);
        if(error!=ESP_OK)return error;
    }
    return ESP_OK;
}
