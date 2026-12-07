#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "control_http.h"
#include "control_codec.h"
#include "control_service.h"
#include "navigation.h"
#include "movement_log.h"
#include "esp_timer.h"
#include "mbedtls/sha256.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

cJSON *control_receipt_json(const control_receipt_t *r)
{
    cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"command_id",r->id);cJSON_AddStringToObject(o,"operation",control_op_name(r->op));
    cJSON_AddBoolToObject(o,"accepted",r->error==ESP_OK);cJSON_AddBoolToObject(o,"duplicate",r->duplicate);
    cJSON_AddStringToObject(o,"phase",r->phase?r->phase:"rejected");
    cJSON_AddStringToObject(o,"result",r->result?r->result:"none");
    cJSON_AddStringToObject(o,"error",esp_err_to_name(r->error));cJSON_AddNumberToObject(o,"applied_revision",r->revision);
    return o;
}
cJSON *control_status_json(void)
{
    control_snapshot_t s;control_get(&s);char id[13];navigation_device_id(id);
    cJSON *o=cJSON_CreateObject();cJSON_AddStringToObject(o,"protocol","dumbo_control_v1");
    cJSON_AddStringToObject(o,"device_id",id);cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddNumberToObject(o,"server_ms",esp_timer_get_time()/1000);cJSON_AddNumberToObject(o,"revision",s.revision);
    cJSON_AddStringToObject(o,"mode",s.mode);cJSON_AddStringToObject(o,"link_policy","manual_stop");
    cJSON_AddBoolToObject(o,"ready",s.ready);cJSON_AddBoolToObject(o,"pwm_enabled",s.pwm_enabled);
    cJSON_AddBoolToObject(o,"locked_out",s.locked_out);cJSON_AddNumberToObject(o,"accepted",s.accepted);
    cJSON_AddNumberToObject(o,"rejected",s.rejected);cJSON_AddNumberToObject(o,"duplicates",s.duplicates);
    cJSON_AddNumberToObject(o,"pending",control_service_pending());
    cJSON_AddNumberToObject(o,"queue_capacity",CONTROL_QUEUE_CAPACITY);
    cJSON_AddItemToObject(o,"last_receipt",control_receipt_json(&s.last));
    return o;
}
static bool uint_value(const cJSON *o,const char *key,uint32_t *v)
{
    const cJSON *n=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsNumber(n)||!isfinite(n->valuedouble)||n->valuedouble<0||n->valuedouble>UINT32_MAX||n->valuedouble!=floor(n->valuedouble))return false;
    *v=(uint32_t)n->valuedouble;return true;
}
static bool unique_keys(const cJSON *o)
{
    for(const cJSON *v=o->child;v;v=v->next){
        if(cJSON_IsObject(o))for(const cJSON *p=o->child;p!=v;p=p->next)if(!strcmp(p->string,v->string))return false;
        if((cJSON_IsObject(v)||cJSON_IsArray(v))&&!unique_keys(v))return false;
    }return true;
}

esp_err_t control_http_request(httpd_req_t *req,const char *route,control_receipt_t *r)
{
    *r=(control_receipt_t){.error=ESP_ERR_INVALID_ARG,.result="invalid_json"};
    char type[48]={0};httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16)||req->content_len<=0||req->content_len>=8192)return r->error;
    char *body=malloc(req->content_len+1);if(!body){r->error=ESP_ERR_NO_MEM;return r->error;}
    size_t at=0;while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0){free(body);r->error=ESP_FAIL;return r->error;}at+=n;}
    body[at]=0;cJSON *o=cJSON_ParseWithOpts(body,NULL,true);free(body);
    control_command_t c;char id[13];navigation_device_id(id);
    if(!cJSON_IsObject(o)||!unique_keys(o)||!control_decode(route,o,&c))goto done;
    r->op=c.op;
    if(strcmp(route,"/api/control") && c.op!=CONTROL_STOP){r->error=ESP_ERR_INVALID_STATE;r->result="use_async_control";goto done;}
    const cJSON *guard=cJSON_GetObjectItemCaseSensitive(o,"control");
    if(!guard && c.op==CONTROL_STOP){control_execute(&c,r);goto done;} /* Compatibility stop only. */
    const char *device=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(guard,"device_id"));
    const char *command_id=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(guard,"command_id"));uint32_t boot;
    r->error=ESP_ERR_INVALID_STATE;r->result="control_envelope_required";
    if(!cJSON_IsObject(guard)||!command_id||strlen(command_id)!=32)goto done;
    for(unsigned i=0;i<32;i++)if(!strchr("0123456789abcdef",command_id[i]))goto done;
    memcpy(c.id,command_id,33);memcpy(r->id,command_id,33);r->result="identity_or_boot_mismatch";
    if(!device||strcmp(device,id)||!uint_value(guard,"boot_id",&boot)||boot!=navigation_board_boot_id())goto done;
    const cJSON *intent=!strcmp(route,"/api/control")?cJSON_GetObjectItemCaseSensitive(o,"arguments"):o;
    const cJSON *outer_id=cJSON_GetObjectItemCaseSensitive(intent,"device_id");
    if(outer_id && (!cJSON_IsString(outer_id)||strcmp(cJSON_GetStringValue(outer_id),id)))goto done;
    if(cJSON_GetObjectItemCaseSensitive(intent,"boot_id") && (!uint_value(intent,"boot_id",&boot)||boot!=navigation_board_boot_id()))goto done;
    r->result="invalid_control_revision";
    if(!uint_value(guard,"expected_revision",&c.expected_revision))goto done;
    char *canonical=cJSON_PrintUnformatted(o);if(!canonical){r->error=ESP_ERR_NO_MEM;goto done;}
    int hash_error=mbedtls_sha256((const unsigned char *)canonical,strlen(canonical),c.digest,0);cJSON_free(canonical);
    if(hash_error){r->error=ESP_FAIL;r->result="digest_error";goto done;}
    const cJSON *async=cJSON_GetObjectItemCaseSensitive(guard,"async");
    if(async && !cJSON_IsBool(async)){r->error=ESP_ERR_INVALID_ARG;r->result="invalid_async";goto done;}
    control_service_submit(&c,r);
    if(r->error==ESP_OK && !cJSON_IsTrue(async)) {
        int64_t deadline=esp_timer_get_time()+60000;
        while(r->phase && (!strcmp(r->phase,"queued")||!strcmp(r->phase,"executing")) && esp_timer_get_time()<deadline){
            vTaskDelay(pdMS_TO_TICKS(1));
            control_service_lookup(c.id,r);
        }
    }
done:
    movement_log_audit("control",o,r->error);cJSON_Delete(o);return r->error;
}

static esp_err_t respond(httpd_req_t *req,const control_receipt_t *r)
{
    cJSON *o=control_status_json();
    if(r){cJSON_AddItemToObject(o,"receipt",control_receipt_json(r));cJSON_AddBoolToObject(o,"command_accepted",r->error==ESP_OK);}
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(r&&r->error!=ESP_OK)httpd_resp_set_status(req,r->error==ESP_ERR_INVALID_ARG?"400 Bad Request":"409 Conflict");
    else if(r&&r->phase&&(!strcmp(r->phase,"queued")||!strcmp(r->phase,"executing")))httpd_resp_set_status(req,"202 Accepted");
    esp_err_t e=httpd_resp_sendstr(req,body);cJSON_free(body);return e;
}
static esp_err_t get(httpd_req_t *req)
{
    size_t len=httpd_req_get_url_query_len(req);if(!len)return respond(req,NULL);
    char query[96],id[CONTROL_ID_BYTES];
    if(len>=sizeof(query)||httpd_req_get_url_query_str(req,query,sizeof(query))!=ESP_OK||
       httpd_query_key_value(query,"command_id",id,sizeof(id))!=ESP_OK||strlen(id)!=32)
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid command ID");
    control_receipt_t r={.error=ESP_OK,.result="receipt_not_found",.phase="unknown"};
    memcpy(r.id,id,sizeof(r.id));control_service_lookup(id,&r);return respond(req,&r);
}
static esp_err_t post(httpd_req_t *req){control_receipt_t r;control_http_request(req,"/api/control",&r);return respond(req,&r);}
esp_err_t control_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[]={{.uri="/api/control",.method=HTTP_GET,.handler=get},{.uri="/api/control",.method=HTTP_POST,.handler=post}};
    for(unsigned i=0;i<2;i++){esp_err_t e=httpd_register_uri_handler(server,routes+i);if(e!=ESP_OK)return e;}return ESP_OK;
}
