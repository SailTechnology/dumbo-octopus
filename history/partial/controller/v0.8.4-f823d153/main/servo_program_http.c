#include <math.h>
#include <string.h>
#include "servo_program_http.h"
#include "servo_test.h"
#include "navigation.h"
#include "movement_log.h"
#include "esp_timer.h"

static bool uint_value(const cJSON *o,const char *name,uint32_t *value,uint32_t max)
{
    const cJSON *n=cJSON_GetObjectItemCaseSensitive(o,name);
    if(!cJSON_IsNumber(n) || !isfinite(n->valuedouble) || n->valuedouble<0 ||
       n->valuedouble>max || n->valuedouble!=floor(n->valuedouble))return false;
    *value=(uint32_t)n->valuedouble;return true;
}

cJSON *servo_program_json(void)
{
    servo_program_snapshot_t s;servo_program_get(&s);
    servo_test_snapshot_t output;servo_test_get(&output);
    char id[13];navigation_device_id(id);
    cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"protocol","dumbo_servo_program_v1");
    cJSON_AddStringToObject(o,"device_id",id);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddNumberToObject(o,"server_ms",esp_timer_get_time()/1000);
    cJSON_AddNumberToObject(o,"revision",s.revision);
    cJSON_AddNumberToObject(o,"session_id",s.session_id);
    cJSON_AddBoolToObject(o,"active",s.active && output.enabled);
    cJSON_AddStringToObject(o,"mode","sweep");
    cJSON_AddNumberToObject(o,"servo",s.servo);
    cJSON_AddStringToObject(o,"reason",s.reason);
    cJSON_AddStringToObject(o,"execution","onboard");
    cJSON_AddStringToObject(o,"link_policy","manual_stop");
    cJSON_AddNumberToObject(o,"half_period_s",s.half_period_s);
    cJSON_AddNumberToObject(o,"position",s.position);
    cJSON_AddNumberToObject(o,"pulse_us",s.pulse_us);
    cJSON_AddNumberToObject(o,"direction",s.direction);
    cJSON *p=cJSON_AddObjectToObject(o,"parameters");
    cJSON_AddNumberToObject(p,"min_angle",s.config.min_angle);
    cJSON_AddNumberToObject(p,"neutral",s.config.neutral);
    cJSON_AddNumberToObject(p,"max_angle",s.config.max_angle);
    cJSON_AddNumberToObject(p,"min_pulse_us",s.config.min_pulse_us);
    cJSON_AddNumberToObject(p,"max_pulse_us",s.config.max_pulse_us);
    cJSON_AddNumberToObject(p,"inversion",s.config.inversion);
    cJSON *t=cJSON_AddObjectToObject(o,"timing");
    cJSON_AddNumberToObject(t,"target_period_ms",1000U/output.pwm_frequency_hz);
    cJSON_AddNumberToObject(t,"ticks",s.ticks);
    cJSON_AddNumberToObject(t,"interval_min_ms",s.interval_min_ms);
    cJSON_AddNumberToObject(t,"interval_max_ms",s.interval_max_ms);
    cJSON_AddNumberToObject(t,"interval_mean_ms",s.ticks?(double)s.interval_total_ms/s.ticks:0);
    cJSON_AddNumberToObject(t,"missed_deadlines",s.missed_deadlines);
    return o;
}

static esp_err_t respond(httpd_req_t *req,bool post,esp_err_t error)
{
    cJSON *o=servo_program_json();
    if(post){cJSON_AddBoolToObject(o,"accepted",error==ESP_OK);cJSON_AddStringToObject(o,"error",esp_err_to_name(error));}
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);
    if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(error!=ESP_OK)httpd_resp_set_status(req,error==ESP_ERR_INVALID_ARG?"400 Bad Request":"409 Conflict");
    esp_err_t result=httpd_resp_sendstr(req,body);cJSON_free(body);return result;
}

static esp_err_t program_get(httpd_req_t *req){return respond(req,false,ESP_OK);}

static esp_err_t program_post(httpd_req_t *req)
{
    char body[768],type[48]={0};
    httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16) || req->content_len<=0 || req->content_len>=sizeof(body))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Use bounded JSON");
    size_t at=0;
    while(at<req->content_len){int n=httpd_req_recv(req,body+at,req->content_len-at);if(n<=0)return ESP_FAIL;at+=n;}
    body[at]=0;cJSON *o=cJSON_ParseWithOpts(body,NULL,true);
    const char *action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"action"));
    const char *device=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"device_id"));
    char expected[13];navigation_device_id(expected);
    uint32_t boot,revision,index,session;
    esp_err_t error=ESP_ERR_INVALID_ARG;
    if(cJSON_IsObject(o) && action && device && !strcmp(device,expected) &&
       uint_value(o,"boot_id",&boot,UINT32_MAX) && boot==navigation_board_boot_id()) {
        if(!strcmp(action,"stop")){servo_test_stop("servo_program_manual_stop");error=ESP_OK;}
        else if(uint_value(o,"expected_revision",&revision,UINT32_MAX)) {
            cJSON *duration=cJSON_GetObjectItemCaseSensitive(o,"half_period_s");
            if(cJSON_IsNumber(duration) && isfinite(duration->valuedouble) && duration->valuedouble>=.02) {
                if(!strcmp(action,"start") && uint_value(o,"servo",&index,4)) {
                    cJSON *p=cJSON_GetObjectItemCaseSensitive(o,"parameters");
                    const char *names[]={"min_angle","neutral","max_angle","min_pulse_us","max_pulse_us","inversion"};
                    uint32_t values[6];bool valid=cJSON_IsObject(p);
                    for(unsigned i=0;i<6 && valid;i++)valid=uint_value(p,names[i],values+i,i==5?1:4096);
                    if(valid){
                        servo_program_config_t config={values[0],values[1],values[2],values[3],values[4],values[5]!=0};
                        error=servo_program_start(index,&config,duration->valuedouble,revision);
                    }
                }else if(!strcmp(action,"set_speed") && uint_value(o,"session_id",&session,UINT32_MAX) && session)
                    error=servo_program_set_speed(session,revision,duration->valuedouble);
            }
        }
    }else if(cJSON_IsObject(o))error=ESP_ERR_INVALID_STATE;
    movement_log_audit("servo_program",o,error);
    cJSON_Delete(o);return respond(req,true,error);
}

esp_err_t servo_program_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[]={
        {.uri="/api/servo-program",.method=HTTP_GET,.handler=program_get},
        {.uri="/api/servo-program",.method=HTTP_POST,.handler=program_post}};
    for(unsigned i=0;i<2;i++){esp_err_t e=httpd_register_uri_handler(server,routes+i);if(e!=ESP_OK)return e;}
    return ESP_OK;
}
