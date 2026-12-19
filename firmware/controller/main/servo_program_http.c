#include <math.h>
#include <string.h>
#include "servo_program_http.h"
#include "control_http.h"
#include "servo_test.h"
#include "navigation.h"
#include "movement_log.h"
#include "esp_timer.h"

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
    cJSON_AddBoolToObject(o,"air_supported",true);
    cJSON_AddBoolToObject(o,"pwm_enabled",output.enabled);
    cJSON_AddBoolToObject(o,"driver_ok",output.last_error==ESP_OK);
    cJSON_AddStringToObject(o,"mode",s.air_end_ms?"air_direction":"sweep");
    cJSON_AddNumberToObject(o,"servo",s.servo);
    cJSON_AddStringToObject(o,"reason",s.reason);
    cJSON_AddStringToObject(o,"execution","onboard");
    cJSON_AddStringToObject(o,"link_policy",s.air_end_ms?"bounded_once":"manual_stop");
    cJSON_AddNumberToObject(o,"half_period_s",s.half_period_s);
    cJSON_AddNumberToObject(o,"half_period_up_s",s.half_period_s);
    cJSON_AddNumberToObject(o,"half_period_down_s",s.half_period_down_s);
    cJSON_AddNumberToObject(o,"hold_a_s",s.hold_a_s);
    cJSON_AddNumberToObject(o,"hold_b_s",s.hold_b_s);
    cJSON_AddBoolToObject(o,"holding",s.holding);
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
    cJSON_AddNumberToObject(t,"target_period_ms",output.pwm_frequency_hz?1000U/output.pwm_frequency_hz:0);
    cJSON_AddNumberToObject(t,"ticks",s.ticks);
    cJSON_AddNumberToObject(t,"interval_min_ms",s.interval_min_ms);
    cJSON_AddNumberToObject(t,"interval_max_ms",s.interval_max_ms);
    cJSON_AddNumberToObject(t,"interval_mean_ms",s.ticks?(double)s.interval_total_ms/s.ticks:0);
    cJSON_AddNumberToObject(t,"missed_deadlines",s.missed_deadlines);
    return o;
}

static esp_err_t respond(httpd_req_t *req,bool post,esp_err_t error,const control_receipt_t *receipt)
{
    cJSON *o=servo_program_json();
    cJSON_AddItemToObject(o,"control",control_status_json());
    if(receipt)cJSON_AddItemToObject(o,"receipt",control_receipt_json(receipt));
    if(post){cJSON_AddBoolToObject(o,"accepted",error==ESP_OK);cJSON_AddStringToObject(o,"error",esp_err_to_name(error));}
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);
    if(!body)return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    if(error!=ESP_OK)httpd_resp_set_status(req,error==ESP_ERR_INVALID_ARG?"400 Bad Request":"409 Conflict");
    esp_err_t result=httpd_resp_sendstr(req,body);cJSON_free(body);return result;
}

static esp_err_t program_get(httpd_req_t *req){return respond(req,false,ESP_OK,NULL);}

static esp_err_t program_post(httpd_req_t *req)
{
    control_receipt_t r;esp_err_t error=control_http_request(req,"/api/servo-program",&r);
    return respond(req,true,error,&r);
}

esp_err_t servo_program_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[]={
        {.uri="/api/servo-program",.method=HTTP_GET,.handler=program_get},
        {.uri="/api/servo-program",.method=HTTP_POST,.handler=program_post}};
    for(unsigned i=0;i<2;i++){esp_err_t e=httpd_register_uri_handler(server,routes+i);if(e!=ESP_OK)return e;}
    return ESP_OK;
}
