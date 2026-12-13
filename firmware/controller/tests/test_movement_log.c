/* Exercises the production log ring and HTTP serializers without hardware. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
typedef int esp_err_t,TickType_t;typedef void *SemaphoreHandle_t,*httpd_handle_t;
typedef struct {size_t content_len;const char *body,*query;} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum{ESP_OK,ESP_FAIL,ESP_ERR_NO_MEM,ESP_ERR_INVALID_ARG,HTTP_GET,HTTP_POST,HTTPD_400_BAD_REQUEST,MALLOC_CAP_SPIRAM=1,MALLOC_CAP_8BIT=2};
#define pdPASS 1
#define portMAX_DELAY 0
#define pdMS_TO_TICKS(x) (x)
#include "movement_log.h"
#include "servo_test.h"
#include "navigation.h"
#include "power_monitor.h"
static uint64_t test_ms=100;
static char *response;
int64_t esp_timer_get_time(void){return test_ms*1000;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)1;}
void xSemaphoreTake(SemaphoreHandle_t h,int timeout){}
void xSemaphoreGive(SemaphoreHandle_t h){}
void *heap_caps_calloc(size_t n,size_t size,int flags){return calloc(n,size);}
TickType_t xTaskGetTickCount(void){return test_ms;}
void vTaskDelayUntil(TickType_t *t,int delay){}
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,int core){return pdPASS;}
void servo_motion_get(motion_snapshot_t *s){memset(s,0,sizeof(*s));s->config=motion_defaults();}
void servo_group_get(servo_group_snapshot_t *s){memset(s,0,sizeof(*s));}
void servo_test_get(servo_test_snapshot_t *s){memset(s,0,sizeof(*s));}
void navigation_get(navigation_snapshot_t *s){memset(s,0,sizeof(*s));}
void power_monitor_get(power_snapshot_t *s){memset(s,0,sizeof(*s));}
void navigation_device_id(char id[13]){strcpy(id,"test");}
uint32_t navigation_board_boot_id(void){return 123;}
size_t httpd_req_get_url_query_len(httpd_req_t *r){return strlen(r->query?r->query:"");}
int httpd_req_get_url_query_str(httpd_req_t *r,char *out,size_t n){snprintf(out,n,"%s",r->query?r->query:"");return ESP_OK;}
int httpd_query_key_value(const char *q,const char *key,char *out,size_t n){
    char pattern[32];snprintf(pattern,sizeof(pattern),"%s=",key);const char *p=strstr(q,pattern);if(!p)return ESP_FAIL;p+=strlen(pattern);size_t len=strcspn(p,"&");if(len>=n)return ESP_FAIL;memcpy(out,p,len);out[len]=0;return ESP_OK;
}
int httpd_req_recv(httpd_req_t *r,char *out,size_t n){memcpy(out,r->body,n);return n;}
int httpd_resp_set_type(httpd_req_t *r,const char *s){return ESP_OK;}
int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){return ESP_OK;}
int httpd_resp_set_status(httpd_req_t *r,const char *s){return ESP_OK;}
int httpd_resp_sendstr(httpd_req_t *r,const char *s){free(response);response=strdup(s);return ESP_OK;}
int httpd_resp_send_err(httpd_req_t *r,int e,const char *s){return ESP_FAIL;}
int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){return ESP_OK;}
#include "../main/movement_log.c"
static cJSON *read_page(const char *q){httpd_req_t r={.query=q};assert(log_get(&r)==ESP_OK);cJSON *o=cJSON_Parse(response);assert(o);return o;}
int main(void){
    assert(movement_log_start()==ESP_OK);
    for(unsigned i=0;i<EVENT_CAP+10;i++){test_ms++;movement_log_event("test","value=42",0);}
    cJSON *o=read_page("kind=events&limit=100&after=1");assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"gap")));assert(cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows"))==100);assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    const char *clock="{\"device_id\":\"test\",\"boot_id\":123,\"utc_ms\":1793923200000}";
    httpd_req_t req={.content_len=(int)strlen(clock),.body=clock};assert(clock_post(&req)==ESP_OK);
    o=read_page("kind=events&limit=1");cJSON *row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);assert(cJSON_IsNumber(cJSON_GetObjectItem(row,"utc_ms")));assert(cJSON_GetObjectItem(row,"utc_ms")->valuedouble-cJSON_GetObjectItem(row,"uptime_ms")->valuedouble==s_utc_offset);cJSON_Delete(o);
    s_samples[0]=(log_sample_t){.seq=1,.ms=test_ms,.depth_m=1.25f,.depth_target_m=1.2f,
        .depth_error_m=.05f,.depth_rate_mps=.01f,.depth_correction_us=-4.0f};
    s_sample_seq=1;o=read_page("kind=samples&limit=1");
    row=cJSON_GetArrayItem(cJSON_GetObjectItem(o,"rows"),0);
    assert(fabs(cJSON_GetObjectItem(row,"depth_m")->valuedouble-1.25)<1e-5);
    assert(fabs(cJSON_GetObjectItem(row,"depth_target_m")->valuedouble-1.2)<1e-5);
    assert(fabs(cJSON_GetObjectItem(row,"depth_error_m")->valuedouble-.05)<1e-5);
    assert(fabs(cJSON_GetObjectItem(row,"depth_rate_mps")->valuedouble-.01)<1e-5);
    assert(fabs(cJSON_GetObjectItem(row,"depth_correction_us")->valuedouble+4.0)<1e-5);
    cJSON *meta=read_page("kind=samples&limit=1");
    assert(cJSON_GetObjectItem(meta,"sample_hz")->valuedouble==10);
    assert(cJSON_GetObjectItem(meta,"window_s")->valuedouble==600);
    assert(strstr(cJSON_GetObjectItem(meta,"storage")->valuestring,"volatile"));
    cJSON_Delete(meta);
    cJSON_Delete(o);
    clock="{\"device_id\":\"other\",\"boot_id\":123,\"utc_ms\":1793923200000}";req.content_len=strlen(clock);req.body=clock;assert(clock_post(&req)==ESP_FAIL);
    test_ms+=WINDOW_MS+1;o=read_page("kind=events");assert(!cJSON_GetArraySize(cJSON_GetObjectItem(o,"rows")));assert(!cJSON_IsTrue(cJSON_GetObjectItem(o,"more")));cJSON_Delete(o);
    assert(log_get(&(httpd_req_t){.query="limit=999"})==ESP_FAIL);
    puts("PASS production rolling log wrap, gap detection, pagination, 30 minute expiry, UTC projection, clock identity and depth telemetry serialization");
    free(response);free(s_events);free(s_samples);
}

