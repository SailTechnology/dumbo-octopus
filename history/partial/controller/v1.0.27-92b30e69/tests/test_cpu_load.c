/* Production read-only endpoint: no full task-list or stack scans. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#ifndef DISABLE_CPU_STATS
#define CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS 1
#endif
#define configNUMBER_OF_CORES 2
#define configTASKLIST_INCLUDE_COREID 1
#define configRUN_TIME_COUNTER_TYPE uint64_t
#define pdFALSE 0
#define tskNO_AFFINITY (-1)
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(lock) ((void)(lock))
#define portEXIT_CRITICAL(lock) ((void)(lock))
enum {ESP_OK, ESP_FAIL, HTTP_GET, eRunning};
typedef int esp_err_t, portMUX_TYPE;
typedef void *httpd_handle_t;
typedef struct {unsigned index;} *TaskHandle_t;
typedef struct {unsigned xTaskNumber, uxCurrentPriority; int xCoreID; uint64_t ulRunTimeCounter;} TaskStatus_t;
typedef struct {int unused;} httpd_req_t;
typedef struct {const char *uri; int method; esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
static int64_t now=1000000;
static struct {unsigned index;} handles[5]={{0},{1},{2},{3},{4}};
static unsigned current_role, info_calls;
static httpd_uri_t route;
static char body[2048];
int64_t esp_timer_get_time(void) {return now;}
TaskHandle_t xTaskGetCurrentTaskHandle(void) {return (TaskHandle_t)&handles[current_role];}
uint64_t ulTaskGetIdleRunTimeCounterForCore(unsigned core) {assert(core<2);return now*(core?5:70)/100;}
void vTaskGetInfo(TaskHandle_t task,TaskStatus_t *out,int scan_stack,int state)
{
    assert(task && !scan_stack && state==eRunning);
    ++info_calls;
    *out=(TaskStatus_t){.xTaskNumber=task->index+1,.uxCurrentPriority=task->index?6:9,
        .xCoreID=task->index?0:1,.ulRunTimeCounter=(uint64_t)now*(task->index?4:90)/100};
}
uint32_t navigation_board_boot_id(void) {return 123;}
void navigation_device_id(char out[13]) {memcpy(out,"testboard001",13);}
esp_err_t httpd_resp_set_type(httpd_req_t *r,const char *type) {(void)r;assert(!strcmp(type,"application/json"));return ESP_OK;}
esp_err_t httpd_resp_set_hdr(httpd_req_t *r,const char *key,const char *value)
{(void)r;assert(!strcmp(key,"Cache-Control") && !strcmp(value,"no-store"));return ESP_OK;}
esp_err_t httpd_resp_send(httpd_req_t *r,const char *data,size_t n)
{(void)r;assert(n<sizeof(body));memcpy(body,data,n);body[n]=0;return ESP_OK;}
esp_err_t httpd_resp_sendstr(httpd_req_t *r,const char *data) {return httpd_resp_send(r,data,strlen(data));}
esp_err_t httpd_register_uri_handler(httpd_handle_t server,const httpd_uri_t *handler)
{assert(server && handler->method==HTTP_GET && !strcmp(handler->uri,"/api/cpu"));route=*handler;return ESP_OK;}
#include "../main/cpu_load.c"
int main(void)
{
    assert(cpu_load_http_register((void *)1)==ESP_OK);
    for(current_role=0;current_role<5;++current_role)cpu_load_track_task((cpu_load_task_t)current_role);
    httpd_req_t request={0};
    for(unsigned sample=0;sample<2;++sample) {
        assert(route.handler(&request)==ESP_OK);puts(body);now+=1000000;
    }
#ifndef DISABLE_CPU_STATS
    assert(info_calls==10);
#else
    assert(!info_calls);
#endif
    return 0;
}
