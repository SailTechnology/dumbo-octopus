/* Exercise the actual boot/wrapper/HTTP code without inducing a board crash. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "cJSON.h"
#define RTC_NOINIT_ATTR
#define IRAM_ATTR
#define ESP_IDF_VERSION_VAL(a,b,c) (((a)<<16)|((b)<<8)|(c))
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(5,5,3)
typedef int esp_err_t;
enum {ESP_OK=0,ESP_FAIL=-1,HTTP_GET=0};
typedef void *httpd_handle_t;
typedef struct {char response[2048];} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
typedef enum {ESP_RST_POWERON,ESP_RST_PANIC,ESP_RST_INT_WDT,ESP_RST_TASK_WDT,ESP_RST_WDT,ESP_RST_SW} esp_reset_reason_t;
typedef struct {unsigned char app_elf_sha256[32];} esp_app_desc_t;
typedef struct {uint32_t pc,a1,a0,exccause,excvaddr;} XtExcFrame;
typedef struct {int core,exception;const void *addr,*frame;} panic_info_t;
static esp_reset_reason_t reset_reason;
static esp_app_desc_t app;
static unsigned stock_calls;
static bool frame_readable=true;
esp_reset_reason_t esp_reset_reason(void){return reset_reason;}
const esp_app_desc_t *esp_app_get_description(void){return &app;}
bool esp_ptr_internal(const void *p){return p && frame_readable;}
unsigned uxTaskGetStackHighWaterMark(void *task){assert(!task);return 4567;}
void __real_esp_panic_handler(panic_info_t *info){assert(info);++stock_calls;}
esp_err_t httpd_resp_send_500(httpd_req_t *r){(void)r;return ESP_FAIL;}
esp_err_t httpd_resp_set_type(httpd_req_t *r,const char *v){(void)r;assert(!strcmp(v,"application/json"));return ESP_OK;}
esp_err_t httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){(void)r;assert(!strcmp(k,"Cache-Control")&&!strcmp(v,"no-store"));return ESP_OK;}
esp_err_t httpd_resp_sendstr(httpd_req_t *r,const char *s){assert(strlen(s)<sizeof(r->response));strcpy(r->response,s);return ESP_OK;}
esp_err_t httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){assert(h&&!strcmp(r->uri,"/api/crash")&&r->handler);return ESP_OK;}
#include "../main/crash_record.c"

int main(void){
    memset(&app,0xab,sizeof(app));crash_record_boot_init();assert(!previous_valid);
    XtExcFrame f={.pc=0x42012340,.a1=0x3fca1234,.a0=0x82011111,.exccause=28,.excvaddr=0};
    panic_info_t info={.core=1,.exception=4,.addr=(void*)(uintptr_t)0x42012344,.frame=&f};
    __wrap_esp_panic_handler(&info);
    assert(stock_calls==1 && crash_record_valid(&retained) && retained.pc==f.pc);
    f.pc=0x42099999;__wrap_esp_panic_handler(&info);
    assert(stock_calls==2 && retained.pc==0x42012340); /* First fault wins. */
    reset_reason=ESP_RST_PANIC;memset(&app,0xcd,sizeof(app));crash_record_boot_init();
    assert(previous_valid && previous.pc==0x42012340 && previous.elf_sha256[0]==0xabababab);
    httpd_req_t req;assert(crash_get(&req)==ESP_OK);
    cJSON *o=cJSON_Parse(req.response);assert(o);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(o,"available")));
    assert(cJSON_GetObjectItem(o,"pc")->valuedouble==0x42012340);
    assert(strlen(cJSON_GetObjectItem(o,"elf_sha256")->valuestring)==64);cJSON_Delete(o);
    frame_readable=false;__wrap_esp_panic_handler(&info);
    assert(crash_record_valid(&retained) && retained.pc==0x42012344 && !retained.sp);
    crash_record_t saved=retained;
    for(unsigned i=0;i<sizeof(saved)/4;i++){
        retained=saved;((volatile uint32_t*)&retained)[i]^=1;
        assert(!crash_record_valid(&retained));
    }
    retained=saved;retained.magic=0;crash_record_boot_init();assert(!previous_valid);
    retained=saved;reset_reason=ESP_RST_POWERON;crash_record_boot_init();assert(!previous_valid);
    assert(crash_record_http_register((void*)1)==ESP_OK);
    puts("PASS crash capture: first fault, stock handler retained, RTC checksum/torn writes, reset reason, original ELF and HTTP readback");
}
