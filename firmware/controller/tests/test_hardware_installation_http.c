#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "navigation.h"
#include "hardware_installation_http.h"
#include "installation_motion.h"
#define main nvs_test_main
#include "test_hardware_installation.c"
#undef main
static httpd_uri_t routes[2];static unsigned nr;static int lock_ok=1,lock_depth,pwm,ota,pool;static navigation_snapshot_t nav;
const char *esp_err_to_name(esp_err_t e){switch(e){case ESP_OK:return "ESP_OK";case ESP_ERR_NVS_NOT_FOUND:return "ESP_ERR_NVS_NOT_FOUND";case ESP_ERR_INVALID_ARG:return "ESP_ERR_INVALID_ARG";default:return "ESP_ERR_INVALID_STATE";}}
int httpd_req_recv(httpd_req_t *r,char *out,size_t n){if(n>7)n=7;memcpy(out,r->body+r->at,n);r->at+=n;return (int)n;}
esp_err_t httpd_resp_set_type(httpd_req_t *r,const char *s){(void)r;(void)s;return ESP_OK;}
esp_err_t httpd_resp_set_hdr(httpd_req_t *r,const char *a,const char *b){(void)r;(void)a;(void)b;return ESP_OK;}
esp_err_t httpd_resp_set_status(httpd_req_t *r,const char *s){r->status=atoi(s);return ESP_OK;}
esp_err_t httpd_resp_sendstr(httpd_req_t *r,const char *s){snprintf(r->response,sizeof(r->response),"%s",s);return ESP_OK;}
esp_err_t httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){(void)h;assert(nr<2);routes[nr++]=*r;return ESP_OK;}
void navigation_get(navigation_snapshot_t *p){*p=nav;}
void navigation_device_id(char *p){memcpy(p,"fixture00001",13);}
uint32_t navigation_board_boot_id(void){return 17;}
bool servo_control_enter(void){if(!lock_ok)return false;assert(!lock_depth);lock_depth=1;return true;}
void servo_control_leave(void){assert(lock_depth);lock_depth=0;}
bool servo_installation_idle(void){assert(lock_depth);return !pwm;}
bool pool_sample_live(void){return pool!=0;}
static bool optical_busy;
bool optical_link_busy(void){return optical_busy;}
bool ota_update_is_busy(void){return ota!=0;}
static httpd_req_t call(int method,const char *body){httpd_req_t r={.body=body,.content_len=body?(int)strlen(body):0,.status=200};assert(routes[method].handler(&r)==ESP_OK);assert(!lock_depth);return r;}
static void check(const char *body,int status){int old=opens_write;httpd_req_t r=call(HTTP_POST,body);assert(r.status==status);assert(strstr(r.response,"\"accepted\":false"));assert(opens_write==old);}
#define EYES "\"eyes\":{\"left_eye\":1,\"rpy_deg\":[[null,0,0],[1,2,3]],\"position_mm\":[[null,null,null],[1,2,3]]}"
#define REQ "{\"device_id\":\"fixture00001\",\"boot_id\":17,\"revision\":1," EYES "}"
int main(void){
 assert(nvs_test_main()==0);flash[0]=0;assert(hardware_installation_http_register(NULL)==ESP_OK);assert(nr==2);
 httpd_req_t r=call(HTTP_GET,NULL);assert(r.status==200&&strstr(r.response,"\"device_id\":\"fixture00001\"")&&strstr(r.response,"\"saved\":false")&&strstr(r.response,"ESP_ERR_NVS_NOT_FOUND"));
 check("{\"device_id\":\"wrong\",\"boot_id\":17,\"revision\":1," EYES "}",409);
 check("{\"device_id\":\"fixture00001\",\"boot_id\":18,\"revision\":1," EYES "}",409);
 check("{\"device_id\":\"fixture00001\",\"boot_id\":17,\"revision\":2," EYES "}",409);
 check("{\"device_id\":\"fixture00001\",\"device_id\":\"fixture00001\",\"boot_id\":17,\"revision\":1," EYES "}",400);
 check("{\"device_id\":\"fixture00001\",\"boot_id\":17,\"revision\":1,\"eyes\":{\"left_eye\":0,\"left_eye\":1,\"rpy_deg\":[[null,null,null],[null,null,null]],\"position_mm\":[[null,null,null],[null,null,null]]}}",400);
 pwm=1;check(REQ,409);pwm=0;ota=1;check(REQ,409);ota=0;pool=1;check(REQ,409);pool=0;
 optical_busy=true;check(REQ,409);optical_busy=false;
 nav.recording=true;check(REQ,409);nav.recording=false;nav.calibrating=true;check(REQ,409);nav.calibrating=false;nav.accel_calibrating=true;check(REQ,409);nav.accel_calibrating=false;lock_ok=0;check(REQ,409);lock_ok=1;
 r=call(HTTP_POST,REQ);assert(r.status==200&&strstr(r.response,"\"accepted\":true")&&strstr(r.response,"\"revision\":2")&&strstr(r.response,"\"saved\":true"));check(REQ,409);
 motion_config_t installed=parameter_defaults(),trial=parameter_defaults();for(int i=0;i<4;i++){installed.channel[i]=3-i;installed.direction[i]=-1;installed.pwm_half_span_us[i]=500+i;}for(int i=0;i<5;i++){installed.center_us[i]=1200+i;installed.trim_us[i]=10+i;installed.min_us[i]=100+i;installed.max_us[i]=1900+i;}installed.flap_total_deg=88;trial.amplitude_us=444;trial.mount_deg[0]=32;
 installation_motion_preserve(&trial,&installed);
 assert(!memcmp(trial.channel,installed.channel,sizeof(trial.channel))&&!memcmp(trial.direction,installed.direction,sizeof(trial.direction))&&!memcmp(trial.pwm_half_span_us,installed.pwm_half_span_us,sizeof(trial.pwm_half_span_us))&&!memcmp(trial.center_us,installed.center_us,sizeof(trial.center_us))&&!memcmp(trial.trim_us,installed.trim_us,sizeof(trial.trim_us))&&!memcmp(trial.min_us,installed.min_us,sizeof(trial.min_us))&&!memcmp(trial.max_us,installed.max_us,sizeof(trial.max_us))&&trial.flap_total_deg==88&&trial.amplitude_us==444&&trial.mount_deg[0]==32);
 puts("production HTTP and installation_motion tests passed");return 0;
}
