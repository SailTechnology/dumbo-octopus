#define main servo_runtime_main
#include "test_servo_group_runtime.c"
#undef main
#include "optical_eye.h"
#include "pool_sample.h"
#include "status_led.h"
#include "ptk_readonly.h"
void ptk_job_get_snapshot(ptk_job_snapshot_t *s){*s=(ptk_job_snapshot_t){.status="idle"};}
typedef struct {char response[2048]; int status;} httpd_req_t;
typedef struct {const char *uri; int method; esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum {HTTP_GET,HTTPD_500_INTERNAL_SERVER_ERROR=500};
typedef struct {char version[32];} esp_app_desc_t;
static const esp_app_desc_t app={"1.0.0-n8r8"};
static const esp_app_desc_t *esp_app_get_description(void){return &app;}
uint32_t navigation_board_boot_id(void){return 123456;}
void navigation_device_id(char out[13]){memcpy(out,"abcdef123456",13);}
void optical_eye_get(optical_snapshot_t *s){memset(s,0,sizeof(*s));s->eyes[0].online=true;s->eyes[0].frame_hz=112.4;}
void pool_sample_summary(ps_run_t *s){memset(s,0,sizeof(*s));s->phase=PS_DONE;s->id=99;s->n[0]=48000;s->n[1]=6200;s->n[2]=6200;}
void status_led_get(status_led_snapshot_t *s){memset(s,0,sizeof(*s));s->state="idle";s->battery_state="battery_ok";}
int discovery_rssi(void){return -54;}
static int httpd_resp_send_err(httpd_req_t *r,int status,const char *s){r->status=status;snprintf(r->response,sizeof(r->response),"%s",s);return ESP_OK;}
static int httpd_resp_send(httpd_req_t *r,const char *s,int n){assert(n>=0&&(size_t)n<sizeof(r->response));memcpy(r->response,s,n);r->response[n]=0;return ESP_OK;}
static int httpd_resp_set_type(httpd_req_t *r,const char *s){(void)r;(void)s;return ESP_OK;}
static int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *s){(void)r;(void)k;(void)s;return ESP_OK;}
static int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *r){(void)h;(void)r;return ESP_OK;}
#include "../main/telemetry.c"
int main(void)
{
    fresh(0);assert(servo_test_start()==ESP_OK);fresh(20);tick();
    test_nav.sensor_ready=true;test_nav.samples=1;test_nav.updated_ms=test_now;test_nav.attitude_quaternion[0]=1;test_nav.temperature_c=26.3;test_nav.state="ready";
    httpd_req_t r={.status=200};assert(telemetry_get(&r)==ESP_OK&&r.status==200);
    puts(r.response);
    assert(strlen(r.response)<900); /* Includes identity and all compact1 groups. */
    assert(strstr(r.response,"\"pool_sample\":[\"complete\",99,0,[48000,6200,6200]]"));
    test_power.channels[0].current_a=NAN;assert(telemetry_get(&r)==ESP_OK);
    assert(!strstr(r.response,"nan")&&!strstr(r.response,"inf"));
    test_nav.calibrating=true;assert(telemetry_get(&r)==ESP_OK);
    assert(strstr(r.response,"\"imu\":[true,false,"));
    test_nav.calibrating=false;test_nav.driver_error=ESP_FAIL;
    assert(telemetry_get(&r)==ESP_OK);
    assert(strstr(r.response,"\"imu\":[true,false,"));
    /* One-second idle INA polling must not flicker the current validity mask.
     * Active telemetry retains the previous 800 ms bound. No timestamps move. */
    fresh(3000);
    for(unsigned i=0;i<5;++i)test_power.channels[i].updated_ms=test_now-900;
    test_power.ina_poll_ms=1000;assert(telemetry_get(&r)==ESP_OK);
    const char *power_begin=strstr(r.response,"\"power\":");
    const char *valid=strstr(power_begin,",31,[");
    assert(valid && valid<strstr(r.response,"\"protection\":"));
    test_power.ina_poll_ms=200;assert(telemetry_get(&r)==ESP_OK);
    const char *invalid=strstr(strstr(r.response,"\"power\":"),",0,[");
    assert(invalid && invalid<strstr(r.response,"\"protection\":"));
    for(unsigned i=0;i<5;++i)assert(test_power.channels[i].updated_ms==test_now-900);
    return 0;
}
