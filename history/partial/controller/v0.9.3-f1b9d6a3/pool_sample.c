#include "pool_sample.h"
#include "status_led.h"
#include "status_led_policy.h"
#include "servo_test.h"
#include "ota_update.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "cJSON.h"
#include "mbedtls/base64.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Stored in the idle navigation recorder's PSRAM. Frozen until an explicit
   release. Firmware HTTP handlers run serially; producers never modify a
   terminal session. All per-sample critical sections are bounded. */
typedef struct {
    uint64_t seq,board_us,sensor_us;
    uint32_t dt,flags;
    float accel[3],gyro[3],raw_accel[3],raw_gyro[3],q[4];
} ps_imu_t;
typedef struct {
    uint64_t t[4]; int32_t raw[4]; uint32_t seq; uint8_t eye,counter[4],pad[7];
} ps_eye_t;
_Static_assert(sizeof(ps_imu_t)==96 && sizeof(ps_eye_t)==64 && __BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__,"pool_sample_v1 wire ABI");
#define IMU_ROWS (PS_DURATION_S*848u+2)
static ps_imu_t *imu;
static ps_eye_t *adc;
static size_t adc_capacity;
static ps_run_t run;
static uint32_t epoch,revision,eye_boot;
static uint8_t last_counter[2];
static double freq[6];
/* This is an R8 GPIO receipt supplied by the GCS, not optical detection. */
static char beacon_device[13];
static uint32_t beacon_command;
static uint64_t beacon_phase_us;
static optical_calibration_t calibration[2];
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static bool active;

bool pool_sample_live(void){return __atomic_load_n(&active,__ATOMIC_ACQUIRE);}
static void sync_active(void){__atomic_store_n(&active,ps_live(run.phase),__ATOMIC_RELEASE);}
ps_phase_t pool_sample_tick(uint64_t now,bool unsafe,uint64_t *remaining) {
    portENTER_CRITICAL(&lock);
    ps_tick(&run,now,unsafe);
    uint64_t deadline=run.phase==PS_DELAY?run.begin:run.end;
    *remaining=ps_live(run.phase)&&deadline>now?deadline-now:0;
    ps_phase_t p=run.phase; sync_active();
    portEXIT_CRITICAL(&lock);return p;
}
void pool_sample_imu(const navigation_frame_t *r) {
    portENTER_CRITICAL(&lock);
    uint64_t t=r->board_time_us;
    if(ps_live(run.phase) && !(r->flags&NAV_FRAME_TIMEBASE_READY) && r->fifo_read_us>=run.begin)
        ps_fail(&run,"imu_timebase");
    if(ps_in_window(&run,t,t)) {
        uint32_t n=run.n[0];
        if ((r->flags&NAV_FRAME_SATURATED) || !r->dt_us) ps_fail(&run,"imu_invalid");
        else if(n>=IMU_ROWS) ps_fail(&run,"imu_buffer_full");
        else if(n && (epoch!=r->clock_epoch || revision!=r->calibration_revision || r->seq!=imu[n-1].seq+1 ||
                 r->sensor_time_us!=imu[n-1].sensor_us+r->dt_us)) ps_fail(&run,"imu_discontinuity");
        else if(ps_sample(&run,0,t)) {
            epoch=r->clock_epoch; revision=r->calibration_revision;
            ps_imu_t *o=imu+n;
            o->seq=r->seq; o->board_us=t; o->sensor_us=r->sensor_time_us; o->dt=r->dt_us; o->flags=r->flags;
            memcpy(o->accel,r->accel_mps2,12); memcpy(o->gyro,r->gyro_rps,12);
            memcpy(o->raw_accel,r->raw_accel_mps2,12); memcpy(o->raw_gyro,r->raw_gyro_rps,12);
            memcpy(o->q,r->attitude_quaternion,16);
        }
    }
    sync_active();portEXIT_CRITICAL(&lock);
}
void pool_sample_eye(const optical_frame_t *r,const optical_calibration_t *cal) {
    unsigned e=r->eye;
    if(e>1)return;
    portENTER_CRITICAL(&lock);
    if(ps_in_window(&run,r->read_us[0],r->read_us[3])) {
        uint32_t n=run.n[1]+run.n[2]; const optical_calibration_t *c=calibration+e;
        bool bad=run.n[1+e] && (uint8_t)(r->counter[0]-last_counter[e])!=1;
        for(unsigned j=1;j<4;j++) bad|=r->read_us[j]<=r->read_us[j-1] || (uint8_t)(r->counter[j]-r->counter[j-1])!=1;
        if (c->flags!=cal->flags || c->mapping!=cal->mapping || memcmp(c->dark,cal->dark,sizeof(c->dark)) ||
            memcmp(c->gain,cal->gain,sizeof(c->gain))) ps_fail(&run,"eye_calibration_changed");
        else if(bad || (n && r->seq!=adc[n-1].seq+1)) ps_fail(&run,"eye_discontinuity");
        else if(n>=adc_capacity) ps_fail(&run,"eye_buffer_full");
        else if(ps_sample(&run,1+e,r->read_us[3])) {
            ps_eye_t *o=adc+n; memset(o,0,sizeof(*o)); o->seq=r->seq;o->eye=e;
            memcpy(o->t,r->read_us,32);memcpy(o->raw,r->raw,16);memcpy(o->counter,r->counter,4);last_counter[e]=r->counter[3];
        }
    }
    sync_active();portEXIT_CRITICAL(&lock);
}
static esp_err_t fail(httpd_req_t *r,const char *status,const char *message) {
    httpd_resp_set_status(r,status);httpd_resp_set_type(r,"text/plain");return httpd_resp_sendstr(r,message);
}
static void metadata(cJSON *o) {
    cJSON *a=cJSON_AddArrayToObject(o,"eyes");
    for(unsigned i=0;i<2;i++){
        cJSON *e=cJSON_CreateObject();cJSON_AddItemToArray(a,e);cJSON_AddNumberToObject(e,"address",0x44+i);
        const optical_calibration_t *c=calibration+i;
        cJSON *v=cJSON_AddObjectToObject(e,"calibration");cJSON_AddNumberToObject(v,"mapping",c->mapping);
        cJSON_AddBoolToObject(v,"dark_valid",c->flags&OPTICAL_DARK_VALID);cJSON_AddBoolToObject(v,"flat_valid",c->flags&OPTICAL_FLAT_VALID);
        cJSON_AddItemToObject(v,"dark_abcd",cJSON_CreateDoubleArray(c->dark,4));
        cJSON_AddItemToObject(v,"gain_abcd",cJSON_CreateDoubleArray(c->gain,4));
    }
}
static ps_run_t snapshot(void){ps_run_t s;portENTER_CRITICAL(&lock);s=run;portEXIT_CRITICAL(&lock);return s;}
static esp_err_t status(httpd_req_t *req) {
    ps_run_t s=snapshot(); uint64_t now=esp_timer_get_time(),due=s.phase==PS_DELAY?s.begin:s.end;
    char device[13];navigation_device_id(device);
    cJSON *o=cJSON_CreateObject();if(!o)return httpd_resp_send_500(req);
    cJSON_AddStringToObject(o,"protocol","pool_sample_v1");cJSON_AddStringToObject(o,"device_id",device);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());cJSON_AddNumberToObject(o,"session_id",s.id);
    cJSON_AddNumberToObject(o,"beacon_receipt_version",1);
    cJSON_AddNumberToObject(o,"delay_ms",PS_DELAY_S*1000);cJSON_AddNumberToObject(o,"duration_ms",PS_DURATION_S*1000);
    cJSON_AddStringToObject(o,"state",ps_name(s.phase));cJSON_AddStringToObject(o,"reason",s.reason?s.reason:"idle");
    cJSON_AddNumberToObject(o,"begin_us",s.begin);cJSON_AddNumberToObject(o,"end_us",s.end);
    cJSON_AddNumberToObject(o,"remaining_ms",ps_live(s.phase)&&due>now?(due-now+999)/1000:0);
    cJSON_AddNumberToObject(o,"imu_count",s.n[0]);cJSON_AddNumberToObject(o,"eye0_count",s.n[1]);cJSON_AddNumberToObject(o,"eye1_count",s.n[2]);
    if(s.phase!=PS_IDLE) {
        uint32_t ce,cr;portENTER_CRITICAL(&lock);ce=epoch;cr=revision;portEXIT_CRITICAL(&lock);
        cJSON_AddNumberToObject(o,"clock_epoch",ce);cJSON_AddNumberToObject(o,"calibration_revision",cr);
        cJSON_AddNumberToObject(o,"eye_boot_id",eye_boot);
        cJSON_AddStringToObject(o,"beacon_device_id",beacon_device);
        cJSON_AddNumberToObject(o,"beacon_command_id",beacon_command);
        cJSON_AddNumberToObject(o,"beacon_phase_start_us",(double)beacon_phase_us);
        cJSON_AddItemToObject(o,"frequencies_hz",cJSON_CreateDoubleArray(freq,6));metadata(o);
    }
    char *json=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!json)return httpd_resp_send_500(req);
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    esp_err_t result=httpd_resp_sendstr(req,json);free(json);return result;
}
static bool query_u32(const char *q,const char *key,uint32_t *out) {
    char v[16];if(httpd_query_key_value(q,key,v,sizeof(v))!=ESP_OK || !v[0])return false;
    uint64_t n=0;for(const char *p=v;*p;p++){if(*p<'0'||*p>'9')return false;n=n*10+(*p-'0');if(n>UINT32_MAX)return false;}
    *out=(uint32_t)n;return true;
}
static esp_err_t get(httpd_req_t *req) {
    if(!httpd_req_get_url_query_len(req))return status(req);
    char q[128],part[8];uint32_t id,boot,offset;ps_run_t s=snapshot();
    if(httpd_req_get_url_query_str(req,q,sizeof(q))!=ESP_OK || httpd_query_key_value(q,"part",part,sizeof(part))!=ESP_OK ||
        !query_u32(q,"session_id",&id)||!query_u32(q,"boot_id",&boot)||!query_u32(q,"offset",&offset)||
        (strcmp(part,"imu")&&strcmp(part,"eye")))return fail(req,"400 Bad Request","invalid page");
    if(!id || s.id!=id || boot!=navigation_board_boot_id() || ps_live(s.phase) || !imu)
        return fail(req,"409 Conflict","session not frozen or changed");
    bool inertial=!strcmp(part,"imu");uint32_t total=inertial?s.n[0]:s.n[1]+s.n[2];
    if(offset>=total)return fail(req,"400 Bad Request","invalid offset");
    uint32_t count=total-offset;if(count>128)count=128;
    size_t size=inertial?sizeof(*imu):sizeof(*adc),n=count*size,cap=4*((n+2)/3)+1,used=0;
    unsigned char *encoded=malloc(cap);if(!encoded)return httpd_resp_send_500(req);
    const void *src=inertial?(const void*)(imu+offset):(const void*)(adc+offset);
    if(mbedtls_base64_encode(encoded,cap,&used,src,n)){free(encoded);return httpd_resp_send_500(req);}
    char head[256],device[13];navigation_device_id(device);
    snprintf(head,sizeof(head),"{\"device_id\":\"%s\",\"boot_id\":%" PRIu32 ",\"session_id\":%" PRIu32 ",\"part\":\"%s\",\"offset\":%" PRIu32 ",\"count\":%" PRIu32 ",\"data\":\"",device,boot,id,part,offset,count);
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    esp_err_t err=httpd_resp_sendstr_chunk(req,head);
    if(err==ESP_OK)err=httpd_resp_send_chunk(req,(char*)encoded,used);
    free(encoded);if(err==ESP_OK)err=httpd_resp_sendstr_chunk(req,"\"}");if(err==ESP_OK)err=httpd_resp_send_chunk(req,NULL,0);
    return err;
}
static const char *arm(const cJSON *o,const char *robot) {
    const cJSON *frequencies=cJSON_GetObjectItemCaseSensitive(o,"frequencies_hz");
    const cJSON *dev=cJSON_GetObjectItemCaseSensitive(o,"beacon_device_id");
    const cJSON *cmd=cJSON_GetObjectItemCaseSensitive(o,"beacon_command_id");
    const cJSON *phase=cJSON_GetObjectItemCaseSensitive(o,"beacon_phase_start_us");
    if(!cJSON_IsString(dev) || strlen(dev->valuestring)!=12 || strspn(dev->valuestring,"0123456789abcdef")!=12 ||
       !strcmp(dev->valuestring,robot) || !cJSON_IsNumber(cmd) || !(cmd->valuedouble>=1 && cmd->valuedouble<=UINT32_MAX) ||
       cmd->valuedouble!=(uint32_t)cmd->valuedouble || !cJSON_IsNumber(phase) ||
       !(phase->valuedouble>=1 && phase->valuedouble<=9007199254740991.) || phase->valuedouble!=(uint64_t)phase->valuedouble)
        return "valid independent R8 start receipt required";
    if(!cJSON_IsArray(frequencies)||cJSON_GetArraySize(frequencies)!=6)return "six distinct carrier frequencies required";
    double fs[6];for(unsigned i=0;i<6;i++){const cJSON *x=cJSON_GetArrayItem(frequencies,i);
        if(!cJSON_IsNumber(x)||!(x->valuedouble>=1 && x->valuedouble<=100))return "invalid frequency";
        fs[i]=x->valuedouble;for(unsigned j=0;j<i;j++)if(fs[j]==fs[i])return "duplicate frequency";}
    static optical_snapshot_t eyes;optical_eye_get(&eyes);
    for(unsigned i=0;i<2;i++)if(!eyes.eyes[i].online || eyes.eyes[i].capture_kind ||
        (eyes.eyes[i].calibration.flags&3)!=3)return "both eyes must be online, idle and dark/flat calibrated";
    servo_group_snapshot_t group;servo_group_get(&group);servo_test_snapshot_t servo;servo_test_get(&servo);
    status_led_snapshot_t led;status_led_get(&led);status_led_test_snapshot_t test;status_led_test_get(&test);
    if(!led.external_driver_ready || test.active || group.enabled || servo.enabled || group.protection.latched ||
       group.low_battery || group.shutdown_requested || ota_update_is_busy() || movement_fault_reason(servo.reason))return "LED, power, PWM or OTA not ready";
    void *arena=NULL;size_t bytes=0;
    if(!navigation_pool_borrow(&arena,&bytes))return "IMU recorder busy/unavailable or prior IMU recording retained";
    size_t reserve=IMU_ROWS*sizeof(*imu);
    if(bytes<=reserve+2*128*PS_DURATION_S*sizeof(*adc)){navigation_pool_release();return "insufficient joint recording memory";}
    portENTER_CRITICAL(&lock);
    bool ok=ps_arm(&run,esp_timer_get_time());
    if(ok) {
        imu=arena;adc=(ps_eye_t*)((uint8_t*)arena+reserve);adc_capacity=(bytes-reserve)/sizeof(*adc);
        for(unsigned i=0;i<2;i++)calibration[i]=eyes.eyes[i].calibration;
        memcpy(freq,fs,sizeof(freq));eye_boot=eyes.boot_id;epoch=revision=0;sync_active();
        memcpy(beacon_device,dev->valuestring,sizeof(beacon_device));
        beacon_command=(uint32_t)cmd->valuedouble;beacon_phase_us=(uint64_t)phase->valuedouble;
    }
    portEXIT_CRITICAL(&lock);
    if(!ok)navigation_pool_release();
    return ok?NULL:"session not idle";
}
static esp_err_t post(httpd_req_t *req) {
    char buf[512],device[13];if(!req->content_len || req->content_len>=sizeof(buf))return fail(req,"400 Bad Request","invalid size");
    size_t n=0;while(n<req->content_len){int k=httpd_req_recv(req,buf+n,req->content_len-n);if(k<=0)return ESP_FAIL;n+=k;}
    buf[n]=0;cJSON *o=cJSON_Parse(buf);navigation_device_id(device);ps_run_t s=snapshot();
    cJSON *dev=cJSON_GetObjectItemCaseSensitive(o,"device_id"),*boot=cJSON_GetObjectItemCaseSensitive(o,"boot_id"),
          *id=cJSON_GetObjectItemCaseSensitive(o,"session_id"),*a=cJSON_GetObjectItemCaseSensitive(o,"action");
    const char *error=NULL;
    if(!cJSON_IsString(dev)||!device[0]||strcmp(dev->valuestring,device)||!cJSON_IsNumber(boot)||!navigation_board_boot_id()||
       boot->valuedouble!=navigation_board_boot_id()||!cJSON_IsNumber(id)||id->valuedouble!=s.id||!cJSON_IsString(a))error="target or session changed";
    else if(!strcmp(a->valuestring,"start"))error=s.phase!=PS_IDLE?"previous session pending":arm(o,device);
    else if(!strcmp(a->valuestring,"cancel")){
        portENTER_CRITICAL(&lock);if(ps_live(run.phase)){run.phase=PS_CANCELLED;run.reason="operator_cancelled";sync_active();}else error="not active";
        portEXIT_CRITICAL(&lock);
    }else if(!strcmp(a->valuestring,"release") && s.phase!=PS_IDLE && !ps_live(s.phase)){
        portENTER_CRITICAL(&lock);imu=NULL;adc=NULL;memset(&run,0,sizeof(run));run.id=s.id;portEXIT_CRITICAL(&lock);
        navigation_pool_release();
    }else error="action not allowed";
    cJSON_Delete(o);return error?fail(req,"409 Conflict",error):status(req);
}
esp_err_t pool_sample_http_register(httpd_handle_t server) {
    const httpd_uri_t a={.uri="/api/pool-sample",.method=HTTP_GET,.handler=get};
    const httpd_uri_t b={.uri="/api/pool-sample",.method=HTTP_POST,.handler=post};
    esp_err_t err=httpd_register_uri_handler(server,&a);
    return err==ESP_OK?httpd_register_uri_handler(server,&b):err;
}
