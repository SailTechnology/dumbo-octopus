/* Same servo scheduler, current monitoring and voltage guard and offline ticket code as the target. */
#include <stdlib.h>
#if defined(__APPLE__)
#define COMMON_DIGEST_FOR_OPENSSL
#include <CommonCrypto/CommonDigest.h>
static int mbedtls_sha256(const unsigned char *input,size_t len,unsigned char out[32],int sha224){
    if(sha224||len>UINT32_MAX)return -1;
    return CC_SHA256(input,(CC_LONG)len,out)?0:-1;
}
#else
#include <windows.h>
#include <bcrypt.h>
static int mbedtls_sha256(const unsigned char *input,size_t len,unsigned char out[32],int sha224){
    BCRYPT_ALG_HANDLE alg=NULL;BCRYPT_HASH_HANDLE hash=NULL;
    if(sha224||BCryptOpenAlgorithmProvider(&alg,BCRYPT_SHA256_ALGORITHM,NULL,0))return -1;
    int error=BCryptCreateHash(alg,&hash,NULL,0,NULL,0,0)||BCryptHashData(hash,(PUCHAR)input,(ULONG)len,0)||BCryptFinishHash(hash,out,32,0);
    if(hash)BCryptDestroyHash(hash);BCryptCloseAlgorithmProvider(alg,0);return error;
}
#endif
#define FIN_BENCH_HOST_TEST 1
#define main original_servo_tests
#define TEST_EXTERNAL_DEPTH_SNAPSHOT
#include "test_servo_group_runtime.c"
#undef main
#include "cJSON.h"
#include "depth_sensor.h"
#include "status_led.h"
#include "../main/parameter_codec.c"
typedef struct {int method;size_t content_len;} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t*);} httpd_uri_t;
enum {HTTP_GET,HTTP_POST,HTTPD_400_BAD_REQUEST=400,ESP_ERR_NVS_NOT_FOUND=50,NVS_READWRITE};
typedef int nvs_handle_t;
static char blob[4096],batch_blob[4096];static size_t stored,batch_stored;static int nvs_error;
static int nvs_open(const char *s,int m,int *h){(void)m;*h=!strcmp(s,"fin_batch_v1")?2:1;return ESP_OK;}
static int nvs_set_blob(int h,const char *s,const void *p,size_t n){
    (void)s;if(nvs_error)return ESP_FAIL;assert(n<=sizeof blob);memcpy(h==2?batch_blob:blob,p,n);if(h==2)batch_stored=n;else stored=n;return ESP_OK;}
static int nvs_get_blob(int h,const char *s,void *p,size_t *n){
    (void)s;size_t len=h==2?batch_stored:stored;if(!len)return ESP_ERR_NVS_NOT_FOUND;assert(*n>=len);memcpy(p,h==2?batch_blob:blob,len);*n=len;return ESP_OK;}
static int nvs_commit(int h){(void)h;return ESP_OK;}
static int xTaskCreate(void (*fn)(void*),const char *s,int n,void *a,int p,void *h){
    return xTaskCreatePinnedToCore(fn,s,n,a,p,h,0);}
static size_t hcopy(char *d,const char *s,size_t n){snprintf(d,n,"%s",s);return strlen(s);}
#undef strlcpy
#define strlcpy hcopy
static int httpd_req_recv(httpd_req_t *r,char *p,size_t n){(void)r;(void)p;(void)n;return -1;}
static int httpd_req_get_hdr_value_str(httpd_req_t *r,const char *k,char *out,size_t n){
    (void)r;(void)k;snprintf(out,n,"application/json");return ESP_OK;}
static int httpd_resp_send_err(httpd_req_t *r,int n,const char *p){(void)r;(void)n;(void)p;return ESP_FAIL;}
static int httpd_resp_set_status(httpd_req_t *r,const char *p){(void)r;(void)p;return ESP_OK;}
#define httpd_resp_set_type httpd_resp_set_status
static char *http_response;
static int httpd_resp_sendstr(httpd_req_t *r,const char *p){(void)r;free(http_response);http_response=malloc(strlen(p)+1);strcpy(http_response,p);return ESP_OK;}
static int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){(void)k;return httpd_resp_sendstr(r,v);}
static int httpd_register_uri_handler(httpd_handle_t s,const httpd_uri_t *r){(void)s;(void)r;return ESP_OK;}
static const char *http_query="offset=0&count=64";
static int httpd_req_get_url_query_str(httpd_req_t *r,char *b,size_t n){(void)r;snprintf(b,n,"%s",http_query);return ESP_OK;}
static int httpd_query_key_value(const char *q,const char *k,char *b,size_t n){
    size_t keylen=strlen(k);
    for(const char *p=q;p&&*p;p=strchr(p,'&'),p=p?p+1:NULL)if(!strncmp(p,k,keylen)&&p[keylen]=='='){
        p+=keylen+1;size_t len=strcspn(p,"&");if(len>=n)return ESP_FAIL;memcpy(b,p,len);b[len]=0;return ESP_OK;
    }
    return ESP_FAIL;
}
bool ota_update_is_busy(void){return false;}
bool pool_sample_live(void){return false;}
uint32_t navigation_board_boot_id(void){return 17;}
void navigation_device_id(char out[13]){strcpy(out,"board0000001");}
void depth_snapshot(depth_snapshot_t *s){memset(s,0,sizeof(*s));}
void status_led_test_get(status_led_test_snapshot_t *s){memset(s,0,sizeof *s);}
#define names bench_state_names
#define EMPTY FIN_BENCH_EMPTY
#define worker bench_worker
#include "../main/fin_bench.c"
#undef worker
#undef EMPTY
#undef names
static cJSON *packet(unsigned seq){
    control_snapshot_t ctrl;control_get(&ctrl);
    cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"action","arm");cJSON_AddStringToObject(o,"device_id","board0000001");
    char label[65];snprintf(label,sizeof label,"%032x",seq);
    cJSON_AddStringToObject(o,"charge_id",label);cJSON_AddStringToObject(o,"group_id",label);
    snprintf(label,sizeof label,"%064x",seq);cJSON_AddStringToObject(o,"recipe_sha256",label);
    cJSON_AddNumberToObject(o,"boot_id",17);cJSON_AddNumberToObject(o,"expected_revision",ctrl.revision);
    cJSON_AddNumberToObject(o,"parameter_revision",s_motion.parameter_revision);
    cJSON_AddNumberToObject(o,"delay_s",30);cJSON_AddNumberToObject(o,"dwell_s",40);
    cJSON_AddNumberToObject(o,"rest_lo_v",7.9);cJSON_AddNumberToObject(o,"rest_hi_v",8.2);
    cJSON_AddNumberToObject(o,"load_lo_v",7.7);cJSON_AddNumberToObject(o,"max_sag_v",.25);cJSON_AddNumberToObject(o,"max_imbalance_v",.1);
    motion_config_t c=s_motion.config;c.stabilize=c.autonomous=c.inertial_assist=false;
    c.amplitude_us=c.twist_us=20;c.frequency_hz=1;c.waveform_id=0;c.stroke_fraction=.5;
    cJSON_AddItemToObject(o,"config",parameter_encode(&c));return o;
}
static void run_ms(unsigned ms){
    for(unsigned i=0;i<ms/5;i++){
        fresh(5);tick();bench_step();uint8_t rgb[3];char id[33];int edge=fin_bench_light(rgb,20,id);
        if(edge>=0)fin_bench_light_sent(edge,id,esp_timer_get_time());
    }
}
static void archive(unsigned s){
    bench_step();cJSON *o=packet(s);
    cJSON_ReplaceItemInObject(o,"action",cJSON_CreateString("archive"));assert(handle(o));cJSON_Delete(o);
}
static void arm(unsigned s){
    fresh(5);tick();cJSON *o=packet(s);assert(handle(o));assert(!handle(o));cJSON_Delete(o);
}
static cJSON *wave_packet(unsigned seq,const char *action,const char *hash){
    cJSON *o=packet(seq);cJSON_ReplaceItemInObject(o,"action",cJSON_CreateString(action));
    cJSON_AddStringToObject(o,"wave_sha256",hash);return o;
}
static void upload_wave(unsigned seq){
    uint16_t data[8001][5];
    for(unsigned i=0;i<8001;i++)for(unsigned j=0;j<5;j++)data[i][j]=(uint16_t)(1500+(j==0?lround(20*sin(i*.025)):0));
    for(unsigned j=0;j<5;j++)data[0][j]=data[8000][j]=1500;
    unsigned char raw[32];char hash[65];assert(!mbedtls_sha256((unsigned char *)data,sizeof data,raw,0));
    for(unsigned i=0;i<32;i++)sprintf(hash+2*i,"%02x",raw[i]);
    cJSON *o=wave_packet(seq,"begin",hash);cJSON_AddNumberToObject(o,"dt_ms",5);cJSON_AddNumberToObject(o,"count",8001);
    replay_alloc_fail=true;assert(!wave_handle(o));replay_alloc_fail=false;assert(wave_handle(o));cJSON_Delete(o);
    /* Duplicate/overlapping chunks are rejected without advancing the cursor. */
    o=wave_packet(seq,"chunk",hash);cJSON_AddNumberToObject(o,"offset",1);cJSON_AddArrayToObject(o,"rows");assert(!wave_handle(o));cJSON_Delete(o);
    for(unsigned offset=0;offset<8001;offset+=64){
        o=wave_packet(seq,"chunk",hash);cJSON_AddNumberToObject(o,"offset",offset);cJSON *rows=cJSON_AddArrayToObject(o,"rows");
        for(unsigned i=offset;i<offset+64&&i<8001;i++){
            cJSON *row=cJSON_CreateArray();cJSON_AddItemToArray(rows,row);
            for(unsigned j=0;j<5;j++)cJSON_AddItemToArray(row,cJSON_CreateNumber(data[i][j]));
        }
        assert(wave_handle(o));assert(!wave_handle(o));cJSON_Delete(o);
    }
    o=wave_packet(seq,"seal",hash);replay.data[5]++;
    assert(!wave_handle(o));assert(!replay.sealed);replay.data[5]--;assert(wave_handle(o));cJSON_Delete(o);
    assert(replay.sealed&&replay.received==8001&&replay.total==0);
}
static void replay_arm(unsigned seq){
    cJSON *o=wave_packet(seq,"arm",replay.hash);motion_config_t cfg=s_motion.config;
    cfg.stabilize=cfg.inertial_assist=cfg.autonomous=false;cfg.amplitude_us=cfg.twist_us=0;cfg.frequency_hz=1;
    cJSON_ReplaceItemInObject(o,"config",parameter_encode(&cfg));assert(handle(o));assert(!handle(o));cJSON_Delete(o);
}
static void test_replay(void){
    upload_wave(20);replay_arm(20);all_stopped();run_ms(30000);assert(t.state==RUN&&replay.total==1);
    run_ms(500);assert(replay.total>20&&s_group.pulse_us[0]==replay.data[5*replay.last_index]);
    assert(s_motion.config.amplitude_us==0&&s_motion.config.twist_us==0);
    run_ms(40000);all_stopped();assert(t.state==POSTZERO&&replay.total==8001&&replay.drops==0);
    for(unsigned i=0;i<8001;i++){
        assert(replay.trace[i].index==i&&replay.trace[i].us==replay.first_us+i*5000ULL);
        assert(!memcmp(replay.trace[i].pwm,replay.data+5*i,10)&&replay.trace[i].valid_mask==63);
    }
    run_ms(8010);assert(t.state==COMPLETE);httpd_req_t get={.method=HTTP_GET};assert(trace_http(&get)==ESP_OK);
    cJSON *page=cJSON_Parse(http_response);assert(page&&keys_unique(page));
    assert(number(page,"total")==8001&&cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(page,"columns"))==32);
    assert(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(page,"rows"))==64);cJSON_Delete(page);archive(20);
    /* Terminal trace survives archive, but a new upload explicitly replaces it. */
    assert(replay.total==8001);upload_wave(21);replay_arm(21);servo_test_stop("manual");run_ms(31000);all_stopped();
    assert(t.state==FAILED&&!replay.total);archive(21);
    upload_wave(22);replay_arm(22);run_ms(30010);fresh(80);tick();all_stopped();
    assert(t.state==FAILED&&replay.drops==1);archive(22);
    upload_wave(23);replay_arm(23);run_ms(30000);failed_channel=2;run_ms(20);failed_channel=-1;
    all_stopped();assert(t.state==FAILED&&replay.total==1);archive(23);
    upload_wave(24);replay_arm(24);run_ms(30010);fresh(5);test_power.channels[2].current_a=7;tick();
    assert(s_motion.active && !s_group.protection.latched);servo_test_stop("manual");all_stopped();
    assert(t.state==FAILED);unsigned n=replay.total;run_ms(1000);assert(replay.total==n);archive(24);reset();
    upload_wave(25);replay_arm(25);assert(fin_bench_register(NULL)==ESP_OK);run_ms(31000);all_stopped();
    assert(t.state==FAILED&&!replay.data&&!strcmp(t.reason,"reboot_no_resume"));archive(25);
}
int fin_bench_test_main(void){
    uint32_t frame=99;
    assert(fin_bench_replay_index(1000000,1000000,5,4,UINT32_MAX,&frame)==1 && frame==0);
    assert(fin_bench_replay_index(1000000,1004999,5,4,0,&frame)==0);
    assert(fin_bench_replay_index(1000000,1005000,5,4,0,&frame)==1 && frame==1);
    assert(fin_bench_replay_index(1000000,1015000,5,8,1,&frame)==1 && frame==2);
    assert(fin_bench_replay_index(1000000,1020000,5,8,2,&frame)==1 && frame==3);
    assert(fin_bench_replay_index(1000000,1030000,5,8,3,&frame)==-1);
    assert(fin_bench_replay_index(1000000,999999,5,4,0,&frame)==-1);
    assert(fin_bench_replay_index(1000000,1024999,5,4,2,&frame)==1 && frame==3);
    assert(fin_bench_replay_index(1000000,1025000,5,4,2,&frame)==-1);
    assert(fin_bench_replay_index(1000000,1020000,5,4,3,&frame)==-1);
    assert(fin_bench_replay_index(1000000,1000000,7,4,UINT32_MAX,&frame)==-1);
    fresh(0);assert(servo_test_start()==ESP_OK);tick();assert(fin_bench_register(NULL)==ESP_OK);
    cJSON *replay=packet(99);
    cJSON_AddStringToObject(replay,"wave_sha256","0000000000000000000000000000000000000000000000000000000000000000");
    assert(!handle(replay));assert(t.state==FIN_BENCH_EMPTY);all_stopped();cJSON_Delete(replay);
    replay=packet(99);cJSON_AddNullToObject(replay,"wave_sha256");
    assert(!handle(replay));assert(t.state==FIN_BENCH_EMPTY);all_stopped();cJSON_Delete(replay);
    arm(1);all_stopped();
    control_command_t conflict=intent(CONTROL_GROUP_TEST);control_receipt_t receipt;
    assert(control_execute(&conflict,&receipt)!=ESP_OK);
    run_ms(30010);assert(t.state==RUN && s_motion.active && t.session==s_motion.session_id);
    run_ms(40000);assert(t.state==POSTZERO && !s_motion.active);all_stopped();
    run_ms(8010);assert(t.state==COMPLETE && !dirty && t.n>0 && t.marks[0] && t.marks[1] && t.marks[2]);
    assert(t.stopped-t.ack==40000 && t.pre==8 && t.post==8);
    archive(1);cJSON *same=packet(1);assert(!handle(same));cJSON_Delete(same);
    replay=packet(99);cJSON_AddStringToObject(replay,"wave_sha256","invalid");
    assert(!handle(replay));assert(t.state==ARCHIVED);all_stopped();cJSON_Delete(replay);
    arm(2);servo_test_stop("manual");run_ms(31000);all_stopped();assert(t.state==FAILED);archive(2);
    arm(3);run_ms(30010);fresh(5);test_power.pack_v=7.72f;tick();all_stopped();
    assert(t.state==FAILED && !strcmp(t.reason,"bench_voltage_drop"));archive(3);
    arm(4);run_ms(30010);fresh(5);test_power.adc_valid[1]=false;tick();all_stopped();assert(t.state==FAILED);archive(4);
    arm(5);run_ms(30010);fresh(5);test_power.channels[2].current_a=12;tick();
    assert(s_motion.active && !s_group.protection.latched);servo_test_stop("manual");all_stopped();assert(t.state==FAILED);
    archive(5);reset();
    assert(servo_group_set_current_protection(false)==ESP_OK);
    assert(servo_group_set_external_supply(true)==ESP_OK);
    arm(9);run_ms(31000);fresh(5);test_power.samples=0;test_power.pack_v=NAN;
    test_power.channels[2].error=ESP_FAIL;tick();assert(s_motion.active && t.state==RUN);
    servo_test_stop("manual");all_stopped();archive(9);
    assert(servo_group_set_external_supply(false)==ESP_OK);
    assert(servo_group_set_current_protection(true)==ESP_OK);
    arm(6);assert(fin_bench_register(NULL)==ESP_OK);run_ms(31000);all_stopped();
    assert(t.state==FAILED && !strcmp(t.reason,"reboot_no_resume"));archive(6);
    arm(7);fresh(30000);bench_step();assert(t.state==FAILED && !s_state.enabled);archive(7);
    test_replay();
    t.version=1;stored=(offsetof(ticket_t,wave_hash)+_Alignof(ticket_t)-1)/_Alignof(ticket_t)*_Alignof(ticket_t);
    memcpy(blob,&t,stored);assert(fin_bench_register(NULL)==ESP_OK);assert(t.version==2&&t.state==ARCHIVED&&!t.wave_hash[0]);all_stopped();
    nvs_error=1;cJSON *bad=packet(8);assert(!handle(bad));cJSON_Delete(bad);
    run_ms(31000);all_stopped();assert(!available && !fin_bench_live() && !lock_depth);
    puts("PASS: native and sealed replay, SHA mismatch, allocation failure, duplicate chunks, physical PWM trace, timestamped electrical samples, terminal paging, manual stop, missed frame, LEDC fault, no auto-resume, high current without shutdown, reboot, charge identity, local stop, sag, stale ADC, LED anchors and NVS failure");
    return 0;
}
#ifndef FIN_BATCH_HOST_TEST
int main(void){return fin_bench_test_main();}
#endif
