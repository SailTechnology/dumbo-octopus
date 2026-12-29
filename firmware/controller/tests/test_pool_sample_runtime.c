/* Production callbacks, HTTP handlers and journal, driven by a virtual board clock. */
#include "optical_sdk/test_sdk.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "cJSON.h"
#ifdef _WIN32
static size_t strlcpy(char *out,const char *in,size_t cap) {
    size_t n=strlen(in);if(cap){size_t copy=n<cap-1?n:cap-1;memcpy(out,in,copy);out[copy]=0;}return n;
}
#endif
typedef struct {const char *body,*query;size_t content_len,pos,len;char reply[50000],identity[128],type[40];int status;} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum {HTTP_GET,HTTP_POST,ESP_ERR_NVS_NOT_FOUND=99};
int xSemaphoreTake(SemaphoreHandle_t p,unsigned t){(void)t;assert(p);return pdTRUE;}
int xSemaphoreGive(SemaphoreHandle_t p){assert(p);return pdTRUE;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void*)1;}
static const char *esp_err_to_name(int e){return e==ESP_OK?"ESP_OK":"ESP_FAIL";}
static unsigned send_calls,fail_send_at;
static esp_err_t httpd_resp_set_status(httpd_req_t *r,const char *s){r->status=atoi(s);return ESP_OK;}
static esp_err_t httpd_resp_set_type(httpd_req_t *r,const char *s){snprintf(r->type,sizeof(r->type),"%s",s);return ESP_OK;}
static esp_err_t httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){if(!strcmp(k,"X-Pool-Page"))snprintf(r->identity,sizeof(r->identity),"%s",v);return ESP_OK;}
static esp_err_t httpd_resp_send_chunk(httpd_req_t *r,const char *s,size_t n){
    if(++send_calls==fail_send_at)return ESP_FAIL;
    assert(r->len+n<sizeof(r->reply));if(n)memcpy(r->reply+r->len,s,n);r->len+=n;r->reply[r->len]=0;return ESP_OK;
}
static esp_err_t httpd_resp_sendstr_chunk(httpd_req_t *r,const char *s){return httpd_resp_send_chunk(r,s,strlen(s));}
static esp_err_t httpd_resp_send(httpd_req_t *r,const char *s,size_t n){r->len=0;return httpd_resp_send_chunk(r,s,n);}
static esp_err_t httpd_resp_sendstr(httpd_req_t *r,const char *s){r->len=0;return httpd_resp_sendstr_chunk(r,s);}
static esp_err_t httpd_resp_send_500(httpd_req_t *r){r->status=500;return ESP_FAIL;}
static int httpd_req_recv(httpd_req_t *r,char *b,size_t n){memcpy(b,r->body+r->pos,n);r->pos+=n;return (int)n;}
static size_t httpd_req_get_url_query_len(httpd_req_t *r){return r->query?strlen(r->query):0;}
static int httpd_req_get_url_query_str(httpd_req_t *r,char *b,size_t n){return snprintf(b,n,"%s",r->query)<(int)n?ESP_OK:ESP_FAIL;}
static int httpd_query_key_value(const char *q,const char *key,char *b,size_t n){
    size_t k=strlen(key);
    for(const char *p=q;*p;){size_t l=strcspn(p,"&");
        if(l>k && !strncmp(p,key,k) && p[k]=='=' && l-k-1<n){memcpy(b,p+k+1,l-k-1);b[l-k-1]=0;return ESP_OK;}
        p+=l;if(*p)++p;
    }return ESP_FAIL;
}
static int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *u){(void)h;assert(u->handler);return ESP_OK;}
int mbedtls_base64_encode(unsigned char *,size_t,size_t *,const unsigned char *,size_t);
#include "../main/pool_sample.c"

static uint64_t now,receipt_boot=17;
static bool paced, pause_fail;static uint32_t command_id;static unsigned depth_rate=10;
void vTaskDelay(unsigned ms){now+=1000u*ms;}
esp_err_t optical_eye_command(optical_command_t *cmd){assert(cmd->kind==EYE_SAMPLER && cmd->pool_setup && cmd->paced==cmd->irq_wait);if(pause_fail && !cmd->paced)return ESP_FAIL;paced=cmd->paced;cmd->id=++command_id;return ESP_OK;}
void depth_snapshot(depth_snapshot_t *s){memset(s,0,sizeof(*s));s->valid=s->prom_valid=s->device_ack=true;
    s->pressure_pa=100000;s->config=(depth_config_t){depth_rate,1000,1000};}
esp_err_t depth_configure(const depth_config_t *s){depth_rate=s->rate_hz;return ESP_OK;}
static bool leased,low_voltage,monitor_only,eye1_online=true,commit_fail;
static unsigned commits,pending;static bool exists[3];static ps_ticket_t staged,flash[3];
static union {uint64_t align;unsigned char buf[7327008];} arena;
static unsigned slot(const char *k){if(!strcmp(k,"armed"))return 0;if(!strcmp(k,"terminal"))return 1;assert(!strcmp(k,"rejected"));return 2;}
esp_err_t nvs_open(const char *ns,int mode,nvs_handle_t *h){(void)mode;assert(!strcmp(ns,"pool_evidence"));*h=1;return ESP_OK;}
esp_err_t nvs_set_blob(nvs_handle_t h,const char *k,const void *data,size_t n){(void)h;assert(n==sizeof(staged));pending=slot(k);memcpy(&staged,data,n);return ESP_OK;}
esp_err_t nvs_commit(nvs_handle_t h){(void)h;assert(!paced);commits++;if(commit_fail)return ESP_FAIL;flash[pending]=staged;exists[pending]=true;return ESP_OK;}
esp_err_t nvs_get_blob(nvs_handle_t h,const char *k,void *data,size_t *n){
    (void)h;unsigned i=slot(k);if(!exists[i])return ESP_ERR_NVS_NOT_FOUND;
    assert(*n==sizeof(staged));memcpy(data,flash+i,*n);return ESP_OK;
}
void nvs_close(nvs_handle_t h){assert(h==1);}
int64_t esp_timer_get_time(void){return now;}
uint32_t navigation_board_boot_id(void){return (uint32_t)receipt_boot;}
void navigation_device_id(char id[13]){memcpy(id,"001122334455",13);}
size_t navigation_pool_bytes(void){return sizeof(arena);}
bool navigation_pool_borrow(void **p,size_t *n){if(leased)return false;leased=true;*p=arena.buf;*n=sizeof(arena);return true;}
void navigation_pool_release(void){leased=false;}
void optical_eye_get(optical_snapshot_t *s){
    memset(s,0,sizeof(*s));s->boot_id=11;s->paced=paced;s->direct_available=true;s->sampler_command_id=command_id;
    for(unsigned e=0;e<2;e++){s->eyes[e].online=!e||eye1_online;s->eyes[e].updated_us=now;s->eyes[e].frames=(uint32_t)(now/4000);s->eyes[e].frame.read_us[3]=(int64_t)(now/4000)*4000;s->eyes[e].i2c_hz=400000;s->eyes[e].calibration.flags=3;}
}
void servo_group_get(servo_group_snapshot_t *s){memset(s,0,sizeof(*s));s->low_battery=low_voltage;s->protection.enabled=!monitor_only;}
void servo_test_get(servo_test_snapshot_t *s){memset(s,0,sizeof(*s));s->reason="idle";}
void status_led_get(status_led_snapshot_t *s){memset(s,0,sizeof(*s));s->external_driver_ready=true;}
void status_led_test_get(status_led_test_snapshot_t *s){memset(s,0,sizeof(*s));}
bool ota_update_is_busy(void){return false;}
void movement_log_event(const char *a,const char *d,int result){(void)a;(void)d;(void)result;}
static httpd_req_t req;
static void command(const char *action,const char *extra){
    char body[500];snprintf(body,sizeof(body),"{\"action\":\"%s\",\"device_id\":\"001122334455\",\"boot_id\":%u,\"session_id\":%u%s}",
        action,(unsigned)receipt_boot,run.id,extra);
    memset(&req,0,sizeof(req));req.body=body;req.content_len=strlen(body);post(&req);
}
static void start(void){command("start",",\"beacon_device_id\":\"ffeeddccbbaa\",\"beacon_command_id\":2,\"beacon_phase_start_us\":123,\"frequencies_hz\":[8,13,18,22.5,28.5,33]");}
static void query(const char *q){memset(&req,0,sizeof(req));req.query=q;get(&req);}
static void imu_frame(unsigned i,bool unmapped){
    navigation_frame_t f={.seq=i+1,.fifo_read_us=now,.board_time_us=unmapped?0:now,.sensor_time_us=2500+i*1250u,
        .dt_us=1250,.flags=unmapped?0:NAV_FRAME_TIMEBASE_READY,.clock_epoch=5};
    f.raw_gyro_rps[0]=(float)i;pool_sample_imu(&f);
}
static void optical(unsigned i,unsigned e,unsigned n){
    optical_frame_t f={.seq=n,.eye=e};for(unsigned c=0;c<4;c++){f.read_us[c]=now+c+e*10;f.counter[c]=4*i+c;f.raw[c]=i+100*e+c;}
    pool_sample_eye(&f,calibration+e);
}
static void reboot(void){
    memset(&run,0,sizeof(run));imu=NULL;adc=NULL;leased=active=false;arm_attempted=terminal_attempted=false;receipt_boot++;now=1;
}
static void write_pages(const char *path){
    FILE *file=fopen(path,"wb");assert(file);query(NULL);fprintf(file,"%s\n",req.reply);
    for(unsigned eye=0;eye<3;eye++){
        unsigned total=eye==2?run.n[PS_DEPTH]:eye?run.n[1]+run.n[2]:run.n[0];
        for(unsigned offset=0;offset<total;offset+=128){
            char q[112];snprintf(q,sizeof(q),"part=%s&offset=%u&boot_id=%u&session_id=%u",
                eye==2?"depth":eye?"eye":"imu",offset,(unsigned)receipt_boot,(unsigned)run.id);
            query(q);assert(!req.status);fprintf(file,"%s\n",req.reply);
        }
    }
    assert(!fclose(file));
}
static void write_binary_pages(const char *path){
    char filename[1024];snprintf(filename,sizeof(filename),"%s.binary",path);
    FILE *file=fopen(filename,"wb");assert(file);query(NULL);fprintf(file,"%s\n",req.reply);
    for(unsigned part=0;part<3;part++){
        unsigned total=part==2?run.n[PS_DEPTH]:part?run.n[1]+run.n[2]:run.n[0];
        for(unsigned offset=0;offset<total;offset+=512){
            char q[128];snprintf(q,sizeof(q),"part=%s&offset=%u&boot_id=%u&session_id=%u&format=binary&limit=512",
                part==2?"depth":part?"eye":"imu",offset,(unsigned)receipt_boot,(unsigned)run.id);
            unsigned before=send_calls;query(q);
            assert(!req.status && send_calls==before+1 && !strcmp(req.type,"application/octet-stream"));
            fprintf(file,"%s\n%zu\n",req.identity,req.len);
            assert(fwrite(req.reply,1,req.len,file)==req.len);fputc('\n',file);
        }
    }
    assert(!fclose(file));
}
static void capture_250hz(const char *path){
    enum { IMU_COUNT=PS_DURATION_S*800, EYE_COUNT=PS_DURATION_S*250 };
    uint64_t remain;
    now=run.begin;pool_sample_tick(now,NULL,&remain);
    pool_sample_led_applied(run.id,PS_STARTING,run.begin+700);
    assert(run.led_start_us==run.begin+700);
    for(unsigned i=0,j=0;i<IMU_COUNT || j<2*EYE_COUNT;){
        uint64_t inertial=i<IMU_COUNT?run.begin+i*1250ULL:UINT64_MAX;
        unsigned eye=j%2;
        uint64_t first=j<2*EYE_COUNT?run.begin+(j/2)*4000ULL+eye*400:UINT64_MAX-3000;
        if(inertial<=first+3000 && i<IMU_COUNT){
            now=inertial;if(i%40==0)pool_sample_depth(now,i/40+1,100000+(int32_t)(i/40),2312,8451200+i,8801000+i);imu_frame(i++,false);
        }else{
            now=first+3000;
            optical_frame_t row={.seq=j+1,.eye=eye};
            for(unsigned c=0;c<4;c++){
                row.read_us[c]=first+c*1000;
                row.counter[c]=(uint8_t)(4*(j/2)+c);
                row.raw[c]=10000+(int)c*100+(int)eye;
            }
            pool_sample_eye(&row,calibration+eye);j++;
        }
        pool_sample_tick(now,NULL,&remain);
    }
    now=run.end+150000;
    assert(pool_sample_tick(now,NULL,&remain)==PS_DONE && !pool_sample_live());
    assert(run.n[0]==IMU_COUNT && run.n[1]==EYE_COUNT && run.n[2]==EYE_COUNT);
    assert(!run.fault_mask && !run.dropped[0] && !run.dropped[1] && !run.dropped[2]);
    pool_sample_maintenance();assert(commits==2 && !paced);write_pages(path);write_binary_pages(path);
    query(NULL);cJSON *meta=cJSON_Parse(req.reply);assert(meta);
    assert(cJSON_GetObjectItem(meta,"led_start_delay_us")->valuedouble==700);
    assert(cJSON_GetObjectItem(meta,"sample_led_policy_version")->valueint==3);
    assert(!strcmp(cJSON_GetObjectItem(meta,"led_start_state")->valuestring,"starting"));cJSON_Delete(meta);
    puts("PASS: complete 60s board capture at 800 Hz IMU and 250 Hz per eye per quadrant");
}
int main(int argc,char **argv){
    pool_sample_http_register((void*)1);start();assert(run.phase==PS_DELAY && commits==1 && adc_capacity>=30002 && depth_rate==20 && paced);
    if(argc==3 && !strcmp(argv[1],"--250hz")){capture_250hz(argv[2]);return 0;}
    unsigned seq=0;uint64_t remain;
    for(unsigned i=0;i<48000;i++){
        now=run.begin+i*1250ULL;imu_frame(i,i==2000);
        if(i%40==0)pool_sample_depth(now,i/40+1,100000,2211,8000000,8500000);
        if(i%8==0){optical(i/8,0,++seq);if(i<1600)optical(i/8,1,++seq);}
        if(i==1600)pool_sample_eye_io(1,now,ESP_ERR_TIMEOUT,"wait_drdy",3,7);
        pool_sample_tick(now,NULL,&remain);
        if(i>=1600)assert(run.phase==PS_DIAGNOSTIC);
    }
    assert(commits==1 && imu[2000].board_us==0 && imu[2000].flags==0 && imu[2000].raw_gyro[0]==2000);
    now=run.end+150000;assert(pool_sample_tick(now,NULL,&remain)==PS_FAILED && !pool_sample_live());
    assert(run.n[0]==48000 && run.n[1]==6000 && run.n[2]==200 && !strcmp(run.first_fault,"eye_io_error"));
    pool_sample_maintenance();pool_sample_maintenance();assert(commits==2 && flash[1].n[0]==48000 && flash[1].io[1].channel==3);
    assert(flash[1].tail_imu.seq==48000 && flash[1].tail_eye[1].raw[0]==299);
    if(argc==2)write_pages(argv[1]);
    query("part=imu&offset=1999&boot_id=17&session_id=1");assert(strstr(req.reply,"\"count\":128"));
    fail_send_at=send_calls+3;
    memset(&req,0,sizeof(req));req.query="part=imu&offset=0&boot_id=17&session_id=1";
    assert(get(&req)==ESP_FAIL && run.n[0]==48000 && leased);
    fail_send_at=0;query("part=imu&offset=0&boot_id=17&session_id=1");
    cJSON *retry=cJSON_Parse(req.reply);assert(retry && cJSON_GetObjectItem(retry,"count")->valueint==128);cJSON_Delete(retry);
    puts("PASS export disconnect: aborted chunk keeps frozen data and the same page can be retried");
    query("part=imu&offset=1999&boot_id=17&session_id=1&format=binary&limit=512");
    assert(!req.status && req.len==512*sizeof(*imu) && !memcmp(req.reply,imu+1999,req.len));
    assert(!strcmp(req.identity,"1,001122334455,17,1,imu,1999,512"));
    query("part=depth&offset=1199&boot_id=17&session_id=1&format=binary&limit=512");
    assert(!req.status && req.len==sizeof(*depth_rows) && !memcmp(req.reply,depth_rows+1199,req.len));
    query("part=imu&offset=0&boot_id=18&session_id=1&format=binary");assert(req.status==409);
    query("part=imu&offset=0&boot_id=17&session_id=1&format=binary&limit=513");assert(req.status==400);
    query("part=imu&offset=0&boot_id=17&session_id=1&format=binary&limit=0");assert(req.status==400);
    query("part=imu&offset=0&boot_id=17&session_id=1&format=unknown");assert(req.status==400);
    fail_send_at=send_calls+1;
    memset(&req,0,sizeof(req));req.query="part=imu&offset=0&boot_id=17&session_id=1&format=binary";
    assert(get(&req)==ESP_FAIL && run.n[0]==48000 && leased);
    fail_send_at=0;query("part=imu&offset=0&boot_id=17&session_id=1&format=binary");
    assert(!req.status && req.len==512*sizeof(*imu));
    puts("PASS binary pages: immutable raw bytes, bounded count, identity, final short page and disconnect/retry");
    query("part=eye&offset=0&boot_id=18&session_id=1");assert(req.status==409);
    command("release","");assert(req.status==409 && leased);
    command("release",",\"archive_verified\":true,\"archived_imu\":48000,\"archived_eye\":6200,\"archived_depth\":1200");assert(!leased);
    reboot();query("journal=1");assert(strstr(req.reply,"last_imu_b64") && strstr(req.reply,"last_eye1_b64") && strstr(req.reply,"eye_io_error"));
    low_voltage=true;start();assert(req.status==409 && !leased && !strcmp(flash[2].reason,"battery protection"));low_voltage=false;
    eye1_online=false;start();assert(req.status==409 && !leased);eye1_online=true;monitor_only=low_voltage=true;start();assert(run.phase==PS_DELAY && !run.fault_mask && flash[0].boot==18);monitor_only=low_voltage=false;
    now=run.begin;pool_sample_tick(now,NULL,&remain);assert(run.phase==PS_STARTING);
    adc_capacity=1;optical(0,0,1);optical(1,1,2);imu_frame(0,false);assert(run.n[1]==1 && run.dropped[2]==1 && run.n[0]==1);
    now++;pool_sample_tick(now,"protection_latched",&remain);imu_frame(1,false);
    assert(run.phase==PS_FAILED && run.n[0]==1 && !strcmp(run.reason,"protection_latched") && run.frozen_us==now);
    /* Reset before terminal flush: old terminal and newer arm marker stay distinct. */
    reboot();assert(flash[0].boot==18 && flash[1].boot==17 && flash[2].boot==18);
    eye1_online=true;commit_fail=true;start();assert(req.status==409 && arm_error==ESP_FAIL && flash[0].boot==18);
    pool_sample_maintenance();query(NULL);
    assert(run.n[0]==0 && run.phase==PS_FAILED && terminal_error==ESP_FAIL && flash[1].boot==17 && !paced);
    assert(strstr(req.reply,"armed_journal_failed") && strstr(req.reply,"\"terminal_commit\":\"ESP_FAIL\""));
    reboot();commit_fail=false;start();now=run.end+150000;pool_sample_tick(now,NULL,&remain);
    unsigned before=commits;pause_fail=true;pool_sample_maintenance();
    assert(commits==before && terminal_error==ESP_ERR_TIMEOUT && paced);
    pause_fail=false;
    puts("PASS journal faults: no flash write without sampler pause, no capture after failed arm commit, terminal export stays unpaced");
    puts("PASS: real 60s callbacks, one eye lost, retained bad IMU, independent capacity, freeze, pages, Flash commit and restart evidence");
}
