/* Production recorder and HTTP handlers under a virtual clock, no device. */
#include "optical_sdk/test_sdk.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
typedef struct cJSON {struct cJSON *next,*prev,*child;int type;char *valuestring;int valueint;double valuedouble;char *string;} cJSON;
cJSON *cJSON_ParseWithOpts(const char *,const char **,int);void cJSON_Delete(cJSON *);
cJSON *cJSON_CreateObject(void);cJSON *cJSON_AddObjectToObject(cJSON *,const char *);
cJSON *cJSON_AddNumberToObject(cJSON *,const char *,double);cJSON *cJSON_AddStringToObject(cJSON *,const char *,const char *);
cJSON *cJSON_AddBoolToObject(cJSON *,const char *,int);char *cJSON_PrintUnformatted(const cJSON *);
cJSON *cJSON_GetObjectItemCaseSensitive(const cJSON *,const char *);
int cJSON_IsObject(const cJSON *);int cJSON_IsNumber(const cJSON *);int cJSON_IsString(const cJSON *);int cJSON_IsBool(const cJSON *);int cJSON_IsTrue(const cJSON *);
typedef struct {const char *body,*query;size_t content_len,pos,len;char reply[50000],identity[160];int status;} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum {HTTP_GET,HTTP_POST};
static esp_err_t httpd_resp_set_status(httpd_req_t *r,const char *s){r->status=atoi(s);return ESP_OK;}
static esp_err_t httpd_resp_set_type(httpd_req_t *r,const char *s){(void)r;(void)s;return ESP_OK;}
static esp_err_t httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){if(!strcmp(k,"X-Optical-Link-Page"))snprintf(r->identity,sizeof(r->identity),"%s",v);return ESP_OK;}
static esp_err_t httpd_resp_send(httpd_req_t *r,const char *p,size_t n){assert(n<sizeof(r->reply));memcpy(r->reply,p,n);r->len=n;r->reply[n]=0;return ESP_OK;}
static esp_err_t httpd_resp_sendstr(httpd_req_t *r,const char *p){return httpd_resp_send(r,p,strlen(p));}
static esp_err_t httpd_resp_send_500(httpd_req_t *r){r->status=500;return ESP_FAIL;}
static int httpd_req_recv(httpd_req_t *r,char *p,size_t n){memcpy(p,r->body+r->pos,n);r->pos+=n;return n;}
static size_t httpd_req_get_url_query_len(httpd_req_t *r){return r->query?strlen(r->query):0;}
static int httpd_req_get_url_query_str(httpd_req_t *r,char *p,size_t n){return snprintf(p,n,"%s",r->query)<(int)n?ESP_OK:ESP_FAIL;}
static int httpd_register_uri_handler(httpd_handle_t h,const httpd_uri_t *u){(void)h;assert(u->handler);return ESP_OK;}
#include "../main/optical_link.c"
static uint64_t clock_us;static bool leased,ota,boot_confirmed=true,eye_started=true,eye_paused,calibrating;static size_t arena_size=7327008;
static union {uint64_t align;unsigned char data[7327008];} arena;
int64_t esp_timer_get_time(void){return clock_us;}
uint32_t navigation_board_boot_id(void){return 17;}
void navigation_device_id(char id[13]){memcpy(id,"001122334455",13);}
bool navigation_pool_borrow(void **p,size_t *n){if(leased)return false;leased=true;*p=arena.data;*n=arena_size;return true;}
void navigation_pool_release(void){assert(leased);leased=false;}
bool ota_update_is_busy(void){return ota;}
bool ota_update_boot_confirmed(void){return boot_confirmed;}
void optical_eye_get(optical_snapshot_t *out){memset(out,0,sizeof(*out));out->started=eye_started;out->paused=eye_paused;out->eyes[0].capture_kind=calibrating?EYE_DARK:0;}
static httpd_req_t call_post(const char *body){httpd_req_t r={.body=body,.content_len=strlen(body)};post(&r);return r;}
static httpd_req_t call_get(const char *query){httpd_req_t r={.query=query};get(&r);return r;}
static void save_fixture(const char *dir,const char *name,const void *data,size_t len){char path[1024];snprintf(path,sizeof(path),"%s/%s",dir,name);FILE *f=fopen(path,"wb");assert(f);assert(fwrite(data,1,len,f)==len);assert(!fclose(f));}
int main(int argc,char **argv){
    const char *start="{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":0,\"eye\":1,\"channel\":2,\"delay_s\":1,\"duration_s\":1}";
    httpd_req_t r=call_post("{\"action\":\"start\",\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":0,\"eye\":1,\"channel\":2}");assert(r.status==400&&!leased);
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":0,\"eye\":1,\"channel\":2,\"extra\":1}");assert(r.status==400&&!leased);
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":0,\"eye\":1,\"channel\":2,\"min_amplitude_counts\":1e999}");assert(r.status==400&&!leased);
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":0,\"eye\":1,\"channel\":2,\"duration_s\":0}");assert(r.status==400&&!leased);
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":18,\"session_id\":0,\"eye\":1,\"channel\":2}");assert(r.status==409&&!leased);
    ota=true;r=call_post(start);assert(r.status==409&&!leased);ota=false;
    boot_confirmed=false;r=call_post(start);assert(r.status==409&&!leased);boot_confirmed=true;
    eye_paused=true;r=call_post(start);assert(r.status==409&&!leased);eye_paused=false;
    calibrating=true;r=call_post(start);assert(r.status==409&&!leased);calibrating=false;
    arena_size=100;r=call_post(start);assert(r.status==409&&!leased);arena_size=sizeof(arena.data);
    r=call_post(start);assert(!r.status && leased && optical_link_busy());uint32_t gen;uint8_t eye,ch;
    assert(optical_link_sampling_request(&gen,&eye,&ch)&&eye==1&&ch==2);
    optical_link_sampler_ready(gen,true,"continuous_ready");optical_link_raw(gen,0,5,1,0);assert(s.nr==0);
    clock_us=1000000;optical_link_tick(clock_us);optical_link_raw(gen,clock_us,123,1,7);assert(s.nr==1&&s.flag_gap==1&&s.flag_timing==1&&s.flag_rail==1&&dec.samples==0);
    navigation_frame_t f={0};f.fifo_read_us=clock_us;f.seq=9;optical_link_imu(&f);optical_link_depth(clock_us,3,100,20,4,5);assert(s.ni==1&&s.nd==1);
    clock_us=2000000;assert(!optical_link_sampling_request(&gen,&eye,&ch));assert(s.phase==FROZEN&&leased);
    r=call_post("{\"action\":\"release\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":1}");assert(r.status==409&&leased);
    optical_link_sampler_ready(gen,false,"restore_failed");assert(!s.restored);
    optical_link_sampler_ready(gen+1,false,"standard_restored");assert(!s.restored);
    r=call_get("part=raw&device_id=001122334455&boot_id=17&session_id=1&offset=0&limit=1");assert(!r.status&&r.len==16&&!strcmp(r.identity,"1,001122334455,17,1,raw,0,1"));
    if(argc>1){save_fixture(argv[1],"raw.bin",r.reply,r.len);save_fixture(argv[1],"raw.header",r.identity,strlen(r.identity));
        r=call_get("part=imu&device_id=001122334455&boot_id=17&session_id=1&offset=0&limit=1");assert(!r.status);save_fixture(argv[1],"imu.bin",r.reply,r.len);save_fixture(argv[1],"imu.header",r.identity,strlen(r.identity));
        r=call_get("part=depth&device_id=001122334455&boot_id=17&session_id=1&offset=0&limit=1");assert(!r.status);save_fixture(argv[1],"depth.bin",r.reply,r.len);save_fixture(argv[1],"depth.header",r.identity,strlen(r.identity));
        r=call_get(NULL);assert(!r.status);save_fixture(argv[1],"status.json",r.reply,r.len);}
    r=call_get("part=raw&device_id=001122334455&boot_id=17&session_id=1&offset=0&limit=1&limit=2");assert(r.status==400);
    r=call_get("part=raw&device_id=001122334456&boot_id=17&session_id=1&offset=0&limit=1");assert(r.status==409);
    optical_link_sampler_ready(gen,false,"standard_restored");assert(s.restored);
    r=call_post("{\"action\":\"release\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":1}");assert(!r.status&&!leased&&!optical_link_busy());
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":1,\"eye\":0,\"channel\":0,\"delay_s\":30}");assert(!r.status&&leased);
    assert(optical_link_sampling_request(&gen,&eye,&ch));optical_link_abort("switch_failed");assert(!optical_link_sampling_request(NULL,NULL,NULL));
    optical_link_sampler_ready(gen,false,"standard_restored");assert(s.restored);
    r=call_post("{\"action\":\"release\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":2}");assert(!r.status&&!leased);
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":2,\"eye\":0,\"channel\":0,\"delay_s\":30}");assert(!r.status&&leased);
    r=call_post("{\"action\":\"stop\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":3}");assert(!r.status&&s.restored);
    r=call_post("{\"action\":\"release\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":3}");assert(!r.status&&!leased);
    r=call_post("{\"action\":\"start\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":3,\"eye\":0,\"channel\":0,\"delay_s\":0,\"duration_s\":60}");assert(!r.status&&s.depth_cap==3122&&s.rate==50);
    assert(optical_link_sampling_request(&gen,&eye,&ch));optical_link_sampler_ready(gen,true,"continuous_ready");
    uint64_t begin=clock_us;ol_packet_t tx={.sequence=13,.source_ms=65000,.x_mm=1234,.y_mm=5432,.test=true};uint8_t wire[OL_FRAME_BYTES];ol_encode(&tx,wire);ol_balance(wire);
    unsigned imu_n=0;for(unsigned i=0;i<126000;i++){uint64_t elapsed=(uint64_t)i*1000000/2100;clock_us=begin+elapsed;
        unsigned bit=elapsed>=30000?(unsigned)((elapsed-30000)/20000):OL_FRAME_BITS;
        int32_t value=bit<OL_FRAME_BITS && ((wire[bit/8]>>(7-bit%8))&1)?100000:200000;
        optical_link_raw(gen,clock_us,value,(uint8_t)i,0);
        if((uint64_t)imu_n*2100<=(uint64_t)i*848){navigation_frame_t frame={0};frame.seq=imu_n++;frame.board_time_us=clock_us;frame.flags=NAV_FRAME_TIMEBASE_READY;optical_link_imu(&frame);}}
    for(unsigned i=0;i<3000;i++){uint64_t t=begin+(uint64_t)i*20000;optical_link_depth(t,i,0,0,0,0);}
    assert(s.nr==126000&&s.ni==50880&&s.nd==3000&&!s.raw_overflow&&!s.imu_overflow&&!s.depth_overflow);
    assert(s.np>=1 && packet_rows[0].sequence==13 && packet_rows[0].test && packet_rows[0].source_ms==65000 && packet_rows[0].x_mm==1234);
    clock_us=begin+60000000;optical_link_tick(clock_us);assert(s.phase==FROZEN&&!s.restored);
    if(argc>1){
        r=call_get(NULL);save_fixture(argv[1],"full-status.json",r.reply,r.len);
        const char *parts[]={"raw","packets","imu","depth"};uint32_t counts[]={s.nr,s.np,s.ni,s.nd};
        for(unsigned p=0;p<4;p++)for(uint32_t offset=0;offset<counts[p];offset+=512){
            char query[200],name[80];uint32_t limit=counts[p]-offset;if(limit>512)limit=512;
            snprintf(query,sizeof(query),"part=%s&device_id=001122334455&boot_id=17&session_id=4&offset=%u&limit=%u",parts[p],offset,limit);
            r=call_get(query);assert(!r.status);
            snprintf(name,sizeof(name),"full-%s-%u.bin",parts[p],offset);save_fixture(argv[1],name,r.reply,r.len);
            snprintf(name,sizeof(name),"full-%s-%u.header",parts[p],offset);save_fixture(argv[1],name,r.identity,strlen(r.identity));
        }
    }
    puts("PASS production recorder lifecycle, HTTP, pool and restore");return 0;
}
