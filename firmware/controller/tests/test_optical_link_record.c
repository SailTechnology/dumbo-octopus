/* Production recorder and HTTP handlers under a virtual clock, no device. */
#include "optical_sdk/test_sdk.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
typedef struct cJSON {struct cJSON *next,*prev,*child;int type;char *valuestring;int valueint;double valuedouble;char *string;} cJSON;
cJSON *cJSON_ParseWithOpts(const char *,const char **,int);void cJSON_Delete(cJSON *);
cJSON *cJSON_CreateObject(void);cJSON *cJSON_AddObjectToObject(cJSON *,const char *);
cJSON *cJSON_AddArrayToObject(cJSON *,const char *);int cJSON_AddItemToArray(cJSON *,cJSON *);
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
static httpd_req_t action(const char *verb,const char *parameters) {
    char body[512];snprintf(body,sizeof(body),"{\"action\":\"%s\",\"device_id\":\"001122334455\",\"boot_id\":17,\"session_id\":%u%s}",verb,s.id,parameters?parameters:"");
    return call_post(body);
}
static void release_run(void) {
    optical_link_abort("test_stop");optical_link_sampler_ready(s.generation,false,"standard_restored");
    httpd_req_t r=action("release",NULL);assert(!r.status&&!leased);
}
/* An independent optical source and RC response, with arbitrary phase relative
 * to route changes. No decoder state or expected frame is handed to selection. */
static void illuminate(uint32_t gen,uint64_t end,int dc,int amplitude,int kind) {
    uint64_t period=packet_period_us(s.rate),bit_us=1000000/s.rate;
    double first=dc,last=dc;uint8_t counter=0;
    for(;clock_us<end;clock_us+=500) {
        uint64_t t=clock_us+13751,frame_no=t/period,within=t%period;
        ol_packet_t packet={.sequence=(uint8_t)frame_no,.source_ms=(uint16_t)(frame_no*period/1000),.x_mm=3456,.y_mm=7890,.test=true};
        uint8_t wire[OL_FRAME_BYTES];
        if(s.rate==OL_POOL_RATE)ol_pool_encode_crc(&packet,wire,s.crc_bits);else ol_encode(&packet,wire);
        ol_balance_bytes(wire,ol_frame_bytes_for_crc(s.rate,s.crc_bits));
        unsigned b=(unsigned)(within/bit_us);
        bool on=b<8*ol_frame_bytes_for_crc(s.rate,s.crc_bits) && ((wire[b/8]>>(7-b%8))&1);
        if(kind==1)on=(t/bit_us)%2; /* Bright flicker with no target preamble/CRC. */
        if(kind==2)on=(t/3649)%2; /* Non-target flicker with large fast score. */
        double input=dc+(on?amplitude:-amplitude);
        first=input+(first-input)*exp(-.0005/.001034);
        last=first+(last-first)*exp(-.0005/.0033);
        int32_t raw=(int32_t)last;uint8_t flags=(raw<=-8300000||raw>=8300000)?4:0;
        optical_link_raw(gen,clock_us,raw,counter++,flags);
        if(gen!=s.generation || !s.ready || s.switch_pending || s.phase==FROZEN){clock_us+=500;break;}
    }
}
static void scan_all(bool missing_first_eye,bool signal,unsigned rate) {
    httpd_req_t r=action("start",rate==50?",\"delay_s\":1,\"duration_s\":15":",\"bitrate\":500,\"equalize\":true,\"delay_s\":0,\"duration_s\":1");
    assert(!r.status&&s.phase==SCANNING&&s.auto_select&&!s.begin);
    for(unsigned route=0;route<8;route++) {
        uint32_t gen;uint8_t eye,ch;
        assert(optical_link_sampling_request(&gen,&eye,&ch)&&eye==route/4&&ch==route%4);
        if(missing_first_eye && route<4)optical_link_sampler_ready(gen,false,"continuous_setup_failed");
        else {
            clock_us+=700;optical_link_sampler_ready(gen,true,"continuous_ready");
            static const int gains[]={50000,300000,500,12000,60000,40000,0,30000};
            int dc=route==0?6000000:route==1?8200000:1000000;
            illuminate(gen,s.scan_deadline,dc,signal?gains[route]:0,route==0?1:0);
            optical_link_tick(clock_us);
        }
        assert(s.phase==SCANNING&&s.switch_pending&&!optical_link_sampling_request(NULL,NULL,NULL));
        assert(!s.nr&&!s.np&&!s.ni&&!s.nd);
        optical_link_sampler_ready(gen+99,false,"standard_restored");assert(s.switch_pending);
        optical_link_sampler_ready(gen,false,"standard_restored");
        if(route<7) {
            assert(s.scanned==route+1&&s.generation!=gen&&!s.ready&&s.restored);
            optical_link_sampler_ready(gen,true,"continuous_ready");
            optical_link_raw(gen,clock_us,123,0,0);assert(!s.ready&&!s.scan[route+1].samples);
        }
    }
    assert(s.scanned==8);
    if(!signal){assert(s.phase==FROZEN&&!s.locked&&!strcmp(s.reason,"no_qualified_channel"));return;}
    assert(s.phase==LOCKING&&s.eye==1&&s.channel==0&&!s.locked&&!s.begin);
    assert(!s.scan[0].qualified&&!s.scan[1].qualified);
    if(!missing_first_eye)assert(s.scan[1].rails>0&&!strcmp(s.scan[1].result,"saturated"));
    assert(s.scan[4].qualified&&s.scan[4].packets>=2&&s.scan[5].qualified);
    uint32_t gen;uint8_t eye,ch;assert(optical_link_sampling_request(&gen,&eye,&ch));
    clock_us+=500;optical_link_sampler_ready(gen,true,"continuous_ready");
    assert(s.locked&&s.begin==clock_us+(uint64_t)s.delay*1000000&&s.end-s.begin==(uint64_t)s.duration*1000000);
}
static void autolock_tests(const char *dir) {
    release_run();
    const char *bad[]={",\"eye\":0",",\"channel\":1",",\"auto_select\":false",",\"auto_select\":1",",\"auto_select\":true,\"eye\":0,\"channel\":0"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);i++){httpd_req_t r=action("start",bad[i]);assert(r.status==400&&!leased);}
    scan_all(false,true,50);
    uint32_t gen=s.generation;uint64_t begin=s.begin;uint8_t eye,ch;
    clock_us=begin;illuminate(gen,begin+4000000,1000000,60000,0);assert(s.np>=1&&s.nr>0);
    illuminate(gen,begin+10000000,6000000,0,0);
    httpd_req_t r=call_get(NULL);assert(strstr(r.reply,"\"signal_lost\":true"));
    assert(optical_link_sampling_request(&gen,&eye,&ch)&&gen==s.generation&&eye==1&&ch==0&&s.scanned==8);
    for(unsigned i=0;i<s.nr;i++)assert(raw_rows[i].eye==1&&raw_rows[i].channel==0);
    clock_us=s.end;optical_link_tick(clock_us);assert(s.phase==FROZEN&&!strcmp(s.reason,"completed"));
    optical_link_sampler_ready(gen,false,"standard_restored");
    if(dir){
        r=call_get(NULL);save_fixture(dir,"autolock-status.json",r.reply,r.len);
        const char *parts[]={"raw","packets"};uint32_t counts[]={s.nr,s.np};
        for(unsigned p=0;p<2;p++)for(uint32_t offset=0;offset<counts[p];offset+=512) {
            char query[200],name[80];uint32_t limit=counts[p]-offset;if(limit>512)limit=512;
            snprintf(query,sizeof(query),"part=%s&device_id=001122334455&boot_id=17&session_id=%u&offset=%u&limit=%u",parts[p],s.id,offset,limit);
            r=call_get(query);assert(!r.status);
            snprintf(name,sizeof(name),"autolock-%s-%u.bin",parts[p],offset);save_fixture(dir,name,r.reply,r.len);
            snprintf(name,sizeof(name),"autolock-%s-%u.header",parts[p],offset);save_fixture(dir,name,r.identity,strlen(r.identity));
        }
    }
    release_run();scan_all(true,true,500);release_run();scan_all(false,false,50);release_run();
    /* Missing callbacks are bounded, restoration is mandatory after a claim. */
    r=action("start",NULL);assert(!r.status);assert(optical_link_sampling_request(&gen,NULL,NULL));
    clock_us=s.setup_deadline;optical_link_tick(clock_us);assert(s.switch_pending);
    clock_us=s.switch_deadline;optical_link_tick(clock_us);assert(s.phase==FROZEN&&!s.restored&&!strcmp(s.reason,"scan_restore_timeout"));
    r=action("release",NULL);assert(r.status==409);release_run();
    /* Cancellation before/after claim cannot select or restart a later route. */
    r=action("start",NULL);assert(!r.status);r=action("stop",NULL);assert(!r.status&&s.restored);release_run();
    r=action("start",NULL);assert(!r.status);assert(optical_link_sampling_request(&gen,NULL,NULL));
    optical_link_sampler_ready(gen,true,"continuous_ready");r=action("stop",NULL);assert(!r.status&&!s.restored);
    optical_link_sampler_ready(gen,false,"standard_restored");assert(s.phase==FROZEN&&!optical_link_sampling_request(NULL,NULL,NULL));release_run();
    /* Stop while switching cannot start the next route after restoration. */
    r=action("start",NULL);assert(!r.status);assert(optical_link_sampling_request(&gen,NULL,NULL));
    optical_link_sampler_ready(gen,false,"continuous_setup_failed");r=action("stop",NULL);assert(!r.status);
    optical_link_sampler_ready(gen,false,"standard_restored");assert(s.phase==FROZEN&&!s.switch_pending);release_run();
    puts("PASS autolock: CRC amplitude ranking, bright flicker, saturation, missing eye, 50/500 bit/s, no-signal, timeout, cancellation, stale callbacks, single-channel recording and loss without rescan");
}
static void moving_scan(const int gains[8]) {
    assert(s.phase==SCANNING && !s.switch_pending);
    for(unsigned i=0;i<8;i++) {
        uint32_t gen;uint8_t eye,ch;
        assert(optical_link_sampling_request(&gen,&eye,&ch)&&eye==i/4&&ch==i%4);
        clock_us+=700;optical_link_sampler_ready(gen,true,"continuous_ready");
        illuminate(gen,s.scan_deadline,1000000,gains[i],0);optical_link_tick(clock_us);
        assert(s.switch_pending&&!optical_link_sampling_request(NULL,NULL,NULL));
        optical_link_sampler_ready(gen,false,"standard_restored");
    }
    assert(s.phase==LOCKING);
    uint32_t gen;assert(optical_link_sampling_request(&gen,NULL,NULL));
    clock_us+=700;optical_link_sampler_ready(gen,true,"continuous_ready");
    assert(s.phase==RECORDING&&s.locked);
}
static void moving_begin(void) {
    uint32_t old=s.generation,nr=s.nr;
    assert(s.phase==SCANNING&&s.rescanning&&s.scan_entry_pending&&s.switch_pending);
    assert(!optical_link_sampling_request(NULL,NULL,NULL));
    optical_link_raw(old,clock_us,123,0,0);assert(s.nr==nr);
    optical_link_sampler_ready(old+99,false,"standard_restored");assert(s.switch_pending);
    optical_link_sampler_ready(old,false,"standard_restored");
    assert(!s.switch_pending&&s.generation!=old&&s.scanned==0);
    optical_link_sampler_ready(old,true,"continuous_ready");assert(!s.ready);
}
static void periodic_rescan_tests(const char *dir) {
    assert(!leased&&s.phase==IDLE);
    httpd_req_t r=action("start",",\"bitrate\":400,\"crc_bits\":16,\"delay_s\":0,\"duration_s\":60,\"rescan_interval_s\":2,\"scan_mode\":\"full\"");
    assert(!r.status&&s.rescan_interval==2&&s.switch_margin==20);
    const int initial[]={0,0,0,0,60000,0,0,0};moving_scan(initial);
    uint64_t begin=s.begin,end=s.end;uint32_t id=s.id;
    illuminate(s.generation,s.next_rescan,1000000,60000,0);assert(s.np>0);
    optical_link_tick(clock_us);assert(s.rescan_from_loss==false);moving_begin();
    navigation_frame_t imu={.seq=1,.board_time_us=clock_us,.flags=NAV_FRAME_TIMEBASE_READY};
    optical_link_imu(&imu);optical_link_depth(clock_us,1,100,20,0,0);assert(s.ni==1&&s.nd==1);
    const int similar[]={0,0,0,0,60000,65000,0,0};moving_scan(similar);
    assert(s.eye==1&&s.channel==0&&s.rescan_count==1&&rescan_rows[0].outcome==RESCAN_HELD);
    assert(s.id==id&&s.begin==begin&&s.end==end&&s.rescan_total_us>8000000);
    bool scan_raw=false;for(unsigned i=0;i<s.nr;i++)scan_raw|=(raw_rows[i].flags&8)!=0;assert(scan_raw);
    r=call_get(NULL);assert(strstr(r.reply,"\"current_packet_available\":false"));
    illuminate(s.generation,s.next_rescan,1000000,60000,0);optical_link_tick(clock_us);moving_begin();
    const int stronger[]={0,0,0,0,60000,120000,0,0};moving_scan(stronger);
    assert(s.eye==1&&s.channel==1&&s.rescan_count==2&&rescan_rows[1].outcome==RESCAN_SWITCHED);
    assert(s.begin==begin&&s.end==end&&s.id==id);
    /* No fresh coordinate on the new route: loss triggers before 2 s. */
    clock_us=s.locked_us+1000000;optical_link_tick(clock_us);assert(s.rescan_from_loss);moving_begin();
    const int dark[8]={0};moving_scan(dark);
    assert(s.eye==1&&s.channel==1&&s.rescan_count==3&&rescan_rows[2].outcome==RESCAN_NO_SIGNAL);
    r=call_get(NULL);assert(strstr(r.reply,"\"current_packet_available\":false"));
    /* Ending during a rescan freezes at the original deadline. */
    clock_us=end-500000;optical_link_tick(clock_us);moving_begin();
    uint32_t gen=s.generation;assert(optical_link_sampling_request(NULL,NULL,NULL));
    clock_us=end;optical_link_tick(clock_us);
    assert(s.phase==FROZEN&&s.end==end&&s.rescan_count==4&&rescan_rows[3].outcome==RESCAN_INTERRUPTED);
    optical_link_sampler_ready(gen,true,"continuous_ready");assert(s.phase==FROZEN);
    optical_link_sampler_ready(gen,false,"standard_restored");assert(s.restored);
    r=call_get(NULL);assert(strstr(r.reply,"\"rescan_history\":["));
    if(dir) {
        save_fixture(dir,"moving-status.json",r.reply,r.len);
        const char *parts[]={"raw","packets","imu","depth"};uint32_t counts[]={s.nr,s.np,s.ni,s.nd};
        for(unsigned p=0;p<4;p++)for(uint32_t offset=0;offset<counts[p];offset+=512) {
            char query[200],name[80];uint32_t limit=counts[p]-offset;if(limit>512)limit=512;
            snprintf(query,sizeof(query),"part=%s&device_id=001122334455&boot_id=17&session_id=%u&offset=%u&limit=%u",parts[p],s.id,offset,limit);
            r=call_get(query);assert(!r.status);
            snprintf(name,sizeof(name),"moving-%s-%u.bin",parts[p],offset);save_fixture(dir,name,r.reply,r.len);
            snprintf(name,sizeof(name),"moving-%s-%u.header",parts[p],offset);save_fixture(dir,name,r.identity,strlen(r.identity));
        }
    }
    release_run();
    r=action("start",",\"bitrate\":400,\"delay_s\":0,\"rescan_interval_s\":0");
    assert(!r.status&&s.rescan_interval==0);release_run();
    r=action("start",",\"bitrate\":400,\"eye\":0,\"channel\":0,\"rescan_interval_s\":2");
    assert(r.status==400&&!leased);
    r=action("start",",\"bitrate\":400");assert(!r.status&&s.rescan_interval==2&&s.interleaved);release_run();
    puts("PASS periodic 400-bit rescans: real decoder amplitudes, hysteresis, handover, loss retry, raw/IMU/depth retention, stale callbacks, unchanged deadline and history");
}
/* Drive the actual restore/configure callbacks and actual decoder. The
 * channel model supplies only raw samples, never expected candidates. */
static void fast_scan(const int gains[8],const int kinds[8]) {
    unsigned visits=0;
    while(s.phase==SCANNING) {
        assert(++visits<=24 && !s.switch_pending);
        unsigned route=s.eye*4+s.channel;uint32_t gen;
        assert(optical_link_sampling_request(&gen,NULL,NULL));
        clock_us+=700;optical_link_sampler_ready(gen,true,"continuous_ready");
        illuminate(gen,s.scan_deadline,1000000,gains[route],kinds[route]);optical_link_tick(clock_us);
        assert(s.switch_pending || s.phase==FROZEN);
        optical_link_sampler_ready(gen,false,"standard_restored");
    }
    if(s.phase==LOCKING) {
        uint32_t gen;assert(optical_link_sampling_request(&gen,NULL,NULL));
        clock_us+=700;optical_link_sampler_ready(gen,true,"continuous_ready");
        assert(s.phase==RECORDING && s.locked);
    }
}
static void fast_rescan_tests(const char *dir) {
    assert(!leased);httpd_req_t r;
    const char *bad[]={",\"bitrate\":400,\"crc_bits\":12",",\"bitrate\":500,\"crc_bits\":8",
        ",\"scan_mode\":\"interleaved\"",",\"bitrate\":400,\"eye\":0,\"channel\":0,\"scan_mode\":\"interleaved\""};
    for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);i++){r=action("start",bad[i]);assert(r.status==400&&!leased);}
    r=action("start",",\"bitrate\":400,\"delay_s\":0,\"duration_s\":60");
    assert(!r.status && s.crc_bits==8 && s.interleaved && s.scan_window==80000 && s.verify_window==942000);
    const int kinds[8]={0},initial[8]={0,0,0,0,60000,0,0,0};
    uint64_t search_begin=clock_us;fast_scan(initial,kinds);
    assert(s.eye==1 && s.channel==0 && s.verified_mask==(1u<<4) && s.scan[4].qualified);
    assert(s.locked_us-search_begin<2000000);
    uint64_t begin=s.begin,end=s.end;uint32_t id=s.id;
    illuminate(s.generation,s.next_rescan,1000000,60000,0);optical_link_tick(clock_us);moving_begin();
    assert(s.scan_stage==SCAN_FAST_ONE && s.scan_index==5);
    uint32_t before=s.np;uint64_t last_ready=packet_rows[before-1].end_us+packet_rows[before-1].decode_delay_us;
    navigation_frame_t imu={.seq=1,.board_time_us=clock_us,.flags=NAV_FRAME_TIMEBASE_READY};
    optical_link_imu(&imu);optical_link_depth(clock_us,1,100,20,0,0);
    fast_scan(initial,kinds);
    assert(s.rescan_count==1 && rescan_rows[0].outcome==RESCAN_PROBED && s.eye==1 && s.channel==0);
    assert(rescan_rows[0].end-rescan_rows[0].begin<105000 && rescan_rows[0].kind==SCAN_FAST_ONE);
    r=call_get(NULL);assert(strstr(r.reply,"\"current_packet_available\":false"));
    illuminate(s.generation,s.next_rescan,1000000,60000,0);assert(s.np>before);
    uint64_t first_ready=packet_rows[before].end_us+packet_rows[before].decode_delay_us;
    printf("interleaved model: weak probe %llu us; packet-ready gap including reacquisition %llu us\n",
        (unsigned long long)(rescan_rows[0].end-rescan_rows[0].begin),(unsigned long long)(first_ready-last_ready));
    optical_link_tick(clock_us);moving_begin();assert(s.scan_index==6);
    const int stronger[8]={0,0,0,0,60000,0,180000,0};fast_scan(stronger,kinds);
    assert(s.eye==1 && s.channel==2 && s.rescan_count==2 && rescan_rows[1].outcome==RESCAN_SWITCHED);
    assert(rescan_rows[1].qualified_mask==(1u<<6) && s.probe_cursor==0);
    illuminate(s.generation,s.next_rescan,1000000,180000,0);optical_link_tick(clock_us);moving_begin();
    assert(s.scan_index==7);
    const int noise[8]={0,0,0,0,0,0,180000,1500000},noise_kind[8]={0,0,0,0,0,0,0,2};
    fast_scan(noise,noise_kind);
    assert(s.eye==1 && s.channel==2 && s.rescan_count==3 && rescan_rows[2].outcome==RESCAN_REJECTED);
    assert(rescan_rows[2].qualified_mask==0 && rescan_rows[2].packets[7]==0);
    /* Loss requests a complete strength sweep, followed by CRC validation. */
    clock_us=s.locked_us+1000000;optical_link_tick(clock_us);moving_begin();
    assert(s.rescan_from_loss && s.scan_stage==SCAN_FAST_ALL);
    const int moved[8]={0,100000,0,0,0,0,0,0};fast_scan(moved,kinds);
    assert(s.eye==0 && s.channel==1 && s.rescan_count==4 && rescan_rows[3].from_loss);
    assert(s.begin==begin && s.end==end && s.id==id && s.ni==1 && s.nd==1);
    bool scan_raw=false;for(unsigned i=0;i<s.nr;i++)scan_raw|=(raw_rows[i].flags&8)!=0;assert(scan_raw);
    for(unsigned i=0;i<s.np;i++) {
        assert(packet_rows[i].x_mm==3456 && packet_rows[i].y_mm==7890);
        assert(packet_rows[i].end_us-packet_rows[i].start_us==140000);
        for(unsigned j=7;j<11;j++)assert(packet_rows[i].wire[j]==0);
    }
    clock_us=end-50000;optical_link_tick(clock_us);moving_begin();
    uint32_t gen;assert(optical_link_sampling_request(&gen,NULL,NULL));
    clock_us=end;optical_link_tick(clock_us);assert(s.phase==FROZEN && s.rescan_count==5 && s.end==end);
    optical_link_sampler_ready(gen,true,"continuous_ready");assert(s.phase==FROZEN);
    optical_link_sampler_ready(gen,false,"standard_restored");
    if(dir) {
        r=call_get(NULL);save_fixture(dir,"fast-status.json",r.reply,r.len);
        const char *parts[]={"raw","packets","imu","depth"};uint32_t counts[]={s.nr,s.np,s.ni,s.nd};
        for(unsigned p=0;p<4;p++)for(uint32_t offset=0;offset<counts[p];offset+=512) {
            char query[200],name[80];uint32_t limit=counts[p]-offset;if(limit>512)limit=512;
            snprintf(query,sizeof(query),"part=%s&device_id=001122334455&boot_id=17&session_id=%u&offset=%u&limit=%u",parts[p],s.id,offset,limit);
            r=call_get(query);assert(!r.status);
            snprintf(name,sizeof(name),"fast-%s-%u.bin",parts[p],offset);save_fixture(dir,name,r.reply,r.len);
            snprintf(name,sizeof(name),"fast-%s-%u.header",parts[p],offset);save_fixture(dir,name,r.identity,strlen(r.identity));
        }
    }
    release_run();
    /* Initial darkness must not spend eight extra CRC windows. */
    r=action("start",",\"bitrate\":400,\"delay_s\":0");assert(!r.status);search_begin=clock_us;
    const int dark[8]={0};fast_scan(dark,kinds);
    assert(s.phase==FROZEN && !strcmp(s.reason,"no_qualified_channel") && clock_us-search_begin<850000);
    release_run();
    puts("PASS interleaved CRC8: initial sweep, weak probe, stronger handover, bright non-target rejection, loss sweep, deadlines, records and darkness");
}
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
    puts("PASS production recorder lifecycle, HTTP, pool and restore");
    autolock_tests(argc>1?argv[1]:NULL);periodic_rescan_tests(argc>1?argv[1]:NULL);fast_rescan_tests(argc>1?argv[1]:NULL);return 0;
}
