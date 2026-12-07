/* Run the production HTTP/transaction/codec code with UART/RTOS doubles.
 * Passing tests prove software behavior, not real edge timing or a servo reply. */
#include "test_sdk.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../main/ptk_readonly.c"

void movement_log_audit(const char *a,const cJSON *b,esp_err_t c){(void)a;(void)b;(void)c;}
void movement_log_event(const char *a,const char *b,esp_err_t c){(void)a;(void)b;(void)c;}
esp_err_t servo_profile_save_frame(unsigned i,const char *frame){(void)i;return frame&&strlen(frame)==76?ESP_OK:ESP_FAIL;}
static ptk_job_request_t queued_job;
static bool job_queued;
static unsigned snapshot_during_uart;
QueueHandle_t xQueueCreate(unsigned count,unsigned size){(void)count;assert(size==sizeof(queued_job));return (void *)2;}
int xQueueSend(QueueHandle_t q,const void *item,unsigned ticks){(void)q;(void)ticks;queued_job=*(const ptk_job_request_t *)item;job_queued=true;return 1;}
int xTaskCreate(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle)
{(void)fn;(void)name;(void)stack;(void)arg;(void)priority;(void)handle;return 1;}
void vTaskDelete(void *task){(void)task;}
int httpd_req_get_url_query_str(httpd_req_t *r,char *out,size_t size){if(!r->query)return ESP_FAIL;snprintf(out,size,"%s",r->query);return ESP_OK;}
int httpd_query_key_value(const char *q,const char *k,char *out,size_t size){(void)k;if(strncmp(q,"id=",3))return ESP_FAIL;snprintf(out,size,"%s",q+3);return ESP_OK;}

uart_dev_t fake_uart;
gpio_dev_t GPIO;
enum scenario { GOOD, PARTIAL_BLOCK, NO_BLOCK, AF_ECHO, SCAN_TIMEOUT, BAD_CRC,
                WRONG_FAMILY, DUPLICATE_AF, FRAME_ERROR, OVERFLOW, RX_PENDING,
                SOFTWARE_OVERFLOW, LATE_TAIL, TX_STUCK, SETUP_FAIL,
                WRITE_NO_ACK, WRITE_CORRUPT, RESTORE_FAIL, WRITE_RETAIN_MARKER, WRITE_SAVE_BUSY, PWM_MODE_BUSY };
static enum scenario scenario;
static int64_t clock_us, tx_done, fault_at, ota_at, save_ready_at;
static unsigned installations, deletions, flushes, claims, releases, writes;
static unsigned configured_stop_bits;
static unsigned block_writes;
static bool frame_error_monitor;
static bool output_enabled, driver_installed, claimed, line_high, mutex_free;
static unsigned data_events, error_event;
static float bus_v, current_a;
static bool fail_restore;
static uint8_t block_reply[38];
static const uint8_t af_reply[9]={0xaf,0xfa,0,9,0,0xa7,0,0xd1,0x81};
static const uint8_t captured[29]={0x26,0x2d,0x0c,0x42,0x5c,0xdc,0x40,0x5f,0x08,0x85,
    0,0x20,0x4d,0x82,0,0x40,0x1f,1,0,0x64,8,0x41,0x55,0x62,0,0,0x40,0x0a,0xa1};
static uint8_t sent[PTK_MAX_STEPS][38];
static int64_t sent_at[PTK_MAX_STEPS];
typedef struct { int64_t at; size_t size, used; uint8_t bytes[600]; } segment_t;
static segment_t segments[64];
static unsigned segment_count, segment_index;
static unsigned checks;
static const char *fixture_dir;

static void schedule(int64_t at, const uint8_t *bytes, size_t size)
{
    assert(segment_count<64 && size<=sizeof(segments[0].bytes));
    segment_t *s=&segments[segment_count++];
    s->at=at; s->size=size; s->used=0; memcpy(s->bytes,bytes,size);
}

static void reset(enum scenario selected)
{
    scenario=selected; clock_us=1000000; tx_done=fault_at=ota_at=save_ready_at=0;
    s_active_servo=4;
    installations=deletions=flushes=claims=releases=writes=0;
    configured_stop_bits=0; frame_error_monitor=false;
    block_writes=0;s_recovery_pending=false;
    data_events=error_event=segment_count=segment_index=0;
    output_enabled=driver_installed=claimed=false; line_high=mutex_free=true;
    bus_v=8.424f; current_a=.024f; fail_restore=false;
    memset(sent,0,sizeof(sent)); memset(sent_at,0,sizeof(sent_at));
    memset(block_reply,0,sizeof(block_reply)); block_reply[0]=0x26; block_reply[1]=0x2d;
    block_reply[2]=12; block_reply[3]=66; block_reply[7]=0x81;
    uint8_t sum=0; for (size_t i=0;i<37;++i) sum+=block_reply[i];
    block_reply[37]=(uint8_t)(sum-1);
}

int64_t esp_timer_get_time(void) { return clock_us; }
void esp_rom_delay_us(unsigned int us) { clock_us+=us; }
void vTaskDelay(unsigned int ticks) {
    clock_us+=(int64_t)ticks*1000;
    if(job_queued){job_queued=false;ptk_job_execute(&queued_job);}
    else if(claimed && s_job.busy){ptk_job_snapshot_t snapshot;ptk_job_get_snapshot(&snapshot);assert(snapshot.busy);++snapshot_during_uart;}
}
bool ota_update_is_busy(void) { return ota_at && clock_us>=ota_at; }
void power_monitor_get(power_snapshot_t *p)
{
    memset(p,0,sizeof(*p)); p->samples=1;
    p->channels[s_active_servo]=(power_channel_t){ESP_OK,(uint64_t)clock_us/1000,bus_v,
        fault_at && clock_us>=fault_at ? .7f : current_a};
}
void navigation_get(navigation_snapshot_t *n) { memset(n,0,sizeof(*n)); }
void navigation_device_id(char id[13]) { memcpy(id,"ac276ed30abc",13); }
uint32_t navigation_board_boot_id(void) {return 12345;}
esp_err_t servo_test_claim_channel(unsigned index) { assert(index==s_active_servo); return servo_test_claim_gpio8(); }
esp_err_t servo_test_release_channel(unsigned index) { assert(index==s_active_servo); return servo_test_release_gpio8(); }
esp_err_t servo_test_claim_gpio8(void) { assert(!claimed); claimed=true; ++claims; return ESP_OK; }
esp_err_t servo_test_release_gpio8(void)
{ assert(claimed && !output_enabled && !driver_installed); claimed=false; ++releases; return fail_restore ? ESP_FAIL : ESP_OK; }
const char *esp_err_to_name(esp_err_t err) { return err==ESP_OK ? "ESP_OK" : "ESP_FAIL"; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { static unsigned n;return (void *)(uintptr_t)(++n); }
int xSemaphoreTake(SemaphoreHandle_t s,unsigned int ticks) { (void)ticks;if(s==s_job_lock)return 1;if(!mutex_free)return 0;mutex_free=false;return 1; }
void xSemaphoreGive(SemaphoreHandle_t s) { if(s!=s_job_lock)mutex_free=true; }
int xQueueReset(QueueHandle_t q) { (void)q; data_events=error_event=0; return 1; }
int xQueueReceive(QueueHandle_t q,void *out,unsigned int ticks)
{
    (void)q;(void)ticks; uart_event_t *e=out;
    if(data_events) { --data_events; *e=(uart_event_t){UART_DATA,1,true}; return 1; }
    if(error_event) { *e=(uart_event_t){(int)error_event,0,false};error_event=0;return 1; }
    return 0;
}
esp_err_t gpio_set_direction(int pin,int mode) { assert(pin==PTK_GPIO && mode==GPIO_MODE_INPUT); output_enabled=false;return ESP_OK; }
esp_err_t gpio_set_pull_mode(int pin,int mode) { assert(pin==PTK_GPIO && mode==GPIO_PULLUP_ONLY);return ESP_OK; }
int gpio_get_level(int pin) { assert(pin==PTK_GPIO && !output_enabled);return line_high; }
void gpio_ll_output_enable(gpio_dev_t *dev,int pin) { (void)dev;assert(pin==PTK_GPIO && !output_enabled);output_enabled=true; }
void gpio_ll_output_disable(gpio_dev_t *dev,int pin) { (void)dev;assert(pin==PTK_GPIO);output_enabled=false; }
void gpio_ll_set_output_enable_ctrl(gpio_dev_t *dev,int pin,bool p,bool i) { (void)dev;assert(pin==PTK_GPIO && !p && !i); }
void gpio_ll_od_disable(gpio_dev_t *dev,int pin) { (void)dev;assert(pin==PTK_GPIO); }

void uart_ll_write_txfifo(uart_dev_t *dev,const uint8_t *bytes,unsigned int size)
{
    (void)dev; assert(driver_installed && claimed && output_enabled && writes<PTK_MAX_STEPS);
    assert(size==4 || size==10 || size==38); memcpy(sent[writes],bytes,size); sent_at[writes++]=clock_us;
    assert(frame_error_monitor);
    tx_done=clock_us+(size*(9+configured_stop_bits)*1000000ULL+115199)/115200;
    schedule(tx_done,bytes,size);
    if (size==38) {
        ++block_writes;
        if (scenario==WRITE_SAVE_BUSY) save_ready_at=tx_done+150000;
        assert(bytes[0]==0x26 && bytes[1]==0x40 && (bytes[29]&0x80));
        uint8_t check[38];memcpy(check,bytes,38);ptk_block_checksum(check);assert(!memcmp(check,bytes,38));
        if (scenario==RESTORE_FAIL && block_writes==2) return;
        memcpy(block_reply,bytes,38);
        if (scenario!=WRITE_RETAIN_MARKER) block_reply[29]&=0x7f;
        if (scenario==WRITE_CORRUPT && block_writes==1) block_reply[20]^=1;
        ptk_block_checksum(block_reply);
        if (scenario!=WRITE_NO_ACK) {
            const uint8_t ack[]={0x80,0x80,0x80,0x80};schedule(tx_done+1000,ack,4);
        }
        return;
    }
    if(size==4) {
        assert(!memcmp(bytes,"\x81\0\0\x81",4));
        if (scenario==PWM_MODE_BUSY && clock_us<1150000) return;
        if (scenario==WRITE_SAVE_BUSY && clock_us<save_ready_at) return;
        if(scenario==NO_BLOCK) return;
        if(scenario==PARTIAL_BLOCK) { schedule(tx_done+1000,captured,sizeof(captured));return; }
        schedule(tx_done+1000,block_reply,38);return;
    }
    assert(ptk_af_read_register(bytes[4]) && size==10);
    if(scenario==AF_ECHO || (scenario==SCAN_TIMEOUT && bytes[4]==0x3f)) return;
    if(scenario==WRONG_FAMILY) {schedule(tx_done+1000,block_reply,38);return;}
    if(scenario==SOFTWARE_OVERFLOW) {uint8_t noise[600]={0};schedule(tx_done+1000,noise,sizeof(noise));return;}
    uint8_t reply[9];memcpy(reply,af_reply,9);
    if(scenario==BAD_CRC) reply[8]^=1;
    schedule(tx_done+1000,reply,3);
    schedule(tx_done+2000,reply+3,2);
    schedule(tx_done+(scenario==LATE_TAIL ? 499000 : 3000),reply+5,4);
    if(scenario==DUPLICATE_AF) schedule(tx_done+4000,reply,9);
}
bool uart_ll_is_tx_idle(uart_dev_t *dev) { (void)dev;clock_us+=10;return scenario!=TX_STUCK && clock_us>=tx_done; }
unsigned int uart_ll_get_rxfifo_len(uart_dev_t *dev) { (void)dev;return scenario==RX_PENDING ? 1 : 0; }
esp_err_t uart_driver_install(int port,int rx,int tx,int queue_len,QueueHandle_t *q,int flags)
{ assert(port==1 && rx==2048 && tx==0 && queue_len==64 && flags==0 && !driver_installed);driver_installed=true;++installations;*q=(void *)2;return ESP_OK; }
esp_err_t uart_driver_delete(int port) { assert(port==1 && driver_installed && !output_enabled);driver_installed=false;++deletions;return ESP_OK; }
esp_err_t uart_param_config(int port,const uart_config_t *c)
{ assert(port==1 && c->baud_rate==115200 && c->data_bits==8 && (c->stop_bits==1 || c->stop_bits==2) && !c->parity && !c->flow_ctrl);
  configured_stop_bits=c->stop_bits;return scenario==SETUP_FAIL ? ESP_FAIL : ESP_OK; }
esp_err_t uart_set_pin(int port,int tx,int rx,int rts,int cts) { assert(port==1 && tx==PTK_GPIO && rx==PTK_GPIO && rts==-1 && cts==-1);return ESP_OK; }
esp_err_t uart_set_rx_full_threshold(int port,int value) { assert(port==1 && value==8);return ESP_OK; }
esp_err_t uart_set_rx_timeout(int port,uint8_t value) { assert(port==1 && value==3);return ESP_OK; }
esp_err_t uart_enable_intr_mask(int port,uint32_t mask) { assert(port==1 && mask==UART_INTR_FRAM_ERR);frame_error_monitor=true;return ESP_OK; }
esp_err_t uart_get_baudrate(int port,uint32_t *baud) { assert(port==1);*baud=115200;return ESP_OK; }
esp_err_t uart_flush_input(int port) { assert(port==1 && !writes);++flushes;return ESP_OK; }
int uart_read_bytes(int port,void *out,uint32_t capacity,unsigned int ticks)
{
    assert(port==1 && !ticks && driver_installed && !output_enabled);
    if(segment_index==segment_count || segments[segment_index].at>clock_us) return 0;
    segment_t *s=&segments[segment_index]; size_t n=s->size-s->used;
    if(n>capacity)n=capacity;
    memcpy(out,s->bytes+s->used,n);s->used+=n;++data_events;
    if(s->used==s->size)++segment_index;
    if(writes>1 && scenario==FRAME_ERROR)error_event=UART_FRAME_ERR;
    if(writes>1 && scenario==OVERFLOW)error_event=UART_FIFO_OVF;
    return (int)n;
}
esp_err_t uart_get_buffered_data_len(int port,size_t *size) { assert(port==1);*size=0;return ESP_OK; }

esp_err_t httpd_resp_sendstr(httpd_req_t *req,const char *body) { free(req->response);req->response=strdup(body);return ESP_OK; }
esp_err_t httpd_resp_send_err(httpd_req_t *req,int code,const char *body) { req->status=code;return httpd_resp_sendstr(req,body); }
esp_err_t httpd_resp_set_type(httpd_req_t *req,const char *v) { (void)req;assert(!strcmp(v,"application/json"));return ESP_OK; }
esp_err_t httpd_resp_set_hdr(httpd_req_t *req,const char *k,const char *v) { (void)req;assert(!strcmp(k,"Cache-Control") && !strcmp(v,"no-store"));return ESP_OK; }
esp_err_t httpd_resp_set_status(httpd_req_t *req,const char *status) { req->status=atoi(status);return ESP_OK; }
esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *req,const char *name,char *out,size_t capacity)
{ assert(!strcmp(name,"Content-Type"));snprintf(out,capacity,"%s",req->content_type);return ESP_OK; }
int httpd_req_recv(httpd_req_t *req,char *out,size_t size)
{ if(size>req->content_len-req->offset)size=req->content_len-req->offset;memcpy(out,req->body+req->offset,size);req->offset+=size;return (int)size; }
esp_err_t httpd_register_uri_handler(httpd_handle_t server,const httpd_uri_t *uri) { (void)server;assert(!strcmp(uri->uri,"/api/ptk") || !strcmp(uri->uri,"/api/ptk-write") || !strcmp(uri->uri,"/api/ptk/job"));return ESP_OK; }

static cJSON *request(const char *body,int expected_status,const char *fixture)
{
    httpd_req_t req={.content_len=strlen(body),.body=body,.content_type="application/json",.status=200};
    assert(probe_post(&req)==ESP_OK); assert(req.status==expected_status);
    if(fixture) {
        char path[512];snprintf(path,sizeof(path),"%s/%s.json",fixture_dir,fixture);
        FILE *file=fopen(path,"wb");assert(file);fputs(req.response,file);fputc('\n',file);fclose(file);
    }
    cJSON *j=expected_status==200 ? cJSON_Parse(req.response) : NULL;
    if(expected_status==200)assert(j);
    free(req.response);++checks;return j;
}

static cJSON *write_request(const char *action,int delta,const uint8_t expected[38],int status,const char *fixture)
{
    char compact[77],body[220];for(size_t i=0;i<38;++i)sprintf(compact+i*2,"%02X",expected[i]);
    snprintf(body,sizeof(body),"{\"servo\":4,\"action\":\"%s\",\"delta\":%d,\"expected_hex\":\"%s\"}",action,delta,compact);
    httpd_req_t req={.content_len=strlen(body),.body=body,.content_type="application/json",.status=200};
    assert(write_bench_post(&req)==ESP_OK && req.status==status);
    if (fixture) {
        char path[512];snprintf(path,sizeof(path),"%s/%s.json",fixture_dir,fixture);
        FILE *f=fopen(path,"wb");assert(f);fputs(req.response,f);fputc('\n',f);fclose(f);
    }
    cJSON *result=status==200 ? cJSON_Parse(req.response) : NULL;
    if(status==200)assert(result);free(req.response);++checks;return result;
}
static bool flag(cJSON *j,const char *key) { return cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(j,key)); }
static int number(cJSON *j,const char *key) { return cJSON_GetObjectItemCaseSensitive(j,key)->valueint; }
static void restored(void)
{ assert(!output_enabled && !driver_installed && !claimed && claims==releases && installations==deletions);++checks; }
static cJSON *session(enum scenario selected,const char *action,const char *fixture)
{
    reset(selected);char body[128];
    snprintf(body,sizeof(body),"{\"servo\":4,\"action\":\"%s\",\"window_ms\":500%s}",action,!strcmp(action,"session") ? ",\"reg\":61" : "");
    cJSON *j=request(body,200,fixture);restored();return j;
}

static void runtime_tests(void)
{
    reset(GOOD);snapshot_during_uart=0;
    cJSON *one=request("{\"servo\":4,\"action\":\"session\",\"reg\":61,\"window_ms\":500,\"stop_bits\":1}",200,"session_8n1_success");
    assert(configured_stop_bits==1 && flag(one,"response_valid") && flag(one,"frame_error_monitor_enabled"));
    restored();cJSON_Delete(one);
    reset(GOOD);
    cJSON *two=request("{\"servo\":4,\"action\":\"session\",\"reg\":61,\"window_ms\":500,\"stop_bits\":2}",200,"session_8n2_control");
    assert(configured_stop_bits==2 && flag(two,"response_valid") && flag(two,"frame_error_monitor_enabled"));
    restored();cJSON_Delete(two);
    cJSON *j=session(GOOD,"session","session_success");
    assert(flag(j,"response_valid") && flag(j,"parameters_complete") && writes==2 && installations==1 && flushes==1 && configured_stop_bits==1);
    assert(sent_at[1]-sent_at[0]>=100000);cJSON_Delete(j);
    j=session(PARTIAL_BLOCK,"session","session_partial_prelude");
    assert(flag(j,"response_valid") && !flag(j,"parameters_complete") && writes==2);cJSON_Delete(j);
    j=session(NO_BLOCK,"session","session_af_only");
    assert(flag(j,"response_valid") && !flag(j,"parameters_complete"));cJSON_Delete(j);
    j=session(GOOD,"scan","scan_success");
    assert(flag(j,"af_scan_complete") && flag(j,"parameters_complete") && writes==9 && installations==1 && flushes==1);
    const uint8_t regs[]={0x38,0x3d,0x3f,0x50,0x51,0x52,0x53,0x54};
    for(unsigned i=0;i<8;++i)assert(sent[i+1][4]==regs[i]);cJSON_Delete(j);
    j=session(SCAN_TIMEOUT,"scan","scan_timeout");
    assert(!flag(j,"af_scan_complete") && writes==4 && number(j,"steps_run")==4);cJSON_Delete(j);
    const enum scenario bad[]={AF_ECHO,BAD_CRC,WRONG_FAMILY,DUPLICATE_AF,FRAME_ERROR,OVERFLOW,SOFTWARE_OVERFLOW};
    for(size_t i=0;i<sizeof(bad)/sizeof(*bad);++i) {
        j=session(bad[i],"scan",bad[i]==AF_ECHO ? "scan_echo_only" : NULL);
        assert(!flag(j,"response_valid") && !flag(j,"af_scan_complete") && writes==2);cJSON_Delete(j);
    }
    j=session(LATE_TAIL,"session","session_late_tail");
    assert(flag(j,"response_valid") && writes==2);cJSON_Delete(j);
    j=session(RX_PENDING,"session",NULL);
    assert(!flag(j,"response_valid") && writes==1);cJSON_Delete(j);
    j=session(TX_STUCK,"session",NULL);
    assert(!flag(j,"accepted") && writes==1 && clock_us-sent_at[0]<10000);cJSON_Delete(j);
    j=session(SETUP_FAIL,"session",NULL);
    assert(!flag(j,"accepted") && writes==0);cJSON_Delete(j);
    j=session(PARTIAL_BLOCK,"block","block_partial");
    assert(!flag(j,"response_valid") && number(j,"candidate_length")==38 && number(j,"candidate_bytes")==29);
    assert(!strcmp(cJSON_GetStringValue(cJSON_GetObjectItem(j,"reason")),"partial_response"));cJSON_Delete(j);
    reset(GOOD);line_high=false;
    j=request("{\"servo\":4,\"action\":\"session\",\"reg\":61}",200,NULL);
    assert(!flag(j,"accepted") && !writes);restored();cJSON_Delete(j);
    reset(GOOD);bus_v=9;
    j=request("{\"servo\":4,\"action\":\"block\"}",200,NULL);
    assert(flag(j,"accepted") && claims==1 && installations==1 && writes==1);restored();cJSON_Delete(j);
    reset(GOOD);fault_at=clock_us+50000;
    j=request("{\"servo\":4,\"action\":\"session\",\"reg\":61}",200,NULL);
    assert(flag(j,"accepted") && writes==2);restored();cJSON_Delete(j);
    reset(GOOD);ota_at=clock_us+50000;
    j=request("{\"servo\":4,\"action\":\"session\",\"reg\":61}",200,NULL);
    assert(!flag(j,"accepted") && writes==0);restored();cJSON_Delete(j);
    reset(GOOD);ota_at=clock_us+PTK_MODE_SETTLE_US+50000;
    j=request("{\"servo\":4,\"action\":\"session\",\"reg\":61}",200,NULL);
    assert(!flag(j,"accepted") && writes==1);restored();cJSON_Delete(j);
    reset(GOOD);fail_restore=true;
    j=request("{\"servo\":4,\"action\":\"block\"}",200,NULL);
    assert(!flag(j,"accepted") && !flag(j,"parameters_complete"));restored();cJSON_Delete(j);
}

static void rejection_tests(void)
{
    reset(GOOD);unsigned before=s_attempts;
    const char *bad[]={"{}","null","[]","bad JSON","{\"servo\":4,\"action\":\"write\"}",
        "{\"servo\":4,\"action\":\"raw\"}","{\"servo\":5,\"action\":\"block\"}",
        "{\"servo\":4.5,\"action\":\"block\"}","{\"servo\":4,\"action\":\"scan\",\"reg\":61}",
        "{\"servo\":4,\"action\":\"session\"}","{\"servo\":4,\"action\":\"session\",\"reg\":61.5}",
        "{\"servo\":4,\"action\":\"block\",\"window_ms\":49}",
        "{\"servo\":4,\"action\":\"block\",\"window_ms\":1001}",
        "{\"servo\":4,\"action\":\"block\",\"window_ms\":100.5}",
        "{\"servo\":4,\"action\":\"block\",\"stop_bits\":0}",
        "{\"servo\":4,\"action\":\"block\",\"stop_bits\":3}",
        "{\"servo\":4,\"action\":\"block\",\"stop_bits\":1.5}",
        "{\"servo\":4,\"action\":\"block\",\"stop_bits\":\"1\"}"};
    for(size_t i=0;i<sizeof(bad)/sizeof(*bad);++i)request(bad[i],400,NULL);
    for(int reg=-1;reg<=256;++reg) {
        if(reg>=0 && reg<=255 && ptk_af_read_register((uint8_t)reg))continue;
        char body[128];snprintf(body,sizeof(body),"{\"servo\":4,\"action\":\"session\",\"reg\":%d}",reg);
        request(body,400,NULL);
    }
    assert(s_attempts==before && !claims && !installations && !writes);++checks;
}

static void codec_tests(void)
{
    reset(GOOD);assert(ptk_readonly_codec_selftest());
    for(unsigned size=0;size<38;++size) {
        size_t offset;assert(!ptk_find_expected_response(block_reply,size,PTK_RESPONSE_BLOCK,&offset));++checks;
    }
    step_result_t s={.request={.tx_size=10,.expected=PTK_RESPONSE_AF}};
    ptk_make_read_request(true,0x3d,s.request.tx);
    memcpy(s.rx,s.request.tx,10);memcpy(s.rx+10,af_reply,9);s.rx_size=19;
    classify_step(&s);assert(s.response_valid && s.frame_size==9 && s.rx[18]==0x81);++checks;
    s.rx[18]^=1;classify_step(&s);assert(!s.response_valid);++checks;
    s.rx[18]^=1;s.rx[19]=0;s.rx_size=20;classify_step(&s);assert(!s.response_valid);++checks;
    ptk_read_step_t plan[PTK_MAX_STEPS];
    assert(!ptk_make_read_plan("write",0,500,plan));assert(!ptk_make_read_plan("session",1,500,plan));
    for(unsigned r=0;r<256;++r) {
        assert((ptk_make_read_plan("session",(uint8_t)r,500,plan)==2)==ptk_af_read_register((uint8_t)r));++checks;
    }
}

static void write_tests(void)
{
    const uint8_t original[]={0x26,0x40,0x0b,0x0c,0x09,0xc4,0x05,0xdc,0x01,0xf4,0x0d,0x58,0x08,0x00,0x02,0xa8,
        0x32,0x30,0x00,0x01,0xf4,0x64,0x00,0x00,0x91,0x0f,0x00,0x41,0x54,0x31,0x0c,0x00,0x00,0x00,0x01,0x3c,0x01,0xa1};
    uint8_t target[38],tx[38];size_t offset;
    assert(ptk_read_block_valid(original));
    assert(ptk_make_bench_target(original,PTK_NEUTRAL_CYCLE,8,target) && target[12]==8 && target[13]==8);
    assert(ptk_make_block_write(target,tx) && (tx[29]&0x80));
    assert(!ptk_make_bench_target(original,PTK_NEUTRAL_CYCLE,9,target));
    assert(!ptk_make_bench_target(original,PTK_NEUTRAL_CYCLE,0,target));
    assert(!ptk_make_bench_target(original,PTK_GAIN_CYCLE,2,target));
    assert(!ptk_make_bench_target(original,PTK_REAPPLY,1,target));
    const uint8_t ack[]={0x80,0x80,0x80,0x80};
    assert(ptk_find_expected_response(ack,4,PTK_RESPONSE_WRITE_ACK,&offset)==4);
    assert(!ptk_find_expected_response(ack,3,PTK_RESPONSE_WRITE_ACK,&offset));
    assert(!ptk_find_expected_response(tx,38,PTK_RESPONSE_WRITE_ACK,&offset));checks+=10;
    memcpy(target,original,38);target[29]|=0x80;ptk_block_checksum(target);
    assert(ptk_block_parameters_equal(original,target));++checks;
    target[29]^=0x40;ptk_block_checksum(target);
    assert(!ptk_block_parameters_equal(original,target));++checks;
    memcpy(target,original,38);target[29]^=0x10;ptk_block_checksum(target);
    assert(!ptk_block_parameters_equal(original,target));++checks;
    memcpy(target,original,38);target[13]^=1;ptk_block_checksum(target);
    assert(!ptk_block_parameters_equal(original,target));++checks;
    memcpy(target,original,38);target[37]^=1;
    assert(!ptk_block_parameters_equal(original,target));++checks;
    const char *modes[]={"reapply","neutral_cycle","gain_cycle"};
    const int deltas[]={0,8,1};
    for(size_t i=0;i<3;++i) {
        reset(GOOD);memcpy(block_reply,original,38);
        char fixture[48];snprintf(fixture,sizeof(fixture),"write_%s",modes[i]);
        cJSON *j=write_request(modes[i],deltas[i],original,200,fixture);
        assert(flag(j,"accepted") && flag(j,"restored") && flag(j,"target_ack") && flag(j,"target_verified"));
        assert(!flag(j,"recovery_pending") && !memcmp(block_reply,original,38));
        assert(block_writes==(i ? 2U : 1U));assert(installations==1 && flushes==1);restored();cJSON_Delete(j);
    }
    /* Real S1 returned the write ACK immediately, ignored the first read,
     * then answered the second. Model a bounded save interval after ACK. */
    for(size_t i=0;i<3;++i) {
        reset(WRITE_SAVE_BUSY);memcpy(block_reply,original,38);
        cJSON *busy=write_request(modes[i],deltas[i],original,200,NULL);
        assert(flag(busy,"accepted") && flag(busy,"restored") && !flag(busy,"recovery_pending"));
        for(unsigned k=0;k+1<writes;++k) if(sent[k][0]==0x26)
            assert(sent_at[k+1]-sent_at[k]>=200000);
        assert(block_writes==(i ? 2U : 1U));restored();cJSON_Delete(busy);++checks;
    }
    reset(PWM_MODE_BUSY);memcpy(block_reply,original,38);
    cJSON *transition=write_request("gain_cycle",1,original,200,NULL);
    assert(flag(transition,"accepted") && flag(transition,"restored") && !flag(transition,"recovery_pending"));
    assert(block_writes==2 && sent_at[0]>=1200000);
    restored();cJSON_Delete(transition);++checks;
    reset(WRITE_NO_ACK);memcpy(block_reply,original,38);
    cJSON *j=write_request("neutral_cycle",8,original,200,"write_no_ack_restored");
    assert(!flag(j,"accepted") && !flag(j,"target_ack") && flag(j,"target_verified") && flag(j,"restored"));
    assert(!memcmp(block_reply,original,38));restored();cJSON_Delete(j);
    reset(WRITE_RETAIN_MARKER);memcpy(block_reply,original,38);
    j=write_request("neutral_cycle",8,original,200,"write_marker_retained");
    assert(flag(j,"accepted") && flag(j,"restored") && !flag(j,"recovery_pending"));
    assert((block_reply[29]&0x80) && ptk_block_parameters_equal(original,block_reply));restored();cJSON_Delete(j);
    reset(WRITE_CORRUPT);memcpy(block_reply,original,38);
    j=write_request("neutral_cycle",8,original,200,"write_mismatch_restored");
    assert(!flag(j,"accepted") && !flag(j,"target_verified") && flag(j,"restored"));
    assert(!memcmp(block_reply,original,38));restored();cJSON_Delete(j);
    reset(RESTORE_FAIL);memcpy(block_reply,original,38);
    j=write_request("neutral_cycle",8,original,200,"write_restore_failed");
    assert(!flag(j,"accepted") && !flag(j,"restored") && flag(j,"recovery_pending"));restored();cJSON_Delete(j);
    scenario=GOOD;memcpy(target,block_reply,38);
    installations=deletions=claims=releases=flushes=writes=block_writes=0;
    segment_count=segment_index=0;
    j=write_request("recover",0,target,200,"write_recovered");
    assert(flag(j,"accepted") && flag(j,"restored") && !flag(j,"recovery_pending"));
    assert(!memcmp(block_reply,original,38));restored();cJSON_Delete(j);
    reset(GOOD);memcpy(block_reply,original,38);block_reply[2]++;ptk_block_checksum(block_reply);
    j=write_request("neutral_cycle",8,original,200,"write_stale_snapshot");
    assert(!flag(j,"accepted") && !flag(j,"write_sent") && !block_writes);restored();cJSON_Delete(j);
    reset(GOOD);memcpy(block_reply,original,38);
    write_request("neutral_cycle",9,original,400,NULL);
    write_request("neutral_cycle",0,original,400,NULL);
    write_request("gain_cycle",2,original,400,NULL);
    write_request("reapply",1,original,400,NULL);
    write_request("raw",0,original,400,NULL);
    assert(!writes && !installations);++checks;
    char compact[77],body[220];
    for(size_t i=0;i<38;++i)sprintf(compact+i*2,"%02X",original[i]);
    snprintf(body,sizeof(body),"{\"servo\":5,\"action\":\"reapply\",\"expected_hex\":\"%s\"}",compact);
    const char *bad[]={body,"null","{}","[]","{\"servo\":4,\"action\":\"reapply\",\"expected_hex\":\"00\"}"};
    for(size_t i=0;i<sizeof(bad)/sizeof(*bad);++i) {
        httpd_req_t req={.content_len=strlen(bad[i]),.body=bad[i],.content_type="application/json",.status=200};
        assert(write_bench_post(&req)==ESP_OK && req.status==400);free(req.response);++checks;
    }
    assert(!writes && !installations);++checks;
}

static void formal_write_tests(void)
{
    const uint8_t original[]={0x26,0x40,0x0b,0x0c,0x09,0xc4,0x05,0xdc,0x01,0xf4,0x0d,0x58,0x08,0x00,0x02,0xa8,
        0x32,0x30,0x00,0x01,0xf4,0x64,0x00,0x00,0x91,0x0f,0x00,0x41,0x54,0x31,0x0c,0x00,0x00,0x00,0x01,0x3c,0x01,0xa1};
    const char *patches[]={"{\"neutral\":2056}",
        "{\"neutral\":2050,\"min_angle\":700,\"max_angle\":3400,\"min_pulse_us\":600,\"max_pulse_us\":2400,\"gain\":12,\"damping\":13,\"deadband\":3,\"soft_start\":171,\"max_power\":140,\"stall_time_ms\":4000,\"stall_power\":4,\"inversion\":0}",
        "{}","[]","{\"neutral\":true}","{\"neutral\":4000}","{\"neutral\":2056.5}",
        "{\"unknown\":1}","{\"stall_time_ms\":123}","{\"max_power\":151}"};
    char compact[77];for(size_t i=0;i<38;++i)sprintf(compact+i*2,"%02X",original[i]);
    for(size_t i=0;i<sizeof(patches)/sizeof(*patches);++i) {
        reset(WRITE_RETAIN_MARKER);memcpy(block_reply,original,38);
        char body[700];snprintf(body,sizeof(body),"{\"servo\":4,\"action\":\"set\",\"expected_hex\":\"%s\",\"parameters\":%s}",compact,patches[i]);
        httpd_req_t req={.content_len=strlen(body),.body=body,.content_type="application/json",.status=200};
        assert(write_bench_post(&req)==ESP_OK);
        if(i<2) {
            assert(req.status==200);
            cJSON *j=cJSON_Parse(req.response);assert(j);
            assert(flag(j,"accepted") && flag(j,"committed") && !flag(j,"restored") && !flag(j,"recovery_pending"));
            assert(block_writes==1 && writes==5);
            char path[512];snprintf(path,sizeof(path),"%s/%s.json",fixture_dir,i ? "formal_all_parameters" : "formal_neutral");
            FILE *f=fopen(path,"wb");assert(f);fputs(req.response,f);fputc('\n',f);fclose(f);cJSON_Delete(j);
            restored();
        } else assert(req.status==400 && !writes);
        free(req.response);++checks;
    }
    reset(WRITE_NO_ACK);memcpy(block_reply,original,38);
    char body[256];snprintf(body,sizeof(body),"{\"servo\":4,\"action\":\"set\",\"expected_hex\":\"%s\",\"parameters\":{\"neutral\":2056}}",compact);
    httpd_req_t req={.content_len=strlen(body),.body=body,.content_type="application/json",.status=200};
    assert(write_bench_post(&req)==ESP_OK && req.status==200);
    cJSON *j=cJSON_Parse(req.response);assert(j);
    assert(!flag(j,"accepted") && !flag(j,"committed") && flag(j,"restored") && !memcmp(block_reply,original,38));
    free(req.response);cJSON_Delete(j);restored();++checks;
}

static void all_channel_tests(void)
{
    for(unsigned channel=0;channel<5;++channel) {
        reset(GOOD);
        char body[256],compact[77];
        snprintf(body,sizeof(body),"{\"servo\":%u,\"action\":\"block\"}",channel);
        cJSON *read=request(body,200,NULL);
        assert(flag(read,"parameters_complete") && number(read,"servo")== (int)channel && number(read,"gpio")== (int)channel+4);
        cJSON_Delete(read);restored();
        reset(GOOD);uint8_t original[38]={0x26,0x40,0x0b,0x0c,0x09,0xc4,0x05,0xdc,0x01,0xf4,0x0c,0x7c,0x07,0x24,0x01,0xcc,0x32,0x30,0x00,0x01,0xf4,0x64,0x00,0x00,0x8c,0x0f,0x00,0x41,0x54,0x31,0x0c,0x00,0x00,0x00,0x01,0x3c,0x01,0x05};
        ptk_block_checksum(original);memcpy(block_reply,original,38);
        for(size_t i=0;i<38;++i)sprintf(compact+i*2,"%02X",original[i]);
        snprintf(body,sizeof(body),"{\"servo\":%u,\"action\":\"gain_cycle\",\"delta\":1,\"expected_hex\":\"%s\"}",channel,compact);
        httpd_req_t req={.content_len=strlen(body),.body=body,.content_type="application/json",.status=200};
        assert(write_bench_post(&req)==ESP_OK && req.status==200);
        cJSON *written=cJSON_Parse(req.response);assert(written);
        assert(flag(written,"accepted") && flag(written,"restored") && number(written,"servo")== (int)channel);
        assert(!memcmp(block_reply,original,38));
        free(req.response);cJSON_Delete(written);restored();++checks;
    }
    reset(GOOD);
}

static void job_tests(void)
{
    reset(GOOD);snapshot_during_uart=0;
    const char *bad_bodies[]={
        "{\"mode\":\"read\",\"servo\":2,\"device_id\":\"other\"}",
        "{\"mode\":\"read\",\"servo\":2,\"boot_id\":12346}",
        "{\"mode\":\"read\",\"servo\":2,\"boot_id\":true}"};
    for(unsigned i=0;i<3;i++){
        httpd_req_t bad={.body=bad_bodies[i],.content_type="application/json",.content_len=strlen(bad_bodies[i]),.status=200};
        assert(job_post(&bad)==ESP_OK && bad.status==409 && !job_queued && !writes);
        free(bad.response);++checks;
    }
    const char *body="{\"mode\":\"read\",\"servo\":2,\"save_profile\":true,\"device_id\":\"ac276ed30abc\",\"boot_id\":12345}";
    httpd_req_t req={.body=body,.content_type="application/json",.content_len=strlen(body),.status=200};
    assert(job_post(&req)==ESP_OK && req.status==202 && job_queued && !writes);
    cJSON *ack=cJSON_Parse(req.response);assert(ack && number(ack,"boot_id")==12345 &&
        !strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(ack,"device_id")),"ac276ed30abc"));cJSON_Delete(ack);
    unsigned id=s_job.id;free(req.response);
    req=(httpd_req_t){.body=body,.content_type="application/json",.content_len=strlen(body),.status=200};
    assert(job_post(&req)==ESP_OK && req.status==409 && !writes);free(req.response);
    char query[32];snprintf(query,sizeof(query),"id=%u",id);
    req=(httpd_req_t){.query=query,.status=200};assert(job_get(&req)==ESP_OK);
    assert(strstr(req.response,"running"));free(req.response);
    vTaskDelay(1);assert(!job_queued && writes==1 && snapshot_during_uart>0);
    req=(httpd_req_t){.query=query,.status=200};assert(job_get(&req)==ESP_OK);
    cJSON *result=cJSON_Parse(req.response);assert(result);
    assert(number(result,"boot_id")==12345 && !strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(result,"device_id")),"ac276ed30abc"));
    assert(!strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(result,"status")),"done"));
    assert(flag(cJSON_GetObjectItemCaseSensitive(result,"result"),"profile_saved"));
    cJSON_Delete(result);free(req.response);restored();++checks;
    const uint8_t original[]={0x26,0x40,0x0b,0x0c,0x09,0xc4,0x05,0xdc,0x01,0xf4,0x0d,0x58,0x08,0x00,0x02,0xa8,
        0x32,0x30,0x00,0x01,0xf4,0x64,0x00,0x00,0x91,0x0f,0x00,0x41,0x54,0x31,0x0c,0x00,0x00,0x00,0x01,0x3c,0x01,0xa1};
    reset(WRITE_RETAIN_MARKER);memcpy(block_reply,original,38);
    char compact[77],write_body[256];for(size_t i=0;i<38;i++)sprintf(compact+i*2,"%02X",original[i]);
    snprintf(write_body,sizeof(write_body),"{\"mode\":\"write\",\"servo\":4,\"expected_hex\":\"%s\",\"parameters\":{\"neutral\":2056},\"save_profile\":true}",compact);
    req=(httpd_req_t){.body=write_body,.content_type="application/json",.content_len=strlen(write_body),.status=200};
    assert(job_post(&req)==ESP_OK && req.status==202 && !writes);free(req.response);
    vTaskDelay(1);assert(!s_job.busy && s_job.status==200 && block_writes==1);
    result=cJSON_Parse(s_job.result);assert(result && flag(result,"profile_saved") && flag(result,"committed"));
    cJSON_Delete(result);restored();++checks;
}
int main(int argc,char **argv)
{
    assert(argc==2);fixture_dir=argv[1];reset(GOOD);
    assert(ptk_readonly_register(NULL)==ESP_OK);
    assert(!writes && !installations);++checks;
    codec_tests();rejection_tests();runtime_tests();write_tests();formal_write_tests();all_channel_tests();job_tests();
    printf("{\"checks\":%u,\"hardware_io\":false,\"production_runtime_exercised\":true}\n",checks);
    return 0;
}
