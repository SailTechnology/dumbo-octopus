/* Drive the production timer/ISR state machine with two clocked single-shot
 * ADCs. Command completions progress even when the optical task is asleep. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t,portMUX_TYPE,BaseType_t,StaticSemaphore_t;
typedef void *SemaphoreHandle_t,*gptimer_handle_t;
enum {ESP_OK,ESP_FAIL,ESP_ERR_NO_MEM,ESP_ERR_TIMEOUT,ESP_ERR_INVALID_STATE,ESP_ERR_INVALID_ARG};
enum {GPTIMER_CLK_SRC_DEFAULT,GPTIMER_COUNT_UP};
#define IRAM_ATTR
#define DRAM_ATTR
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portENTER_CRITICAL_ISR(x) ((void)(x))
#define portEXIT_CRITICAL_ISR(x) ((void)(x))
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(t) (t)
#define portYIELD_FROM_ISR() ((void)0)
typedef struct {int clk_src,direction,resolution_hz,intr_priority;} gptimer_config_t;
typedef struct {int dummy;} gptimer_alarm_event_data_t;
typedef struct {uint64_t alarm_count,reload_count;struct {bool auto_reload_on_alarm;}flags;} gptimer_alarm_config_t;
typedef struct {bool (*on_alarm)(gptimer_handle_t,const gptimer_alarm_event_data_t *,void *);} gptimer_event_callbacks_t;
static int64_t now=100000,alarm_at,wire_at;
static bool owned,firing,token,wire_start,lose_wire;
static unsigned wire_eye,wire_ch,wire_size,starts;
static int64_t adc_ready[2];
static uint8_t adc_count[2],adc_ch[2],sampled[4];
static int inject_delta,short_reply;
static void advance(int64_t until);
int64_t esp_timer_get_time(void){return now;}
void vTaskDelay(unsigned ticks){advance(now+ticks*1000);}
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *s){return s;}
int xSemaphoreTake(SemaphoreHandle_t s,unsigned ticks){
    assert(s);int64_t end=now+ticks*1000;
    while (now<end && !token) advance(now+1);
    bool had=token;token=false;return had;
}
int xSemaphoreGiveFromISR(SemaphoreHandle_t s,BaseType_t *wake){assert(s && !token);token=true;*wake=1;return 1;}
esp_err_t gptimer_new_timer(const gptimer_config_t *cfg,gptimer_handle_t *out){assert(cfg->resolution_hz==1000000);*out=(void *)1;return 0;}
esp_err_t gptimer_register_event_callbacks(gptimer_handle_t t,const gptimer_event_callbacks_t *cb,void *arg){assert(t && cb->on_alarm && !arg);return 0;}
esp_err_t gptimer_set_alarm_action(gptimer_handle_t t,const gptimer_alarm_config_t *cfg){assert(t && cfg->alarm_count==500 && !cfg->reload_count && cfg->flags.auto_reload_on_alarm);return 0;}
esp_err_t gptimer_enable(gptimer_handle_t t){assert(t);return 0;}
esp_err_t gptimer_del_timer(gptimer_handle_t t){assert(t);return 0;}
esp_err_t gptimer_set_raw_count(gptimer_handle_t t,uint64_t count){assert(t && !count && !firing);return 0;}
esp_err_t gptimer_start(gptimer_handle_t t){assert(t && !firing);firing=true;alarm_at=now+500;return 0;}
esp_err_t gptimer_stop(gptimer_handle_t t){assert(t);firing=false;return 0;}
#include "../main/eye_clock.c"
esp_err_t eye_clock_bus_claim(void){assert(!owned && !wire_at);owned=true;return ESP_OK;}
void eye_clock_bus_release(bool reset){assert(owned);if(reset)wire_at=0;assert(!wire_at);owned=false;}
void eye_clock_bus_read(uint8_t addr,uint8_t cmd,uint8_t len){
    assert(owned && !wire_at);wire_start=false;wire_size=len;memset(sampled,0,sizeof(sampled));
    if (addr>=0x44 && cmd==ADS122_RDATA) {
        unsigned eye=addr-0x44;assert(len==4 && eye<2);
        if (adc_ready[eye] && adc_ready[eye]<=now+42) {++adc_count[eye];adc_ready[eye]=0;}
        sampled[0]=(uint8_t)(adc_count[eye]+inject_delta);inject_delta=0;
        sampled[1]=(uint8_t)(eye+1);sampled[2]=adc_ch[eye];sampled[3]=0xa7;
    } else if (addr>=0x44) {assert(cmd==ADS122_RREG(0) && len==1);sampled[0]=ADS122_REG0(adc_ch[addr-0x44]);}
    else {assert(addr==0x40 && cmd==2 && len==2);sampled[0]=0x34;sampled[1]=0x51;}
    wire_at=now+(len==4?178:len==2?123:102);
}
void eye_clock_bus_start(uint8_t address,uint8_t mux){
    assert(owned && !wire_at);wire_start=true;wire_eye=address-0x44;
    wire_ch=(mux>>4)-8;assert(wire_eye<2 && wire_ch<4);
    wire_at=now+124;wire_size=0;++starts;
}
static void advance(int64_t until){
    while(now<until){
        int64_t next=until;
        if(firing && alarm_at<next)next=alarm_at;
        if(wire_at && !lose_wire && wire_at<next)next=wire_at;
        now=next;
        if(firing && now==alarm_at){alarm_at+=500;tick((void *)1,NULL,NULL);}
        if(wire_at && !lose_wire && now==wire_at){
            wire_at=0;
            if(wire_start){adc_ch[wire_eye]=wire_ch;adc_ready[wire_eye]=now+542;}
            unsigned n=wire_size;if(short_reply && n){--n;short_reply=0;}
            eye_clock_bus_done(ESP_OK,sampled,n,now,128);
        }
    }
}
static void begin(void){
    const uint8_t ch[]={1,3},count[]={254,6};
    memcpy(adc_ch,ch,2);memcpy(adc_count,count,2);
    adc_ready[0]=adc_ready[1]=now+100;lose_wire=false;inject_delta=0;
    assert(eye_clock_start(ch,count,now+100)==ESP_OK);
}
int main(void){
    begin();
    eye_clock_stats_t stats;eye_clock_sample_t rows[64];
    int64_t prev[2][4]={{0}};uint8_t last_counter[]={254,6},ch[]={1,3},aux[2];
    unsigned checked=0;
    for(unsigned loop=0;loop<350;++loop){
        /* Hardware keeps its own 500 us edges while consumer latency varies. */
        advance(now+1800+(loop%7)*700);
        if(loop%23==0){assert(eye_clock_aux_read(0x40,2,aux,2,-1)==ESP_OK && aux[1]==0x51);}
        if(loop%31==0){
            int required=loop%4;
            assert(eye_clock_aux_read(0x44,ADS122_RREG(0),aux,1,required)==ESP_OK);
            assert(aux[0]==ADS122_REG0(required));
        }
        size_t n=eye_clock_drain(rows,64,&stats);
        for(size_t i=0;i<n;++i){
            eye_clock_sample_t *row=&rows[i];unsigned e=row->eye,c=row->channel;
            assert(c==ch[e] && row->data[0]==(uint8_t)(last_counter[e]+1));
            assert(row->data[1]==e+1 && row->data[2]==c && row->data[3]==0xa7);
            if(prev[e][c])assert(row->read_us-prev[e][c]==4000);
            assert(row->read_us-row->launch_us==178 && row->started_us-row->read_us==124);
            prev[e][c]=row->read_us;last_counter[e]=row->data[0];ch[e]=(c+1)&3;++checked;
        }
    }
    assert(checked>2000 && stats.visits==checked && stats.aux_reads>20 &&
           !stats.missed[0] && !stats.missed[1] && !stats.fault && !stats.queue_overflows);
    eye_clock_stop();assert(!owned && !wire_at);
    begin();unsigned before=starts;inject_delta=1;advance(now+990);
    eye_clock_get_stats(&stats);assert(stats.fault==COUNTER_GAP && stats.counter_errors==1 && starts==before);
    eye_clock_stop();
    begin();before=starts;inject_delta=-1;advance(now+990);eye_clock_get_stats(&stats);
    assert(!stats.fault && stats.stale==1 && stats.missed[0]==1 && starts==before);
    eye_clock_stop();
    begin();short_reply=1;advance(now+990);eye_clock_get_stats(&stats);assert(stats.fault==BAD_FIFO);eye_clock_stop();
    begin();lose_wire=true;advance(now+30000);eye_clock_get_stats(&stats);assert(stats.fault==BUS_DEADLINE && !owned);
    eye_clock_stop();lose_wire=false;
    begin();advance(now+30000);eye_clock_get_stats(&stats);assert(stats.fault==LEASE_EXPIRED && !owned);
    eye_clock_stop();
    begin();advance(now+900);alarm_at+=1500;advance(now+2300);eye_clock_get_stats(&stats);
    assert(stats.missed[0]+stats.missed[1]>=3);eye_clock_stop();
    puts("PASS hardware-timed model: 8 real-channel intervals, counter wrap, delayed consumer, MUX audit and INA in bus gaps");
    puts("PASS stale/skip/short data, missed timer edges, stalled bus and owner timeout are detected; bus released");
    return 0;
}
