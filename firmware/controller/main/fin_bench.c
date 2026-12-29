/* One charge ticket, one finite wet trial. No network dependency after arm. */
#include "fin_bench.h"
#include "fin_batch.h"
#include "control_command.h"
#include "control_service.h"
#include "navigation.h"
#include "ota_update.h"
#include "parameter_codec.h"
#include "pool_sample.h"
#include "status_led.h"
#include "esp_timer.h"
#include "nvs.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <stdio.h>
#include "mbedtls/sha256.h"
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

/* Return 1 for the next frame, 0 while holding the previous frame, and -1
 * for invalid time/configuration or more than one overdue frame. A single
 * overdue frame is emitted in sequence and its actual write time is traced.
 * UINT32_MAX means no frame has been emitted. */
int fin_bench_replay_index(uint64_t first_us,uint64_t now_us,uint32_t dt_ms,
                           uint32_t count,uint32_t last_index,uint32_t *index){
    if(!index || (dt_ms!=5 && dt_ms!=10 && dt_ms!=20) || !count ||
       now_us<first_us)return -1;
    uint64_t due=(now_us-first_us)/((uint64_t)dt_ms*1000U);
    if(due>count)return -1;
    if(last_index==UINT32_MAX){if(due)return -1;*index=0;return 1;}
    if(last_index>=count || due<last_index || due>(uint64_t)last_index+2)return -1;
    if(due==last_index)return 0;
    if(last_index==count-1)return -1;
    *index=last_index+1;return 1;
}

enum { EMPTY, DELAY, RUN, POSTZERO, COMPLETE, FAILED, ARCHIVED };
static const char *const names[]={"empty","delay","running","postzero","complete","failed","archived"};
typedef struct {
    uint32_t version, state, boot, session, revision, delay_s, dwell_s, n;
    uint64_t armed, started, ack, stopped, last_sample, marks[3];
    float pre,pre_cell[2],post,post_cell[2],min_v,min_cell[2],end_load;
    double sum;
    double rail_sum[5];
    float rail_min[5];
    uint32_t rail_n[5];
    uint64_t rail_last[5];
    struct {uint32_t sum_mv;uint16_t min_mv,count;} trace[180];
    float rest_lo,rest_hi,load_lo,sag,imbalance;
    char group[33],charge[33],recipe[65],reason[56];
    motion_config_t cfg;
    char wave_hash[65];
    uint32_t wave_dt_ms,wave_count;
} ticket_t;
typedef struct {
    uint64_t us,battery_ms,rail_ms[5];
    uint32_t index,valid_mask;
    uint16_t pwm[5];
    float pack,cell[2],bus[5],current[5];
} replay_sample_t;
typedef struct {
    uint16_t *data;
    replay_sample_t *trace;
    char charge[33],hash[65];
    uint32_t dt_ms,count,received,parameter_revision,last_index,total,drops;
    uint64_t first_us;
    bool sealed;
} replay_t;
static replay_t replay;
static ticket_t t;
static nvs_handle_t nv;
static bool live,dirty,available;
static uint64_t last_tick;
#ifdef FIN_BENCH_HOST_TEST
static bool replay_alloc_fail;
#endif
static void *replay_alloc(size_t count,size_t size){
#ifdef ESP_PLATFORM
    return heap_caps_calloc(count,size,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
#else
    if(replay_alloc_fail)return NULL;
    return calloc(count,size);
#endif
}
static void replay_clear(void){free(replay.data);free(replay.trace);memset(&replay,0,sizeof replay);}
bool fin_bench_replay_enabled_locked(void){return fin_batch_replay_enabled() || (t.wave_hash[0] && (t.state==DELAY||t.state==RUN));}
bool fin_bench_replay_written_locked(uint32_t index,uint64_t us,const power_snapshot_t *p){
    if(fin_batch_live())return fin_batch_written(index,us,p);
    if(!fin_bench_replay_enabled_locked()||!replay.sealed||!replay.trace||!p||
       index!=replay.total||index>=replay.count||strcmp(replay.hash,t.wave_hash)||strcmp(replay.charge,t.charge))return false;
    replay_sample_t *s=&replay.trace[index];s->index=index;s->us=us;
    memcpy(s->pwm,replay.data+5*index,sizeof s->pwm);
    s->battery_ms=p->updated_ms;s->pack=p->pack_v;s->cell[0]=p->midpoint_v;s->cell[1]=p->upper_cell_v;
    uint64_t now=us/1000;
    if(p->samples&&p->adc_valid[0]&&p->adc_valid[1]&&p->battery_input_present&&p->midpoint_connected&&
       now>=p->updated_ms&&now-p->updated_ms<=500&&isfinite(s->pack)&&isfinite(s->cell[0])&&isfinite(s->cell[1]))s->valid_mask|=1;
    for(unsigned j=0;j<5;j++){
        s->rail_ms[j]=p->channels[j].updated_ms;s->bus[j]=p->channels[j].bus_v;s->current[j]=p->channels[j].current_a;
        if(p->channels[j].error==ESP_OK&&now>=s->rail_ms[j]&&now-s->rail_ms[j]<=800&&isfinite(s->bus[j])&&isfinite(s->current[j]))s->valid_mask|=2u<<j;
    }
    replay.last_index=index;replay.total++;return true;
}
bool fin_bench_replay_started_locked(uint64_t us,const power_snapshot_t *p){
    if(fin_batch_live())return fin_batch_started(us,p);
    if(!fin_bench_replay_enabled_locked()||t.state!=DELAY||replay.total)return false;
    replay.first_us=us;return fin_bench_replay_written_locked(0,us,p);
}
int fin_bench_replay_next_locked(uint64_t us,uint16_t pulses[5],uint32_t *index){
    if(fin_batch_live())return fin_batch_next(us,pulses,index);
    if(t.state!=RUN||!fin_bench_replay_enabled_locked()||!replay.sealed||!replay.total||!pulses)return -1;
    if(replay.total==replay.count)return 0;
    int next=fin_bench_replay_index(replay.first_us,us,replay.dt_ms,replay.count,replay.last_index,index);
    if(next<0){replay.drops++;return -1;}
    if(next)memcpy(pulses,replay.data+5*(*index),5*sizeof(uint16_t));
    return next;
}
static bool is_live(unsigned state){return state==DELAY||state==RUN||state==POSTZERO;}
bool fin_bench_live(void){return fin_batch_live() || __atomic_load_n(&live,__ATOMIC_ACQUIRE);}
static void set_state(unsigned s){t.state=s;__atomic_store_n(&live,is_live(s),__ATOMIC_RELEASE);}
static esp_err_t persist(void){
    esp_err_t e=nvs_set_blob(nv,"ticket",&t,sizeof t);
    return e==ESP_OK?nvs_commit(nv):e;
}
static void terminal(unsigned s,const char *why){
    set_state(s);strlcpy(t.reason,why,sizeof t.reason);dirty=true;
}
void fin_bench_stopped_locked(const char *reason,bool ok){
    if(fin_batch_live()){fin_batch_stopped(reason,ok);return;}
    if(!is_live(t.state))return;
    t.stopped=esp_timer_get_time()/1000;
    if(ok && t.state==RUN && !strcmp(reason,"bench_dwell_complete")){
        set_state(POSTZERO);return;
    }
    terminal(FAILED,ok?reason:"stop_driver_error");
}
static bool battery_sample(const power_snapshot_t *p,uint64_t now){
    return p->samples && p->adc_valid[0] && p->adc_valid[1] && p->battery_input_present &&
        p->midpoint_connected && now>=p->updated_ms && now-p->updated_ms<=500 &&
        isfinite(p->pack_v) && isfinite(p->midpoint_v) && isfinite(p->upper_cell_v) &&
        p->pack_v>=0 && p->pack_v<65;
}
static bool battery(const power_snapshot_t *p,uint64_t now){
    return battery_sample(p,now) && p->midpoint_v>3.6f && p->upper_cell_v>3.6f;
}
const char *fin_bench_guard_locked(uint64_t now,const power_snapshot_t *p,
        const servo_group_snapshot_t *g,const motion_snapshot_t *m){
    if(fin_batch_live())return fin_batch_guard(now,p,g,m);
    if(!fin_bench_live())return NULL;
    if(g->protection.latched || (g->protection.enabled && (!battery(p,now)||g->external_supply_mode)))
        return "bench_power_or_protection";
    if(g->protection.enabled && fabsf(p->midpoint_v-p->upper_cell_v)>t.imbalance)return "bench_cell_imbalance";
    if(t.state!=RUN)return g->enabled||m->active?"bench_foreign_output":NULL;
    if(!g->enabled||!m->active||m->session_id!=t.session||m->parameter_revision!=t.revision||
        m->saturated||m->pool_sample_ms)return "bench_motion_changed";
    if(last_tick && now-last_tick>200)return "bench_timing_gap";
    last_tick=now;
    if(g->protection.enabled && (p->pack_v<t.load_lo||t.pre-p->pack_v>t.sag))return "bench_voltage_drop";
    if(battery_sample(p,now) && t.last_sample!=p->updated_ms && p->updated_ms>=t.ack){
        t.last_sample=p->updated_ms;t.end_load=p->pack_v;t.sum+=p->pack_v;t.n++;
        t.min_v=fminf(t.min_v,p->pack_v);
        t.min_cell[0]=fminf(t.min_cell[0],p->midpoint_v);
        t.min_cell[1]=fminf(t.min_cell[1],p->upper_cell_v);
        unsigned sec=(p->updated_ms-t.ack)/1000;
        if(sec<t.dwell_s){
            uint16_t mv=(uint16_t)lroundf(1000*p->pack_v);
            if(!t.trace[sec].count||mv<t.trace[sec].min_mv)t.trace[sec].min_mv=mv;
            t.trace[sec].count++;t.trace[sec].sum_mv+=mv;
        }
    }
    for(unsigned i=0;i<5;i++){
        const power_channel_t *ch=&p->channels[i];
        if(g->protection.enabled && now>=t.ack+800 && (ch->error!=ESP_OK||now<ch->updated_ms||now-ch->updated_ms>800||
            !isfinite(ch->bus_v)||ch->bus_v<=0))return "bench_bus_invalid";
        if(ch->error==ESP_OK && isfinite(ch->bus_v) && ch->bus_v>0 && ch->updated_ms>=t.ack &&
            ch->updated_ms<=now && ch->updated_ms!=t.rail_last[i]){
            if(!t.rail_n[i]||ch->bus_v<t.rail_min[i])t.rail_min[i]=ch->bus_v;
            t.rail_n[i]++;t.rail_sum[i]+=ch->bus_v;t.rail_last[i]=ch->updated_ms;
        }
    }
    if(t.wave_hash[0]){
        if(replay.total==replay.count&&replay.count==t.wave_count)return "bench_dwell_complete";
        if(now>t.ack+1000ULL*t.dwell_s+replay.dt_ms)return "bench_replay_incomplete";
        return NULL;
    }
    return now>=t.ack+1000ULL*t.dwell_s?"bench_dwell_complete":NULL;
}
/* Three optically observable edges on the external LED; only the successful
   driver return supplies a clock anchor. The shore logger observes them separately. */
int fin_bench_light(uint8_t rgb[3],uint8_t peak,char token[33]){
    if(fin_batch_live())return fin_batch_light(rgb,peak,token);
    if(!fin_bench_live()||!servo_control_enter())return -1;
    int edge=-1;
    if(fin_bench_live()){
        uint64_t now=esp_timer_get_time()/1000, due=t.armed+t.delay_s*1000ULL;
        /* Vary both leading edges by the charge token. This helps the shore
           reject a swapped recording; it is not a unique hardware identity. */
        unsigned tag=(unsigned)strtoul(t.charge+30,NULL,16);
        uint64_t target[3]={due-16000+200*(tag>>4),due-10000+200*(tag&15),t.stopped+7000};
        for(int i=0;i<3;i++)if((i<2?t.state==DELAY:t.state==POSTZERO) &&
            now>=target[i] && now<target[i]+400)edge=i;
        rgb[0]=edge>=0?peak:0;rgb[1]=t.state==RUN?peak/3:0;rgb[2]=peak/4;
        strlcpy(token,t.charge,33);
    }
    servo_control_leave();return edge;
}
void fin_bench_light_sent(int i,const char *token,uint64_t us){
    if(fin_batch_live()){fin_batch_light_sent(i,token,us);return;}
    if(i<0||i>=3||!servo_control_enter())return;
    if(fin_bench_live() && !strcmp(token,t.charge) && !t.marks[i])t.marks[i]=us;
    servo_control_leave();
}
static void bench_step(void){
        fin_batch_step();
        if(!servo_control_enter())return;
        uint64_t now=esp_timer_get_time()/1000;
        if(t.state==DELAY && now>=t.armed+1000ULL*t.delay_s){
            servo_group_snapshot_t g;servo_group_get(&g);
            motion_snapshot_t m;servo_motion_get(&m);
            power_snapshot_t p;power_monitor_get(&p);
            status_led_test_snapshot_t led;status_led_test_get(&led);
            if(!servo_installation_idle() || g.protection.latched ||
               (g.protection.enabled && (!battery(&p,now)||g.external_supply_mode||
                p.pack_v<t.rest_lo||p.pack_v>t.rest_hi||fabsf(p.midpoint_v-p.upper_cell_v)>t.imbalance)) ||
               m.parameter_revision!=t.revision ||
               !t.marks[0]||!t.marks[1]||pool_sample_live()||led.active||ota_update_is_busy()||
               now>t.armed+1000ULL*t.delay_s+250){
                terminal(FAILED,"prestart_gate");
            }else{
                t.pre=p.pack_v;t.pre_cell[0]=p.midpoint_v;t.pre_cell[1]=p.upper_cell_v;
                esp_err_t e=servo_motion_start(&t.cfg);
                servo_motion_get(&m);servo_group_get(&g);
                if(e!=ESP_OK || !m.active||!g.enabled||!parameter_equal(&t.cfg,&m.config)||
                   m.saturated||t.state!=DELAY){
                    servo_test_stop("bench_start_readback");terminal(FAILED,"start_readback");
                }else{
                    t.started=m.started_ms;t.ack=t.wave_hash[0]?replay.first_us/1000:esp_timer_get_time()/1000;t.session=m.session_id;
                    t.revision=m.parameter_revision;t.min_v=t.min_cell[0]=t.min_cell[1]=100;
                    last_tick=t.ack;set_state(RUN);
                }
            }
        }else if(t.state==POSTZERO && now>=t.stopped+8000){
            power_snapshot_t p;power_monitor_get(&p);
            servo_group_snapshot_t g;servo_group_get(&g);
            if(g.enabled||!t.marks[2]||(g.protection.enabled && (!battery(&p,now)||!t.n)))
                terminal(FAILED,"postzero_or_marker_missing");
            else{t.post=p.pack_v;t.post_cell[0]=p.midpoint_v;t.post_cell[1]=p.upper_cell_v;
                 terminal(COMPLETE,"local_stop_confirmed");}
        }
        /* Flash I/O only with the trial's PWM stopped. On loss of power the
           earlier committed arm ticket survives; it never becomes a new arm. */
        if(dirty){
            servo_group_snapshot_t g;servo_group_get(&g);
            if(!g.enabled){dirty=false;if(persist()!=ESP_OK){available=false;terminal(FAILED,"journal_write");dirty=false;}}
        }
        servo_control_leave();
}
static void worker(void *arg){
    (void)arg;
    for(;;){vTaskDelay(pdMS_TO_TICKS(fin_bench_live()?25:250));bench_step();}
}
static bool hexid(const char *s,size_t n){return s&&strlen(s)==n&&strspn(s,"0123456789abcdef")==n;}
static double number(cJSON *o,const char *k){
    cJSON *x=cJSON_GetObjectItemCaseSensitive(o,k);return cJSON_IsNumber(x)?x->valuedouble:NAN;
}
static const char *string(cJSON *o,const char *k){return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,k));}
static bool keys_unique(const cJSON *o){
    for(const cJSON *v=o->child;v;v=v->next){
        if(cJSON_IsObject(o))for(const cJSON *p=o->child;p!=v;p=p->next)if(!strcmp(p->string,v->string))return false;
        if((cJSON_IsArray(v)||cJSON_IsObject(v))&&!keys_unique(v))return false;
    }return true;
}
static bool in(double x,double lo,double hi){return isfinite(x)&&x>=lo&&x<=hi;}
static bool span_ok(const motion_config_t *c){
    for(int j=0;j<4;j++){
        unsigned k=c->channel[j];if(k>=5)return false;
        float center=c->center_us[k]+c->trim_us[k];
        float swing=fabsf(c->logical_gain[j])*((j%2)?c->amplitude_us:(fabsf(c->bias_us)+c->twist_us));
        if(swing>fminf(c->pwm_half_span_us[j],fminf(center-c->min_us[k],c->max_us[k]-center)))return false;
    }return true;
}
static bool replay_bounds(const motion_config_t *cfg){
    if(!replay.data||replay.received!=replay.count)return false;
    unsigned used=0;for(unsigned j=0;j<4;j++)used|=1u<<cfg->channel[j];
    for(unsigned i=0;i<replay.count;i++)for(unsigned j=0;j<5;j++){
        uint16_t v=replay.data[5*i+j];long center=lroundf(cfg->center_us[j]+cfg->trim_us[j]);
        if(v>4096||v>=replay.dt_ms*1000||v<cfg->min_us[j]||v>cfg->max_us[j])return false;
        if((i==0||i==replay.count-1||!(used&(1u<<j)))&&v!=center)return false;
    }
    for(unsigned j=0;j<4;j++)for(unsigned i=0;i<replay.count;i++){
        unsigned channel=cfg->channel[j];
        if(fabsf(replay.data[5*i+channel]-cfg->center_us[channel]-cfg->trim_us[channel])>cfg->pwm_half_span_us[j])return false;
    }
    return true;
}
static bool wave_handle(cJSON *o){
    if(fin_batch_live())return false;
    control_snapshot_t ctrl;control_get(&ctrl);motion_snapshot_t m;servo_motion_get(&m);
    servo_test_snapshot_t servo;servo_test_get(&servo);
    char id[13];navigation_device_id(id);
    const char *dev=string(o,"device_id"),*op=string(o,"action"),*charge=string(o,"charge_id"),*hash=string(o,"wave_sha256");
    if(!available||dirty||!op||!dev||strcmp(dev,id)||number(o,"boot_id")!=navigation_board_boot_id()||
       number(o,"expected_revision")!=ctrl.revision||!hexid(charge,32)||!hexid(hash,64)||
       (t.state!=EMPTY&&t.state!=ARCHIVED)||!servo_installation_idle()||!ctrl.ready||ctrl.locked_out||
       control_service_pending()||pool_sample_live()||ota_update_is_busy()||!servo.pwm_frequency_hz)return false;
    uint32_t dt=1000U/servo.pwm_frequency_hz;
    if(!strcmp(op,"begin")){
        double n=number(o,"count"),period=number(o,"dt_ms");
        if(!in(n,2,36001)||n!=floor(n)||period!=dt||(dt!=5&&dt!=10&&dt!=20)||!strcmp(charge,t.charge))return false;
        replay_t candidate={0};candidate.count=(uint32_t)n;candidate.dt_ms=dt;candidate.parameter_revision=m.parameter_revision;
        candidate.data=replay_alloc(candidate.count,5*sizeof(uint16_t));
        candidate.trace=replay_alloc(candidate.count,sizeof(replay_sample_t));
        if(!candidate.data||!candidate.trace){free(candidate.data);free(candidate.trace);return false;}
        strlcpy(candidate.charge,charge,sizeof candidate.charge);strlcpy(candidate.hash,hash,sizeof candidate.hash);
        replay_clear();replay=candidate;control_invalidate_locked();return true;
    }
    if(!replay.data||replay.sealed||strcmp(charge,replay.charge)||strcmp(hash,replay.hash)||
       replay.parameter_revision!=m.parameter_revision||dt!=replay.dt_ms)return false;
    if(!strcmp(op,"chunk")){
        cJSON *rows=cJSON_GetObjectItemCaseSensitive(o,"rows");int n=cJSON_GetArraySize(rows);
        if(!cJSON_IsArray(rows)||n<1||n>64||number(o,"offset")!=replay.received||replay.received+(uint32_t)n>replay.count)return false;
        for(int i=0;i<n;i++){
            cJSON *row=cJSON_GetArrayItem(rows,i);
            if(!cJSON_IsArray(row)||cJSON_GetArraySize(row)!=5)return false;
            for(int j=0;j<5;j++){
                cJSON *value=cJSON_GetArrayItem(row,j);double x=cJSON_IsNumber(value)?value->valuedouble:NAN;
                if(!in(x,0,4096)||x!=floor(x)||x>=dt*1000||x<m.config.min_us[j]||x>m.config.max_us[j])return false;
            }
        }
        for(int i=0;i<n;i++)for(int j=0;j<5;j++)replay.data[5*(replay.received+i)+j]=(uint16_t)cJSON_GetArrayItem(cJSON_GetArrayItem(rows,i),j)->valuedouble;
        replay.received+=(uint32_t)n;control_invalidate_locked();return true;
    }
    if(!strcmp(op,"seal")){
        if(!replay_bounds(&m.config))return false;
        unsigned char sha[32];char hex[65];
        /* ESP32-S3 and the host test target use uint16 little-endian storage. */
        if(mbedtls_sha256((const unsigned char *)replay.data,replay.count*10,sha,0))return false;
        static const char chars[]="0123456789abcdef";
        for(unsigned i=0;i<32;i++){hex[2*i]=chars[sha[i]>>4];hex[2*i+1]=chars[sha[i]&15];}hex[64]=0;
        if(strcmp(hex,replay.hash))return false;
        replay.sealed=true;control_invalidate_locked();return true;
    }
    return false;
}
static bool handle(cJSON *o){
    if(fin_batch_live())return false;
    char id[13];navigation_device_id(id);
    const char *device=string(o,"device_id"),*op=string(o,"action"),*group=string(o,"group_id"),
        *charge=string(o,"charge_id"),*hash=string(o,"recipe_sha256");
    control_snapshot_t ctrl;control_get(&ctrl);
    if(!available||!op||!device||strcmp(device,id)||number(o,"boot_id")!=navigation_board_boot_id()||
       number(o,"expected_revision")!=ctrl.revision||!hexid(charge,32)||!hexid(group,32)||
       !hexid(hash,64)||dirty)return false;
    if(!strcmp(op,"archive")){
        if((t.state!=COMPLETE&&t.state!=FAILED)||strcmp(charge,t.charge)||strcmp(group,t.group)||strcmp(hash,t.recipe))return false;
        uint32_t before=t.state;set_state(ARCHIVED);
        if(persist()!=ESP_OK){set_state(before);return false;}
        control_invalidate_locked();return true;
    }
    const cJSON *wave_field=cJSON_GetObjectItemCaseSensitive(o,"wave_sha256");
    const char *wave=string(o,"wave_sha256");
    if(wave_field&&(!hexid(wave,64)||!replay.sealed||strcmp(wave,replay.hash)||strcmp(charge,replay.charge)))return false;
    if(strcmp(op,"arm")||(t.state!=EMPTY&&t.state!=ARCHIVED)||!strcmp(charge,t.charge)||
       !servo_installation_idle()||!ctrl.ready||ctrl.locked_out||control_service_pending()||
       pool_sample_live()||ota_update_is_busy())return false;
    servo_group_snapshot_t g;servo_group_get(&g);
    if((g.protection.enabled && g.external_supply_mode)||g.protection.latched)return false;
    motion_snapshot_t m;servo_motion_get(&m);
    if(number(o,"parameter_revision")!=m.parameter_revision)return false;
    double delay=number(o,"delay_s"),dwell=number(o,"dwell_s"),lo=number(o,"rest_lo_v"),hi=number(o,"rest_hi_v"),
      floor_v=number(o,"load_lo_v"),sag=number(o,"max_sag_v"),imb=number(o,"max_imbalance_v");
    if(!in(delay,20,300)||delay!=floor(delay)||!in(dwell,40,180)||dwell!=floor(dwell)||
       !in(lo,7.2,9)||!in(hi,lo,9)||!in(floor_v,7.2,lo)||!in(sag,0.001,2)||!in(imb,0.001,0.5))return false;
    power_snapshot_t p;power_monitor_get(&p);
    if(g.protection.enabled && (!battery(&p,esp_timer_get_time()/1000)||p.pack_v<lo||p.pack_v>hi||
       fabsf(p.midpoint_v-p.upper_cell_v)>imb))return false;
    cJSON *cfg=cJSON_GetObjectItemCaseSensitive(o,"config");motion_config_t c;
    if(!parameter_decode(cfg,&c)||c.stabilize||c.inertial_assist||c.autonomous||
       !in(c.frequency_hz,0.2,2)||c.amplitude_us<0||c.twist_us<0||(!wave_field&&!span_ok(&c))||
       (!wave_field&&dwell<2+26/c.frequency_hz))return false;
    if(wave_field){
        servo_test_snapshot_t s;servo_test_get(&s);
        if(!s.pwm_frequency_hz||replay.dt_ms!=1000U/s.pwm_frequency_hz||
           replay.parameter_revision!=m.parameter_revision||replay.count!=(uint32_t)dwell*1000/replay.dt_ms+1||
           !replay_bounds(&c)||c.amplitude_us!=0||c.twist_us!=0)return false;
    }
    /* No silent installation override; only explicit open-loop scan fields may vary. */
    motion_config_t base=m.config;
    base.stabilize=base.autonomous=base.inertial_assist=false;
    base.frequency_hz=c.frequency_hz;base.amplitude_us=c.amplitude_us;base.twist_us=c.twist_us;
    base.stroke_fraction=c.stroke_fraction;base.waveform_id=c.waveform_id;
    memcpy(base.phase_deg,c.phase_deg,sizeof base.phase_deg);
    if(!parameter_equal(&c,&base))return false;
    memset(&t,0,sizeof t);t.version=2;t.cfg=c;t.delay_s=delay;t.dwell_s=dwell;
    if(wave_field){strlcpy(t.wave_hash,wave,sizeof t.wave_hash);t.wave_dt_ms=replay.dt_ms;t.wave_count=replay.count;}
    t.rest_lo=lo;t.rest_hi=hi;t.load_lo=floor_v;t.sag=sag;t.imbalance=imb;
    t.boot=navigation_board_boot_id();t.revision=m.parameter_revision;
    strlcpy(t.group,group,sizeof t.group);strlcpy(t.charge,charge,sizeof t.charge);
    strlcpy(t.recipe,hash,sizeof t.recipe);t.armed=esp_timer_get_time()/1000;
    set_state(DELAY);
    if(persist()!=ESP_OK){available=false;terminal(FAILED,"journal_arm");dirty=false;return false;}
    control_invalidate_locked();return true;
}
static esp_err_t http_handler(httpd_req_t *r){
    bool ok=true;cJSON *o=NULL;
    if(r->method==HTTP_POST){
        char type[64]={0};httpd_req_get_hdr_value_str(r,"Content-Type",type,sizeof type);
        if(strncmp(type,"application/json",16)||(type[16]&&type[16]!=';'))
            return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"application/json required");
        size_t n=r->content_len;if(!n||n>7000)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid length");
        char *buf=malloc(n+1);if(!buf)return ESP_ERR_NO_MEM;
        size_t at=0;while(at<n){int k=httpd_req_recv(r,buf+at,n-at);if(k<=0){free(buf);return ESP_FAIL;}at+=k;}
        buf[n]=0;o=cJSON_ParseWithOpts(buf,NULL,true);free(buf);
        if(!cJSON_IsObject(o)||!keys_unique(o)){cJSON_Delete(o);return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid object");}
    }
    if(!servo_control_enter()){cJSON_Delete(o);return ESP_ERR_INVALID_STATE;}
    if(o)ok=handle(o);
    ticket_t snap=t;bool durable=!dirty&&available;
    servo_control_leave();cJSON_Delete(o);o=cJSON_CreateObject();
    char dev[13];navigation_device_id(dev);
    cJSON_AddStringToObject(o,"protocol","fin_bench_offline_v1");
    cJSON_AddStringToObject(o,"device_id",dev);cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddStringToObject(o,"state",names[snap.state]);cJSON_AddBoolToObject(o,"durable",durable);
    cJSON_AddStringToObject(o,"group_id",snap.group);cJSON_AddStringToObject(o,"charge_id",snap.charge);
    cJSON_AddStringToObject(o,"recipe_sha256",snap.recipe);cJSON_AddStringToObject(o,"reason",snap.reason);
    if(snap.wave_hash[0])cJSON_AddStringToObject(o,"wave_sha256",snap.wave_hash);
#define NUM(k,v) cJSON_AddNumberToObject(o,k,(double)(v))
    NUM("trial_boot",snap.boot);NUM("session",snap.session);NUM("revision",snap.revision);
    NUM("armed_ms",snap.armed);NUM("start_ms",snap.started);NUM("start_ack_ms",snap.ack);NUM("stop_ack_ms",snap.stopped);
    NUM("dwell_s",snap.dwell_s);NUM("delay_s",snap.delay_s);NUM("load_samples",snap.n);
    NUM("pre_v",snap.pre);NUM("post_v",snap.post);NUM("load_min_v",snap.n?snap.min_v:NAN);
    NUM("load_mean_v",snap.n?snap.sum/snap.n:NAN);NUM("load_end_v",snap.end_load);
    cJSON *marks=cJSON_AddArrayToObject(o,"marker_us");
    for(int i=0;i<3;i++)cJSON_AddItemToArray(marks,cJSON_CreateNumber((double)snap.marks[i]));
    cJSON_AddItemToObject(o,"pre_cell_v",cJSON_CreateFloatArray(snap.pre_cell,2));
    cJSON_AddItemToObject(o,"load_min_cell_v",snap.n?cJSON_CreateFloatArray(snap.min_cell,2):cJSON_CreateNull());
    cJSON_AddItemToObject(o,"post_cell_v",cJSON_CreateFloatArray(snap.post_cell,2));
    cJSON_AddItemToObject(o,"bus_min_v",cJSON_CreateFloatArray(snap.rail_min,5));
    cJSON *bus=cJSON_AddArrayToObject(o,"bus_mean_v");
    for(unsigned i=0;i<5;i++)cJSON_AddItemToArray(bus,cJSON_CreateNumber(snap.rail_n[i]?snap.rail_sum[i]/snap.rail_n[i]:0));
    cJSON *trace=cJSON_AddArrayToObject(o,"pack_trace");
    for(unsigned i=0;i<snap.dwell_s&&i<180;i++){
        unsigned count=snap.trace[i].count;double row[4]={i,count,snap.trace[i].min_mv*.001,count?snap.trace[i].sum_mv*.001/count:0};
        cJSON_AddItemToArray(trace,cJSON_CreateDoubleArray(row,4));
    }
    if(snap.version)cJSON_AddItemToObject(o,"config",parameter_encode(&snap.cfg));
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return ESP_ERR_NO_MEM;
    if(!ok)httpd_resp_set_status(r,"409 Conflict");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");httpd_resp_set_type(r,"application/json");
    esp_err_t e=httpd_resp_sendstr(r,body);cJSON_free(body);return e;
}
static esp_err_t json_response(httpd_req_t *r,cJSON *o,bool ok){
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return ESP_ERR_NO_MEM;
    if(!ok)httpd_resp_set_status(r,"409 Conflict");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");httpd_resp_set_type(r,"application/json");
    esp_err_t e=httpd_resp_sendstr(r,body);cJSON_free(body);return e;
}
static cJSON *wave_status(void){
    cJSON *o=cJSON_CreateObject();char id[13];navigation_device_id(id);
    servo_test_snapshot_t s;servo_test_get(&s);
    cJSON_AddStringToObject(o,"protocol","fin_bench_wave_v1");cJSON_AddStringToObject(o,"device_id",id);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    cJSON_AddStringToObject(o,"charge_id",replay.charge);cJSON_AddStringToObject(o,"wave_sha256",replay.hash);
    cJSON_AddNumberToObject(o,"dt_ms",s.pwm_frequency_hz?1000U/s.pwm_frequency_hz:0);
    cJSON_AddNumberToObject(o,"count",replay.count);cJSON_AddNumberToObject(o,"received",replay.received);
    cJSON_AddBoolToObject(o,"sealed",replay.sealed);return o;
}
static esp_err_t wave_http(httpd_req_t *r){
    cJSON *input=NULL;
    if(r->method==HTTP_POST){
        char type[64]={0};httpd_req_get_hdr_value_str(r,"Content-Type",type,sizeof type);
        if(strncmp(type,"application/json",16)||(type[16]&&type[16]!=';')||!r->content_len||r->content_len>7000)
            return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid JSON body");
        size_t n=r->content_len,at=0;char *buf=malloc(n+1);if(!buf)return ESP_ERR_NO_MEM;
        while(at<n){int k=httpd_req_recv(r,buf+at,n-at);if(k<=0){free(buf);return ESP_FAIL;}at+=(size_t)k;}buf[n]=0;
        input=cJSON_ParseWithOpts(buf,NULL,true);free(buf);
        if(!cJSON_IsObject(input)||!keys_unique(input)){cJSON_Delete(input);return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid object");}
    }
    if(!servo_control_enter()){cJSON_Delete(input);return ESP_ERR_INVALID_STATE;}
    bool ok=!input||wave_handle(input);cJSON *out=wave_status();servo_control_leave();cJSON_Delete(input);
    return json_response(r,out,ok);
}
static void trace_value(cJSON *row,double value,bool valid){
    cJSON_AddItemToArray(row,valid&&isfinite(value)?cJSON_CreateNumber(value):cJSON_CreateNull());
}
static esp_err_t trace_http(httpd_req_t *r){
    char query[100],a[20],b[20],*end;unsigned long offset,count;
    if(httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK||httpd_query_key_value(query,"offset",a,sizeof a)!=ESP_OK||
       httpd_query_key_value(query,"count",b,sizeof b)!=ESP_OK)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"offset and count required");
    if(!*a||!*b||strspn(a,"0123456789")!=strlen(a)||strspn(b,"0123456789")!=strlen(b))return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"unsigned indices required");
    offset=strtoul(a,&end,10);if(*end||offset>36001)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"offset invalid");
    count=strtoul(b,&end,10);if(*end||!count||count>64)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"count invalid");
    replay_sample_t *rows=malloc(count*sizeof(*rows));if(!rows)return ESP_ERR_NO_MEM;
    if(!servo_control_enter()){free(rows);return ESP_ERR_INVALID_STATE;}
    bool present=t.wave_hash[0]&&replay.trace&&!strcmp(t.wave_hash,replay.hash)&&!strcmp(t.charge,replay.charge);
    bool ok=(t.state==COMPLETE||t.state==FAILED||t.state==ARCHIVED)&&offset<=replay.total;
    unsigned n=ok&&present?(unsigned)fmin((double)count,replay.total-offset):0;
    if(n)memcpy(rows,replay.trace+offset,n*sizeof(*rows));
    cJSON *out=wave_status();
    /* Replace the status keys rather than emitting ambiguous duplicate JSON keys. */
    cJSON_ReplaceItemInObject(out,"charge_id",cJSON_CreateString(t.charge));
    cJSON_ReplaceItemInObject(out,"wave_sha256",cJSON_CreateString(t.wave_hash));
    cJSON_AddBoolToObject(out,"available",present);cJSON_AddNumberToObject(out,"total",present?replay.total:0);
    cJSON_AddNumberToObject(out,"drop_count",replay.drops);cJSON_AddNumberToObject(out,"offset",offset);
    cJSON_AddNumberToObject(out,"first_us",replay.first_us);
    servo_control_leave();
    const char *columns[]={"frame_index","time_us","s0_us","s1_us","s2_us","s3_us","s4_us",
        "battery_sample_ms","pack_v","cell0_v","cell1_v","battery_valid",
        "s0_sample_ms","s0_bus_v","s0_current_a","s0_valid","s1_sample_ms","s1_bus_v","s1_current_a","s1_valid",
        "s2_sample_ms","s2_bus_v","s2_current_a","s2_valid","s3_sample_ms","s3_bus_v","s3_current_a","s3_valid",
        "s4_sample_ms","s4_bus_v","s4_current_a","s4_valid"};
    cJSON_AddItemToObject(out,"columns",cJSON_CreateStringArray(columns,32));cJSON *array=cJSON_AddArrayToObject(out,"rows");
    for(unsigned i=0;i<n;i++){
        const replay_sample_t *s=&rows[i];cJSON *row=cJSON_CreateArray();cJSON_AddItemToArray(array,row);
        trace_value(row,s->index,true);trace_value(row,(double)s->us,true);
        for(unsigned j=0;j<5;j++)trace_value(row,s->pwm[j],true);
        bool valid=(s->valid_mask&1)!=0;trace_value(row,(double)s->battery_ms,true);trace_value(row,s->pack,valid);
        trace_value(row,s->cell[0],valid);trace_value(row,s->cell[1],valid);trace_value(row,valid?1:0,true);
        for(unsigned j=0;j<5;j++){valid=(s->valid_mask&(2u<<j))!=0;trace_value(row,(double)s->rail_ms[j],true);
            trace_value(row,s->bus[j],valid);trace_value(row,s->current[j],valid);trace_value(row,valid?1:0,true);}
    }
    free(rows);return json_response(r,out,ok);
}
esp_err_t fin_bench_register(httpd_handle_t server){
    esp_err_t batch_err=fin_batch_register(server);if(batch_err!=ESP_OK)return batch_err;
    if(nvs_open("fin_bench_v1",NVS_READWRITE,&nv)!=ESP_OK)return ESP_FAIL;
    replay_clear();size_t n=sizeof t;esp_err_t e=nvs_get_blob(nv,"ticket",&t,&n);
    size_t old_size=(offsetof(ticket_t,wave_hash)+_Alignof(ticket_t)-1)/_Alignof(ticket_t)*_Alignof(ticket_t);
    if(e!=ESP_ERR_NVS_NOT_FOUND){
        if(e!=ESP_OK||t.state>ARCHIVED)return ESP_FAIL;
        if(n==old_size&&t.version==1){memset((char *)&t+offsetof(ticket_t,wave_hash),0,sizeof t - offsetof(ticket_t,wave_hash));t.version=2;}
        else if(n!=sizeof t||t.version!=2)return ESP_FAIL;
    }
    if(is_live(t.state)){terminal(FAILED,"reboot_no_resume");if(persist()!=ESP_OK)return ESP_FAIL;dirty=false;}
    if(xTaskCreate(worker,"fin_bench",8192,NULL,4,NULL)!=pdPASS)return ESP_ERR_NO_MEM;
    available=true;
    httpd_uri_t get={.uri="/api/fin-bench",.method=HTTP_GET,.handler=http_handler};
    httpd_uri_t post={.uri="/api/fin-bench",.method=HTTP_POST,.handler=http_handler};
    httpd_uri_t routes[]={get,post,{.uri="/api/fin-bench-wave",.method=HTTP_GET,.handler=wave_http},
        {.uri="/api/fin-bench-wave",.method=HTTP_POST,.handler=wave_http},
        {.uri="/api/fin-bench-trace",.method=HTTP_GET,.handler=trace_http}};
    for(unsigned i=0;i<sizeof routes/sizeof routes[0];i++){e=httpd_register_uri_handler(server,&routes[i]);if(e!=ESP_OK)return e;}
    return ESP_OK;
}
