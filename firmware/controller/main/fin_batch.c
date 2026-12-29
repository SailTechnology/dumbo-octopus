/* A55 external-supply batch. All motion hooks run under the servo mutex.
 * PSRAM is volatile: NVS records ownership/outcome, never an auto-resume request.
 * PWM timestamps mean successful LEDC writes, not measured shaft positions. */
#include "fin_batch.h"
#include "fin_bench.h"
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
#include "mbedtls/sha256.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

#define B_GROUPS 96U
#define B_FRAMES 160000U
#define B_POWER 24032U
#define B_EVENTS 2048U
#define B_IMU 90000U
#define B_IMU_INTERVAL_US 20000ULL
#define B_IMU_LONG_INTERVAL_US 30000ULL
#define B_MAX_US 2400000000ULL
#define B_GAP_US 10000000ULL
enum {B_EMPTY,B_LOADING,B_READY,B_DELAY,B_STARTING,B_RUN,B_GAP,B_DONE,B_FAILED,B_ARCHIVED};
static const char *const b_names[]={"empty","loading","ready","delay","starting","running","gap","complete","failed","archived"};
enum {BE_ARM=1,BE_START,BE_WINDOW_START,BE_CYCLE,BE_WINDOW_END,BE_FEATHER,BE_OFF,BE_MARK,BE_DONE,BE_FAIL};
typedef struct {
    uint32_t offset,count,condition,begin_us,end_us,period_us,activation_us;
    uint64_t start_us,stop_us;
    uint32_t written;
    uint8_t cycle,flags;
} b_group_t;
typedef struct {uint64_t us;uint32_t kind,group,value,target_us;} b_event_t;
typedef struct {
    uint64_t us,adc_ms,rail_ms[5];
    float pack,cell[2],bus[5],current[5];
    uint32_t valid;
} b_power_t;
typedef struct {
    uint32_t us;
    int16_t rpy_cdeg[3],gyro_ddeg_s[3],accel_mm_s2[3];
} b_imu_t;
typedef struct {
    uint32_t version,state,boot,completed;
    char run[33],manifest[65],wave[65],reason[64];
} b_journal_t;
static b_journal_t bj;
static struct {
    uint16_t *wave;
    uint32_t *frame_us;
    b_power_t *power;
    b_event_t *events;
    b_imu_t *imu;
    b_group_t groups[B_GROUPS];
    uint64_t marks[B_GROUPS+2],armed_us,stop_us,last_guard,last_power;
    uint32_t dt,count,received,ngroups,loaded,current,frames,npower,nevents,delay_s,nimu,imu_dropped;
    uint32_t revision,session,drops,imu_interval_us;
    uint64_t last_imu;
    float lo,hi;
    motion_config_t cfg;
    bool sealed,dirty,available;
} b;
static nvs_handle_t b_nv;
static bool b_live;
#ifdef FIN_BATCH_HOST_TEST
static bool b_alloc_fail;
#endif
static void *b_alloc(size_t n,size_t size){
#ifdef ESP_PLATFORM
    return heap_caps_calloc(n,size,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
#else
    if(b_alloc_fail)return NULL;
    return calloc(n,size);
#endif
}
bool fin_batch_live(void){return __atomic_load_n(&b_live,__ATOMIC_ACQUIRE);}
static bool b_is_live(unsigned s){return s>=B_DELAY&&s<=B_GAP;}
static void b_state(unsigned s){bj.state=s;__atomic_store_n(&b_live,b_is_live(s),__ATOMIC_RELEASE);}
static void b_free(void){free(b.wave);free(b.frame_us);free(b.power);free(b.events);free(b.imu);memset(&b,0,sizeof b);}
static int16_t b_i16(double value,double scale){
    if(!isfinite(value))return 0;
    double scaled=value*scale;
    if(scaled>32767)return 32767;
    if(scaled<-32768)return -32768;
    return (int16_t)lrint(scaled);
}
void fin_batch_imu(uint64_t us,const navigation_snapshot_t *nav){
    if(!fin_batch_live()||!b.imu||!nav||!nav->sensor_ready)return;
    uint64_t now_ms=us/1000;
    if(!nav->updated_ms||now_ms<nav->updated_ms||now_ms-nav->updated_ms>100)return;
    if(b.last_imu&&us-b.last_imu<b.imu_interval_us)return;
    b.last_imu=us;
    if(b.nimu>=B_IMU){++b.imu_dropped;return;}
    b_imu_t *row=&b.imu[b.nimu++];row->us=us>=b.armed_us?(uint32_t)(us-b.armed_us):0;
    for(unsigned i=0;i<3;i++){
        row->rpy_cdeg[i]=b_i16(nav->euler_deg[i],100.);
        row->gyro_ddeg_s[i]=b_i16(nav->gyro_rps[i]*57.29577951308232,10.);
        row->accel_mm_s2[i]=b_i16(nav->accel_mps2[i],1000.);
    }
}
static bool b_event(unsigned kind,uint64_t us,unsigned value,unsigned target){
    if(!b.events||b.nevents>=B_EVENTS)return false;
    b.events[b.nevents++]=(b_event_t){us,kind,b.current+1,value,target};return true;
}
static esp_err_t b_save(void){
    esp_err_t e=nvs_set_blob(b_nv,"ticket",&bj,sizeof bj);
    return e==ESP_OK?nvs_commit(b_nv):e;
}
static void b_fail(const char *why){
    (void)b_event(BE_FAIL,esp_timer_get_time(),0,0);
    b_state(B_FAILED);strlcpy(bj.reason,why,sizeof bj.reason);b.dirty=true;
}
static bool b_power_ok(const power_snapshot_t *p,uint64_t now,const servo_group_snapshot_t *g){
    if(g->protection.latched)return false;
    if(!g->protection.enabled)return true;
    if(!g->external_supply_mode||
       !p->samples||!p->adc_valid[0]||!p->battery_input_present||now<p->updated_ms||
       now-p->updated_ms>500||!isfinite(p->pack_v)||p->pack_v<b.lo||p->pack_v>b.hi)return false;
    for(unsigned j=0;j<5;j++){
        const power_channel_t *v=&p->channels[j];
        if(v->error!=ESP_OK||now<v->updated_ms||now-v->updated_ms>(g->enabled?800:1300)||
           !isfinite(v->bus_v)||!isfinite(v->current_a)||v->bus_v<b.lo||v->bus_v>b.hi)return false;
    }
    return true;
}
static bool b_power_log(uint64_t us,const power_snapshot_t *p){
    if(b.npower&&us-b.last_power<100000)return true;
    if(b.npower>=B_POWER)return false;
    b_power_t *v=&b.power[b.npower++];v->us=us;v->adc_ms=p->updated_ms;v->pack=p->pack_v;
    v->cell[0]=p->midpoint_v;v->cell[1]=p->upper_cell_v;
    uint64_t now=us/1000;
    if(p->samples&&p->adc_valid[0]&&p->battery_input_present&&now>=p->updated_ms&&now-p->updated_ms<=500&&isfinite(v->pack))v->valid|=1;
    if(p->adc_valid[1]&&p->midpoint_connected&&isfinite(v->cell[0])&&isfinite(v->cell[1]))v->valid|=2;
    for(unsigned j=0;j<5;j++){
        const power_channel_t *ch=&p->channels[j];v->rail_ms[j]=ch->updated_ms;v->bus[j]=ch->bus_v;v->current[j]=ch->current_a;
        if(ch->error==ESP_OK&&now>=ch->updated_ms&&now-ch->updated_ms<=power_monitor_current_max_age_ms(p)&&isfinite(ch->bus_v)&&isfinite(ch->current_a))v->valid|=4u<<j;
    }
    b.last_power=us;return true;
}
bool fin_batch_replay_enabled(void){return bj.state==B_STARTING||bj.state==B_RUN;}
bool fin_batch_written(uint32_t index,uint64_t us,const power_snapshot_t *p){
    if(!fin_batch_replay_enabled()||!b.sealed||!p||b.current>=b.ngroups)return false;
    b_group_t *g=&b.groups[b.current];
    if(index!=g->written||index>=g->count||b.frames!=g->offset+index||us<b.armed_us||us-b.armed_us>B_MAX_US)return false;
    b.frame_us[b.frames++]=(uint32_t)(us-b.armed_us);g->written++;
    uint32_t nominal=index*b.dt*1000;
    if(!(g->flags&1)&&nominal>=g->begin_us){g->flags|=1;if(!b_event(BE_WINDOW_START,us,index,g->begin_us))return false;}
    if(g->activation_us&&!(g->flags&2)&&nominal>=g->activation_us){g->flags|=2;if(!b_event(BE_FEATHER,us,index,g->activation_us))return false;}
    if(g->period_us)while(g->cycle<=5&&nominal>=g->begin_us+(uint64_t)g->cycle*g->period_us){
        if(!b_event(BE_CYCLE,us,g->cycle,g->begin_us+g->cycle*g->period_us))return false;
        ++g->cycle;
    }
    if(!(g->flags&4)&&nominal>=g->end_us){g->flags|=4;if(!b_event(BE_WINDOW_END,us,index,g->end_us))return false;}
    return true;
}
bool fin_batch_started(uint64_t us,const power_snapshot_t *p){
    if(bj.state!=B_STARTING||b.current>=b.ngroups)return false;
    b_group_t *g=&b.groups[b.current];if(g->written)return false;
    g->start_us=us;
    return b_event(BE_START,us,0,0)&&fin_batch_written(0,us,p);
}
int fin_batch_next(uint64_t us,uint16_t pwm[5],uint32_t *index){
    if(bj.state!=B_RUN||!b.sealed)return -1;
    b_group_t *g=&b.groups[b.current];if(g->written==g->count)return 0;
    int result=fin_bench_replay_index(g->start_us,us,b.dt,g->count,g->written-1,index);
    if(result<0){b.drops++;return -1;}
    if(result)memcpy(pwm,b.wave+5*(g->offset+*index),5*sizeof(uint16_t));
    return result;
}
void fin_batch_stopped(const char *reason,bool ok){
    if(!fin_batch_live())return;
    uint64_t us=esp_timer_get_time();
    if(ok&&bj.state==B_RUN&&!strcmp(reason,"batch_group_complete")){
        b.groups[b.current].stop_us=b.stop_us=us;bj.completed=b.current+1;
        if(!b_event(BE_OFF,us,b.groups[b.current].written,0)){b_fail("event_capacity");return;}
        b_state(B_GAP);b.dirty=true;return;
    }
    b_fail(ok?reason:"batch_stop_driver_error");
}
const char *fin_batch_guard(uint64_t now,const power_snapshot_t *p,
    const servo_group_snapshot_t *g,const motion_snapshot_t *m){
    if(!fin_batch_live())return NULL;
    uint64_t us=esp_timer_get_time();
    if(us<b.armed_us||us-b.armed_us>B_MAX_US)return "batch_deadline";
    if(b.last_guard&&now-b.last_guard>200)return "batch_scheduler_gap";
    b.last_guard=now;
    if(!b_power_ok(p,now,g))return "batch_supply_or_protection";
    if(!b_power_log(us,p))return "batch_power_log_full";
    if(m->parameter_revision!=b.revision)return "batch_parameters_changed";
    servo_test_snapshot_t s;servo_test_get(&s);
    if(!s.pwm_frequency_hz||1000U/s.pwm_frequency_hz!=b.dt)return "batch_carrier_changed";
    if(bj.state!=B_RUN)return g->enabled||m->active?"batch_foreign_output":NULL;
    if(!g->enabled||!m->active||m->session_id!=b.session||m->saturated||m->pool_sample_ms)return "batch_motion_changed";
    b_group_t *slot=&b.groups[b.current];
    if(slot->written==slot->count)return "batch_group_complete";
    if(us>=slot->start_us+((uint64_t)slot->count+1)*b.dt*1000)return "batch_wave_incomplete";
    return NULL;
}
static void b_start_group(void){
    motion_snapshot_t m;servo_motion_get(&m);servo_group_snapshot_t g;servo_group_get(&g);
    status_led_test_snapshot_t led;status_led_test_get(&led);
    if(!servo_installation_idle()||m.parameter_revision!=b.revision||pool_sample_live()||ota_update_is_busy()||led.active){b_fail("batch_prestart_gate");return;}
    b_state(B_STARTING);
    esp_err_t e=servo_motion_start(&b.cfg);servo_motion_get(&m);servo_group_get(&g);
    if(e!=ESP_OK||bj.state!=B_STARTING||!g.enabled||!m.active||!parameter_equal(&m.config,&b.cfg)||!b.groups[b.current].written){
        servo_test_stop("batch_start_readback");b_fail("batch_start_readback");return;
    }
    b.revision=m.parameter_revision;b.session=m.session_id;b_state(B_RUN);
}
void fin_batch_step(void){
    if(!b.available||!servo_control_enter())return;
    uint64_t us=esp_timer_get_time();
    if(fin_batch_live()){
        power_snapshot_t p;power_monitor_get(&p);servo_group_snapshot_t g;servo_group_get(&g);motion_snapshot_t m;servo_motion_get(&m);
        const char *why=fin_batch_guard(us/1000,&p,&g,&m);
        if(why)servo_test_stop(why);
        else if(bj.state==B_DELAY&&us>=b.armed_us+(uint64_t)b.delay_s*1000000){
            if(!b.marks[0]||!b.marks[1])b_fail("initial_markers_missing");else b_start_group();
        }else if(bj.state==B_GAP&&us>=b.stop_us+B_GAP_US){
            if(!b.marks[b.current+2])b_fail("group_marker_missing");
            else if(b.current+1==b.ngroups){
                if(!b_event(BE_DONE,us,b.frames,0))b_fail("event_capacity");
                else {b_state(B_DONE);strlcpy(bj.reason,"all_groups_pwm_off",sizeof bj.reason);b.dirty=true;}
            }else{b.current++;b_start_group();}
        }
    }
    if(b.dirty){
        servo_group_snapshot_t g;servo_group_get(&g);
        if(!g.enabled){b.dirty=false;if(b_save()!=ESP_OK){b_fail("batch_journal_write");b.available=false;b.dirty=false;}}
    }
    servo_control_leave();
}
/* 2 prelude edges and one edge inside EVERY confirmed PWM-off interval.
 * The variable offset fingerprints edge order; timestamps come from LED ACKs.
 * A photodiode/marker must be captured on the FORCE clock; Wi-Fi is not sync. */
static uint64_t b_mark_due(unsigned i){
    if(i<2)return b.armed_us+(i?6000000:2000000);
    unsigned tag=(unsigned)strtoul(bj.run+30,NULL,16);
    return b.groups[i-2].stop_us+6000000+100000*((tag+7*i)%16);
}
int fin_batch_light(uint8_t rgb[3],uint8_t peak,char token[33]){
    if(!fin_batch_live()||!servo_control_enter())return -1;
    uint64_t us=esp_timer_get_time();int edge=-1;
    if(bj.state==B_DELAY)for(unsigned i=0;i<2;i++){uint64_t due=b_mark_due(i);if(us>=due&&us<due+400000)edge=(int)i;}
    if(bj.state==B_GAP){unsigned i=b.current+2;uint64_t due=b_mark_due(i);if(us>=due&&us<due+400000)edge=(int)i;}
    rgb[0]=edge>=0?peak:0;rgb[1]=rgb[2]=0;
    strlcpy(token,bj.run,33);servo_control_leave();return edge;
}
void fin_batch_light_sent(int i,const char *token,uint64_t us){
    if(!servo_control_enter())return;
    if(fin_batch_live()&&i>=0&&(unsigned)i<b.ngroups+2&&!strcmp(token,bj.run)&&!b.marks[i]){
        b.marks[i]=us;if(!b_event(BE_MARK,us,(unsigned)i,0))servo_test_stop("batch_event_log_full");
    }
    servo_control_leave();
}
static const char *b_str(const cJSON *o,const char *key){return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,key));}
static double b_num(const cJSON *o,const char *key){cJSON *v=cJSON_GetObjectItemCaseSensitive(o,key);return cJSON_IsNumber(v)?v->valuedouble:NAN;}
static bool b_uint(double n,unsigned lo,unsigned hi){return isfinite(n)&&n==floor(n)&&n>=lo&&n<=hi;}
static bool b_hex(const char *s,size_t n){return s&&strlen(s)==n&&strspn(s,"0123456789abcdef")==n;}
static bool b_unique(const cJSON *o){
    for(const cJSON *v=o->child;v;v=v->next){
        if(cJSON_IsObject(o))for(const cJSON *p=o->child;p!=v;p=p->next)if(!strcmp(p->string,v->string))return false;
        if((cJSON_IsArray(v)||cJSON_IsObject(v))&&!b_unique(v))return false;
    }return true;
}
static bool b_bounds(void){
    if(b.loaded!=b.ngroups||b.received!=b.count)return false;
    unsigned used=0;for(unsigned j=0;j<4;j++)used|=1u<<b.cfg.channel[j];
    uint32_t expected=0;
    for(unsigned k=0;k<b.ngroups;k++){
        b_group_t *g=&b.groups[k];if(g->offset!=expected)return false;expected+=g->count;
        for(unsigned i=0;i<g->count;i++)for(unsigned j=0;j<5;j++){
            unsigned v=b.wave[5*(g->offset+i)+j];long center=lroundf(b.cfg.center_us[j]+b.cfg.trim_us[j]);
            if(v>4096||v>=b.dt*1000||v<b.cfg.min_us[j]||v>b.cfg.max_us[j])return false;
            if((!i||i==g->count-1||!(used&(1u<<j)))&&(long)v!=center)return false;
        }
    }
    if(expected!=b.count)return false;
    for(unsigned j=0;j<4;j++)for(unsigned i=0;i<b.count;i++){
        unsigned c=b.cfg.channel[j];if(fabsf(b.wave[5*i+c]-b.cfg.center_us[c]-b.cfg.trim_us[c])>b.cfg.pwm_half_span_us[j])return false;
    }
    return true;
}
static bool b_handle(cJSON *o){
    control_snapshot_t ctrl;control_get(&ctrl);motion_snapshot_t m;servo_motion_get(&m);
    servo_group_snapshot_t g;servo_group_get(&g);servo_test_snapshot_t s;servo_test_get(&s);
    char dev[13];navigation_device_id(dev);const char *op=b_str(o,"action"),*id=b_str(o,"device_id"),*run=b_str(o,"run_id");
    if(!b.available||b.dirty||!op||!id||strcmp(id,dev)||b_num(o,"boot_id")!=navigation_board_boot_id()||
       b_num(o,"expected_revision")!=ctrl.revision||!b_hex(run,32))return false;
    if(!strcmp(op,"archive")){
        if((bj.state!=B_DONE&&bj.state!=B_FAILED&&bj.state!=B_READY&&bj.state!=B_LOADING)||strcmp(run,bj.run)||!servo_installation_idle())return false;
        unsigned prev=bj.state;b_state(B_ARCHIVED);if(b_save()!=ESP_OK){b_state(prev);return false;}
        b_free();b.available=true;
        control_invalidate_locked();return true;
    }
    if(fin_bench_live()||!ctrl.ready||ctrl.locked_out||!servo_installation_idle()||control_service_pending()||
       pool_sample_live()||ota_update_is_busy()||!s.pwm_frequency_hz)return false;
    if(!strcmp(op,"begin")){
        const char *manifest=b_str(o,"manifest_sha256"),*wave=b_str(o,"wave_sha256");
        double n=b_num(o,"count"),groups=b_num(o,"groups"),dt=b_num(o,"dt_ms");
        if((bj.state!=B_EMPTY&&bj.state!=B_ARCHIVED)||!strcmp(run,bj.run)||!b_hex(manifest,64)||!b_hex(wave,64)||
           !b_uint(n,2,B_FRAMES)||!b_uint(groups,1,B_GROUPS)||dt!=1000U/s.pwm_frequency_hz||(dt!=5&&dt!=10&&dt!=20))return false;
        motion_config_t cfg=m.config;cfg.stabilize=cfg.autonomous=cfg.inertial_assist=false;cfg.amplitude_us=cfg.twist_us=0;
        if(!motion_config_valid(&cfg))return false;
        uint16_t *w=b_alloc((size_t)n,10);uint32_t *f=b_alloc((size_t)n,4);
        b_power_t *p=b_alloc(B_POWER,sizeof *p);b_event_t *e=b_alloc(B_EVENTS,sizeof *e);b_imu_t *u=b_alloc(B_IMU,sizeof *u);
        if(!w||!f||!p||!e||!u){free(w);free(f);free(p);free(e);free(u);return false;}
        b_free();b.available=true;b.wave=w;b.frame_us=f;b.power=p;b.events=e;b.imu=u;b.cfg=cfg;b.revision=m.parameter_revision;
        b.count=(unsigned)n;b.ngroups=(unsigned)groups;b.dt=(unsigned)dt;
        memset(&bj,0,sizeof bj);bj.version=1;bj.boot=navigation_board_boot_id();
        strlcpy(bj.run,run,sizeof bj.run);strlcpy(bj.manifest,manifest,sizeof bj.manifest);strlcpy(bj.wave,wave,sizeof bj.wave);b_state(B_LOADING);
        control_invalidate_locked();return true;
    }
    if(strcmp(run,bj.run)||!b.wave||m.parameter_revision!=b.revision||b.dt!=1000U/s.pwm_frequency_hz)return false;
    if(!strcmp(op,"group")){
        double offset=b_num(o,"offset"),count=b_num(o,"count"),condition=b_num(o,"condition"),a=b_num(o,"begin_us"),z=b_num(o,"end_us"),period=b_num(o,"period_us"),act=b_num(o,"activation_us");
        if(bj.state!=B_LOADING||b.loaded>=b.ngroups||b_num(o,"index")!=b.loaded||!b_uint(offset,0,b.count)||
           !b_uint(count,2,12001)||offset+count>b.count||!b_uint(condition,0,9999)||!b_uint(a,0,60000000)||
           !b_uint(z,1,60000000)||a>=z||!b_uint(period,0,10000000)||!b_uint(act,0,60000000)||act>a||
           z+2000000>(count-1)*b.dt*1000||
           (period&&fabs(z-a-5*period)>5))return false;
        b.groups[b.loaded++]=(b_group_t){.offset=offset,.count=count,.condition=condition,.begin_us=a,.end_us=z,.period_us=period,.activation_us=act};
        control_invalidate_locked();return true;
    }
    if(!strcmp(op,"chunk")){
        cJSON *rows=cJSON_GetObjectItemCaseSensitive(o,"rows");int n=cJSON_GetArraySize(rows);
        if(bj.state!=B_LOADING||!cJSON_IsArray(rows)||n<1||n>64||b_num(o,"offset")!=b.received||b.received+(unsigned)n>b.count)return false;
        for(int i=0;i<n;i++){
            cJSON *row=cJSON_GetArrayItem(rows,i);if(!cJSON_IsArray(row)||cJSON_GetArraySize(row)!=5)return false;
            for(int j=0;j<5;j++){cJSON *v=cJSON_GetArrayItem(row,j);if(!cJSON_IsNumber(v)||!b_uint(v->valuedouble,0,4096)||v->valuedouble>=b.dt*1000)return false;}
        }
        for(int i=0;i<n;i++)for(int j=0;j<5;j++)b.wave[5*(b.received+i)+j]=(uint16_t)cJSON_GetArrayItem(cJSON_GetArrayItem(rows,i),j)->valuedouble;
        b.received+=(unsigned)n;control_invalidate_locked();return true;
    }
    if(!strcmp(op,"seal")){
        if(bj.state!=B_LOADING||!b_bounds())return false;
        unsigned char raw[32];char hex[65];if(mbedtls_sha256((unsigned char *)b.wave,b.count*10,raw,0))return false;
        for(unsigned i=0;i<32;i++)sprintf(hex+2*i,"%02x",raw[i]);
        if(strcmp(hex,bj.wave))return false;
        b.sealed=true;b_state(B_READY);control_invalidate_locked();return true;
    }
    if(!strcmp(op,"arm")){
        double delay=b_num(o,"delay_s"),lo=b_num(o,"supply_lo_v"),hi=b_num(o,"supply_hi_v");
        if(bj.state!=B_READY||!b.sealed||!b_uint(delay,10,300)||!isfinite(lo)||!isfinite(hi)||lo<3||hi>12||lo>=hi)return false;
        uint64_t planned_us=(uint64_t)(b.count-b.ngroups)*b.dt*1000+b.ngroups*B_GAP_US+(uint64_t)delay*1000000;
        if(planned_us>B_MAX_US-1000000)return false;
        b.lo=lo;b.hi=hi;power_snapshot_t p;power_monitor_get(&p);
        status_led_test_snapshot_t led;status_led_test_get(&led);
        if(!b_power_ok(&p,esp_timer_get_time()/1000,&g)||led.active)return false;
        /* Reserve timing margin before using 50 Hz; 30 ms also covers the hard deadline. */
        b.imu_interval_us=planned_us+30000000ULL<B_IMU*B_IMU_INTERVAL_US?
            B_IMU_INTERVAL_US:B_IMU_LONG_INTERVAL_US;
        b.delay_s=(unsigned)delay;b.armed_us=esp_timer_get_time();b.last_guard=b.armed_us/1000;
        b_state(B_DELAY);
        if(b_save()!=ESP_OK){b_fail("batch_arm_journal");b.available=false;b.dirty=false;return false;}
        if(!b_event(BE_ARM,b.armed_us,b.ngroups,0)){b_fail("event_capacity");return false;}
        control_invalidate_locked();return true;
    }
    return false;
}
static cJSON *b_status(void){
    cJSON *o=cJSON_CreateObject();char dev[13];navigation_device_id(dev);control_snapshot_t ctrl;control_get(&ctrl);
    servo_test_snapshot_t s;servo_test_get(&s);
    cJSON_AddStringToObject(o,"protocol","fin_batch_v1");cJSON_AddStringToObject(o,"device_id",dev);
    cJSON_AddStringToObject(o,"state",b_names[bj.state]);cJSON_AddStringToObject(o,"run_id",bj.run);
    cJSON_AddStringToObject(o,"manifest_sha256",bj.manifest);cJSON_AddStringToObject(o,"wave_sha256",bj.wave);
    cJSON_AddStringToObject(o,"reason",bj.reason);
#define BN(k,v) cJSON_AddNumberToObject(o,k,(double)(v))
    BN("boot_id",navigation_board_boot_id());BN("trial_boot",bj.boot);BN("control_revision",ctrl.revision);BN("parameter_revision",b.revision);
    BN("dt_ms",s.pwm_frequency_hz?1000U/s.pwm_frequency_hz:0);BN("count",b.count);BN("received",b.received);BN("groups",b.ngroups);
    BN("loaded_groups",b.loaded);BN("completed_groups",bj.completed);BN("frames",b.frames);BN("power_rows",b.npower);BN("event_rows",b.nevents);
    BN("drop_count",b.drops);BN("armed_us",b.armed_us);BN("delay_s",b.delay_s);BN("max_frames",B_FRAMES);BN("max_groups",B_GROUPS);
    BN("imu_rows",b.nimu);BN("imu_dropped",b.imu_dropped);
    BN("imu_rate_hz",1000000./(b.imu_interval_us?b.imu_interval_us:B_IMU_INTERVAL_US));
    BN("allocated_bytes",b.wave?b.count*14+B_POWER*sizeof(b_power_t)+B_EVENTS*sizeof(b_event_t)+B_IMU*sizeof(b_imu_t):0);
#ifdef ESP_PLATFORM
    BN("free_spiram_bytes",heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    BN("largest_spiram_block",heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
#endif
    cJSON_AddBoolToObject(o,"sealed",b.sealed);cJSON_AddBoolToObject(o,"durable",b.available&&!b.dirty);
    cJSON_AddBoolToObject(o,"trace_available",b.wave&&b.frame_us);cJSON_AddBoolToObject(o,"trace_survives_power_loss",false);
    if(!fin_batch_live()){
        cJSON *groups=cJSON_AddArrayToObject(o,"group_records");
        for(unsigned i=0;i<b.ngroups;i++){
            const b_group_t *g=&b.groups[i];double row[]={i+1,g->condition,g->offset,g->count,(double)g->start_us,(double)g->stop_us,g->written,g->begin_us,g->end_us,g->period_us,g->activation_us};
            cJSON_AddItemToArray(groups,cJSON_CreateDoubleArray(row,11));
        }
        cJSON *marks=cJSON_AddArrayToObject(o,"marker_us");for(unsigned i=0;i<b.ngroups+2;i++)cJSON_AddItemToArray(marks,cJSON_CreateNumber((double)b.marks[i]));
        if(b.wave)cJSON_AddItemToObject(o,"config",parameter_encode(&b.cfg));
    }
#undef BN
    return o;
}
static esp_err_t b_json(httpd_req_t *r,cJSON *o,bool ok){
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return ESP_ERR_NO_MEM;
    if(!ok)httpd_resp_set_status(r,"409 Conflict");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");httpd_resp_set_type(r,"application/json");
    esp_err_t e=httpd_resp_sendstr(r,body);cJSON_free(body);return e;
}
static esp_err_t b_http(httpd_req_t *r){
    cJSON *input=NULL;
    if(r->method==HTTP_POST){
        char type[64]={0};httpd_req_get_hdr_value_str(r,"Content-Type",type,sizeof type);
        if(strncmp(type,"application/json",16)||(type[16]&&type[16]!=';')||!r->content_len||r->content_len>7000)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid JSON body");
        size_t n=r->content_len,at=0;char *buf=malloc(n+1);if(!buf)return ESP_ERR_NO_MEM;
        while(at<n){int k=httpd_req_recv(r,buf+at,n-at);if(k<=0){free(buf);return ESP_FAIL;}at+=(size_t)k;}buf[n]=0;
        input=cJSON_ParseWithOpts(buf,NULL,true);free(buf);
        if(!cJSON_IsObject(input)||!b_unique(input)){cJSON_Delete(input);return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid object");}
    }
    if(!servo_control_enter()){cJSON_Delete(input);return ESP_ERR_INVALID_STATE;}
    bool ok=!input||b_handle(input);cJSON *out=b_status();servo_control_leave();cJSON_Delete(input);return b_json(r,out,ok);
}
static esp_err_t b_log_http(httpd_req_t *r){
    char q[140],a[16],c[16],kind[16];
    if(httpd_req_get_url_query_str(r,q,sizeof q)!=ESP_OK||httpd_query_key_value(q,"offset",a,sizeof a)!=ESP_OK||
       httpd_query_key_value(q,"count",c,sizeof c)!=ESP_OK||httpd_query_key_value(q,"kind",kind,sizeof kind)!=ESP_OK||
       !*a||!*c||strspn(a,"0123456789")!=strlen(a)||strspn(c,"0123456789")!=strlen(c))return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"kind/offset/count required");
    unsigned long off=strtoul(a,NULL,10),n=strtoul(c,NULL,10);
    if(off>B_FRAMES||!n||n>64)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid page");
    if(!servo_control_enter())return ESP_ERR_INVALID_STATE;
    unsigned total=!strcmp(kind,"frames")?b.frames:!strcmp(kind,"power")?b.npower:!strcmp(kind,"events")?b.nevents:
        !strcmp(kind,"imu")?b.nimu:UINT32_MAX;
    bool ok=!fin_batch_live()&&b.wave&&total!=UINT32_MAX&&off<=total;
    cJSON *o=cJSON_CreateObject();cJSON_AddStringToObject(o,"run_id",bj.run);cJSON_AddStringToObject(o,"wave_sha256",bj.wave);
    cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());cJSON_AddNumberToObject(o,"offset",off);cJSON_AddNumberToObject(o,"total",ok?total:0);
    cJSON *rows=cJSON_AddArrayToObject(o,"rows");
    if(ok)for(unsigned i=(unsigned)off;i<total&&i<off+n;i++){
        double v[32];unsigned size=0;
        if(!strcmp(kind,"frames")){
            v[size++]=i;v[size++]=(double)(b.armed_us+b.frame_us[i]);for(unsigned j=0;j<5;j++)v[size++]=b.wave[5*i+j];
        }else if(!strcmp(kind,"events")){
            const b_event_t *e=&b.events[i];v[size++]=(double)e->us;v[size++]=e->kind;v[size++]=e->group;v[size++]=e->value;v[size++]=e->target_us;
        }else if(!strcmp(kind,"imu")){
            const b_imu_t *u=&b.imu[i];v[size++]=u->us;
            for(unsigned j=0;j<3;j++)v[size++]=u->rpy_cdeg[j];
            for(unsigned j=0;j<3;j++)v[size++]=u->gyro_ddeg_s[j];
            for(unsigned j=0;j<3;j++)v[size++]=u->accel_mm_s2[j];
        }else{
            const b_power_t *p=&b.power[i];v[size++]=(double)p->us;v[size++]=(double)p->adc_ms;v[size++]=p->pack;
            v[size++]=p->cell[0];v[size++]=p->cell[1];v[size++]=p->valid;
            for(unsigned j=0;j<5;j++){v[size++]=(double)p->rail_ms[j];v[size++]=p->bus[j];v[size++]=p->current[j];}
        }
        cJSON_AddItemToArray(rows,cJSON_CreateDoubleArray(v,(int)size));
    }
    servo_control_leave();return b_json(r,o,ok);
}
esp_err_t fin_batch_register(httpd_handle_t server){
    b_free();memset(&bj,0,sizeof bj);b_state(B_EMPTY);
    if(nvs_open("fin_batch_v1",NVS_READWRITE,&b_nv)!=ESP_OK)return ESP_FAIL;
    size_t n=sizeof bj;esp_err_t e=nvs_get_blob(b_nv,"ticket",&bj,&n);
    if(e!=ESP_ERR_NVS_NOT_FOUND&&(e!=ESP_OK||n!=sizeof bj||bj.version!=1||bj.state>B_ARCHIVED))return ESP_FAIL;
    if(b_is_live(bj.state)||bj.state==B_LOADING||bj.state==B_READY){b_state(B_FAILED);strlcpy(bj.reason,"reboot_no_resume_logs_lost",sizeof bj.reason);if(b_save()!=ESP_OK)return ESP_FAIL;}
    b.available=true;
    httpd_uri_t routes[]={{.uri="/api/fin-batch",.method=HTTP_GET,.handler=b_http},
        {.uri="/api/fin-batch",.method=HTTP_POST,.handler=b_http},
        {.uri="/api/fin-batch-log",.method=HTTP_GET,.handler=b_log_http}};
    for(unsigned i=0;i<sizeof routes/sizeof routes[0];i++){e=httpd_register_uri_handler(server,&routes[i]);if(e!=ESP_OK)return e;}
    return ESP_OK;
}
