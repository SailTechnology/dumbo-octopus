#include "pool_sample.h"
#include "task_storage.h"
#include "depth_sensor.h"
#include "status_led.h"
#include "status_led_policy.h"
#include "servo_test.h"
#include "ota_update.h"
#include "movement_log.h"
#include "nvs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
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
typedef struct {
    uint64_t board_us;
    uint32_t seq;
    int32_t pressure_pa, temp_centi_c;
    uint32_t raw_d1, raw_d2, reserved;
} ps_depth_t;
_Static_assert(sizeof(ps_depth_t)==32,"pool depth wire ABI");
#define DEPTH_ROWS (PS_DURATION_S*20u+2)
static ps_depth_t *depth_rows;
static uint32_t reference_pa;
static float density;
static bool reference_zeroed, sensor_only;
#define IMU_ROWS (PS_DURATION_S*848u+2)
static ps_imu_t *imu;
static ps_eye_t *adc;
static size_t adc_capacity;
static ps_run_t run;
static uint32_t epoch,revision,eye_boot;
static uint8_t last_counter[2];
static uint32_t last_eye_index[2], interval_over_4500[2][4];
typedef struct {uint64_t us;uint32_t count;int32_t error,channel,reg;char stage[28];} ps_io_fault_t;
static ps_io_fault_t eye_io[2];
static double freq[6];
/* This is an R8 GPIO receipt supplied by the GCS, not optical detection. */
static char beacon_device[13];
static uint32_t beacon_command;
static uint64_t beacon_phase_us;
static optical_calibration_t calibration[2];
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static bool active;
static SemaphoreHandle_t journal_mutex;
static bool arm_attempted,terminal_attempted,capture_ready;
static esp_err_t arm_error,terminal_error;

bool pool_sample_live(void){return __atomic_load_n(&active,__ATOMIC_ACQUIRE);}
void pool_sample_summary(ps_run_t *out) {
    portENTER_CRITICAL(&lock); *out=run; portEXIT_CRITICAL(&lock);
}
void pool_sample_led_applied(uint32_t id,ps_phase_t shown,uint64_t emitted_us) {
    portENTER_CRITICAL(&lock);ps_mark_led_start(&run,id,shown,emitted_us);portEXIT_CRITICAL(&lock);
}
static void sync_active(void){__atomic_store_n(&active,ps_live(run.phase),__ATOMIC_RELEASE);}
static bool finite_vector(const float *v,unsigned count){
    for(unsigned j=0;j<count;j++)if(!isfinite(v[j]))return false;
    return true;
}
ps_phase_t pool_sample_tick(uint64_t now,const char *stop_reason,uint64_t *remaining) {
    portENTER_CRITICAL(&lock);
    if(stop_reason)ps_freeze(&run,PS_FAILED,now,stop_reason);
    else {
        if(ps_live(run.phase) && now>=run.end+150000 && !run.first_fault) {
            for(unsigned i=1;i<PS_STREAMS;i++) {
                uint32_t n=run.n[i]; uint64_t span=run.last[i]-run.first[i];
                unsigned low=i==PS_DEPTH?195:2495,high=i==PS_DEPTH?205:2505;
                uint64_t numerator=n>0?(uint64_t)(n-1)*10000000:0;
                if(!span || numerator<span*low || numerator>span*high)
                    ps_sensor_fault(&run,i,now,i==PS_DEPTH?"depth_rate":"eye_rate");
                if(i!=PS_DEPTH)for(unsigned ch=0;ch<4;ch++)
                    if(n && interval_over_4500[i-1][ch]>(n-1)/100)
                        ps_sensor_fault(&run,i,now,"eye_interval_p99");
            }
        }
        ps_tick(&run,now,false);
    }
    uint64_t deadline=run.phase==PS_DELAY?run.begin:run.end;
    *remaining=ps_live(run.phase)&&deadline>now?deadline-now:0;
    ps_phase_t p=run.phase; sync_active();
    portEXIT_CRITICAL(&lock);return p;
}
void pool_sample_imu(const navigation_frame_t *r) {
    portENTER_CRITICAL(&lock);
    bool mapped=(r->flags&NAV_FRAME_TIMEBASE_READY) && r->board_time_us;
    uint64_t t=mapped?r->board_time_us:r->fifo_read_us;
    if(ps_in_window(&run,t,t)) {
        uint32_t n=run.n[0];
        if(!mapped)ps_sensor_fault(&run,0,t,"imu_timebase");
        if((r->flags&NAV_FRAME_SATURATED) || !r->dt_us || !finite_vector(r->accel_mps2,3) || !finite_vector(r->gyro_rps,3) ||
            !finite_vector(r->raw_accel_mps2,3) || !finite_vector(r->raw_gyro_rps,3) || !finite_vector(r->attitude_quaternion,4))
            ps_sensor_fault(&run,0,t,"imu_invalid");
        if(n && (epoch!=r->clock_epoch || revision!=r->calibration_revision || r->seq!=imu[n-1].seq+1 ||
                 r->sensor_time_us!=imu[n-1].sensor_us+r->dt_us))ps_sensor_fault(&run,0,t,"imu_discontinuity");
        if(n>=IMU_ROWS)ps_full(&run,0,t);
        else if(ps_sample(&run,0,t)) {
            if(!n){epoch=r->clock_epoch; revision=r->calibration_revision;}
            ps_imu_t *o=imu+n;
            o->seq=r->seq; o->board_us=r->board_time_us; o->sensor_us=r->sensor_time_us; o->dt=r->dt_us; o->flags=r->flags;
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
    bool ordered=r->read_us[0]>0;
    for(unsigned j=1;j<4;j++)ordered=ordered && r->read_us[j]>r->read_us[j-1];
    uint64_t t=ordered?(uint64_t)r->read_us[3]:(uint64_t)esp_timer_get_time();
    if(ps_in_window(&run,ordered?(uint64_t)r->read_us[0]:t,t)) {
        uint32_t n=run.n[1]+run.n[2]; const optical_calibration_t *c=calibration+e;
        bool bad=!ordered || (run.n[1+e] && (uint8_t)(r->counter[0]-last_counter[e])!=1);
        for(unsigned j=1;j<4;j++) bad|=(uint8_t)(r->counter[j]-r->counter[j-1])!=1;
        if (c->flags!=cal->flags || c->mapping!=cal->mapping || memcmp(c->dark,cal->dark,sizeof(c->dark)) ||
            memcmp(c->gain,cal->gain,sizeof(c->gain))) ps_sensor_fault(&run,1+e,t,"eye_calibration_changed");
        if(bad || (n && r->seq!=adc[n-1].seq+1)) ps_sensor_fault(&run,1+e,t,"eye_discontinuity");
        if(run.n[1+e])for(unsigned ch=0;ch<4;ch++){
            int64_t dt=r->read_us[ch]-(int64_t)adc[last_eye_index[e]].t[ch];
            if(dt<=0)ps_sensor_fault(&run,1+e,t,"eye_discontinuity");
            if(dt>4500)++interval_over_4500[e][ch];
        }
        if(n>=adc_capacity) ps_full(&run,1+e,t);
        else if(ps_sample(&run,1+e,t)) {
            ps_eye_t *o=adc+n; memset(o,0,sizeof(*o)); o->seq=r->seq;o->eye=e;
            memcpy(o->t,r->read_us,32);memcpy(o->raw,r->raw,16);memcpy(o->counter,r->counter,4);
            last_counter[e]=r->counter[3];last_eye_index[e]=n;
        }
    }
    sync_active();portEXIT_CRITICAL(&lock);
}
void pool_sample_depth(uint64_t board_us,uint32_t seq,int32_t pressure_pa,int32_t temp_centi_c,
                       uint32_t raw_d1,uint32_t raw_d2) {
    portENTER_CRITICAL(&lock);
    if(ps_in_window(&run,board_us,board_us)) {
        uint32_t n=run.n[PS_DEPTH];
        if(n && seq!=depth_rows[n-1].seq+1) ps_sensor_fault(&run,PS_DEPTH,board_us,"depth_discontinuity");
        if(n>=DEPTH_ROWS) ps_full(&run,PS_DEPTH,board_us);
        else if(ps_sample(&run,PS_DEPTH,board_us))
            depth_rows[n]=(ps_depth_t){board_us,seq,pressure_pa,temp_centi_c,raw_d1,raw_d2,0};
    }
    sync_active();portEXIT_CRITICAL(&lock);
}
void pool_sample_eye_io(unsigned e,uint64_t now,esp_err_t error,const char *stage,int channel,int reg){
    if(e>1)return;
    portENTER_CRITICAL(&lock);
    if(ps_in_window(&run,now,now)){
        ps_io_fault_t *x=&eye_io[e];
        if(!x->count){x->us=now;x->error=error;x->channel=channel;x->reg=reg;strlcpy(x->stage,stage?stage:"unknown",sizeof(x->stage));}
        ++x->count;ps_sensor_fault(&run,e+1,now,"eye_io_error");sync_active();
    }
    portEXIT_CRITICAL(&lock);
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
/* Small, versioned NVS evidence, independent of calibration keys. No flash
   I/O or allocation in producer/LED callbacks; no writes during the 60 s window. */
typedef struct {
    uint32_t version,boot,id,phase,n[3],dropped[3],mask,src,index,command,eye_boot,epoch,revision;
    uint64_t begin,end,frozen,fault_us,first[3],last[3],command_us;
    char reason[96],fault[40],beacon[13];
    double frequency[6];
    ps_imu_t tail_imu;
    ps_eye_t tail_eye[2];
    ps_io_fault_t io[2];
    /* Everything preceding depth_first is the unchanged v1 NVS layout. */
    uint64_t depth_first,depth_last;
    uint32_t depth_n,depth_drop;
    ps_depth_t tail_depth;
} ps_ticket_t;
_Static_assert(sizeof(ps_ticket_t)<=768,"bounded flash evidence");
static esp_err_t store_ticket(const char *key,const ps_ticket_t *d) {
    nvs_handle_t h;esp_err_t e=nvs_open("pool_evidence",NVS_READWRITE,&h);
    if(e==ESP_OK){e=nvs_set_blob(h,key,d,sizeof(*d));if(e==ESP_OK)e=nvs_commit(h);nvs_close(h);}
    return e;
}
/* Only the journal owner uses this snapshot. Flash erases can stall tasks
 * longer than the optical 24 ms lease. Put NVS strictly outside clock operation. */
static TASK_BUFFER optical_snapshot_t journal_eyes;
static bool select_record_clock(bool enabled) {
    optical_eye_get(&journal_eyes);
    if(!enabled && !journal_eyes.paced)return true;
    optical_command_t cmd={.kind=EYE_SAMPLER,.direct=enabled,.paced=enabled,.irq_wait=enabled,.pool_setup=true};
    if(optical_eye_command(&cmd)!=ESP_OK)return false;
    for(unsigned attempt=0;attempt<75;attempt++){
        vTaskDelay(pdMS_TO_TICKS(8));optical_eye_get(&journal_eyes);
        if(journal_eyes.sampler_command_id==cmd.id)break;
    }
    if(journal_eyes.sampler_command_id!=cmd.id || journal_eyes.paced!=enabled)return false;
    if(!enabled)return true;
    /* Use independent device timestamps and counts from two fresh snapshots. */
    vTaskDelay(pdMS_TO_TICKS(15));optical_eye_get(&journal_eyes);
    uint32_t frames[2];int64_t stamps[2];
    for(unsigned e=0;e<2;e++){frames[e]=journal_eyes.eyes[e].frames;stamps[e]=journal_eyes.eyes[e].frame.read_us[3];}
    vTaskDelay(pdMS_TO_TICKS(60));optical_eye_get(&journal_eyes);
    if(!journal_eyes.paced)return false;
    for(unsigned e=0;e<2;e++){
        uint32_t n=journal_eyes.eyes[e].frames-frames[e];
        int64_t span=journal_eyes.eyes[e].frame.read_us[3]-stamps[e];
        if(n<8 || span<=0 || llabs(span-4000LL*n)>100)return false;
    }
    return true;
}
static void persist_run(bool terminal) {
    if(!journal_mutex)return;
    xSemaphoreTake(journal_mutex,portMAX_DELAY);
    static ps_ticket_t d; /* guarded by journal_mutex; keep off app_main's 4 KiB stack */
    memset(&d,0,sizeof(d));d.version=2;d.boot=navigation_board_boot_id();
    portENTER_CRITICAL(&lock);
    bool write=run.id && run.phase!=PS_IDLE &&
        (terminal?(!ps_live(run.phase) && !terminal_attempted):!arm_attempted);
    if(write){
        d.id=run.id;d.begin=run.begin;d.end=run.end;d.phase=terminal?run.phase:PS_DELAY;
        d.command=beacon_command;d.command_us=beacon_phase_us;d.eye_boot=eye_boot;
        memcpy(d.beacon,beacon_device,sizeof(d.beacon));memcpy(d.frequency,freq,sizeof(freq));
        if(terminal){
            d.frozen=run.frozen_us;d.fault_us=run.fault_us;d.mask=run.fault_mask;
            d.src=run.fault_src;d.index=run.fault_index;d.epoch=epoch;d.revision=revision;
            memcpy(d.n,run.n,sizeof(d.n));memcpy(d.dropped,run.dropped,sizeof(d.dropped));
            memcpy(d.first,run.first,sizeof(d.first));memcpy(d.last,run.last,sizeof(d.last));
            memcpy(d.io,eye_io,sizeof(d.io));
            d.depth_n=run.n[PS_DEPTH];d.depth_drop=run.dropped[PS_DEPTH];
            d.depth_first=run.first[PS_DEPTH];d.depth_last=run.last[PS_DEPTH];
            if(d.depth_n)d.tail_depth=depth_rows[d.depth_n-1];
            if(run.reason)strlcpy(d.reason,run.reason,sizeof(d.reason));
            if(run.first_fault)strlcpy(d.fault,run.first_fault,sizeof(d.fault));
            if(d.n[0])d.tail_imu=imu[d.n[0]-1];
            for(unsigned e=0;e<2;e++) if(d.n[e+1])d.tail_eye[e]=adc[last_eye_index[e]];
        }
    }
    portEXIT_CRITICAL(&lock);
    if(write){
        bool paused=select_record_clock(false);
        /* A failed pause is not permission to write flash under the 250 Hz
         * clock. Terminal sessions stay in the standard sampler for export. */
        esp_err_t err=paused?store_ticket(terminal?"terminal":"armed",&d):ESP_ERR_TIMEOUT;
        bool ready=paused && (terminal || (err==ESP_OK && select_record_clock(true)));
        portENTER_CRITICAL(&lock);
        if(run.id==d.id){
            if(terminal){terminal_attempted=true;terminal_error=err;}
            else{arm_attempted=true;arm_error=err;capture_ready=ready;
                if(!ready){ps_freeze(&run,PS_FAILED,esp_timer_get_time(),err!=ESP_OK?"armed_journal_failed":"eye_250_start_failed");sync_active();}}
        }
        portEXIT_CRITICAL(&lock);
        movement_log_event(terminal?"sample_frozen":"sample_armed",terminal?d.reason:"30+60s",err);
    }
    xSemaphoreGive(journal_mutex);
}
void pool_sample_maintenance(void) {
    portENTER_CRITICAL(&lock);
    bool pending=run.phase!=PS_IDLE && !ps_live(run.phase) && !terminal_attempted;
    portEXIT_CRITICAL(&lock);
    if(pending)persist_run(true);
}
static esp_err_t persist_rejection(uint32_t id,const char *reason){
    if(!journal_mutex || pool_sample_live())return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(journal_mutex,portMAX_DELAY);
    ps_ticket_t d={.version=2,.boot=navigation_board_boot_id(),.id=id,.frozen=esp_timer_get_time()};
    strlcpy(d.reason,reason,sizeof(d.reason));
    esp_err_t e=select_record_clock(false)?store_ticket("rejected",&d):ESP_ERR_TIMEOUT;
    xSemaphoreGive(journal_mutex);
    movement_log_event("sample_rejected",reason,e);return e;
}
static void stream_stats(cJSON *o,const uint32_t *n,const uint32_t *drop,const uint64_t *first,const uint64_t *last) {
    cJSON *a=cJSON_AddArrayToObject(o,"streams");
    const char *const names[]={"imu","0x44","0x45"};
    for(unsigned i=0;i<3;i++){
        cJSON *v=cJSON_CreateObject();cJSON_AddItemToArray(a,v);cJSON_AddStringToObject(v,"source",names[i]);
        cJSON_AddNumberToObject(v,"stored",n[i]);cJSON_AddNumberToObject(v,"dropped_full",drop[i]);
        cJSON_AddNumberToObject(v,"first_us",first[i]);cJSON_AddNumberToObject(v,"last_us",last[i]);
    }
}
static const char *commit_status(bool tried,esp_err_t err){return !tried?"pending":err==ESP_OK?"saved":esp_err_to_name(err);}
static void io_stats(cJSON *o,const ps_io_fault_t io[2]){
    cJSON *a=cJSON_AddArrayToObject(o,"eye_io_faults");
    for(unsigned e=0;e<2;e++)if(io[e].count){
        const ps_io_fault_t *x=&io[e];cJSON *v=cJSON_CreateObject();cJSON_AddItemToArray(a,v);
        cJSON_AddNumberToObject(v,"eye",e);cJSON_AddNumberToObject(v,"count",x->count);cJSON_AddNumberToObject(v,"first_us",x->us);
        cJSON_AddNumberToObject(v,"first_error",x->error);cJSON_AddStringToObject(v,"first_stage",x->stage);
        cJSON_AddNumberToObject(v,"first_channel",x->channel);cJSON_AddNumberToObject(v,"first_register",x->reg);
    }
}
static void tail_bytes(cJSON *o,const char *key,const void *data,size_t len){
    unsigned char buf[136];size_t n=0;
    if(mbedtls_base64_encode(buf,sizeof(buf),&n,data,len)==0){buf[n]=0;cJSON_AddStringToObject(o,key,(char *)buf);}
}
static esp_err_t journal_get(httpd_req_t *req){
    char device[13];navigation_device_id(device);
    cJSON *o=cJSON_CreateObject();if(!o)return httpd_resp_send_500(req);
    cJSON_AddStringToObject(o,"device_id",device);cJSON_AddNumberToObject(o,"boot_id",navigation_board_boot_id());
    nvs_handle_t h;esp_err_t open=nvs_open("pool_evidence",NVS_READONLY,&h),result=ESP_OK;
    const char *const keys[]={"armed","terminal","rejected"};
    for(unsigned i=0;i<3;i++){
        ps_ticket_t d={0};size_t n=sizeof(d);esp_err_t err=open;
        if(open==ESP_OK)err=nvs_get_blob(h,keys[i],&d,&n);
        if(err==ESP_ERR_NVS_NOT_FOUND)continue;
        if(err!=ESP_OK || !((d.version==1 && n==offsetof(ps_ticket_t,depth_first)) || (d.version==2 && n==sizeof(d)))){result=err==ESP_OK?ESP_ERR_INVALID_STATE:err;break;}
        cJSON *a=cJSON_AddObjectToObject(o,keys[i]);cJSON_AddNumberToObject(a,"boot_id",d.boot);
        cJSON_AddNumberToObject(a,i==2?"base_session_id":"session_id",d.id);
        cJSON_AddStringToObject(a,"state",i==2?"rejected":i==0?"armed":ps_name(d.phase));
        cJSON_AddStringToObject(a,"reason",d.reason);cJSON_AddNumberToObject(a,"frozen_us",d.frozen);
        if(i==2)continue;
        cJSON_AddNumberToObject(a,"begin_us",d.begin);cJSON_AddNumberToObject(a,"end_us",d.end);
        cJSON_AddStringToObject(a,"beacon_device_id",d.beacon);cJSON_AddNumberToObject(a,"beacon_command_id",d.command);
        cJSON_AddNumberToObject(a,"beacon_phase_start_us",d.command_us);
        cJSON_AddItemToObject(a,"frequencies_hz",cJSON_CreateDoubleArray(d.frequency,6));
        if(!i)continue;
        stream_stats(a,d.n,d.dropped,d.first,d.last);io_stats(a,d.io);
        if(d.version>=2){cJSON_AddNumberToObject(a,"depth_count",d.depth_n);
            cJSON_AddNumberToObject(a,"depth_dropped",d.depth_drop);
            if(d.depth_n)tail_bytes(a,"last_depth_b64",&d.tail_depth,sizeof(d.tail_depth));}
        cJSON_AddNumberToObject(a,"clock_epoch",d.epoch);cJSON_AddNumberToObject(a,"calibration_revision",d.revision);
        cJSON_AddNumberToObject(a,"eye_boot_id",d.eye_boot);
        cJSON_AddStringToObject(a,"first_fault",d.fault);cJSON_AddNumberToObject(a,"fault_us",d.fault_us);
        cJSON_AddNumberToObject(a,"fault_mask",d.mask);cJSON_AddNumberToObject(a,"fault_source",d.mask?(int)d.src:-1);
        cJSON_AddNumberToObject(a,"fault_index",d.index);
        if(d.n[0])tail_bytes(a,"last_imu_b64",&d.tail_imu,sizeof(d.tail_imu));
        for(unsigned e=0;e<2;e++)if(d.n[e+1])tail_bytes(a,e?"last_eye1_b64":"last_eye0_b64",&d.tail_eye[e],sizeof(d.tail_eye[e]));
    }
    if(open==ESP_OK)nvs_close(h);
    cJSON_AddStringToObject(o,"read_result",esp_err_to_name(result));
    char *body=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!body)return httpd_resp_send_500(req);
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    esp_err_t err=httpd_resp_sendstr(req,body);free(body);return err;
}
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
    cJSON_AddNumberToObject(o,"sample_led_policy_version",SAMPLE_LED_POLICY_VERSION);
    cJSON_AddNumberToObject(o,"led_start_us",s.led_start_us);
    cJSON_AddStringToObject(o,"led_start_state",s.led_start_us?ps_name(s.led_start_phase):"not_emitted");
    if(s.led_start_us)cJSON_AddNumberToObject(o,"led_start_delay_us",s.led_start_us-s.begin);
    else cJSON_AddNullToObject(o,"led_start_delay_us");
    cJSON_AddNumberToObject(o,"remaining_ms",ps_live(s.phase)&&due>now?(due-now+999)/1000:0);
    cJSON_AddNumberToObject(o,"imu_count",s.n[0]);cJSON_AddNumberToObject(o,"eye0_count",s.n[1]);cJSON_AddNumberToObject(o,"eye1_count",s.n[2]);
    cJSON_AddNumberToObject(o,"capture_schema",2);
    cJSON_AddNumberToObject(o,"target_eye_quadrant_hz",250);cJSON_AddNumberToObject(o,"target_depth_hz",20);
    cJSON_AddNumberToObject(o,"depth_count",s.n[PS_DEPTH]);cJSON_AddNumberToObject(o,"depth_capacity",DEPTH_ROWS);
    size_t bytes=navigation_pool_bytes(),reserve=IMU_ROWS*sizeof(*imu)+DEPTH_ROWS*sizeof(*depth_rows);
    cJSON_AddNumberToObject(o,"arena_bytes",bytes);cJSON_AddNumberToObject(o,"imu_capacity",bytes>=reserve?IMU_ROWS:0);
    cJSON_AddNumberToObject(o,"eye_capacity_shared",bytes>reserve?(bytes-reserve)/sizeof(*adc):0);
    cJSON_AddNumberToObject(o,"journal_version",1);
    cJSON_AddNumberToObject(o,"binary_page_version",1);
    cJSON_AddNumberToObject(o,"binary_page_max",512);
    if(s.phase!=PS_IDLE) {
        ps_io_fault_t io[2];uint32_t ce,cr;portENTER_CRITICAL(&lock);ce=epoch;cr=revision;memcpy(io,eye_io,sizeof(io));
        bool checked=capture_ready;bool aa=arm_attempted,ta=terminal_attempted;esp_err_t ae=arm_error,te=terminal_error;portEXIT_CRITICAL(&lock);
        cJSON_AddBoolToObject(o,"sensor_rates_verified",checked);
        cJSON_AddStringToObject(o,"armed_commit",commit_status(aa,ae));cJSON_AddStringToObject(o,"terminal_commit",commit_status(ta,te));
        stream_stats(o,s.n,s.dropped,s.first,s.last);io_stats(o,io);
        cJSON *v=cJSON_CreateObject();cJSON_AddItemToArray(cJSON_GetObjectItem(o,"streams"),v);
        cJSON_AddStringToObject(v,"source","depth");cJSON_AddNumberToObject(v,"stored",s.n[PS_DEPTH]);
        cJSON_AddNumberToObject(v,"dropped_full",s.dropped[PS_DEPTH]);
        cJSON_AddNumberToObject(v,"first_us",s.first[PS_DEPTH]);cJSON_AddNumberToObject(v,"last_us",s.last[PS_DEPTH]);
        cJSON_AddBoolToObject(o,"sensor_only",sensor_only);
        cJSON_AddNumberToObject(o,"surface_pa",reference_pa);cJSON_AddNumberToObject(o,"density_kg_m3",density);
        cJSON_AddStringToObject(o,"depth_reference",reference_zeroed?"operator_zero":"pressure_at_arm");
        cJSON_AddStringToObject(o,"first_fault",s.first_fault?s.first_fault:"");
        cJSON_AddNumberToObject(o,"fault_us",s.fault_us);cJSON_AddNumberToObject(o,"fault_index",s.fault_index);
        cJSON_AddNumberToObject(o,"fault_source",s.first_fault?(int)s.fault_src:-1);cJSON_AddNumberToObject(o,"fault_mask",s.fault_mask);
        cJSON_AddNumberToObject(o,"frozen_us",s.frozen_us);
        cJSON_AddNumberToObject(o,"clock_epoch",ce);cJSON_AddNumberToObject(o,"calibration_revision",cr);
        cJSON_AddNumberToObject(o,"eye_boot_id",eye_boot);
        if(!sensor_only){cJSON_AddStringToObject(o,"beacon_device_id",beacon_device);
        cJSON_AddNumberToObject(o,"beacon_command_id",beacon_command);
        cJSON_AddNumberToObject(o,"beacon_phase_start_us",(double)beacon_phase_us);
        }
        cJSON_AddItemToObject(o,"frequencies_hz",sensor_only?cJSON_CreateArray():cJSON_CreateDoubleArray(freq,6));metadata(o);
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
    if(httpd_req_get_url_query_str(req,q,sizeof(q))!=ESP_OK)return fail(req,"400 Bad Request","invalid query");
    if(!strcmp(q,"journal=1"))return journal_get(req);
    if(httpd_query_key_value(q,"part",part,sizeof(part))!=ESP_OK ||
        !query_u32(q,"session_id",&id)||!query_u32(q,"boot_id",&boot)||!query_u32(q,"offset",&offset)||
        (strcmp(part,"imu")&&strcmp(part,"eye")&&strcmp(part,"depth")))return fail(req,"400 Bad Request","invalid page");
    if(!id || s.id!=id || boot!=navigation_board_boot_id() || ps_live(s.phase) || !imu)
        return fail(req,"409 Conflict","session not frozen or changed");
    bool inertial=!strcmp(part,"imu"),depth=!strcmp(part,"depth");
    uint32_t total=inertial?s.n[0]:depth?s.n[PS_DEPTH]:s.n[1]+s.n[2];
    if(offset>=total)return fail(req,"400 Bad Request","invalid offset");
    char format[12];bool binary=false;uint32_t limit=128;
    if(httpd_query_key_value(q,"format",format,sizeof(format))==ESP_OK){
        if(strcmp(format,"binary"))return fail(req,"400 Bad Request","invalid format");
        binary=true;limit=512;
    }
    if(strstr(q,"limit=") && (!query_u32(q,"limit",&limit)||!limit||limit>(binary?512u:128u)))
        return fail(req,"400 Bad Request","invalid limit");
    uint32_t count=total-offset;if(count>limit)count=limit;
    size_t size=inertial?sizeof(*imu):depth?sizeof(*depth_rows):sizeof(*adc),n=count*size;
    const void *src=inertial?(const void*)(imu+offset):depth?(const void*)(depth_rows+offset):(const void*)(adc+offset);
    char device[13];navigation_device_id(device);
    if(binary){
        /* Frozen PSRAM is immutable until another HTTP handler releases it.
         * One Content-Length response, no base64, heap buffer or tiny chunks. */
        char identity[128];
        snprintf(identity,sizeof(identity),"1,%s,%" PRIu32 ",%" PRIu32 ",%s,%" PRIu32 ",%" PRIu32,
                 device,boot,id,part,offset,count);
        httpd_resp_set_type(req,"application/octet-stream");
        httpd_resp_set_hdr(req,"Cache-Control","no-store");
        httpd_resp_set_hdr(req,"X-Pool-Page",identity);
        return httpd_resp_send(req,(const char*)src,n);
    }
    /* HTTP handlers are serialized by the single server. A fixed workspace
     * avoids allocating/freeing 16 KiB on every page from Wi-Fi's internal heap.
     * Non-final blocks are multiples of three: no base64 padding in the middle. */
    static TASK_BUFFER unsigned char encoded[4097];
    char head[256];
    snprintf(head,sizeof(head),"{\"device_id\":\"%s\",\"boot_id\":%" PRIu32 ",\"session_id\":%" PRIu32 ",\"part\":\"%s\",\"offset\":%" PRIu32 ",\"count\":%" PRIu32 ",\"data\":\"",device,boot,id,part,offset,count);
    httpd_resp_set_type(req,"application/json");httpd_resp_set_hdr(req,"Cache-Control","no-store");
    esp_err_t err=httpd_resp_sendstr_chunk(req,head);
    for(size_t at=0;err==ESP_OK && at<n;){
        size_t block=n-at;if(block>3072)block=3072;
        size_t used=0;
        if(mbedtls_base64_encode(encoded,sizeof(encoded),&used,(const unsigned char*)src+at,block))return ESP_FAIL;
        err=httpd_resp_send_chunk(req,(char*)encoded,used);at+=block;
    }
    if(err==ESP_OK)err=httpd_resp_sendstr_chunk(req,"\"}");
    if(err==ESP_OK)err=httpd_resp_send_chunk(req,NULL,0);
    return err;
}
static const char *arm(const cJSON *o,const char *robot,bool raw_only) {
    const cJSON *frequencies=cJSON_GetObjectItemCaseSensitive(o,"frequencies_hz");
    const cJSON *dev=cJSON_GetObjectItemCaseSensitive(o,"beacon_device_id");
    const cJSON *cmd=cJSON_GetObjectItemCaseSensitive(o,"beacon_command_id");
    const cJSON *phase=cJSON_GetObjectItemCaseSensitive(o,"beacon_phase_start_us");
    double fs[6]={0};
    if (!raw_only) {
    if(!cJSON_IsString(dev) || strlen(dev->valuestring)!=12 || strspn(dev->valuestring,"0123456789abcdef")!=12 ||
       !strcmp(dev->valuestring,robot) || !cJSON_IsNumber(cmd) || !(cmd->valuedouble>=1 && cmd->valuedouble<=UINT32_MAX) ||
       cmd->valuedouble!=(uint32_t)cmd->valuedouble || !cJSON_IsNumber(phase) ||
       !(phase->valuedouble>=1 && phase->valuedouble<=9007199254740991.) || phase->valuedouble!=(uint64_t)phase->valuedouble)
        return "valid independent R8 start receipt required";
    if(!cJSON_IsArray(frequencies)||cJSON_GetArraySize(frequencies)!=6)return "six distinct carrier frequencies required";
    for(unsigned i=0;i<6;i++){const cJSON *x=cJSON_GetArrayItem(frequencies,i);
        if(!cJSON_IsNumber(x)||!(x->valuedouble>=1 && x->valuedouble<=100))return "invalid frequency";
        fs[i]=x->valuedouble;for(unsigned j=0;j<i;j++)if(fs[j]==fs[i])return "duplicate frequency";}
    }
    static TASK_BUFFER optical_snapshot_t eyes;optical_eye_get(&eyes);
    for(unsigned i=0;i<2;i++)if(eyes.eyes[i].capture_kind)return i?"eye 0x45 calibration busy":"eye 0x44 calibration busy";
    servo_group_snapshot_t group;servo_group_get(&group);servo_test_snapshot_t servo;servo_test_get(&servo);
    status_led_snapshot_t led;status_led_get(&led);status_led_test_snapshot_t test;status_led_test_get(&test);
    if(!led.external_driver_ready || test.active)return "status LED unavailable or in test";
    if(group.enabled || servo.enabled)return "PWM active";
    if((group.protection.enabled && group.low_battery) || group.shutdown_requested)return "battery protection";
    if(group.protection.latched || movement_fault_reason(servo.reason))return "hardware protection or servo fault";
    if(ota_update_is_busy())return "OTA active";
    void *arena=NULL;size_t bytes=0;
    if(!navigation_pool_borrow(&arena,&bytes))return "IMU recorder busy/unavailable or prior IMU recording retained";
    size_t reserve=IMU_ROWS*sizeof(*imu)+DEPTH_ROWS*sizeof(*depth_rows);
    if(bytes<reserve+(2*250*PS_DURATION_S+2)*sizeof(*adc)){navigation_pool_release();return "insufficient joint recording memory";}
    depth_snapshot_t depth;
    depth_snapshot(&depth);
    if(!depth.valid || !depth.prom_valid || !depth.device_ack || depth.age_ms>250){
        navigation_pool_release();return "depth sensor not ready";
    }
    if(depth.config.rate_hz!=20){
        depth_config_t cfg=depth.config;cfg.rate_hz=20;
        if(depth_configure(&cfg)!=ESP_OK){navigation_pool_release();return "depth 20 Hz unavailable";}
    }
    for(unsigned attempt=0;attempt<100;attempt++){
        optical_eye_get(&eyes);depth_snapshot(&depth);
        int64_t now_us=esp_timer_get_time();
        if(eyes.direct_available && !eyes.paused && eyes.eyes[0].online && eyes.eyes[1].online &&
           eyes.eyes[0].i2c_hz==400000 && eyes.eyes[1].i2c_hz==400000 &&
           now_us-eyes.eyes[0].updated_us<100000 && now_us-eyes.eyes[1].updated_us<100000 &&
           depth.valid && depth.prom_valid && depth.device_ack && depth.config.rate_hz==20 && depth.age_ms<=100)break;
        if(attempt==99){navigation_pool_release();return "250 Hz eyes or 20 Hz depth not ready";}
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    portENTER_CRITICAL(&lock);
    uint64_t now=esp_timer_get_time();bool ok=ps_arm(&run,now);
    if(ok) {
        imu=arena;depth_rows=(ps_depth_t*)((uint8_t*)arena+IMU_ROWS*sizeof(*imu));
        density=depth.config.rho;reference_zeroed=depth.zeroed;
        reference_pa=depth.zeroed?depth.surface_pa:(uint32_t)depth.pressure_pa;
        sensor_only=raw_only;
        adc=(ps_eye_t*)((uint8_t*)arena+reserve);adc_capacity=(bytes-reserve)/sizeof(*adc);
        memset(eye_io,0,sizeof(eye_io));memset(interval_over_4500,0,sizeof(interval_over_4500));
        for(unsigned i=0;i<2;i++){
            calibration[i]=eyes.eyes[i].calibration;
            if(!eyes.eyes[i].online)ps_sensor_fault(&run,i+1,now,"eye_offline_at_arm");
            else if(!raw_only && (calibration[i].flags&3)!=3)ps_sensor_fault(&run,i+1,now,"eye_missing_dark_flat");
        }
        memcpy(freq,fs,sizeof(freq));eye_boot=eyes.boot_id;epoch=revision=0;sync_active();
        capture_ready=false;arm_attempted=terminal_attempted=false;arm_error=terminal_error=ESP_OK;
        memset(beacon_device,0,sizeof(beacon_device));beacon_command=0;beacon_phase_us=0;
        if(!raw_only){memcpy(beacon_device,dev->valuestring,sizeof(beacon_device));
            beacon_command=(uint32_t)cmd->valuedouble;beacon_phase_us=(uint64_t)phase->valuedouble;}
    }
    portEXIT_CRITICAL(&lock);
    if(!ok)navigation_pool_release();
    else {persist_run(false);if(!capture_ready)return "250 Hz verification after flash commit failed";}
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
    else if(!strcmp(a->valuestring,"start") || !strcmp(a->valuestring,"start_sensors")){
        error=s.phase!=PS_IDLE?"previous session pending":arm(o,device,!strcmp(a->valuestring,"start_sensors"));
        if(error && !ps_live(s.phase)){
            if(persist_rejection(s.id,error)!=ESP_OK){
                char msg[176];snprintf(msg,sizeof(msg),"%s; rejection NVS commit failed",error);
                cJSON_Delete(o);return fail(req,"409 Conflict",msg);
            }
        }
    }
    else if(!strcmp(a->valuestring,"cancel")){
        portENTER_CRITICAL(&lock);if(ps_live(run.phase)){ps_freeze(&run,PS_CANCELLED,esp_timer_get_time(),"operator_cancelled");sync_active();}else error="not active";
        portEXIT_CRITICAL(&lock);
        pool_sample_maintenance();
    }else if(!strcmp(a->valuestring,"release") && s.phase!=PS_IDLE && !ps_live(s.phase)){
        const cJSON *ic=cJSON_GetObjectItemCaseSensitive(o,"archived_imu"),*ec=cJSON_GetObjectItemCaseSensitive(o,"archived_eye");
        if(!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o,"archive_verified")) || !cJSON_IsNumber(ic) ||
            ic->valuedouble!=s.n[0] || !cJSON_IsNumber(ec) || ec->valuedouble!=s.n[1]+s.n[2] ||
            !cJSON_IsNumber(cJSON_GetObjectItem(o,"archived_depth")) ||
            cJSON_GetObjectItem(o,"archived_depth")->valuedouble!=s.n[PS_DEPTH])error="matching raw archive receipt required";
        else{
            pool_sample_maintenance();
            portENTER_CRITICAL(&lock);imu=NULL;adc=NULL;depth_rows=NULL;memset(&run,0,sizeof(run));run.id=s.id;portEXIT_CRITICAL(&lock);
            navigation_pool_release();
        }
    }else error="action not allowed";
    cJSON_Delete(o);return error?fail(req,"409 Conflict",error):status(req);
}
esp_err_t pool_sample_http_register(httpd_handle_t server) {
    journal_mutex=xSemaphoreCreateMutex();if(!journal_mutex)return ESP_ERR_NO_MEM;
    const httpd_uri_t a={.uri="/api/pool-sample",.method=HTTP_GET,.handler=get};
    const httpd_uri_t b={.uri="/api/pool-sample",.method=HTTP_POST,.handler=post};
    esp_err_t err=httpd_register_uri_handler(server,&a);
    return err==ESP_OK?httpd_register_uri_handler(server,&b):err;
}
