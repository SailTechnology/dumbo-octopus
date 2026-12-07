/* Exercise the production sampler/command/storage functions with an ADC double.
 * This verifies host behavior, NOT electrical bus timing or actual silicon. */
#include "test_sdk.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "../main/optical_eye.c"
bool pool_sample_live(void){return false;}
void pool_sample_eye(const optical_frame_t *r,const optical_calibration_t *c){(void)r;(void)c;assert(false);}
void pool_sample_eye_io(unsigned e,uint64_t t,esp_err_t err,const char *stage,int ch,int reg){
    (void)e;(void)t;(void)err;(void)stage;(void)ch;(void)reg;assert(false);
}

struct fake_device { uint8_t registers[4], count; bool present, ready, corrupt_crc, frozen, wrong_count, ignore_mux_write;
    int64_t ready_at; unsigned conversion_delay_us, data_reads; int32_t raw[4]; } devices[2];
static int64_t clock_us;
static unsigned bus_wait_us;
static unsigned busy_at_call, transport_calls;
static unsigned device_speed[2], device_removals;
static bool ota_busy, nvs_fail;
static optical_calibration_t flash_cal[2];
static bool flash_present[2];
static optical_command_t queued;
static bool queue_full;
static bool stop_at_frame_delay;
static uint32_t expected_frame_count[OPTICAL_EYE_COUNT];
static jmp_buf frame_finished;

int64_t esp_timer_get_time(void) { return clock_us; }
void vTaskDelay(unsigned ms) {
    clock_us += ms*1000;
    if (stop_at_frame_delay) {
        /* The production owner must publish a complete sweep for both eyes
         * before blocking for one tick. This verifies the fairness handoff
         * exists, not real FreeRTOS/I2C contention or electrical timing. */
        assert(ms == 1);
        for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i)
            assert(s_snapshot.eyes[i].frames == expected_frame_count[i]);
        longjmp(frame_finished, 1);
    }
}
uint32_t esp_random(void) { return 12345678; }
void *heap_caps_calloc(size_t n,size_t size,unsigned flags) { (void)flags; return calloc(n,size); }
bool ota_update_is_busy(void) { return ota_busy; }
i2c_master_bus_handle_t board_i2c_bus(void) { return (void *)1; }
QueueHandle_t xQueueCreate(unsigned count,size_t size) { assert(count==1 && size==sizeof(queued)); return (void *)2; }
int xQueueSend(QueueHandle_t queue,const void *data,unsigned wait) { (void)queue;(void)wait; if(queue_full)return 0; memcpy(&queued,data,sizeof(queued));queue_full=true;return 1; }
int xQueueReceive(QueueHandle_t queue,void *data,unsigned wait) { (void)queue;(void)wait;if(!queue_full)return 0;memcpy(data,&queued,sizeof(queued));queue_full=false;return 1; }
void vQueueDelete(QueueHandle_t queue) { (void)queue; }
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,unsigned core)
{ (void)fn;(void)name;(void)stack;(void)arg;(void)priority;(void)handle;assert(core==0);return pdPASS; }

esp_err_t board_i2c_add_device(const i2c_device_config_t *config,i2c_master_dev_handle_t *out)
{ assert(config->device_address==0x44||config->device_address==0x45);
  assert(config->scl_speed_hz==400000 || config->scl_speed_hz==100000);
  device_speed[config->device_address-0x44]=config->scl_speed_hz;
  *out=&devices[config->device_address-0x44];return ESP_OK; }
esp_err_t board_i2c_remove_device(i2c_master_dev_handle_t d,uint8_t address) {assert(d==&devices[address-0x44]);++device_removals;return ESP_OK; }
esp_err_t board_i2c_probe(uint8_t address,int timeout)
{ (void)timeout;assert(address>=0x44 && address<=0x45);return devices[address-0x44].present?ESP_OK:ESP_ERR_NOT_FOUND; }

esp_err_t board_i2c_transmit(i2c_master_dev_handle_t d,uint8_t address,const uint8_t *bytes,size_t size,int timeout)
{
    assert(d==&devices[address-0x44]);
    if (++transport_calls == busy_at_call) return BOARD_I2C_ERR_BUSY;
    clock_us+=100+bus_wait_us;
    unsigned waited=bus_wait_us;bus_wait_us=0;
    if(waited>=(unsigned)timeout*1000)return ESP_ERR_TIMEOUT;
    if(!d->present)return ESP_ERR_NOT_FOUND;
    if(size==2) {assert((bytes[0]&0xf3)==0x40);unsigned reg=(bytes[0]>>2)&3;
        if(reg!=0 || !d->ignore_mux_write)d->registers[reg]=bytes[1];}
    else if(bytes[0]==ADS122_RESET) {memset(d->registers,0,4);d->count=0;d->ready=false;d->ready_at=0;}
    else if(bytes[0]==ADS122_START) {assert(!(d->registers[1]&8));if(!d->frozen) {
        d->count+=d->wrong_count?2:1;d->ready_at=clock_us+d->conversion_delay_us;d->ready=!d->conversion_delay_us;}}
    else assert(false);
    return ESP_OK;
}

esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t d,uint8_t address,const uint8_t *tx,size_t txlen,uint8_t *rx,size_t rxlen,int timeout)
{
    assert(d==&devices[address-0x44]);
    if (++transport_calls == busy_at_call) return BOARD_I2C_ERR_BUSY;
    clock_us+=100+bus_wait_us;
    unsigned waited=bus_wait_us;bus_wait_us=0;
    if(waited>=(unsigned)timeout*1000)return ESP_ERR_TIMEOUT;
    if(!d->present)return ESP_ERR_NOT_FOUND;
    if(!d->frozen && d->ready_at && clock_us>=d->ready_at)d->ready=true;
    assert(txlen==1 && d->registers[2]==0x60);
    size_t payload;
    if(tx[0]==ADS122_RDATA) {
        assert(rxlen==6 && d->ready);
        unsigned ch=(d->registers[0]>>4)-8;assert(ch<4);
        uint32_t raw=d->raw[ch];rx[0]=d->count;rx[1]=raw>>16;rx[2]=raw>>8;rx[3]=raw;
        payload=4;d->ready=false;d->ready_at=0;++d->data_reads;
    } else {
        assert((tx[0]&0xf3)==0x20 && rxlen==3);
        unsigned reg=(tx[0]>>2)&3;rx[0]=d->registers[reg];if(reg==2 && d->ready)rx[0]|=0x80;payload=1;
    }
    uint16_t crc=ads122_crc16(rx,payload);rx[payload]=crc>>8;rx[payload+1]=crc;
    if(d->corrupt_crc)rx[payload]^=1;
    return ESP_OK;
}

esp_err_t nvs_open(const char *name,int mode,nvs_handle_t *handle) {assert(!strcmp(name,"optical_cal"));(void)mode;*handle=1;return ESP_OK;}
static int key_index(const char *key) {assert(!strcmp(key,"eye44_v1")||!strcmp(key,"eye45_v1"));return !strcmp(key,"eye44_v1")?0:1;}
esp_err_t nvs_get_blob(nvs_handle_t handle,const char *key,void *out,size_t *size)
{(void)handle;int i=key_index(key);if(!flash_present[i])return ESP_ERR_NOT_FOUND;assert(*size>=sizeof(flash_cal[i]));*size=sizeof(flash_cal[i]);memcpy(out,&flash_cal[i],*size);return ESP_OK;}
esp_err_t nvs_set_blob(nvs_handle_t handle,const char *key,const void *data,size_t size)
{(void)handle;if(nvs_fail)return ESP_FAIL;int i=key_index(key);assert(size==sizeof(flash_cal[i]));memcpy(&flash_cal[i],data,size);flash_present[i]=true;return ESP_OK;}
esp_err_t nvs_commit(nvs_handle_t handle) {(void)handle;return nvs_fail?ESP_FAIL:ESP_OK;}
void nvs_close(nvs_handle_t handle) {(void)handle;}

static esp_err_t convert(eye_context_t *e,unsigned ch)
{
    int64_t started=0;
    esp_err_t err=start_channel(e,ch,&started);
    if(err==ESP_OK)err=read_channel(e,ch,started);
    return err;
}

int main(void)
{
    clock_us=100000;
    assert(optical_eye_start()==ESP_OK);
    assert(device_speed[0]==400000 && device_speed[1]==400000);
    eye_context_t *e=&s_eyes[0];
    connect_eye(e);assert(!e->status.online && e->status.last_error==ESP_ERR_NOT_FOUND);
    devices[0].present=true;connect_eye(e);assert(e->status.online && e->counter==0);
    /* A shared-bus wait longer than 10 ms must not be mistaken for a missing ADC. */
    uint8_t register_value;
    bus_wait_us=20000;assert(read_register(e,1,&register_value)==ESP_OK && register_value==ADS122_REG1);
    assert(e->status.io_success_over_10ms==1 && e->status.io_success_max_us==20100 &&
           !strcmp(e->status.io_slowest_stage,"read_register"));
    bus_wait_us=60000;assert(read_register(e,1,&register_value)==ESP_ERR_TIMEOUT);
    assert(e->status.io_success_over_10ms==1 && e->status.io_success_max_us==20100);
    fault(e,ESP_ERR_TIMEOUT);
    assert(e->status.i2c_timeouts==1 && e->status.conversion_timeouts==0 &&
           !strcmp(e->status.last_fault_stage,"read_register") && e->status.last_fault_register==1);
    assert(e->status.i2c_target_hz==100000 && e->status.i2c_hz==400000 && e->status.i2c_fallbacks==1);
    connect_eye(e);
    assert(device_speed[0]==100000 && device_speed[1]==400000 && device_removals==1 &&
           e->status.i2c_hz==100000 && e->status.i2c_fallbacks==1);
    for(int ch=0;ch<4;++ch)devices[0].raw[ch]=1000000+ch*10000;
    for(int ch=0;ch<4;++ch) {assert(convert(e,ch)==ESP_OK);assert(e->pending_frame.raw[ch]==devices[0].raw[ch]);}
    /* Production start performs MUX readback during conversion and does not
     * depend on an unconditional 2 ms sleep. DRDY still waits for a late ADC. */
    int64_t conversion_begin=clock_us;
    assert(convert(e,0)==ESP_OK && clock_us-conversion_begin==500);
    e->verify_mux=false;
    conversion_begin=clock_us;
    assert(convert(e,0)==ESP_OK && clock_us-conversion_begin==400);
    e->verify_mux=true;
    devices[0].conversion_delay_us=800;
    conversion_begin=clock_us;
    assert(convert(e,1)==ESP_OK && clock_us-conversion_begin>=1000);
    devices[0].conversion_delay_us=0;
    unsigned reads=devices[0].data_reads;
    devices[0].ignore_mux_write=true;
    assert(convert(e,2)==ESP_ERR_INVALID_RESPONSE && devices[0].data_reads==reads);
    devices[0].ignore_mux_write=false;connect_eye(e);
    devices[0].count=255;e->counter=255;assert(convert(e,0)==ESP_OK && e->counter==0);
    devices[0].corrupt_crc=true;assert(convert(e,0)==ESP_ERR_INVALID_CRC && e->status.crc_errors==1);devices[0].corrupt_crc=false;
    fault(e,ESP_ERR_INVALID_CRC);assert(!e->status.online && !e->status.measurement.angle_valid);
    connect_eye(e);devices[0].wrong_count=true;assert(convert(e,0)==ESP_ERR_INVALID_RESPONSE && e->status.sequence_errors==1);devices[0].wrong_count=false;
    connect_eye(e);devices[0].frozen=true;int64_t before=clock_us;assert(convert(e,0)==ESP_ERR_TIMEOUT && clock_us-before<30000);
    fault(e,ESP_ERR_TIMEOUT);assert(e->status.conversion_timeouts==1 && !strcmp(e->status.last_fault_stage,"wait_drdy"));devices[0].frozen=false;
    connect_eye(e);devices[0].registers[1]^=8;assert(verify_registers(e,0)==ESP_ERR_INVALID_RESPONSE);
    connect_eye(e);devices[0].present=false;assert(convert(e,0)==ESP_ERR_NOT_FOUND);devices[0].present=true;connect_eye(e);
    /* Both endpoints can exist without resetting the other ADC. */
    devices[1].present=true;devices[0].count=17;connect_eye(&s_eyes[1]);assert(devices[0].count==17);
    optical_command_t cmd={.kind=EYE_DARK,.eye=2};assert(optical_eye_command(&cmd)==ESP_ERR_INVALID_ARG);
    cmd.eye=0;ota_busy=true;assert(optical_eye_command(&cmd)==ESP_ERR_INVALID_STATE);ota_busy=false;
    assert(optical_eye_command(&cmd)==ESP_OK && cmd.id>0);assert(optical_eye_command(&cmd)==ESP_ERR_INVALID_STATE);queue_full=false;
    double mean[]={1,1.01,.99,1}, sd[]={.001,.001,.001,.001};
    assert(optical_calibrate_dark(&e->status.calibration,mean,sd));e->status.dirty=true;
    assert(save_calibration(e,0)==ESP_OK && e->status.saved && !e->status.dirty);
    optical_calibration_default(&e->status.calibration);assert(load_calibration(e,0)==ESP_OK && e->status.calibration.dark[1]==1.01);
    assert(load_calibration(&s_eyes[1],1)==ESP_ERR_NOT_FOUND);
    flash_cal[0].mapping^=1;optical_calibration_t valid=e->status.calibration;assert(load_calibration(e,0)==ESP_ERR_INVALID_RESPONSE && !memcmp(&valid,&e->status.calibration,sizeof(valid)));flash_cal[0].mapping^=1;
    nvs_fail=true;e->status.dirty=true;assert(save_calibration(e,0)==ESP_FAIL && e->status.dirty);nvs_fail=false;
    /* Captures require new complete stable frames, and faults cancel them. */
    e->status.updated_us=clock_us;cmd=(optical_command_t){.kind=EYE_DARK,.eye=0,.id=5};process_command(&cmd);assert(e->status.capture_kind==EYE_DARK);
    fault(e,ESP_ERR_TIMEOUT);assert(!e->status.capture_kind && !strcmp(e->status.message,"capture_failed_connection"));
    connect_eye(e);e->status.updated_us=clock_us;process_command(&cmd);
    for(int n=0;n<200 && e->status.capture_kind;++n) {
        clock_us+=25000;e->status.updated_us=clock_us;e->status.frame.read_us[0]=clock_us-10000;
        for(int q=0;q<4;++q)e->status.frame.raw[optical_quadrant_channel[q]]=(int32_t)llround(mean[q]*8388608/2.8);
        optical_measure(&e->status.calibration,e->status.frame.raw,&e->status.measurement);capture_frame(e);
    }
    assert(!e->status.capture_kind && !strcmp(e->status.message,"dark_ok") && e->status.capture_count>=64);
    assert(!e->status.measurement.angle_valid && !e->status.measurement.light_valid && e->status.dirty);
    /* Ring overflow exposes loss rather than duplicating old samples. */
    for(uint32_t i=1;i<=600;++i) {s_frames[(i-1)%OPTICAL_FRAME_CAPACITY].seq=i;s_frame_seq=i;}
    optical_frame_t frames[64];uint32_t oldest,latest,lost;
    assert(optical_eye_frames(0,frames,64,&oldest,&latest,&lost)==64 && oldest==89 && latest==600 && lost==88 && frames[0].seq==89);
    assert(optical_eye_frames(600,frames,64,&oldest,&latest,&lost)==0);
    /* Execute the production task through its first complete frame. */
    for (unsigned i=0; i<OPTICAL_EYE_COUNT; ++i)
        expected_frame_count[i] = s_eyes[i].status.frames + 1;
    stop_at_frame_delay = true;
    if (!setjmp(frame_finished)) optical_task(NULL);
    stop_at_frame_delay = false;
    /* A lock miss at every position in a normal dual-eye sweep must discard
     * only that eye's incomplete sweep, without reconnect or speed fallback.
     * The next sweep must contain four newly converted samples, not old data. */
    for (unsigned fail_at=1; fail_at<=32; ++fail_at) {
        for(unsigned i=0;i<2;++i) {
            connect_eye(&s_eyes[i]);
            s_eyes[i].mux_checked=true;
            s_eyes[i].verify_us=clock_us;
            s_eyes[i].status.i2c_target_hz=400000;
            s_eyes[i].status.i2c_hz=400000;
        }
        unsigned victim=((fail_at-1)%8<2 || ((fail_at-1)%8>=4 && (fail_at-1)%8<6))?0:1;
        uint32_t fallback=s_eyes[victim].status.i2c_fallbacks;
        uint32_t reconnects=s_eyes[victim].status.reconnects;
        uint32_t dropped=s_eyes[victim].status.dropped_sweeps;
        uint32_t waits=s_eyes[victim].status.bus_wait_timeouts;
        optical_frame_t previous=s_eyes[victim].status.frame;
        for(unsigned i=0;i<2;++i)expected_frame_count[i]=s_eyes[i].status.frames+(i!=victim);
        busy_at_call=transport_calls+fail_at;
        stop_at_frame_delay=true;
        if(!setjmp(frame_finished))optical_task(NULL);
        stop_at_frame_delay=false;busy_at_call=0;
        assert(s_eyes[victim].status.online && s_eyes[victim].status.i2c_target_hz==400000);
        assert(s_eyes[victim].status.reconnects==reconnects && s_eyes[victim].status.i2c_fallbacks==fallback);
        assert(s_eyes[victim].status.dropped_sweeps==dropped+1 && s_eyes[victim].status.bus_wait_timeouts==waits+1);
        assert(!s_eyes[victim].status.measurement.angle_valid);
        assert(!memcmp(&s_snapshot.eyes[victim].frame,&previous,sizeof(previous)));
        int64_t resume=clock_us;
        for(unsigned i=0;i<2;++i)expected_frame_count[i]=s_eyes[i].status.frames+1;
        stop_at_frame_delay=true;
        if(!setjmp(frame_finished))optical_task(NULL);
        stop_at_frame_delay=false;
        for(unsigned i=0;i<2;++i)for(unsigned ch=0;ch<4;++ch)
            assert(s_snapshot.eyes[i].frame.read_us[ch]>resume);
        assert(s_snapshot.eyes[victim].last_error==ESP_OK);
    }
    /* A persistent wrong MUX is rejected during the periodic audit before
     * any frame is published for that eye. The healthy eye still publishes. */
    devices[0].ignore_mux_write=true;
    s_eyes[0].verify_us=clock_us-1000001;
    expected_frame_count[0]=s_eyes[0].status.frames;
    expected_frame_count[1]=s_eyes[1].status.frames+1;
    stop_at_frame_delay=true;
    if(!setjmp(frame_finished))optical_task(NULL);
    stop_at_frame_delay=false;
    assert(!s_snapshot.eyes[0].online && s_snapshot.eyes[0].last_error==ESP_ERR_INVALID_RESPONSE);
    puts("PASS: 32 arbitration-fault positions, isolated incomplete-sweep discard, fresh recovery and periodic MUX audit");
    puts("PASS: production sampler register/read/CRC/counter/timeout/reconnect, queue, NVS isolation/failure/readback, capture cancel and ring overflow (mock hardware)");
    puts("PASS: complete four-channel sweeps are published before a one-tick lower-priority handoff (mock scheduler)");
    free(s_frames);
    return 0;
}
