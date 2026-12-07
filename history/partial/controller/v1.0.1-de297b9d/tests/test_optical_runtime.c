/* Test the production sampler with timed, latched ADC and I2C doubles.
 * Throughput here is a timing MODEL, never electrical/FreeRTOS validation. */
#include "test_sdk.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "../main/optical_eye.c"

_Static_assert(sizeof(optical_frame_t) == 64, "raw frame ABI changed");
struct fake_device {
    uint8_t registers[4], count;
    bool present, ready, converting, corrupt_crc, frozen, wrong_count, ignore_mux_write;
    int64_t ready_at;
    unsigned conversion_delay_us, data_reads, rreg_reads, pending_ch;
    int32_t raw[4], latched_raw;
} devices[2];
static int64_t clock_us, timer_at, task_stop_at;
static unsigned api_overhead_us=25, bus_wait_us, busy_at_call, transport_calls, busy_eye;
static unsigned device_speed[2], device_removals, blocked_waits, notifications, wake_latency_us;
static bool ota_busy, nvs_fail, timer_armed, timer_fail, task_fail;
static bool recording;
static uint32_t recorded[2];
static optical_frame_t last_record[2];
static optical_calibration_t flash_cal[2];
static bool flash_present[2];
static optical_command_t queued;
static bool queue_full;
static esp_timer_create_args_t timer_args;
static void (*owner_task)(void *);
static jmp_buf task_finished;

bool pool_sample_live(void) { return recording; }
void pool_sample_eye(const optical_frame_t *r,const optical_calibration_t *c)
{
    (void)c; assert(recording && r->eye < 2);
    for (unsigned q=0;q<4;++q) {
        assert(r->raw[q] == devices[r->eye].raw[q]);
        if (q) {
            assert((uint8_t)(r->counter[q]-r->counter[q-1])==1);
            assert(r->read_us[q]>r->read_us[q-1]);
        }
        if (recorded[r->eye]) assert(r->read_us[q]>last_record[r->eye].read_us[q]);
    }
    ++recorded[r->eye]; last_record[r->eye]=*r;
}
void pool_sample_eye_io(unsigned e,uint64_t t,esp_err_t err,const char *stage,int ch,int reg)
{ (void)t;(void)stage;(void)ch;(void)reg;assert(e<2 && err!=ESP_OK); }
int64_t esp_timer_get_time(void) { return clock_us; }
void vTaskDelay(unsigned ticks) { clock_us+=(int64_t)ticks*1000; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (void *)3; }
void xTaskNotifyGive(TaskHandle_t t) { assert(t==(void *)3);++notifications; }
uint32_t ulTaskNotifyTake(int clear,unsigned wait)
{
    assert(clear==pdTRUE);
    if (!notifications && wait) {
        assert(wait==portMAX_DELAY && timer_armed);
        ++blocked_waits; clock_us=timer_at+wake_latency_us;timer_armed=false;
        timer_args.callback(timer_args.arg);
        if (task_stop_at && clock_us>=task_stop_at) longjmp(task_finished,1);
    }
    unsigned result=notifications;notifications=0;return result;
}
esp_err_t esp_timer_create(const esp_timer_create_args_t *a,esp_timer_handle_t *out)
{ if(timer_fail)return ESP_ERR_NO_MEM;timer_args=*a;*out=(void *)4;return ESP_OK; }
esp_err_t esp_timer_start_once(esp_timer_handle_t h,uint64_t delay)
{ assert(h==(void *)4 && delay);timer_at=clock_us+(int64_t)delay;timer_armed=true;return ESP_OK; }
esp_err_t esp_timer_stop(esp_timer_handle_t h)
{ assert(h==(void *)4);bool armed=timer_armed;timer_armed=false;return armed?ESP_OK:ESP_ERR_INVALID_STATE; }
esp_err_t esp_timer_delete(esp_timer_handle_t h)
{ assert(h==(void *)4);timer_armed=false;return ESP_OK; }
uint32_t esp_random(void) { return 12345678; }
void *heap_caps_calloc(size_t n,size_t size,unsigned flags) { (void)flags;return calloc(n,size); }
bool ota_update_is_busy(void) { return ota_busy; }
i2c_master_bus_handle_t board_i2c_bus(void) { return (void *)1; }
QueueHandle_t xQueueCreate(unsigned count,size_t size)
{ assert(count==1 && size==sizeof(queued));return (void *)2; }
int xQueueSend(QueueHandle_t q,const void *d,unsigned wait)
{ (void)q;(void)wait;if(queue_full)return 0;memcpy(&queued,d,sizeof(queued));queue_full=true;return 1; }
int xQueueReceive(QueueHandle_t q,void *d,unsigned wait)
{ (void)q;(void)wait;if(!queue_full)return 0;memcpy(d,&queued,sizeof(queued));queue_full=false;return 1; }
void vQueueDelete(QueueHandle_t q) { (void)q; }
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,unsigned core)
{ (void)name;(void)stack;(void)arg;(void)handle;assert(core==0 && priority==3);owner_task=fn;return task_fail?0:pdPASS; }
esp_err_t board_i2c_add_device(const i2c_device_config_t *cfg,i2c_master_dev_handle_t *out)
{
    assert(cfg->device_address==0x44 || cfg->device_address==0x45);
    assert(cfg->scl_speed_hz==400000 || cfg->scl_speed_hz==100000);
    device_speed[cfg->device_address-0x44]=cfg->scl_speed_hz;
    *out=&devices[cfg->device_address-0x44];return ESP_OK;
}
esp_err_t board_i2c_remove_device(i2c_master_dev_handle_t d,uint8_t address)
{ assert(d==&devices[address-0x44]);++device_removals;return ESP_OK; }
esp_err_t board_i2c_probe(uint8_t address,int timeout)
{ (void)timeout;assert(address>=0x44 && address<=0x45);return devices[address-0x44].present?ESP_OK:ESP_ERR_NOT_FOUND; }
static void settle(struct fake_device *d,int64_t at)
{
    if(d->converting && !d->frozen && at>=d->ready_at) {
        d->count+=d->wrong_count?2:1;d->latched_raw=d->raw[d->pending_ch];
        d->ready=true;d->converting=false;
    }
}
static unsigned line_us(uint8_t address,unsigned clocks)
{ return (clocks*1000000U+device_speed[address-0x44]-1)/device_speed[address-0x44]; }
static esp_err_t begin_io(struct fake_device *d,uint8_t address,int timeout)
{
    assert(d==&devices[address-0x44]);
    if(++transport_calls==busy_at_call){clock_us+=50000;busy_eye=address-0x44;return BOARD_I2C_ERR_BUSY;}
    clock_us+=bus_wait_us;unsigned waited=bus_wait_us;bus_wait_us=0;
    if(waited>=(unsigned)timeout*1000)return ESP_ERR_TIMEOUT;
    return d->present?ESP_OK:ESP_ERR_NOT_FOUND;
}
esp_err_t board_i2c_transmit(i2c_master_dev_handle_t d,uint8_t address,const uint8_t *bytes,size_t size,int timeout)
{
    esp_err_t err=begin_io(d,address,timeout);if(err!=ESP_OK)return err;
    clock_us+=line_us(address,9*(1+(unsigned)size))+api_overhead_us;settle(d,clock_us);
    if(size==2) {
        assert((bytes[0]&0xf3)==0x40);unsigned reg=(bytes[0]>>2)&3;
        if(reg!=0 || !d->ignore_mux_write)d->registers[reg]=bytes[1];
    } else if(bytes[0]==ADS122_RESET) {
        memset(d->registers,0,4);d->count=0;d->ready=d->converting=false;d->latched_raw=0;
    } else if(bytes[0]==ADS122_START) {
        assert(!(d->registers[1]&8));
        d->pending_ch=(d->registers[0]>>4)-8;assert(d->pending_ch<4);
        d->ready_at=clock_us+d->conversion_delay_us;d->converting=true;d->ready=false;
    } else assert(false);
    return ESP_OK;
}
esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t d,uint8_t address,const uint8_t *tx,size_t txlen,uint8_t *rx,size_t rxlen,int timeout)
{
    esp_err_t err=begin_io(d,address,timeout);if(err!=ESP_OK)return err;
    assert(txlen==1 && d->registers[2]==0x60);
    /* Latch when RDATA reaches the ADC, not when the whole receive finishes. */
    settle(d,clock_us+line_us(address,18));
    size_t payload;
    if(tx[0]==ADS122_RDATA) {
        assert(rxlen==6);uint32_t raw=(uint32_t)d->latched_raw;
        rx[0]=d->count;rx[1]=raw>>16;rx[2]=raw>>8;rx[3]=raw;
        payload=4;d->ready=false;++d->data_reads;
    } else {
        assert((tx[0]&0xf3)==0x20 && rxlen==3);
        unsigned reg=(tx[0]>>2)&3;rx[0]=d->registers[reg];
        if(reg==2 && d->ready)rx[0]|=0x80;
        payload=1;++d->rreg_reads;
    }
    uint16_t crc=ads122_crc16(rx,payload);rx[payload]=crc>>8;rx[payload+1]=crc;
    if(d->corrupt_crc)rx[payload]^=1;
    clock_us+=line_us(address,9*(3+(unsigned)rxlen))+api_overhead_us;
    return ESP_OK;
}
esp_err_t nvs_open(const char *name,int mode,nvs_handle_t *h)
{ assert(!strcmp(name,"optical_cal"));(void)mode;*h=1;return ESP_OK; }
static int key_index(const char *key)
{ assert(!strcmp(key,"eye44_v1")||!strcmp(key,"eye45_v1"));return !strcmp(key,"eye44_v1")?0:1; }
esp_err_t nvs_get_blob(nvs_handle_t h,const char *key,void *out,size_t *size)
{ (void)h;int i=key_index(key);if(!flash_present[i])return ESP_ERR_NOT_FOUND;assert(*size>=sizeof(flash_cal[i]));*size=sizeof(flash_cal[i]);memcpy(out,&flash_cal[i],*size);return ESP_OK; }
esp_err_t nvs_set_blob(nvs_handle_t h,const char *key,const void *data,size_t size)
{ (void)h;if(nvs_fail)return ESP_FAIL;int i=key_index(key);assert(size==sizeof(flash_cal[i]));memcpy(&flash_cal[i],data,size);flash_present[i]=true;return ESP_OK; }
esp_err_t nvs_commit(nvs_handle_t h) { (void)h;return nvs_fail?ESP_FAIL:ESP_OK; }
void nvs_close(nvs_handle_t h) { (void)h; }

static esp_err_t convert(eye_context_t *e,unsigned ch)
{
    int64_t started=0;esp_err_t err=start_channel(e,ch,&started);
    if(err!=ESP_OK)return err;
    clock_us=started+EYE_CONVERSION_WAIT_US;
    bool ready=false;
    while(!ready && err==ESP_OK) {
        err=read_channel(e,ch,started,&ready);
        if(!ready && err==ESP_OK)clock_us+=EYE_COUNTER_RETRY_US;
    }
    return err;
}
static void run_for(int64_t duration)
{
    int64_t end=clock_us+duration;
    while(clock_us<end) sampler_wait(scheduler_step());
}
static void normal_pair(bool audit)
{
    for(unsigned i=0;i<2;++i) {
        devices[i].present=true;devices[i].frozen=devices[i].corrupt_crc=devices[i].wrong_count=devices[i].ignore_mux_write=false;
        devices[i].conversion_delay_us=542;s_eyes[i].status.i2c_target_hz=400000;
        connect_eye(&s_eyes[i]);assert(s_eyes[i].status.online);
        s_eyes[i].mux_checked=!audit;s_eyes[i].verify_us=clock_us;
        for(unsigned ch=0;ch<4;++ch)devices[i].raw[ch]=(int32_t)(1000000+i*200000+ch*10000);
    }
    for(unsigned i=0;i<2;++i)s_eyes[i].next_us=clock_us+i*500;
}

int main(void)
{
    clock_us=100000;timer_fail=true;
    assert(optical_eye_start()==ESP_ERR_NO_MEM && !s_commands && !s_frames);timer_fail=false;
    task_fail=true;assert(optical_eye_start()==ESP_ERR_NO_MEM && !s_wake_timer && !s_commands);task_fail=false;
    assert(optical_eye_start()==ESP_OK && owner_task);s_sampler_task=xTaskGetCurrentTaskHandle();
    eye_context_t *e=&s_eyes[0];connect_eye(e);assert(!e->status.online && e->status.last_error==ESP_ERR_NOT_FOUND);
    devices[0].present=true;devices[0].conversion_delay_us=542;connect_eye(e);
    assert(e->status.online && e->counter==0);
    uint8_t reg;bus_wait_us=20000;assert(read_register(e,1,&reg)==ESP_OK && reg==ADS122_REG1);
    assert(e->status.io_success_over_10ms==1 && e->status.io_success_max_us>=20000);
    bus_wait_us=60000;assert(read_register(e,1,&reg)==ESP_ERR_TIMEOUT);fault(e,ESP_ERR_TIMEOUT);
    assert(e->status.i2c_timeouts==1 && e->status.conversion_timeouts==0 && e->status.i2c_target_hz==100000);
    connect_eye(e);assert(device_speed[0]==100000 && device_speed[1]==400000 && device_removals>=1);
    e->status.i2c_target_hz=400000;connect_eye(e);
    for(unsigned ch=0;ch<4;++ch) {
        devices[0].raw[ch]=(int32_t)ch*10000-500000;
        assert(convert(e,ch)==ESP_OK && e->pending_frame.raw[ch]==devices[0].raw[ch]);
    }
    e->verify_mux=false;unsigned old_rreg=devices[0].rreg_reads;
    assert(convert(e,0)==ESP_OK && devices[0].rreg_reads==old_rreg);
    devices[0].conversion_delay_us=1800;unsigned retry=e->status.not_ready_reads;
    assert(convert(e,1)==ESP_OK && e->status.not_ready_reads>retry);
    devices[0].conversion_delay_us=542;
    devices[0].count=e->counter=255;assert(convert(e,0)==ESP_OK && e->counter==0);
    devices[0].corrupt_crc=true;assert(convert(e,0)==ESP_ERR_INVALID_CRC);devices[0].corrupt_crc=false;connect_eye(e);
    devices[0].wrong_count=true;assert(convert(e,0)==ESP_ERR_INVALID_RESPONSE);devices[0].wrong_count=false;connect_eye(e);
    devices[0].frozen=true;int64_t before=clock_us;assert(convert(e,0)==ESP_ERR_TIMEOUT && clock_us-before<30000);
    fault(e,ESP_ERR_TIMEOUT);assert(e->status.conversion_timeouts==1 && e->status.i2c_target_hz==400000);
    devices[0].frozen=false;connect_eye(e);devices[0].registers[1]^=8;assert(verify_registers(e,0)==ESP_ERR_INVALID_RESPONSE);
    connect_eye(e);devices[0].ignore_mux_write=true;assert(convert(e,2)==ESP_ERR_INVALID_RESPONSE);devices[0].ignore_mux_write=false;
    connect_eye(e);devices[0].present=false;assert(convert(e,0)==ESP_ERR_NOT_FOUND);devices[0].present=true;
    devices[1].present=true;devices[0].count=17;connect_eye(&s_eyes[1]);assert(devices[0].count==17);

    optical_command_t cmd={.kind=EYE_DARK,.eye=2};assert(optical_eye_command(&cmd)==ESP_ERR_INVALID_ARG);
    cmd.eye=0;ota_busy=true;assert(optical_eye_command(&cmd)==ESP_ERR_INVALID_STATE);ota_busy=false;
    assert(optical_eye_command(&cmd)==ESP_OK && cmd.id>0);assert(optical_eye_command(&cmd)==ESP_ERR_INVALID_STATE);queue_full=false;
    double mean[]={1,1.01,.99,1},sd[]={.001,.001,.001,.001};
    assert(optical_calibrate_dark(&e->status.calibration,mean,sd));e->status.dirty=true;
    assert(save_calibration(e,0)==ESP_OK && e->status.saved && !e->status.dirty);
    optical_calibration_default(&e->status.calibration);assert(load_calibration(e,0)==ESP_OK && e->status.calibration.dark[1]==1.01);
    assert(load_calibration(&s_eyes[1],1)==ESP_ERR_NOT_FOUND);
    flash_cal[0].mapping^=1;optical_calibration_t valid=e->status.calibration;
    assert(load_calibration(e,0)==ESP_ERR_INVALID_RESPONSE && !memcmp(&valid,&e->status.calibration,sizeof(valid)));flash_cal[0].mapping^=1;
    nvs_fail=true;e->status.dirty=true;assert(save_calibration(e,0)==ESP_FAIL && e->status.dirty);nvs_fail=false;
    connect_eye(e);e->status.updated_us=clock_us;cmd=(optical_command_t){.kind=EYE_DARK,.eye=0,.id=5};process_command(&cmd);
    fault(e,ESP_ERR_TIMEOUT);assert(!e->status.capture_kind && !strcmp(e->status.message,"capture_failed_connection"));
    connect_eye(e);e->status.updated_us=clock_us;process_command(&cmd);
    for(int n=0;n<200 && e->status.capture_kind;++n) {
        clock_us+=25000;e->status.updated_us=clock_us;e->status.frame.read_us[0]=clock_us-10000;
        for(int q=0;q<4;++q)e->status.frame.raw[optical_quadrant_channel[q]]=(int32_t)llround(mean[q]*8388608/2.8);
        optical_measure(&e->status.calibration,e->status.frame.raw,&e->status.measurement);capture_frame(e);
    }
    assert(!e->status.capture_kind && !strcmp(e->status.message,"dark_ok") && e->status.capture_count>=64);
    for(uint32_t i=1;i<=600;++i){s_frames[(i-1)%OPTICAL_FRAME_CAPACITY].seq=i;s_frame_seq=i;}
    optical_frame_t frames[64];uint32_t oldest,latest,lost;
    assert(optical_eye_frames(0,frames,64,&oldest,&latest,&lost)==64 && oldest==89 && latest==600 && lost==88 && frames[0].seq==89);
    assert(optical_eye_frames(600,frames,64,&oldest,&latest,&lost)==0);

    /* First + periodic audits, real conversion delay, no stale-channel results. */
    normal_pair(true);recording=true;unsigned waits=blocked_waits;
    uint32_t counts[2]={s_eyes[0].status.frames,s_eyes[1].status.frames};before=clock_us;run_for(3000000);
    for(unsigned i=0;i<2;++i) {
        double hz=(s_eyes[i].status.frames-counts[i])*1e6/(clock_us-before);
        printf("MODEL 400k, 25us/API, 542us conversion: eye%u %.3f Hz, %u frame overruns\n",i,hz,s_eyes[i].status.frame_overruns);
        assert(hz>245 && hz<=250.1 && recorded[i]>700 && s_eyes[i].mux_checked);
    }
    assert(blocked_waits>waits+500);
    /* Slow APIs, wake jitter, and safe-bus fallback must lower observed rate. */
    api_overhead_us=100;wake_latency_us=30;normal_pair(false);before=clock_us;
    counts[0]=e->status.frames;run_for(1200000);
    double slow_hz=(e->status.frames-counts[0])*1e6/(clock_us-before);
    printf("MODEL 400k, 100us/API, 30us wake jitter: %.3f Hz\n",slow_hz);assert(slow_hz<245 && slow_hz>100);
    api_overhead_us=25;wake_latency_us=0;
    for(unsigned i=0;i<2;++i){s_eyes[i].status.i2c_target_hz=100000;connect_eye(&s_eyes[i]);}
    counts[0]=e->status.frames;before=clock_us;run_for(1200000);
    double safe_hz=(e->status.frames-counts[0])*1e6/(clock_us-before);
    printf("MODEL 100k fallback: %.3f Hz\n",safe_hz);assert(safe_hz<150 && safe_hz>30);
    recording=false;
    normal_pair(false);devices[0].frozen=true;
    counts[0]=e->status.frames;counts[1]=s_eyes[1].status.frames;run_for(40000);
    assert(!e->status.online && e->status.frames==counts[0] && e->status.i2c_target_hz==400000);
    assert(s_eyes[1].status.frames-counts[1]>=8); /* A stalled ADC does not stall its peer. */

    /* Fault every transaction position in a normal pair of four-channel sweeps. */
    for(unsigned fail_at=1;fail_at<=24;++fail_at) {
        normal_pair(false);run_for(8000);normal_pair(false);
        uint32_t drop[2],fallback[2],reconnect[2];optical_frame_t previous[2];
        for(unsigned i=0;i<2;++i){drop[i]=s_eyes[i].status.dropped_sweeps;fallback[i]=s_eyes[i].status.i2c_fallbacks;reconnect[i]=s_eyes[i].status.reconnects;previous[i]=s_eyes[i].status.frame;}
        busy_at_call=transport_calls+fail_at;
        while(transport_calls<busy_at_call) {
            for(unsigned i=0;i<2;++i)previous[i]=s_eyes[i].status.frame;
            sampler_wait(scheduler_step());
        }
        unsigned victim=busy_eye;busy_at_call=0;
        assert(s_eyes[victim].status.online && s_eyes[victim].status.i2c_target_hz==400000);
        assert(s_eyes[victim].status.dropped_sweeps==drop[victim]+1);
        assert(s_eyes[victim].status.i2c_fallbacks==fallback[victim] && s_eyes[victim].status.reconnects==reconnect[victim]);
        assert(!memcmp(&previous[victim],&s_eyes[victim].status.frame,sizeof(previous[victim])));
        int64_t resume=clock_us;uint32_t count=s_eyes[victim].status.frames;
        while(s_eyes[victim].status.frames==count)sampler_wait(scheduler_step());
        for(unsigned ch=0;ch<4;++ch)assert(s_eyes[victim].status.frame.read_us[ch]>resume);
        assert(s_eyes[victim].status.last_error==ESP_OK);
    }
    normal_pair(false);run_for(1000);uint32_t ota_calls=transport_calls;
    ota_busy=true;scheduler_step();assert(transport_calls==ota_calls && !e->waiting && !e->received_mask && !e->counter_valid);
    clock_us+=20000;scheduler_step();assert(transport_calls==ota_calls);
    ota_busy=false;before=clock_us;run_for(15000);
    for(unsigned i=0;i<2;++i)for(unsigned ch=0;ch<4;++ch)assert(s_eyes[i].status.frame.read_us[ch]>before);
    normal_pair(true);devices[0].ignore_mux_write=true;counts[0]=e->status.frames;counts[1]=s_eyes[1].status.frames;run_for(20000);
    assert(!e->status.online && e->status.last_error==ESP_ERR_INVALID_RESPONSE && e->status.frames==counts[0]);
    assert(s_eyes[1].status.frames>counts[1]);
    normal_pair(false);task_stop_at=clock_us+10000;
    if(!setjmp(task_finished))owner_task(NULL);
    task_stop_at=0;
    puts("PASS: timer/task startup cleanup, asynchronous dual ADC scheduling, periodic MUX audit, real-time backoff and notification blocking");
    puts("PASS: 24 arbitration fault positions, counter resync, CRC, duplicate/new/wrapped/skipped counter, timeout, unplug, fallback, isolated recovery");
    puts("PASS: OTA pause discards partial frames, 64-byte ABI, recording timestamps, ring loss, queue, NVS isolation/failure, capture cancellation");
    free(s_frames);return 0;
}
