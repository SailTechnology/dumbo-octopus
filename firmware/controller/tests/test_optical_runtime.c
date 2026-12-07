/* Test the production sampler with timed, latched ADC and I2C doubles.
 * Throughput here is a timing MODEL, never electrical/FreeRTOS validation. */
#include "test_sdk.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "../main/optical_eye.c"
#define TAG POWER_TAG
#define s_lock power_lock
#define s_snapshot power_snapshot
#include "../main/power_monitor.c"
#undef s_snapshot
#undef s_lock
#undef TAG

_Static_assert(sizeof(optical_frame_t) == 64, "raw frame ABI changed");
struct fake_device {
    uint8_t registers[4], count;
    bool present, ready, converting, corrupt_crc, frozen, wrong_count, ignore_mux_write;
    int64_t ready_at;
    unsigned conversion_delay_us, data_reads, rreg_reads, pending_ch, latched_ch;
    int64_t read_completed_us[4];
    int32_t raw[4], latched_raw;
} devices[2], ina_devices[2];
static unsigned ina_speed[2], ina_reads, adc_reads;
static uint16_t ina_config[2];
static bool ina_error_once, ina_lock, servo_enabled=true, servo_probe;
static int64_t clock_us, timer_at, task_stop_at;
static unsigned api_overhead_us=25, bus_wait_us, busy_at_call, transport_calls, busy_eye;
static unsigned device_speed[2], device_removals, blocked_waits, notifications, wake_latency_us;
static bool ota_busy, nvs_fail, timer_armed, timer_fail, task_fail;
static bool hw_timer_armed, hw_timer_dropped;
static int64_t hw_timer_at;
static unsigned hw_count_delay_us, hw_arm_delay_us;
static gptimer_event_callbacks_t hw_timer_callbacks;
static void *hw_timer_context;
static unsigned effective_fast_hz=400000, model_wake_max, random_state=12345;
static unsigned cpu_period_us, cpu_stall_us;
static int64_t next_cpu_us, next_battery_us;
static bool simulation;
static unsigned frame_work_us;
static unsigned record_start[2], max_current_age_ms;
static bool no_psram;
static int64_t first_t[2][4], last_t[2][4], max_dt[2][4];
static unsigned dt_count[2][4], dt_bins[2][4][2001];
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
static bool direct_fail_once, pending_boot, imu_stale;
static unsigned direct_calls, sampler_priority = 5;
static uint64_t rom_busy_us;
static bool link_lease, link_requested, link_ready;
static uint32_t link_generation=40, link_raw_count, link_restore_acks, link_gap_count;
static uint8_t link_counter_previous;
static uint8_t link_eye=1,link_channel=2,link_next_route;
static bool link_followup;
static uint32_t link_visits[8];
static uint64_t link_last_raw_us;
static const char *link_abort_reason;
bool optical_link_busy(void) { return link_lease; }
void optical_link_tick(uint64_t now) { (void)now; }
bool optical_link_sampling_request(uint32_t *gen,uint8_t *eye,uint8_t *ch)
{ if(!link_requested)return false;*gen=link_generation;*eye=link_eye;*ch=link_channel;return true; }
void optical_link_sampler_ready(uint32_t gen,bool ready,const char *reason)
{
    assert(gen==link_generation && reason);link_ready=ready;
    if(ready)++link_visits[link_eye*4+link_channel];
    else if(!strcmp(reason,"standard_restored")) {
        assert(devices[link_eye].registers[1]==ADS122_REG1);
        ++link_restore_acks;
        if(link_followup) {
            link_followup=false;link_eye=link_next_route/4;link_channel=link_next_route%4;
            link_generation++;link_raw_count=0;link_requested=true;
        }
    } else {
        link_requested=false;link_abort_reason=reason;
    }
}
void optical_link_abort(const char *reason)
{ if(link_requested){link_requested=false;link_abort_reason=reason;} }
void optical_link_raw(uint32_t gen,uint64_t us,int32_t raw,uint8_t counter,uint8_t flags)
{
    assert(gen==link_generation && link_ready && link_requested);
    assert(devices[link_eye].registers[1]==ADS122_REG1_CONTINUOUS && raw==devices[link_eye].raw[link_channel]);
    if(link_raw_count) {
        assert(us>link_last_raw_us);
        if((uint8_t)(counter-link_counter_previous)!=1)assert(flags&1);
    }
    if(flags&1)++link_gap_count;
    link_counter_previous=counter;link_last_raw_us=us;++link_raw_count;
}

bool pool_sample_live(void) { return recording; }
void pool_sample_eye(const optical_frame_t *r,const optical_calibration_t *c)
{
    (void)c; assert(recording && r->eye < 2);
    for (unsigned q=0;q<4;++q) {
        assert(r->raw[q] == devices[r->eye].raw[q]);
        assert(r->read_us[q] == devices[r->eye].read_completed_us[q]);
        if (q) {
            assert((uint8_t)(r->counter[q]-r->counter[q-1])==1);
            assert(r->read_us[q]>r->read_us[q-1]);
        }
        if (recorded[r->eye]) assert(r->read_us[q]>last_record[r->eye].read_us[q]);
    }
    if(simulation) for(unsigned q=0;q<4;++q) {
        unsigned i=r->eye;
        if(!first_t[i][q]) first_t[i][q]=r->read_us[q];
        if(last_t[i][q]) {
            int64_t dt=r->read_us[q]-last_t[i][q];
            ++dt_count[i][q];
            if(dt>max_dt[i][q])max_dt[i][q]=dt;
            unsigned bin=(unsigned)((dt+9)/10); if(bin>2000)bin=2000;
            ++dt_bins[i][q][bin];
        }
        last_t[i][q]=r->read_us[q];
    }
    ++recorded[r->eye]; last_record[r->eye]=*r;
    if (simulation) clock_us+=frame_work_us;
}
void pool_sample_eye_io(unsigned e,uint64_t t,esp_err_t err,const char *stage,int ch,int reg)
{ (void)t;(void)stage;(void)ch;(void)reg;assert(e<2 && err!=ESP_OK); }
int64_t esp_timer_get_time(void) { return clock_us; }
void vTaskDelay(unsigned ticks) { clock_us+=(int64_t)ticks*1000; }
void esp_rom_delay_us(uint32_t us) { clock_us += us; rom_busy_us += us; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (void *)3; }
void vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *woken)
{ assert(t==(void *)3);++notifications;*woken=pdTRUE; }
void esp_timer_isr_dispatch_need_yield(void) {}
uint32_t ulTaskNotifyTake(int clear,unsigned wait)
{
    assert(clear==pdTRUE);
    if (!notifications && wait) {
        bool hardware = hw_timer_armed;
        assert(hardware ? hw_timer_armed : timer_armed);
        if (hardware && hw_timer_dropped) {
            clock_us += (int64_t)wait*1000;
            return 0;
        }
        ++blocked_waits; random_state=random_state*1664525U+1013904223U;
        unsigned jitter=model_wake_max ? random_state%(model_wake_max+1) : wake_latency_us;
        clock_us=(hardware ? hw_timer_at : timer_at)+jitter;
        if(simulation && cpu_period_us && clock_us>=next_cpu_us) {
            clock_us+=cpu_stall_us; next_cpu_us=clock_us+cpu_period_us;
        }
        if (hardware) {
            hw_timer_armed = false;
            assert(hw_timer_callbacks.on_alarm((void *)8, NULL, hw_timer_context));
        } else {
            timer_armed = false;
            timer_args.callback(timer_args.arg);
        }
        if (task_stop_at && clock_us>=task_stop_at) longjmp(task_finished,1);
    }
    unsigned result=notifications;notifications=0;return result;
}
esp_err_t esp_timer_create(const esp_timer_create_args_t *a,esp_timer_handle_t *out)
{ assert(a->dispatch_method==ESP_TIMER_ISR);if(timer_fail)return ESP_ERR_NO_MEM;timer_args=*a;*out=(void *)4;return ESP_OK; }
esp_err_t esp_timer_start_once(esp_timer_handle_t h,uint64_t delay)
{ assert(h==(void *)4 && delay);timer_at=clock_us+(int64_t)delay;timer_armed=true;return ESP_OK; }
esp_err_t esp_timer_stop(esp_timer_handle_t h)
{ assert(h==(void *)4);bool armed=timer_armed;timer_armed=false;return armed?ESP_OK:ESP_ERR_INVALID_STATE; }
esp_err_t esp_timer_delete(esp_timer_handle_t h)
{ assert(h==(void *)4);timer_armed=false;return ESP_OK; }
esp_err_t gptimer_new_timer(const gptimer_config_t *config, gptimer_handle_t *out)
{
    assert(config->resolution_hz == 1000000 && config->intr_priority == 2);
    *out = (void *)8; return ESP_OK;
}
esp_err_t gptimer_register_event_callbacks(gptimer_handle_t h, const gptimer_event_callbacks_t *c, void *t)
{
    assert(h == (void *)8 && c->on_alarm);
    hw_timer_callbacks = *c; hw_timer_context = t; return ESP_OK;
}
esp_err_t gptimer_enable(gptimer_handle_t h) { assert(h == (void *)8); return ESP_OK; }
esp_err_t gptimer_start(gptimer_handle_t h) { assert(h == (void *)8); return ESP_OK; }
esp_err_t gptimer_disable(gptimer_handle_t h) { assert(h == (void *)8); return ESP_OK; }
esp_err_t gptimer_del_timer(gptimer_handle_t h) { assert(h == (void *)8); return ESP_OK; }
esp_err_t gptimer_get_raw_count(gptimer_handle_t h, uint64_t *out)
{
    assert(h == (void *)8);
    clock_us += hw_count_delay_us; hw_count_delay_us = 0;
    *out = clock_us; return ESP_OK;
}
esp_err_t gptimer_set_alarm_action(gptimer_handle_t h, const gptimer_alarm_config_t *alarm)
{
    assert(h == (void *)8);
    hw_timer_armed = alarm != NULL;
    if (alarm) {
        hw_timer_at = alarm->alarm_count;
        clock_us += hw_arm_delay_us; hw_arm_delay_us = 0;
    }
    return ESP_OK;
}
uint32_t esp_random(void) { return 12345678; }
void *heap_caps_calloc(size_t n,size_t size,unsigned flags) { (void)flags;return no_psram?NULL:calloc(n,size); }
bool ota_update_is_busy(void) { return ota_busy; }
bool ota_update_boot_confirmed(void) { return !pending_boot; }
void vTaskPrioritySet(TaskHandle_t task, unsigned priority)
{
    assert(!task && (priority == EYE_TASK_PRIORITY || priority == EYE_DIRECT_PRIORITY));
    sampler_priority = priority;
}
i2c_master_bus_handle_t board_i2c_bus(void) { return (void *)1; }
QueueHandle_t xQueueCreate(unsigned count,size_t size)
{ assert(count==1 && size==sizeof(queued));return (void *)2; }
int xQueueSend(QueueHandle_t q,const void *d,unsigned wait)
{ (void)q;(void)wait;if(queue_full)return 0;memcpy(&queued,d,sizeof(queued));queue_full=true;return 1; }
int xQueueReceive(QueueHandle_t q,void *d,unsigned wait)
{ (void)q;(void)wait;if(!queue_full)return 0;memcpy(d,&queued,sizeof(queued));queue_full=false;return 1; }
void vQueueDelete(QueueHandle_t q) { (void)q; }
int xTaskCreatePinnedToCore(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle,unsigned core)
{ (void)name;(void)stack;(void)arg;(void)handle;
    if(priority==4){assert(core==0);return pdPASS;}
    assert(core==1);
    assert(priority==5);owner_task=fn;return task_fail?0:pdPASS; }
esp_err_t board_i2c_add_device(const i2c_device_config_t *cfg,i2c_master_dev_handle_t *out)
{
    if(cfg->device_address==0x40 || cfg->device_address==0x41) {
        unsigned i=cfg->device_address-0x40;ina_speed[i]=cfg->scl_speed_hz;*out=&ina_devices[i];return ESP_OK;
    }
    assert(cfg->device_address==0x44 || cfg->device_address==0x45);
    assert(cfg->scl_speed_hz==400000 || cfg->scl_speed_hz==100000);
    device_speed[cfg->device_address-0x44]=cfg->scl_speed_hz;
    *out=&devices[cfg->device_address-0x44];return ESP_OK;
}
esp_err_t board_i2c_remove_device(i2c_master_dev_handle_t d,uint8_t address)
{ assert(d==(address<0x44? &ina_devices[address-0x40]:&devices[address-0x44]));++device_removals;return ESP_OK; }
esp_err_t board_i2c_probe(uint8_t address,int timeout)
{ (void)timeout;assert(address>=0x44 && address<=0x45);return devices[address-0x44].present?ESP_OK:ESP_ERR_NOT_FOUND; }
static void settle(struct fake_device *d,int64_t at)
{
    while(d->converting && !d->frozen && at>=d->ready_at) {
        d->count+=d->wrong_count?2:1;d->latched_ch=d->pending_ch;d->latched_raw=d->raw[d->pending_ch];
        d->ready=true;d->converting=(d->registers[1]&8)!=0;
        d->ready_at+=d->conversion_delay_us;
    }
}
static unsigned line_us(uint8_t address,unsigned clocks)
{
    unsigned speed=address<0x44?ina_speed[address-0x40]:device_speed[address-0x44];
    if(speed==400000)speed=effective_fast_hz;
    return (clocks*1000000U+speed-1)/speed;
}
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
    if(address<0x44){assert(size==3 && bytes[0]==0);ina_config[address-0x40]=(bytes[1]<<8)|bytes[2];clock_us+=line_us(address,36)+api_overhead_us;return ESP_OK;}
    esp_err_t err=begin_io(d,address,timeout);if(err!=ESP_OK)return err;
    clock_us+=line_us(address,9*(1+(unsigned)size))+api_overhead_us;settle(d,clock_us);
    if(size==2) {
        assert((bytes[0]&0xf3)==0x40);unsigned reg=(bytes[0]>>2)&3;
        if(reg!=0 || !d->ignore_mux_write)d->registers[reg]=bytes[1];
    } else if(bytes[0]==ADS122_RESET) {
        memset(d->registers,0,4);d->count=0;d->ready=d->converting=false;d->latched_raw=0;
    } else if(bytes[0]==ADS122_START) {
        d->pending_ch=(d->registers[0]>>4)-8;assert(d->pending_ch<4);
        d->ready_at=clock_us+d->conversion_delay_us;d->converting=true;d->ready=false;
    } else assert(false);
    return ESP_OK;
}
static unsigned pair_fail_stage;
esp_err_t board_i2c_transmit_pair(i2c_master_dev_handle_t d,uint8_t address,
    const uint8_t *mux,size_t n,const uint8_t *cmd,size_t m,int timeout)
{
    esp_err_t err=begin_io(d,address,timeout);if(err!=ESP_OK)return err;
    assert(n==2 && m==1 && mux[0]==ADS122_WREG(0) && cmd[0]==ADS122_START);
    if(pair_fail_stage==1)return ESP_FAIL;
    clock_us+=line_us(address,27);settle(d,clock_us);
    if(!d->ignore_mux_write)d->registers[0]=mux[1];
    if(pair_fail_stage==2)return ESP_FAIL;
    clock_us+=line_us(address,18);
    assert(!(d->registers[1]&8));
    d->pending_ch=(d->registers[0]>>4)-8;assert(d->pending_ch<4);
    d->ready_at=clock_us+d->conversion_delay_us;d->converting=true;d->ready=false;
    clock_us+=api_overhead_us;
    if(pair_fail_stage==3)return ESP_ERR_TIMEOUT;
    return ESP_OK;
}
esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t d,uint8_t address,const uint8_t *tx,size_t txlen,uint8_t *rx,size_t rxlen,int timeout)
{
    if(address<0x44) {
        assert(d==&ina_devices[address-0x40] && txlen==1 && rxlen==2);
        ++ina_reads;clock_us+=line_us(address,45)+api_overhead_us;
        if(ina_error_once){ina_error_once=false;return ESP_ERR_TIMEOUT;}
        unsigned word=tx[0]==0?ina_config[address-0x40]:tx[0]%2?0:6000;
        rx[0]=word>>8;rx[1]=word;return ESP_OK;
    }
    esp_err_t err=begin_io(d,address,timeout);if(err!=ESP_OK)return err;
    assert(txlen==1 && d->registers[2]==ADS122_REG2);
    /* Latch when RDATA reaches the ADC, not when the whole receive finishes. */
    settle(d,clock_us+line_us(address,18));
    size_t payload;
    if(tx[0]==ADS122_RDATA) {
        assert(rxlen==ADS122_RDATA_BYTES);uint32_t raw=(uint32_t)d->latched_raw;
        rx[0]=d->count;rx[1]=raw>>16;rx[2]=raw>>8;rx[3]=raw;
        payload=4;d->ready=false;++d->data_reads;
    } else {
        assert((tx[0]&0xf3)==0x20 && rxlen==ADS122_RREG_BYTES);
        unsigned reg=(tx[0]>>2)&3;rx[0]=d->registers[reg];
        if(reg==2 && d->ready)rx[0]|=0x80;
        payload=1;++d->rreg_reads;
    }
#if ADS122_CRC_ENABLED
    uint16_t crc=ads122_crc16(rx,payload);rx[payload]=crc>>8;rx[payload+1]=crc;
    if(d->corrupt_crc)rx[payload]^=1;
#else
    (void)payload;
#endif
    clock_us+=line_us(address,9*(3+(unsigned)rxlen))+api_overhead_us;
    if (tx[0]==ADS122_RDATA) d->read_completed_us[d->latched_ch]=clock_us;
    return ESP_OK;
}

bool board_i2c_optical_direct_available(void) { return true; }
static bool irq_wait_selected;
static bool host_clock_running;
esp_err_t eye_clock_start(const uint8_t channel[2],const uint8_t counters[2],int64_t ready_us)
{ (void)channel;(void)counters;(void)ready_us;host_clock_running=true;return ESP_OK; }
void eye_clock_stop(void){host_clock_running=false;}
size_t eye_clock_drain(eye_clock_sample_t *rows,size_t cap,eye_clock_stats_t *stats)
{ (void)rows;(void)cap;assert(host_clock_running);*stats=(eye_clock_stats_t){.fault=1};return 0; }
esp_err_t eye_clock_aux_read(uint8_t addr,uint8_t cmd,uint8_t *data,uint8_t size,int ch)
{ (void)addr;(void)cmd;(void)data;(void)size;(void)ch;return ESP_ERR_INVALID_STATE; }
esp_err_t board_i2c_optical_irq_wait(bool enabled)
{ irq_wait_selected=enabled; return ESP_OK; }

esp_err_t board_i2c_direct_read(uint8_t address, uint8_t command, uint8_t *data, uint8_t size)
{
    ++direct_calls;
    if (direct_fail_once) {
        direct_fail_once = false;
        return ESP_ERR_TIMEOUT;
    }
    const unsigned overhead = api_overhead_us;
    api_overhead_us = 12;
    i2c_master_dev_handle_t device = address < 0x44 ? &ina_devices[address-0x40] : &devices[address-0x44];
    esp_err_t err = board_i2c_transmit_receive(device, address, &command, 1, data, size, 1);
    api_overhead_us = overhead;
    return err;
}

esp_err_t board_i2c_optical_direct_start(uint8_t address, uint8_t mux)
{
    ++direct_calls;
    const uint8_t write[] = {ADS122_WREG(0), mux};
    const uint8_t start = ADS122_START;
    const unsigned overhead = api_overhead_us;
    api_overhead_us = 12;
    esp_err_t err = board_i2c_transmit_pair(&devices[address - 0x44], address,
        write, sizeof(write), &start, 1, 1);
    api_overhead_us = overhead;
    return err;
}
esp_err_t board_i2c_direct_read_timed(uint8_t address, uint8_t command,
    uint8_t *data, uint8_t size, int64_t *completed_us)
{
    esp_err_t err=board_i2c_direct_read(address,command,data,size);
    *completed_us=err==ESP_OK ? clock_us : 0;
    return err;
}
esp_err_t board_i2c_optical_direct_start_timed(uint8_t address, uint8_t mux, int64_t *completed_us)
{
    esp_err_t err=board_i2c_optical_direct_start(address,mux);
    *completed_us=err==ESP_OK ? clock_us : 0;
    return err;
}
esp_err_t board_i2c_optical_visit(uint8_t address, uint8_t previous_counter,
    uint8_t next_mux, board_i2c_eye_visit_t *result)
{
    *result=(board_i2c_eye_visit_t){0};
    esp_err_t err=board_i2c_direct_read_timed(address,ADS122_RDATA,result->data,
        sizeof(result->data),&result->read_us);
    if (err!=ESP_OK || (uint8_t)(result->data[0]-previous_counter)!=1) return err;
    result->start_submitted=true;
    return board_i2c_optical_direct_start_timed(address,next_mux,&result->started_us);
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

SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void *)7;}
int xSemaphoreTake(SemaphoreHandle_t h,unsigned wait){assert(h==(void *)7 && wait==0);if(ina_lock)return 0;ina_lock=true;return pdTRUE;}
int xSemaphoreGive(SemaphoreHandle_t h){assert(h==(void *)7 && ina_lock);ina_lock=false;return pdTRUE;}
TickType_t xTaskGetTickCount(void){return (TickType_t)(clock_us/1000);}
void vTaskDelayUntil(TickType_t *w,unsigned p){*w+=p;clock_us=(int64_t)*w*1000;}
esp_err_t board_i2c_init(void){return ESP_OK;}
void servo_test_get(servo_test_snapshot_t *s)
{memset(s,0,sizeof(*s));s->enabled=servo_enabled;s->deadline_ms=servo_probe?(uint64_t)(clock_us/1000+1000):0;}
void navigation_get(navigation_snapshot_t *nav)
{
    *nav = (navigation_snapshot_t){.sensor_ready = true, .samples = 1,
        .updated_ms = imu_stale ? 0 : (uint64_t)(clock_us / 1000)};
}
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c,adc_oneshot_unit_handle_t *o){(void)c;*o=(void *)5;return ESP_OK;}
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t d,int ch,const adc_oneshot_chan_cfg_t *c){(void)d;(void)ch;(void)c;return ESP_OK;}
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t d,int ch,int *raw){(void)d;(void)ch;*raw=1400;++adc_reads;return ESP_OK;}
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t d,int r,int *v){(void)d;(void)r;*v=1300;return ESP_OK;}
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c,adc_cali_handle_t *o){(void)c;*o=(void *)6;return ESP_OK;}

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
    while(clock_us<end) {
        if(simulation && clock_us>=next_battery_us){power_battery_step();next_battery_us=clock_us+100000;}
        sampler_wait(scheduler_step());
    }
}
static void normal_pair(bool audit)
{
    for(unsigned i=0;i<2;++i) {
        devices[i].present=true;devices[i].frozen=devices[i].corrupt_crc=devices[i].wrong_count=devices[i].ignore_mux_write=false;
        devices[i].conversion_delay_us=542;s_eyes[i].status.i2c_target_hz=400000;
        connect_eye(&s_eyes[i]);assert(s_eyes[i].status.online);
        s_eyes[i].mux_checked=!audit;s_eyes[i].audit_mask=audit?0x0f:0;s_eyes[i].verify_us=clock_us;
        for(unsigned ch=0;ch<4;++ch)devices[i].raw[ch]=(int32_t)(1000000+i*200000+ch*10000);
    }
    for(unsigned i=0;i<2;++i)s_eyes[i].next_us=s_eyes[i].slot_us=((clock_us/1000)+1)*1000+eye_phase(&s_eyes[i]);
}

static int simulate(int argc,char **argv)
{
    assert(argc==11 || argc==12);
    frame_work_us=(unsigned)atoi(argv[9]);
    servo_probe=atoi(argv[10])!=0;
    api_overhead_us=(unsigned)atoi(argv[1]);model_wake_max=(unsigned)atoi(argv[2]);
    effective_fast_hz=(unsigned)atoi(argv[3]);cpu_period_us=(unsigned)atoi(argv[4]);cpu_stall_us=(unsigned)atoi(argv[5]);
    unsigned seconds=(unsigned)atoi(argv[6]), pause_ms=(unsigned)atoi(argv[7]), fallback=(unsigned)atoi(argv[8]);
    clock_us=1000000;
    assert(optical_eye_start()==ESP_OK);s_wake_timer.owner=xTaskGetCurrentTaskHandle();
    assert(power_monitor_start()==ESP_OK);normal_pair(true);
    if(fallback)for(unsigned i=0;i<2;++i){s_eyes[i].status.i2c_target_hz=100000;connect_eye(&s_eyes[i]);}
    if (argc == 12 && atoi(argv[11])) {
        optical_command_t command = {.kind = EYE_SAMPLER, .direct = true,
            .timer_wait = atoi(argv[11]) == 2, .id = 1};
        process_command(&command);
        assert(s_direct_enabled && sampler_priority == EYE_DIRECT_PRIORITY);
    }
    simulation=true;next_cpu_us=clock_us+cpu_period_us;next_battery_us=clock_us;
    recording=true;
    run_for(2500000);
    /* Keep load identical across the measurement boundary. */
    memset(first_t,0,sizeof(first_t));memset(last_t,0,sizeof(last_t));memset(max_dt,0,sizeof(max_dt));
    memset(dt_count,0,sizeof(dt_count));memset(dt_bins,0,sizeof(dt_bins));
    memcpy(record_start,recorded,sizeof(record_start));
    printf("warmup_s=2.5 drops=%u/%u audits=%u/%u\n",s_eyes[0].status.dropped_sweeps,s_eyes[1].status.dropped_sweeps,s_eyes[0].status.register_audits,s_eyes[1].status.register_audits);
    uint32_t drops[2],missed[2],counts[2],early[2];
    for(unsigned i=0;i<2;++i){drops[i]=s_eyes[i].status.dropped_sweeps;missed[i]=s_eyes[i].status.missed_channel_slots;counts[i]=s_eyes[i].status.frames;early[i]=s_eyes[i].status.not_ready_reads;}
    uint32_t cursor=s_frame_seq,lost_sum=0,max_backlog=0;
    int64_t begin=clock_us,end=begin+(int64_t)seconds*1000000,next_pull=clock_us;
    unsigned ina_before=ina_reads,adc_before=adc_reads, forced_before=power_snapshot.ina_forced_reads;
    unsigned late_audits=0;
    while(clock_us<end) {
        if(clock_us>=next_battery_us){power_battery_step();next_battery_us+=100000;}
        if(clock_us>=next_pull) {
            int64_t elapsed=clock_us-begin;
            if(!(elapsed>=5000000 && elapsed<5000000+(int64_t)pause_ms*1000)) {
                optical_frame_t buf[OPTICAL_FRAME_BATCH];uint32_t oldest,latest,lost;
                size_t n=optical_eye_frames(cursor,buf,OPTICAL_FRAME_BATCH,&oldest,&latest,&lost);
                lost_sum+=lost;
                for(size_t j=0;j<n;++j)assert(buf[j].seq==cursor+lost+1+j);
                if(n)cursor=buf[n-1].seq;
                if(latest-cursor>max_backlog)max_backlog=latest-cursor;
            }
            next_pull+=100000;
        }
        for(unsigned q=0;q<5;++q) {
            const power_channel_t *c=&power_snapshot.channels[q];
            unsigned age=(unsigned)(clock_us/1000-c->updated_ms);
            assert(c->error==ESP_OK && c->updated_ms && age<1000);
            if(age>max_current_age_ms)max_current_age_ms=age;
        }
        for(unsigned i=0;i<2;++i)
            if(clock_us-s_eyes[i].verify_us>2000000) ++late_audits;
        sampler_wait(scheduler_step());
    }
    printf("model_seconds=%.6f api_us=%u wake_max_us=%u effective_fast_hz=%u cpu_period_us=%u cpu_stall_us=%u pause_ms=%u fallback=%u\n",(clock_us-begin)*1e-6,api_overhead_us,model_wake_max,effective_fast_hz,cpu_period_us,cpu_stall_us,pause_ms,fallback);
    for(unsigned i=0;i<2;++i)for(unsigned q=0;q<4;++q) {
        unsigned sum=0,p95=2000,p99=2000;
        for(unsigned b=0;b<=2000;++b){sum+=dt_bins[i][q][b];if(sum>=dt_count[i][q]*.95 && p95==2000)p95=b;if(sum>=dt_count[i][q]*.99){p99=b;break;}}
        assert(recorded[i]-record_start[i]==s_eyes[i].status.frames-counts[i] &&
            dt_count[i][q]+1==recorded[i]-record_start[i]);
        printf("eye=%u ch=%u frames=%u wall_hz=%.6f timestamp_hz=%.6f p95_ms=%.3f p99_ms=%.3f max_ms=%.3f drops=%u missed=%u crc=%u seq_errors=%u early=%u\n",i,q,s_eyes[i].status.frames-counts[i],(s_eyes[i].status.frames-counts[i])*1e6/(clock_us-begin),dt_count[i][q]*1e6/(last_t[i][q]-first_t[i][q]),p95*.01,p99*.01,max_dt[i][q]*.001,s_eyes[i].status.dropped_sweeps-drops[i],s_eyes[i].status.missed_channel_slots-missed[i],s_eyes[i].status.crc_errors,s_eyes[i].status.sequence_errors,s_eyes[i].status.not_ready_reads-early[i]);
    }
    printf("ina_reads=%u adc_reads=%u ina_last_scan_us=%u ina_forced=%u ina_deferred=%u ina_max_read_us=%u max_current_age_ms=%u consumer_lost=%u max_backlog=%u blocked_waits=%u audit_overdue_steps=%u\n",ina_reads-ina_before,adc_reads-adc_before,power_snapshot.ina_last_scan_us,power_snapshot.ina_forced_reads-forced_before,power_snapshot.ina_slot_deferrals,power_snapshot.ina_max_read_us,max_current_age_ms,lost_sum,max_backlog,blocked_waits,late_audits);
    assert(adc_reads-adc_before>=128*(seconds*10-1));
    assert(ina_reads-ina_before>=12*(seconds*(servo_probe?10:5)-1));
    return 0;
}

int main(int argc,char **argv)
{
    setvbuf(stdout,NULL,_IONBF,0);
    if(argc>1)return simulate(argc,argv);
    clock_us=100000;timer_fail=true;
    assert(optical_eye_start()==ESP_ERR_NO_MEM && !s_commands && !s_frames);timer_fail=false;
    no_psram=true;
    task_fail=true;assert(optical_eye_start()==ESP_ERR_NO_MEM && !s_wake_timer.handle && !s_commands);
    assert(s_frame_capacity==OPTICAL_FRAME_INTERNAL_CAPACITY);no_psram=false;task_fail=false;
    assert(optical_eye_start()==ESP_OK && owner_task);s_wake_timer.owner=xTaskGetCurrentTaskHandle();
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
    e->audit_mask=0;unsigned old_rreg=devices[0].rreg_reads;
    assert(convert(e,0)==ESP_OK && devices[0].rreg_reads==old_rreg);
    devices[0].conversion_delay_us=1800;unsigned retry=e->status.not_ready_reads;
    assert(convert(e,1)==ESP_OK && e->status.not_ready_reads>retry);
    devices[0].conversion_delay_us=542;
    devices[0].count=e->counter=255;assert(convert(e,0)==ESP_OK && e->counter==0);
#if ADS122_CRC_ENABLED
    devices[0].corrupt_crc=true;assert(convert(e,0)==ESP_ERR_INVALID_CRC);devices[0].corrupt_crc=false;connect_eye(e);
#endif
    devices[0].wrong_count=true;assert(convert(e,0)==ESP_ERR_INVALID_RESPONSE);devices[0].wrong_count=false;connect_eye(e);
    devices[0].frozen=true;int64_t before=clock_us;assert(convert(e,0)==ESP_ERR_TIMEOUT && clock_us-before<30000);
    fault(e,ESP_ERR_TIMEOUT);assert(e->status.conversion_timeouts==1 && e->status.i2c_target_hz==400000);
    devices[0].frozen=false;connect_eye(e);devices[0].registers[1]^=8;assert(verify_registers(e,0)==ESP_ERR_INVALID_RESPONSE);
    connect_eye(e);devices[0].ignore_mux_write=true;assert(convert(e,2)==ESP_OK);assert(verify_registers(e,2)==ESP_ERR_INVALID_RESPONSE);devices[0].ignore_mux_write=false;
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
        optical_measurement_t m;
        optical_measure(&e->status.calibration,e->status.frame.raw,&m);capture_frame(e,&m);
    }
    assert(!e->status.capture_kind && !strcmp(e->status.message,"dark_ok") && e->status.capture_count>=64);
    for(uint32_t i=1;i<=OPTICAL_FRAME_CAPACITY+88;++i){s_frames[(i-1)%OPTICAL_FRAME_CAPACITY].seq=i;s_frame_seq=i;}
    optical_frame_t frames[64];uint32_t oldest,latest,lost;
    assert(optical_eye_frames(0,frames,64,&oldest,&latest,&lost)==64 && oldest==89 && latest==OPTICAL_FRAME_CAPACITY+88 && lost==88 && frames[0].seq==89);
    assert(optical_eye_frames(OPTICAL_FRAME_CAPACITY+88,frames,64,&oldest,&latest,&lost)==0);

    /* First + periodic audits, real conversion delay, no stale-channel results. */
    normal_pair(true);recording=true;unsigned waits=blocked_waits;
    run_for(50000);
    assert(s_eyes[0].mux_checked && s_eyes[1].mux_checked);
    uint32_t counts[2]={s_eyes[0].status.frames,s_eyes[1].status.frames};before=clock_us;run_for(3000000);
    for(unsigned i=0;i<2;++i) {
        double hz=(s_eyes[i].status.frames-counts[i])*1e6/(clock_us-before);
        printf("MODEL 400k, 25us/API, 542us conversion: eye%u %.3f Hz, %u frame overruns\n",i,hz,s_eyes[i].status.frame_overruns);
        assert(hz>249.5 && hz<=250.1 && recorded[i]>740 && s_eyes[i].mux_checked);
    }
    assert(blocked_waits>waits+500);
    /* Slow APIs, wake jitter, and safe-bus fallback must lower observed rate. */
    api_overhead_us=150;wake_latency_us=30;normal_pair(false);before=clock_us;
    counts[0]=e->status.frames;run_for(1200000);
    double slow_hz=(e->status.frames-counts[0])*1e6/(clock_us-before);
    printf("MODEL 400k, 150us/API, 30us wake jitter: %.3f Hz\n",slow_hz);assert(slow_hz<245 && slow_hz>100);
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

    /* Fail after each possible side effect of the fused write operation. */
    for(unsigned stage=1;stage<=3;++stage) {
        normal_pair(false);run_for(8000);
        uint32_t count=e->status.frames;
        optical_frame_t previous=e->status.frame;
        pair_fail_stage=stage;
        while(e->status.online)sampler_wait(scheduler_step());
        pair_fail_stage=0;
        assert(e->status.frames==count && !memcmp(&previous,&e->status.frame,sizeof(previous)));
        assert(!e->waiting && e->received_mask==0 && !e->counter_valid);
        normal_pair(false);int64_t resume=clock_us;run_for(15000);
        for(unsigned q=0;q<4;++q)assert(e->status.frame.raw[q]==devices[0].raw[q] && e->status.frame.read_us[q]>resume);
    }
    puts("PASS: fused write NACK/timeout before MUX, after MUX and after START never publishes a mixed sweep");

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
    ota_busy=false;before=clock_us;run_for(60000);
    for(unsigned i=0;i<2;++i)for(unsigned ch=0;ch<4;++ch)assert(s_eyes[i].status.frame.read_us[ch]>before);
    normal_pair(true);devices[0].ignore_mux_write=true;counts[0]=e->status.frames;counts[1]=s_eyes[1].status.frames;run_for(20000);
    assert(!e->status.online && e->status.last_error==ESP_ERR_INVALID_RESPONSE && e->status.frames==counts[0]);
    assert(s_eyes[1].status.frames>counts[1]);
    normal_pair(false);task_stop_at=clock_us+10000;
    if(!setjmp(task_finished))owner_task(NULL);
    task_stop_at=0;
    optical_command_t direct = {.kind = EYE_SAMPLER, .direct = true, .id = 18};
    pending_boot = true;
    process_command(&direct);
    assert(!s_direct_enabled && !direct_calls);
    pending_boot = false;
    process_command(&direct);
    assert(s_direct_enabled && sampler_priority == EYE_DIRECT_PRIORITY);
    /* Preemption before capturing or arming the timer must not add a second
     * relative wait after an already expired sampling deadline. */
    for (unsigned phase = 0; phase < 2; ++phase) {
        int64_t wait_start = clock_us;
        unsigned blocked_before = blocked_waits;
        if (phase) hw_arm_delay_us = 200;
        else hw_count_delay_us = 200;
        wait_for_direct_alarm(wait_start + 100);
        assert(clock_us == wait_start + 200 && blocked_waits == blocked_before);
        assert(!s_direct_alarm_failed && !hw_timer_armed);
    }
    run_for(12000);
    assert(direct_calls > 30);
    direct.irq_wait = true;
    direct.timer_wait = true;
    process_command(&direct);
    assert(s_direct_irq_wait && irq_wait_selected);
    before=clock_us;
    sampler_wait(before-10);
    assert(clock_us==before); /* Completed I2C already yielded; no extra late wait. */
    before = clock_us;
    uint64_t busy_before = rom_busy_us;
    unsigned waits_before = blocked_waits;
    for (unsigned i=0;i<2;++i) counts[i]=s_eyes[i].status.frames;
    run_for(1200000);
    for (unsigned i=0;i<2;++i) {
        double hz=(s_eyes[i].status.frames-counts[i])*1e6/(clock_us-before);
        assert(hz>249.5 && hz<=250.5);
    }
    assert(s_direct_enabled && s_direct_timer_wait && rom_busy_us==busy_before && blocked_waits>waits_before+1000);
    publish();assert(s_snapshot.direct_timer_wait && s_snapshot.direct_irq_wait);
    puts("MODEL: timer-wait mode keeps both eyes at 250 Hz without inter-visit busy waits; hardware jitter/CPU remain unverified");
    direct.timer_wait = false; process_command(&direct);
    uint32_t missed = e->status.missed_channel_slots;
    clock_us += 1300;
    run_for(30000);
    assert(s_direct_enabled && e->status.missed_channel_slots == missed);
    direct_fail_once = true;
    run_for(6000);
    assert(!s_direct_enabled && sampler_priority == EYE_TASK_PRIORITY && s_direct_fallbacks == 1);
    assert(!s_direct_irq_wait && !irq_wait_selected);
    assert(s_eyes[0].status.i2c_target_hz == 400000 && s_eyes[1].status.i2c_target_hz == 400000);
    run_for(65000);
    assert(s_eyes[0].status.online && s_eyes[1].status.online);
    process_command(&direct);
    assert(s_direct_enabled);
    ota_busy = true;
    scheduler_step();
    assert(!s_direct_enabled && s_ota_paused && sampler_priority == EYE_TASK_PRIORITY);
    ota_busy = false;
    run_for(10000);
    process_command(&direct);
    assert(s_direct_enabled && s_check_imu);
    imu_stale = true;
    run_for(110000);
    assert(!s_direct_enabled && s_direct_fallbacks == 2 &&
           !strcmp(s_sampler_result, "imu_stale_standard_restored"));
    imu_stale = false;
    direct.irq_wait = false; /* Original hybrid path still requires its periodic timer. */
    process_command(&direct);
    assert(s_direct_enabled);
    hw_timer_dropped = true;
    run_for(10000);
    assert(!s_direct_enabled && s_direct_fallbacks == 3 &&
           !strcmp(s_sampler_result, "direct_timer_standard_restored"));
    hw_timer_dropped = false;
    direct.irq_wait = direct.timer_wait = true;
    process_command(&direct);
    assert(s_direct_enabled && irq_wait_selected);
    hw_timer_dropped = true;
    run_for(10000);
    assert(!s_direct_enabled && s_direct_fallbacks == 4 && !irq_wait_selected &&
           !strcmp(s_sampler_result, "direct_timer_standard_restored"));
    puts("PASS: direct mode recovers short scheduling stalls and restores standard on OTA, I/O timeout, stale IMU, or missed alarm");
    puts("PASS: timer/task startup cleanup, asynchronous dual ADC scheduling, periodic MUX audit, real-time backoff and notification blocking");
    puts("PASS: 24 arbitration fault positions, counter resync, CRC, duplicate/new/wrapped/skipped counter, timeout, unplug, fallback, isolated recovery");
    puts("PASS: OTA pause discards partial frames, 64-byte ABI, recording timestamps, ring loss, queue, NVS isolation/failure, capture cancellation");
    /* Real continuous-mode production path; no fabricated quadrant frames,
     * real counters, preserved protection bus slots and restore handshake. */
    hw_timer_dropped=false;assert(power_monitor_start()==ESP_OK);normal_pair(false);run_for(30000);
    recording=false;
    for(unsigned i=0;i<2;i++)counts[i]=s_eyes[i].status.frames;
    unsigned ina_before=ina_reads;
    link_lease=link_requested=true;
    run_for(1200000);
    printf("LINK MODEL ready=%d running=%d samples=%u INA=%u reason=%s\n",link_ready,s_link_running,link_raw_count,ina_reads-ina_before,link_abort_reason?link_abort_reason:"none");
    assert(link_ready && s_link_running && link_raw_count>300 && ina_reads>ina_before);
    for(unsigned i=0;i<2;i++)assert(s_eyes[i].status.frames==counts[i]);
    optical_command_t save={.kind=EYE_SAVE,.eye=1};
    assert(optical_eye_command(&save)==ESP_ERR_INVALID_STATE);
    process_command(&direct);assert(!s_direct_enabled && s_link_running);
    devices[1].wrong_count=true;run_for(2000);devices[1].wrong_count=false;
    assert(link_gap_count>0);
    /* Stop while unplugged cannot acknowledge restoration or release data. */
    link_requested=false;devices[1].present=false;
    run_for(50000);assert(!link_ready || !s_link_running);
    assert(link_restore_acks==0 && s_link_generation==link_generation);
    devices[1].present=true;run_for(60000);
    assert(link_restore_acks==1 && !s_link_generation && !s_link_running);
    assert(!irq_wait_selected && sampler_priority==EYE_TASK_PRIORITY);
    for(unsigned i=0;i<2;i++)assert(s_eyes[i].status.frames>counts[i]);
    link_lease=false;
    /* OTA and bus failure both abort then return to the standard ADC. */
    for(unsigned scenario=0;scenario<3;scenario++) {
        normal_pair(false);link_lease=link_requested=true;link_generation++;
        link_raw_count=0;link_abort_reason=NULL;
        unsigned acks=link_restore_acks;
        run_for(10000);assert(s_link_running);
        if(scenario==0)ota_busy=true;
        else if(scenario==1)direct_fail_once=true;
        else devices[1].frozen=true;
        run_for(40000);
        assert(link_abort_reason && !link_requested && !s_link_generation && link_restore_acks==acks+1);
        ota_busy=false;devices[1].frozen=false;link_lease=false;
        run_for(20000);
    }
    puts("PASS: continuous fixed MUX, counter wraps/gaps, no legacy frames, current monitoring, command exclusion, unplugged restore gate, OTA/I2C/stall abort");
    /* Exercise the production worker's restore/change handshake across all
     * routes and the final lock. A recording must never rotate the MUX. */
    normal_pair(false);memset(link_visits,0,sizeof(link_visits));link_eye=link_channel=0;
    link_lease=link_requested=true;link_generation++;link_raw_count=0;link_abort_reason=NULL;
    for(unsigned route=0;route<8;route++) {
        run_for(20000);assert(s_link_running&&link_ready&&link_raw_count>5);
        assert(link_eye==route/4&&link_channel==route%4&&link_visits[route]==1);
        link_requested=false;link_followup=true;link_next_route=route<7?route+1:5;
    }
    run_for(20000);assert(s_link_running&&link_eye==1&&link_channel==1);
    uint32_t locked_generation=link_generation,visits[8];memcpy(visits,link_visits,sizeof(visits));
    run_for(100000);assert(s_link_running&&link_generation==locked_generation&&!memcmp(visits,link_visits,sizeof(visits)));
    assert(link_visits[5]==2);for(unsigned i=0;i<8;i++)if(i!=5)assert(link_visits[i]==1);
    link_requested=false;run_for(10000);link_lease=false;
    /* An absent eye before configure is skipped and does not touch its ADC. */
    normal_pair(false);devices[0].present=false;s_eyes[0].status.online=false;
    link_eye=0;link_channel=0;link_requested=link_lease=true;link_generation++;link_raw_count=0;
    link_followup=true;link_next_route=4;run_for(20000);
    assert(s_link_running&&link_eye==1&&link_channel==0&&link_raw_count>5);
    link_requested=false;run_for(10000);link_lease=false;devices[0].present=true;
    puts("PASS: scan route restoration, each quadrant once, fixed winner without repeated scan, absent eye skip");
    free(s_frames);return 0;
}
