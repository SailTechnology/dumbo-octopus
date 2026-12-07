#include "eye_clock.h"
#include "eye_clock_bus.h"
#include "ads122c04_protocol.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>

enum { SLOT_US=500, QUEUE_COUNT=64, LEASE_US=24000 };
enum { IDLE, READ_EYE, START_EYE, READ_AUX };
enum { BUS_ERROR=1, BAD_FIFO, COUNTER_GAP, QUEUE_FULL, BUS_DEADLINE, LEASE_EXPIRED, TIMER_MISSING, AUX_DEADLINE };
static DRAM_ATTR portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static gptimer_handle_t timer;
static DRAM_ATTR StaticSemaphore_t aux_storage;
static SemaphoreHandle_t aux_done;
static DRAM_ATTR struct {
    bool owned, stopping, warmed;
    int stage, pending_eye;
    unsigned next_eye, current_eye;
    uint8_t channel[2], counter[2];
    int64_t first_us, next_tick_us, last_tick_us, lease_us, launched_us;
    uint32_t head, tail;
    eye_clock_sample_t sample, ring[QUEUE_COUNT];
    struct {
        bool pending, done;
        uint8_t address, command, size, data[2];
        int required_channel;
        int64_t requested_us;
    } aux;
    eye_clock_stats_t stats;
} clock_state;

/* All *_locked routines run under the same spinlock in internal RAM. */
static void IRAM_ATTR release_locked(bool reset)
{
    if (clock_state.owned) eye_clock_bus_release(reset);
    clock_state.owned=false;
    clock_state.stage=IDLE;
}

static void IRAM_ATTR fault_locked(unsigned fault)
{
    if (!clock_state.stats.fault) {
        clock_state.stats.fault=fault;
        clock_state.stats.last_stage=clock_state.stage;
    }
}

static void IRAM_ATTR issue_locked(int64_t now)
{
    if (clock_state.stage!=IDLE || !clock_state.owned || clock_state.stopping || clock_state.stats.fault) return;
    if (clock_state.pending_eye>=0) {
        unsigned eye=(unsigned)clock_state.pending_eye;
        clock_state.pending_eye=-1;
        clock_state.current_eye=eye;
        clock_state.stage=READ_EYE;
        clock_state.launched_us=now;
        clock_state.sample.eye=eye;
        clock_state.sample.channel=clock_state.channel[eye];
        clock_state.sample.launch_us=now;
        eye_clock_bus_read(0x44+eye,ADS122_RDATA,4);
        return;
    }
    if (!clock_state.aux.pending) return;
    if (clock_state.aux.required_channel>=0 &&
        clock_state.channel[clock_state.aux.address-0x44]!=clock_state.aux.required_channel) return;
    int64_t budget=clock_state.aux.size==2 ? 155 : 135;
    if (clock_state.next_tick_us-now<budget && now-clock_state.aux.requested_us<5000) return;
    clock_state.aux.pending=false;
    clock_state.stage=READ_AUX;
    clock_state.launched_us=now;
    eye_clock_bus_read(clock_state.aux.address,clock_state.aux.command,clock_state.aux.size);
}

static bool IRAM_ATTR tick(gptimer_handle_t unused, const gptimer_alarm_event_data_t *event, void *arg)
{
    (void)unused; (void)event; (void)arg;
    int64_t now=esp_timer_get_time();
    portENTER_CRITICAL_ISR(&lock);
    if (clock_state.owned) {
        if (now>=clock_state.lease_us) {
            fault_locked(LEASE_EXPIRED);
            release_locked(clock_state.stage!=IDLE);
        } else if (clock_state.stage!=IDLE && now-clock_state.launched_us>=1600) {
            fault_locked(BUS_DEADLINE);
        }
    }
    if (clock_state.owned && !clock_state.stopping && !clock_state.stats.fault && now>=clock_state.first_us) {
        if (!clock_state.warmed) {
            clock_state.warmed=true;
            clock_state.next_tick_us=now;
            clock_state.last_tick_us=now;
        }
        uint32_t gap=(uint32_t)(now-clock_state.last_tick_us);
        if (gap>clock_state.stats.max_tick_gap_us) clock_state.stats.max_tick_gap_us=gap;
        int64_t late=now-clock_state.next_tick_us;
        if (late>(int64_t)clock_state.stats.max_tick_late_us) clock_state.stats.max_tick_late_us=(uint32_t)late;
        if (late>=SLOT_US) {
            /* Count actual timer slots that elapsed while interrupts were masked. */
            unsigned lost=(unsigned)late/SLOT_US;
            clock_state.stats.missed[clock_state.next_eye]+=(lost+1)/2;
            clock_state.stats.missed[clock_state.next_eye^1]+=lost/2;
            clock_state.next_eye^=lost&1U;
            clock_state.next_tick_us+=(int64_t)lost*SLOT_US;
        }
        if (clock_state.pending_eye>=0) ++clock_state.stats.missed[clock_state.pending_eye];
        clock_state.pending_eye=(int)clock_state.next_eye;
        clock_state.next_eye^=1;
        clock_state.next_tick_us+=SLOT_US;
        clock_state.last_tick_us=now;
        issue_locked(now);
    }
    clock_state.stats.isr_us+=esp_timer_get_time()-now;
    portEXIT_CRITICAL_ISR(&lock);
    return false;
}

void IRAM_ATTR eye_clock_bus_done(esp_err_t error, const uint8_t data[4], unsigned size,
    int64_t now, uint32_t flags)
{
    BaseType_t woken=pdFALSE;
    portENTER_CRITICAL_ISR(&lock);
    unsigned eye=clock_state.current_eye;
    if (error!=ESP_OK) {
        clock_state.stats.last_flags=flags;
        fault_locked(BUS_ERROR);
    } else if (!clock_state.stats.fault && clock_state.stage==READ_EYE) {
        if (size!=4) fault_locked(BAD_FIFO);
        else {
            uint8_t delta=(uint8_t)(data[0]-clock_state.counter[eye]);
            if (delta==1 && !clock_state.stopping) {
                for (unsigned i=0;i<4;++i) clock_state.sample.data[i]=data[i];
                clock_state.sample.read_us=now;
                clock_state.stage=START_EYE;
                clock_state.launched_us=now;
                eye_clock_bus_start(0x44+eye,ADS122_REG0((clock_state.channel[eye]+1)&3));
                goto done;
            }
            if (!delta) {
                ++clock_state.stats.stale;
                ++clock_state.stats.missed[eye];
            } else if (delta!=1) {
                ++clock_state.stats.counter_errors;
                fault_locked(COUNTER_GAP);
            }
        }
    } else if (!clock_state.stats.fault && clock_state.stage==START_EYE) {
        if (size) fault_locked(BAD_FIFO);
        else if (clock_state.head-clock_state.tail==QUEUE_COUNT) {
            ++clock_state.stats.queue_overflows;
            fault_locked(QUEUE_FULL);
        } else {
            clock_state.sample.started_us=now;
            clock_state.ring[clock_state.head++&(QUEUE_COUNT-1)]=clock_state.sample;
            clock_state.counter[eye]=clock_state.sample.data[0];
            clock_state.channel[eye]=(clock_state.channel[eye]+1)&3;
            ++clock_state.stats.visits;
        }
    } else if (!clock_state.stats.fault && clock_state.stage==READ_AUX) {
        if (size!=clock_state.aux.size) fault_locked(BAD_FIFO);
        else {
            for (unsigned i=0;i<size;++i) clock_state.aux.data[i]=data[i];
            clock_state.aux.done=true;
            ++clock_state.stats.aux_reads;
            xSemaphoreGiveFromISR(aux_done,&woken);
        }
    }
    clock_state.stage=IDLE;
    issue_locked(now);
done:
    clock_state.stats.isr_us+=esp_timer_get_time()-now;
    portEXIT_CRITICAL_ISR(&lock);
    if (woken) portYIELD_FROM_ISR();
}

static esp_err_t init_timer(void)
{
    if (timer) return ESP_OK;
    aux_done=xSemaphoreCreateBinaryStatic(&aux_storage);
    if (!aux_done) return ESP_ERR_NO_MEM;
    const gptimer_config_t cfg={.clk_src=GPTIMER_CLK_SRC_DEFAULT,.direction=GPTIMER_COUNT_UP,
        .resolution_hz=1000000,.intr_priority=2};
    const gptimer_event_callbacks_t cb={.on_alarm=tick};
    const gptimer_alarm_config_t alarm={.alarm_count=SLOT_US,.reload_count=0,.flags.auto_reload_on_alarm=true};
    esp_err_t err=gptimer_new_timer(&cfg,&timer);
    if (err!=ESP_OK) return err;
    err=gptimer_register_event_callbacks(timer,&cb,NULL);
    if (err==ESP_OK) err=gptimer_set_alarm_action(timer,&alarm);
    if (err==ESP_OK) err=gptimer_enable(timer);
    if (err!=ESP_OK) { gptimer_del_timer(timer); timer=NULL; }
    return err;
}

esp_err_t eye_clock_start(const uint8_t channel[2], const uint8_t counter[2], int64_t ready_us)
{
    if (channel[0]>=4 || channel[1]>=4) return ESP_ERR_INVALID_ARG;
    esp_err_t err=init_timer();
    if (err!=ESP_OK) return err;
    err=eye_clock_bus_claim();
    if (err!=ESP_OK) return err;
    (void)xSemaphoreTake(aux_done,0);
    portENTER_CRITICAL(&lock);
    memset(&clock_state,0,sizeof(clock_state));
    clock_state.owned=true;
    clock_state.pending_eye=-1;
    clock_state.first_us=ready_us;
    clock_state.lease_us=esp_timer_get_time()+LEASE_US;
    for (unsigned i=0;i<2;++i) {
        clock_state.channel[i]=channel[i];
        clock_state.counter[i]=counter[i];
    }
    portEXIT_CRITICAL(&lock);
    err=gptimer_set_raw_count(timer,0);
    if (err==ESP_OK) err=gptimer_start(timer);
    if (err!=ESP_OK) {
        portENTER_CRITICAL(&lock);
        release_locked(false);
        portEXIT_CRITICAL(&lock);
    }
    return err;
}

void eye_clock_stop(void)
{
    if (!timer) return;
    portENTER_CRITICAL(&lock);
    clock_state.stopping=true;
    portEXIT_CRITICAL(&lock);
    gptimer_stop(timer);
    /* Let a command already on the wire finish before returning I2C0. */
    for (unsigned attempt=0;attempt<3;++attempt) {
        portENTER_CRITICAL(&lock);
        bool idle=clock_state.stage==IDLE || !clock_state.owned;
        portEXIT_CRITICAL(&lock);
        if (idle) break;
        vTaskDelay(1);
    }
    portENTER_CRITICAL(&lock);
    release_locked(clock_state.stage!=IDLE || clock_state.stats.fault==BUS_ERROR);
    portEXIT_CRITICAL(&lock);
}

size_t eye_clock_drain(eye_clock_sample_t *out, size_t capacity, eye_clock_stats_t *stats)
{
    size_t n=0;
    portENTER_CRITICAL(&lock);
    int64_t now=esp_timer_get_time();
    if (clock_state.owned && now>clock_state.first_us+5000 &&
        (!clock_state.last_tick_us || now-clock_state.last_tick_us>5000)) fault_locked(TIMER_MISSING);
    clock_state.lease_us=now+LEASE_US;
    while (n<capacity && clock_state.tail!=clock_state.head)
        out[n++]=clock_state.ring[clock_state.tail++&(QUEUE_COUNT-1)];
    *stats=clock_state.stats;
    portEXIT_CRITICAL(&lock);
    return n;
}

void eye_clock_get_stats(eye_clock_stats_t *stats)
{
    portENTER_CRITICAL(&lock); *stats=clock_state.stats; portEXIT_CRITICAL(&lock);
}

esp_err_t eye_clock_aux_read(uint8_t address,uint8_t command,uint8_t *data,uint8_t size,int required_channel)
{
    if (!data || !size || size>2 || required_channel < -1 || required_channel>3 ||
        (address!=0x40 && address!=0x41 && address!=0x44 && address!=0x45) ||
        (required_channel>=0 && address<0x44)) return ESP_ERR_INVALID_ARG;
    /* Optical worker is the sole submitter. Only the ISR reads the physical
     * register, in the gap following an optical transaction of the right MUX. */
    (void)xSemaphoreTake(aux_done,0);
    portENTER_CRITICAL(&lock);
    if (!clock_state.owned || clock_state.stats.fault || clock_state.aux.pending || clock_state.stage==READ_AUX) {
        portEXIT_CRITICAL(&lock);
        return ESP_ERR_INVALID_STATE;
    }
    clock_state.aux.done=false;
    clock_state.aux.address=address;
    clock_state.aux.command=command;
    clock_state.aux.size=size;
    clock_state.aux.required_channel=required_channel;
    clock_state.aux.requested_us=esp_timer_get_time();
    clock_state.aux.pending=true;
    portEXIT_CRITICAL(&lock);
    (void)xSemaphoreTake(aux_done,pdMS_TO_TICKS(12));
    portENTER_CRITICAL(&lock);
    bool ok=clock_state.aux.done && !clock_state.stats.fault;
    if (ok) for (unsigned i=0;i<size;++i) data[i]=clock_state.aux.data[i];
    else fault_locked(AUX_DEADLINE);
    clock_state.aux.pending=false;
    portEXIT_CRITICAL(&lock);
    return ok ? ESP_OK : ESP_ERR_TIMEOUT;
}
