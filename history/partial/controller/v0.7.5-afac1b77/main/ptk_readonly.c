#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_config.h"
#include "ptk_readonly.h"
#include "ptk_readonly_plan.h"
#include "ptk_write_codec.h"
#include "ptk_formal_parameters.h"
#include "servo_test.h"
#include "power_monitor.h"
#include "navigation.h"
#include "ota_update.h"
#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "hal/gpio_ll.h"
#include "hal/uart_ll.h"
#include "soc/gpio_struct.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define PTK_UART UART_NUM_1
#define RX_CAPACITY 512U
#define RX_CHUNKS 64U
#define RX_FULL_THRESHOLD 8
#define RX_TIMEOUT_SYMBOLS 3
/* Bench S1 ACKs before it accepts another request. Keep RX/guards active
 * through its save interval; do not resend a write or relax readback checks. */
#define PTK_WRITE_SETTLE_US 200000
_Static_assert(BOARD_SERVO_COUNT == 5 && BOARD_SERVO0_GPIO == 4 && BOARD_SERVO1_GPIO == 5 && BOARD_SERVO2_GPIO == 6 && BOARD_SERVO3_GPIO == 7 && BOARD_SERVO4_GPIO == 8, "PTK channel mapping must match S0..S4 GPIO4..8");

static SemaphoreHandle_t s_mutex;
static unsigned s_active_servo = 4;
#define PTK_GPIO ((int)(s_active_servo + 4))
static portMUX_TYPE s_tx_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_codec_ok;
static uint32_t s_attempts;
static bool s_recovery_pending;
static uint8_t s_recovery_baseline[38];
static unsigned s_recovery_servo = 4;

typedef struct { uint32_t observed_us; uint16_t offset, size; } rx_chunk_t;
typedef struct {
    ptk_read_step_t request;
    uint8_t rx[RX_CAPACITY];
    size_t rx_size, frame_size, frame_offset, matching_frames;
    unsigned int idle_high, idle_samples, framing_errors, parity_errors, break_events;
    unsigned int overflow_errors, discarded_bytes, data_events, timeout_events;
    unsigned int chunk_count, unlogged_chunks, pending_fifo_bytes;
    size_t pending_driver_bytes, candidate_bytes, candidate_length;
    rx_chunk_t chunks[RX_CHUNKS];
    int64_t tx_start_us, tx_release_us, tx_driven_us, receive_end_us, last_rx_us;
    bool tx_idle_completed, response_valid;
    const char *reason;
} step_result_t;

typedef struct {
    step_result_t steps[PTK_MAX_STEPS];
    size_t planned_steps, steps_run;
    unsigned int uart_sessions, input_flushes, stop_bits;
    bool frame_error_monitor_enabled;
    uint32_t actual_baud;
    int64_t start_us;
    const char *reason;
    esp_err_t error, restore_error;
    power_channel_t before, after;
    ptk_write_mode_t write_mode;
    uint8_t expected_block[38], target_block[38];
    bool preflight_passed, write_sent, target_ack, target_verified;
    bool restore_attempted, restore_ack, restored, committed;
} probe_t;

static const char *read_power_fault(power_channel_t *channel)
{
    power_snapshot_t power; power_monitor_get(&power);
    *channel = power.channels[s_active_servo];
    /* PWM/current protection is owned centrally; retain transaction telemetry. */
    return NULL;
}

static bool check_guard(probe_t *p)
{
    const char *fault = read_power_fault(&p->after);
    if (!fault && ota_update_is_busy()) fault = "ota_busy";
    if (!fault) return true;
    p->reason = fault; p->error = ESP_ERR_INVALID_STATE;
    return false;
}

static esp_err_t send_and_release(probe_t *p, step_result_t *s)
{
    uart_dev_t *hw = UART_LL_GET_HW(PTK_UART);
    /* These whitelisted requests fit in FIFO. Keep RX enabled throughout TX,
     * wait for FIFO AND the TX FSM to be idle, then release the physical pin.
     * No task scheduling delay may hold the line after the last stop bit. */
    portENTER_CRITICAL(&s_tx_lock);
    const int64_t start = esp_timer_get_time();
    const int64_t bound_us=(int64_t)((s->request.tx_size*11U*1000000U+115199U)/115200U)+250;
    s->tx_start_us = start-p->start_us;
    gpio_ll_output_enable(&GPIO, PTK_GPIO);
    uart_ll_write_txfifo(hw, s->request.tx, s->request.tx_size);
    while (!uart_ll_is_tx_idle(hw) && esp_timer_get_time()-start < bound_us) { }
    s->tx_idle_completed = uart_ll_is_tx_idle(hw);
    gpio_ll_output_disable(&GPIO, PTK_GPIO);
    s->tx_release_us = esp_timer_get_time()-p->start_us;
    s->tx_driven_us = s->tx_release_us-s->tx_start_us;
    portEXIT_CRITICAL(&s_tx_lock);
    return s->tx_idle_completed ? ESP_OK : ESP_ERR_TIMEOUT;
}

static bool drain_rx(probe_t *p, step_result_t *s, QueueHandle_t events)
{
    uint8_t chunk[64];
    int count;
    while ((count=uart_read_bytes(PTK_UART,chunk,sizeof(chunk),0)) > 0) {
        size_t keep = (size_t)count;
        if (keep > RX_CAPACITY-s->rx_size) keep = RX_CAPACITY-s->rx_size;
        const int64_t observed = esp_timer_get_time()-p->start_us;
        if (s->chunk_count < RX_CHUNKS) {
            s->chunks[s->chunk_count++] = (rx_chunk_t){(uint32_t)observed,(uint16_t)s->rx_size,(uint16_t)keep};
        } else ++s->unlogged_chunks;
        memcpy(s->rx+s->rx_size,chunk,keep); s->rx_size += keep;
        s->last_rx_us = observed;
        s->discarded_bytes += (unsigned int)count-keep;
        /* Bound work even if the line produces a continuous stream. */
        if (s->discarded_bytes) break;
    }
    uart_event_t event;
    while (xQueueReceive(events,&event,0)==pdTRUE) {
        if (event.type == UART_DATA) { ++s->data_events; s->timeout_events += event.timeout_flag; }
        if (event.type == UART_FRAME_ERR) ++s->framing_errors;
        if (event.type == UART_PARITY_ERR) ++s->parity_errors;
        if (event.type == UART_BREAK) ++s->break_events;
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) ++s->overflow_errors;
    }
    if (count < 0) { p->reason="uart_rx_error"; p->error=ESP_FAIL; return false; }
    if (s->discarded_bytes || s->overflow_errors) {
        p->reason="rx_overflow"; p->error=ESP_FAIL; return false;
    }
    return true;
}

static size_t echo_size(const step_result_t *s)
{
    const ptk_read_step_t *r = &s->request;
    return r->tx_size && s->rx_size >= r->tx_size && !memcmp(s->rx,r->tx,r->tx_size) ? r->tx_size : 0;
}

static void classify_step(step_result_t *s)
{
    const size_t echo = echo_size(s);
    size_t cursor = echo, at;
    s->frame_size = s->matching_frames = s->candidate_bytes = s->candidate_length = 0;
    if (s->request.expected != PTK_RESPONSE_ANY) {
        while (cursor < s->rx_size) {
            const size_t n = ptk_find_expected_response(s->rx+cursor,s->rx_size-cursor,s->request.expected,&at);
            if (!n) break;
            if (!s->matching_frames) { s->frame_offset=cursor+at; s->frame_size=n; }
            ++s->matching_frames; cursor += at+n;
        }
    }
    for (size_t i=echo; i<s->rx_size; ++i) {
        size_t length = s->rx[i] == 0x26 ? 38 : 0;
        if (s->request.expected == PTK_RESPONSE_WRITE_ACK && s->rx[i] == 0x80) length=4;
        if (s->rx[i] == 0xaf && s->rx_size-i >= 4 && s->rx[i+1] == 0xfa &&
            s->rx[i+2] == 0 && s->rx[i+3] == 9) length=9;
        if (length) { s->candidate_length=length; s->candidate_bytes=s->rx_size-i; break; }
    }
    const bool clean = s->frame_size && s->frame_offset == echo && s->rx_size == echo+s->frame_size;
    s->response_valid = s->matching_frames == 1 && clean && !s->framing_errors && !s->parity_errors &&
        !s->break_events && !s->overflow_errors && !s->discarded_bytes &&
        !s->pending_fifo_bytes && !s->pending_driver_bytes;
    if (s->framing_errors || s->parity_errors || s->break_events) s->reason="uart_errors";
    else if (s->overflow_errors || s->discarded_bytes) s->reason="rx_overflow";
    else if (s->pending_fifo_bytes || s->pending_driver_bytes) s->reason="rx_pending";
    else if (s->matching_frames > 1) s->reason="multiple_responses";
    else if (s->frame_size && !clean) s->reason="extra_rx_data";
    else if (s->response_valid) s->reason="valid_response";
    else if (!s->rx_size) s->reason="no_rx";
    else if (echo == s->rx_size) s->reason="echo_only";
    else if (ptk_find_read_response(s->rx+echo,s->rx_size-echo,&at)) s->reason="wrong_response_family";
    else if (s->candidate_length && s->candidate_bytes < s->candidate_length) s->reason="partial_response";
    else if (s->candidate_length) s->reason="checksum_mismatch";
    else s->reason="unparsed_rx";
}

static bool collect_step(probe_t *p, step_result_t *s, QueueHandle_t events)
{
    const int64_t deadline = esp_timer_get_time()+(int64_t)s->request.window_ms*1000;
    /* Drain again at the deadline. A short quiet extension keeps a last ISR
     * chunk from being discarded by driver deletion or the next transaction. */
    while (true) {
        if (!drain_rx(p,s,events) || !check_guard(p)) return false;
        const int64_t now = esp_timer_get_time();
        const bool quiet = !s->rx_size || now-p->start_us-s->last_rx_us >= PTK_REPLY_QUIET_US;
        classify_step(s);
        const bool write_settled = s->request.expected != PTK_RESPONSE_WRITE_ACK ||
            now-p->start_us-s->tx_release_us >= PTK_WRITE_SETTLE_US;
        if ((s->request.expected == PTK_RESPONSE_AF || s->request.expected == PTK_RESPONSE_WRITE_ACK) &&
            s->response_valid && quiet && write_settled) break;
        if (now >= deadline && (quiet || now >= deadline+20000)) break;
        vTaskDelay(1);
    }
    if (!drain_rx(p,s,events)) return false;
    p->error=uart_get_buffered_data_len(PTK_UART,&s->pending_driver_bytes);
    if (p->error != ESP_OK) { p->reason="uart_rx_error"; return false; }
    s->pending_fifo_bytes=uart_ll_get_rxfifo_len(UART_LL_GET_HW(PTK_UART));
    s->receive_end_us=esp_timer_get_time()-p->start_us;
    classify_step(s);
    return true;
}

static bool execute_step(probe_t *p,step_result_t *s,QueueHandle_t events)
{
    s->reason="starting";
    if (!check_guard(p)) return false;
    for (unsigned int sample=0;sample<64;++sample) {
        s->idle_high+=gpio_get_level(PTK_GPIO)!=0;
        ++s->idle_samples;esp_rom_delay_us(20);
    }
    if (s->request.tx_size) {
        if (s->idle_high != s->idle_samples) {
            p->reason="line_not_idle_high";p->error=ESP_ERR_INVALID_STATE;return false;
        }
        if (s->request.expected==PTK_RESPONSE_WRITE_ACK) p->write_sent=true;
        p->error=send_and_release(p,s);
        if (p->error!=ESP_OK) { p->reason="tx_timeout";return false; }
    }
    if (!collect_step(p,s,events)) return false;
    p->reason=s->reason;
    return true;
}

static step_result_t *append_block_step(probe_t *p,const uint8_t *write_frame)
{
    if (p->steps_run>=PTK_MAX_STEPS) return NULL;
    step_result_t *s=&p->steps[p->steps_run++];
    if (write_frame) {
        if (!ptk_make_block_write(write_frame,s->request.tx)) return NULL;
        s->request.tx_size=38;s->request.expected=PTK_RESPONSE_WRITE_ACK;s->request.window_ms=500;
    } else {
        s->request.tx_size=ptk_make_read_request(false,0,s->request.tx);
        s->request.expected=PTK_RESPONSE_BLOCK;s->request.window_ms=100;
    }
    return s;
}

static bool block_matches(const step_result_t *s,const uint8_t expected[38])
{
    return s && s->response_valid && s->frame_size==38 &&
           ptk_block_parameters_equal(s->rx+s->frame_offset,expected);
}

static step_result_t *exchange_block(probe_t *p,QueueHandle_t events,const uint8_t *write_frame)
{
    step_result_t *s=append_block_step(p,write_frame);
    if (!s || !execute_step(p,s,events)) return NULL;
    return s;
}

static void run_write_bench(probe_t *p,QueueHandle_t events)
{
    step_result_t *s=exchange_block(p,events,NULL);
    if (!block_matches(s,p->expected_block)) { p->reason="baseline_mismatch";return; }
    s=exchange_block(p,events,NULL);
    if (!block_matches(s,p->expected_block)) { p->reason="baseline_unstable";return; }
    p->preflight_passed=true;
    if (p->write_mode!=PTK_RECOVER) {
        memcpy(s_recovery_baseline,p->expected_block,38);
        s_recovery_pending=true;s_recovery_servo=s_active_servo;
    }
    s=exchange_block(p,events,p->target_block);
    p->target_ack=s && s->response_valid && s->frame_size==4;
    if (s) {
        s=exchange_block(p,events,NULL);
        const bool first=block_matches(s,p->target_block);
        if (s) {
            s=exchange_block(p,events,NULL);
            p->target_verified=first && block_matches(s,p->target_block);
        }
    }
    if (p->write_mode==PTK_SET_PARAMETERS && p->target_verified && p->target_ack) {
        p->committed=true;p->restored=ptk_block_parameters_equal(p->expected_block,p->target_block);
        s_recovery_pending=false;p->reason="parameters_committed";return;
    }
    if (p->write_mode==PTK_NEUTRAL_CYCLE || p->write_mode==PTK_GAIN_CYCLE || !p->target_verified ||
        (p->write_mode==PTK_SET_PARAMETERS && !p->target_ack)) {
        /* Always restore the saved original after a changed-value test. A
         * missing ACK is never treated as proof that the write did not happen. */
        p->restore_attempted=true;
        if (!check_guard(p)) { p->reason="restore_power_or_ota_blocked";return; }
        p->error=ESP_OK;
        const uint8_t *original=p->write_mode==PTK_RECOVER ? s_recovery_baseline : p->expected_block;
        s=exchange_block(p,events,original);
        p->restore_ack=s && s->response_valid && s->frame_size==4;
        if (s) {
            s=exchange_block(p,events,NULL);
            const bool first=block_matches(s,original);
            if (s) {
                s=exchange_block(p,events,NULL);
                p->restored=first && block_matches(s,original);
            }
        }
    } else p->restored=p->target_verified;
    if (p->restored) s_recovery_pending=false;
    p->reason=!p->restored ? "restore_unverified" :
              !p->target_verified ? "write_readback_failed_restored" :
              !p->target_ack ? "write_ack_missing_restored" : "write_verified_restored";
}

static void run_probe(probe_t *p)
{
    p->reason="starting"; p->start_us=esp_timer_get_time();
    const char *fault=read_power_fault(&p->before);
    if (fault) { p->reason=fault; p->error=ESP_ERR_INVALID_STATE; return; }
    static navigation_snapshot_t nav; navigation_get(&nav);
    if (ota_update_is_busy() || nav.recording || nav.calibrating || nav.accel_calibrating) {
        p->reason="busy"; p->error=ESP_ERR_INVALID_STATE; return;
    }
    p->error=servo_test_claim_channel(s_active_servo);
    if (p->error != ESP_OK) { p->reason="servo_busy"; return; }
    bool installed=false;
    QueueHandle_t events=NULL;
    const uart_config_t config={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,.stop_bits=p->stop_bits == 1 ? UART_STOP_BITS_1 : UART_STOP_BITS_2,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    p->error=gpio_set_direction(PTK_GPIO,GPIO_MODE_INPUT);
    if (p->error != ESP_OK) goto cleanup;
    p->error=uart_driver_install(PTK_UART,2048,0,64,&events,0);
    if (p->error != ESP_OK) goto cleanup;
    installed=true; ++p->uart_sessions;
    p->error=uart_param_config(PTK_UART,&config);
    if (p->error != ESP_OK) goto cleanup;
    p->error=uart_set_pin(PTK_UART,PTK_GPIO,PTK_GPIO,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE);
    if (p->error != ESP_OK) goto cleanup;
    p->error=gpio_set_direction(PTK_GPIO,GPIO_MODE_INPUT);
    if (p->error != ESP_OK) goto cleanup;
    gpio_ll_set_output_enable_ctrl(&GPIO,PTK_GPIO,false,false);
    gpio_ll_od_disable(&GPIO,PTK_GPIO);
    p->error=gpio_set_pull_mode(PTK_GPIO,GPIO_PULLUP_ONLY);
    if (p->error != ESP_OK) goto cleanup;
    p->error=uart_set_rx_full_threshold(PTK_UART,RX_FULL_THRESHOLD);
    if (p->error != ESP_OK) goto cleanup;
    p->error=uart_set_rx_timeout(PTK_UART,RX_TIMEOUT_SYMBOLS);
    if (p->error != ESP_OK) goto cleanup;
    /* IDF 5.5.3's default UART_INTR_CONFIG_FLAG omits FRAME_ERR. Without
     * explicitly enabling it a zero frame-error count is not evidence. */
    p->error=uart_enable_intr_mask(PTK_UART,UART_INTR_FRAM_ERR);
    if (p->error != ESP_OK) goto cleanup;
    p->frame_error_monitor_enabled=true;
    p->error=uart_get_baudrate(PTK_UART,&p->actual_baud);
    if (p->error != ESP_OK) goto cleanup;
    /* This is the ONLY input flush, before the first request. Nothing is
     * flushed/reinitialized between block and AF or between AF registers. */
    p->error=uart_flush_input(PTK_UART);
    if (p->error != ESP_OK) goto cleanup;
    ++p->input_flushes; xQueueReset(events);
    vTaskDelay(1);
    if (p->write_mode) { run_write_bench(p,events);goto cleanup; }
    for (size_t i=0; i<p->planned_steps; ++i) {
        step_result_t *s=&p->steps[i];
        ++p->steps_run; s->reason="starting";
        if (!check_guard(p)) goto cleanup;
        for (unsigned int sample=0; sample<64; ++sample) {
            s->idle_high += gpio_get_level(PTK_GPIO) != 0;
            ++s->idle_samples; esp_rom_delay_us(20);
        }
        if (s->request.tx_size) {
            if (s->idle_high != s->idle_samples) {
                p->reason="line_not_idle_high"; p->error=ESP_ERR_INVALID_STATE; goto cleanup;
            }
            p->error=send_and_release(p,s);
            if (p->error != ESP_OK) { p->reason="tx_timeout"; goto cleanup; }
        }
        if (!collect_step(p,s,events)) goto cleanup;
        p->reason=s->reason;
        /* Never continue an AF scan after timeout, duplicate response, UART
         * error, or pending data. A late reply has no register ID to recover. */
        if (s->request.expected == PTK_RESPONSE_AF && !s->response_valid) break;
        if (s->framing_errors || s->parity_errors || s->break_events ||
            s->overflow_errors || s->pending_fifo_bytes || s->pending_driver_bytes) break;
    }
cleanup:
    gpio_ll_output_disable(&GPIO,PTK_GPIO);
    if (installed) uart_driver_delete(PTK_UART);
    p->restore_error=servo_test_release_channel(s_active_servo);
    if (p->error != ESP_OK && !strcmp(p->reason,"starting")) p->reason="driver_error";
    if (p->restore_error != ESP_OK) { p->reason="restore_error"; p->error=p->restore_error; }
    read_power_fault(&p->after);
}

static void hex_encode(char *dst, const uint8_t *src, size_t count)
{
    size_t n=0;
    for (size_t i=0; i<count; ++i) n+=(size_t)sprintf(dst+n,i ? " %02X" : "%02X",src[i]);
    dst[n]=0;
}

static cJSON *step_json(const step_result_t *s)
{
    cJSON *j=cJSON_CreateObject();
    char hex[RX_CAPACITY*3+1];
    const ptk_read_step_t *r=&s->request;
    cJSON_AddStringToObject(j,"action",!r->tx_size ? "listen" : r->expected == PTK_RESPONSE_AF ? "af" :
                           r->expected == PTK_RESPONSE_WRITE_ACK ? "block_write" : "block");
    cJSON_AddStringToObject(j,"reason",s->reason ? s->reason : "not_run");
    cJSON_AddNumberToObject(j,"window_ms",r->window_ms);
    if (r->expected == PTK_RESPONSE_AF) cJSON_AddNumberToObject(j,"register",r->reg);
    cJSON_AddNumberToObject(j,"idle_high_samples",s->idle_high);
    cJSON_AddNumberToObject(j,"idle_samples",s->idle_samples);
    cJSON_AddNumberToObject(j,"tx_driven_us",s->tx_driven_us);
    cJSON_AddNumberToObject(j,"tx_start_us",s->tx_start_us);
    cJSON_AddNumberToObject(j,"tx_release_us",s->tx_release_us);
    cJSON_AddNumberToObject(j,"receive_end_us",s->receive_end_us);
    cJSON_AddBoolToObject(j,"tx_idle_completed",s->tx_idle_completed);
    hex_encode(hex,r->tx,r->tx_size); cJSON_AddStringToObject(j,"tx_hex",hex);
    hex_encode(hex,s->rx,s->rx_size); cJSON_AddStringToObject(j,"rx_hex",hex);
    cJSON_AddNumberToObject(j,"rx_bytes",s->rx_size);
    cJSON_AddNumberToObject(j,"echo_prefix_bytes",echo_size(s));
    cJSON_AddNumberToObject(j,"framing_errors",s->framing_errors);
    cJSON_AddNumberToObject(j,"parity_errors",s->parity_errors);
    cJSON_AddNumberToObject(j,"break_events",s->break_events);
    cJSON_AddNumberToObject(j,"overflow_errors",s->overflow_errors);
    cJSON_AddNumberToObject(j,"discarded_bytes",s->discarded_bytes);
    cJSON_AddNumberToObject(j,"pending_fifo_bytes",s->pending_fifo_bytes);
    cJSON_AddNumberToObject(j,"pending_driver_bytes",s->pending_driver_bytes);
    cJSON_AddNumberToObject(j,"data_events",s->data_events);
    cJSON_AddNumberToObject(j,"timeout_events",s->timeout_events);
    cJSON_AddNumberToObject(j,"candidate_length",s->candidate_length);
    cJSON_AddNumberToObject(j,"candidate_bytes",s->candidate_bytes);
    cJSON_AddNumberToObject(j,"matching_frames",s->matching_frames);
    cJSON_AddBoolToObject(j,"response_valid",s->response_valid);
    cJSON_AddNumberToObject(j,"response_offset",s->frame_offset);
    hex_encode(hex,s->rx+s->frame_offset,s->frame_size); cJSON_AddStringToObject(j,"response_hex",hex);
    cJSON_AddStringToObject(j,"response_family",s->frame_size == 9 ? "af" : s->frame_size == 38 ? "block" :
                           s->frame_size == 4 ? "write_ack" : "none");
    cJSON *chunks=cJSON_AddArrayToObject(j,"rx_chunks");
    for (unsigned int i=0; i<s->chunk_count; ++i) {
        const rx_chunk_t *c=&s->chunks[i];
        cJSON *item=cJSON_CreateObject();
        cJSON_AddNumberToObject(item,"observed_us",c->observed_us);
        cJSON_AddNumberToObject(item,"offset",c->offset);
        cJSON_AddNumberToObject(item,"size",c->size); cJSON_AddItemToArray(chunks,item);
    }
    cJSON_AddNumberToObject(j,"unlogged_chunks",s->unlogged_chunks);
    return j;
}

static esp_err_t send_json(httpd_req_t *req, cJSON *json)
{
    if (!json) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"No memory");
    char *body=cJSON_PrintUnformatted(json); cJSON_Delete(json);
    if (!body) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"No memory");
    httpd_resp_set_type(req,"application/json");
    httpd_resp_set_hdr(req,"Cache-Control","no-store");
    esp_err_t err=httpd_resp_sendstr(req,body); free(body); return err;
}

static esp_err_t probe_get(httpd_req_t *req)
{
    cJSON *j=cJSON_CreateObject();
    char id[13]; navigation_device_id(id);
    cJSON_AddStringToObject(j,"device_id",id);
    cJSON_AddNumberToObject(j,"schema",2);
    cJSON_AddTrueToObject(j,"read_only");
    cJSON_AddNumberToObject(j,"servo",4); cJSON_AddNumberToObject(j,"gpio",8);
    cJSON *servos=cJSON_AddArrayToObject(j,"servos");
    for(unsigned i=0;i<5;++i)cJSON_AddItemToArray(servos,cJSON_CreateNumber(i));
    cJSON_AddNumberToObject(j,"recovery_servo",s_recovery_pending ? (int)s_recovery_servo : -1);
    cJSON_AddNumberToObject(j,"baud",115200); cJSON_AddStringToObject(j,"format","8N1");
    cJSON_AddNumberToObject(j,"default_stop_bits",1);
    cJSON_AddStringToObject(j,"supported_formats","8N1,8N2");
    cJSON_AddTrueToObject(j,"frame_error_monitor_supported");
    cJSON_AddBoolToObject(j,"codec_selftest_passed",s_codec_ok);
    cJSON_AddNumberToObject(j,"attempts",s_attempts);
    cJSON_AddNumberToObject(j,"prelude_ms",PTK_PRELUDE_MS);
    cJSON_AddStringToObject(j,"actions","listen,block,af,session,scan (AF reads: 38,3D,3F,50,51,52,53,54)");
    cJSON_AddStringToObject(j,"write_bench_path","/api/ptk-write");
    cJSON_AddBoolToObject(j,"write_recovery_pending",s_recovery_pending);
    cJSON_AddTrueToObject(j,"parameter_write_supported");
    cJSON_AddStringToObject(j,"parameter_write_action","set");
    return send_json(req,j);
}

static esp_err_t probe_post(httpd_req_t *req)
{
    char body[192],content_type[40]={0};
    httpd_req_get_hdr_value_str(req,"Content-Type",content_type,sizeof(content_type));
    if (strncmp(content_type,"application/json",16) || req->content_len<=0 || req->content_len>=sizeof(body))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Bounded JSON required");
    size_t received=0;
    while (received<req->content_len) {
        int n=httpd_req_recv(req,body+received,req->content_len-received);
        if (n<=0) return ESP_FAIL;
        received+=n;
    }
    body[received]=0;
    cJSON *j=cJSON_ParseWithOpts(body,NULL,true);
    const char *action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(j,"action"));
    const cJSON *servo=cJSON_GetObjectItemCaseSensitive(j,"servo");
    const int selected = cJSON_IsNumber(servo) ? servo->valueint : -1;
    const cJSON *window=cJSON_GetObjectItemCaseSensitive(j,"window_ms");
    const cJSON *reg=cJSON_GetObjectItemCaseSensitive(j,"reg");
    const cJSON *stops=cJSON_GetObjectItemCaseSensitive(j,"stop_bits");
    /* The direct servo link passed checksum-valid repeated block reads in
     * 8N1. 8N2 produced 25 frame errors / 29 corrupt response bytes. The
     * vendor PC-to-CH341 setting is not the proven direct-wire setting. */
    const int stop_bits=stops && cJSON_IsNumber(stops) ? stops->valueint : 1;
    const bool needs_reg=action && (!strcmp(action,"af") || !strcmp(action,"session"));
    const int window_ms=window && cJSON_IsNumber(window) ? window->valueint : 300;
    const bool valid=cJSON_IsObject(j) && cJSON_IsNumber(servo) && servo->valuedouble==selected && selected>=0 && selected<5 &&
        (!window || (cJSON_IsNumber(window) && window->valuedouble==window_ms)) &&
        (!stops || (cJSON_IsNumber(stops) && stops->valuedouble==stop_bits)) && (stop_bits==1 || stop_bits==2) &&
        (!needs_reg || (cJSON_IsNumber(reg) && isfinite(reg->valuedouble) && reg->valuedouble==reg->valueint &&
            reg->valueint>=0 && reg->valueint<=255 && ptk_af_read_register((uint8_t)reg->valueint))) &&
        (needs_reg || !reg);
    ptk_read_step_t plan[PTK_MAX_STEPS];
    const size_t count=valid ? ptk_make_read_plan(action,needs_reg ? (uint8_t)reg->valueint : 0,
                                                 (unsigned int)window_ms,plan) : 0;
    cJSON_Delete(j);
    if (!count) return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"S0..S4; bounded read plan and whitelisted registers required");
    if (!s_mutex || !s_codec_ok || xSemaphoreTake(s_mutex,0)!=pdTRUE) {
        httpd_resp_set_status(req,"503 Service Unavailable");
        return httpd_resp_sendstr(req,"Probe unavailable");
    }
    s_active_servo=(unsigned)selected;
    probe_t *p=calloc(1,sizeof(*p));
    if (!p) { xSemaphoreGive(s_mutex); return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"No memory"); }
    p->planned_steps=count; p->stop_bits=(unsigned int)stop_bits;
    for (size_t i=0; i<count; ++i) p->steps[i].request=plan[i];
    ++s_attempts; run_probe(p);
    /* Single-step keys stay available for old clients. In a sequence they
     * describe the LAST executed step, so a block reply cannot validate AF. */
    j=step_json(&p->steps[p->steps_run ? p->steps_run-1 : 0]);
    cJSON_ReplaceItemInObjectCaseSensitive(j,"reason",cJSON_CreateString(p->reason));
    char id[13]; navigation_device_id(id);
    cJSON_AddStringToObject(j,"device_id",id);
    cJSON_AddNumberToObject(j,"schema",2);
    cJSON_AddNumberToObject(j,"servo",s_active_servo); cJSON_AddNumberToObject(j,"gpio",PTK_GPIO);
    cJSON_AddTrueToObject(j,"read_only"); cJSON_AddBoolToObject(j,"accepted",p->error==ESP_OK);
    cJSON_AddStringToObject(j,"error",esp_err_to_name(p->error));
    cJSON_AddStringToObject(j,"restore_error",esp_err_to_name(p->restore_error));
    cJSON_AddNumberToObject(j,"baud",115200); cJSON_AddNumberToObject(j,"actual_baud",p->actual_baud);
    cJSON_AddStringToObject(j,"format",p->stop_bits == 1 ? "8N1" : "8N2");
    cJSON_AddNumberToObject(j,"stop_bits",p->stop_bits);
    cJSON_AddBoolToObject(j,"frame_error_monitor_enabled",p->frame_error_monitor_enabled);
    cJSON_AddNumberToObject(j,"planned_steps",count); cJSON_AddNumberToObject(j,"steps_run",p->steps_run);
    cJSON_AddNumberToObject(j,"uart_sessions",p->uart_sessions); cJSON_AddNumberToObject(j,"input_flushes",p->input_flushes);
    cJSON_AddNumberToObject(j,"rx_full_threshold",RX_FULL_THRESHOLD);
    cJSON_AddNumberToObject(j,"rx_timeout_symbols",RX_TIMEOUT_SYMBOLS);
    cJSON *steps=cJSON_AddArrayToObject(j,"steps");
    bool block_valid=false; unsigned int af_valid=0;
    for (size_t i=0; i<p->steps_run; ++i) {
        step_result_t *s=&p->steps[i];
        cJSON_AddItemToArray(steps,step_json(s));
        if (s->response_valid && s->frame_size == 38) block_valid=true;
        if (s->response_valid && s->frame_size == 9) ++af_valid;
    }
    cJSON_AddBoolToObject(j,"af_scan_complete",af_valid==8 && p->steps_run==9 && p->error==ESP_OK);
    cJSON_AddBoolToObject(j,"parameters_complete",p->error==ESP_OK && p->restore_error==ESP_OK &&
                         (block_valid || (af_valid==8 && p->steps_run==9)));
    cJSON_AddNumberToObject(j,"bus_v_before",p->before.bus_v); cJSON_AddNumberToObject(j,"current_a_before",p->before.current_a);
    cJSON_AddNumberToObject(j,"bus_v_after",p->after.bus_v); cJSON_AddNumberToObject(j,"current_a_after",p->after.current_a);
    free(p); xSemaphoreGive(s_mutex);
    return send_json(req,j);
}

static esp_err_t write_bench_post(httpd_req_t *req)
{
    char body[768],content_type[40]={0};
    httpd_req_get_hdr_value_str(req,"Content-Type",content_type,sizeof(content_type));
    if (strncmp(content_type,"application/json",16) || req->content_len<=0 || req->content_len>=sizeof(body))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Bounded JSON required");
    size_t size=0;
    while (size<req->content_len) {
        const int n=httpd_req_recv(req,body+size,req->content_len-size);
        if (n<=0) return ESP_FAIL;
        size+=(size_t)n;
    }
    body[size]=0;
    cJSON *j=cJSON_ParseWithOpts(body,NULL,true);
    const cJSON *servo=cJSON_GetObjectItemCaseSensitive(j,"servo");
    const int selected = cJSON_IsNumber(servo) ? servo->valueint : -1;
    const cJSON *delta_json=cJSON_GetObjectItemCaseSensitive(j,"delta");
    const char *action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(j,"action"));
    const char *hex=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(j,"expected_hex"));
    const ptk_write_mode_t mode=action && !strcmp(action,"reapply") ? PTK_REAPPLY :
        action && !strcmp(action,"neutral_cycle") ? PTK_NEUTRAL_CYCLE :
        action && !strcmp(action,"gain_cycle") ? PTK_GAIN_CYCLE :
        action && !strcmp(action,"recover") ? PTK_RECOVER :
        action && !strcmp(action,"set") ? PTK_SET_PARAMETERS : 0;
    const int delta=delta_json && cJSON_IsNumber(delta_json) ? delta_json->valueint : 0;
    uint8_t expected[38],target[38];
    bool valid=cJSON_IsObject(j) && cJSON_IsNumber(servo) && servo->valuedouble==selected && selected>=0 && selected<5 && mode &&
        (!delta_json || (cJSON_IsNumber(delta_json) && delta_json->valuedouble==delta)) &&
        ptk_compact_read_frame(hex,expected);
    if (valid && mode==PTK_SET_PARAMETERS) {
        const cJSON *parameters=cJSON_GetObjectItemCaseSensitive(j,"parameters");
        valid=!s_recovery_pending && !delta && cJSON_IsObject(parameters);
        uint16_t values[PTK_PARAM_COUNT]={0},mask=0;
        const cJSON *item=NULL;
        if (valid) cJSON_ArrayForEach(item,parameters) {
            size_t index=0;
            while (index<PTK_PARAM_COUNT && strcmp(item->string,ptk_parameter_names[index])) ++index;
            if (index==PTK_PARAM_COUNT || !cJSON_IsNumber(item) || !isfinite(item->valuedouble) ||
                item->valuedouble!=item->valueint || item->valueint<0 || item->valueint>65535) { valid=false;break; }
            if (mask&(1U<<index)) { valid=false;break; }
            mask|=(uint16_t)(1U<<index);values[index]=(uint16_t)item->valueint;
        }
        if (valid) valid=ptk_patch_parameter_values(expected,mask,values,target);
    } else if (valid && mode==PTK_RECOVER) {
        valid=s_recovery_pending && selected==(int)s_recovery_servo && !delta;
        if (valid) memcpy(target,s_recovery_baseline,38);
    } else if (valid) valid=!s_recovery_pending && ptk_make_bench_target(expected,mode,delta,target);
    cJSON_Delete(j);
    if (!valid) return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Selected-servo snapshot required; reapply or bounded neutral/gain cycle only");
    if (!s_mutex || !s_codec_ok || xSemaphoreTake(s_mutex,0)!=pdTRUE) {
        httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_sendstr(req,"Probe unavailable");
    }
    s_active_servo=(unsigned)selected;
    probe_t *p=calloc(1,sizeof(*p));
    if (!p) { xSemaphoreGive(s_mutex);return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"No memory"); }
    p->write_mode=mode;p->stop_bits=1;
    memcpy(p->expected_block,expected,38);memcpy(p->target_block,target,38);
    ++s_attempts;run_probe(p);
    j=cJSON_CreateObject();char id[13],hexbuf[115];navigation_device_id(id);
    cJSON_AddStringToObject(j,"device_id",id);cJSON_AddNumberToObject(j,"servo",s_active_servo);cJSON_AddNumberToObject(j,"gpio",PTK_GPIO);
    cJSON_AddFalseToObject(j,"read_only");cJSON_AddStringToObject(j,"format","8N1");
    cJSON_AddBoolToObject(j,"preflight_passed",p->preflight_passed);
    cJSON_AddBoolToObject(j,"write_sent",p->write_sent);cJSON_AddBoolToObject(j,"target_ack",p->target_ack);
    cJSON_AddBoolToObject(j,"target_verified",p->target_verified);
    cJSON_AddBoolToObject(j,"restore_attempted",p->restore_attempted);cJSON_AddBoolToObject(j,"restore_ack",p->restore_ack);
    cJSON_AddBoolToObject(j,"restored",p->restored);cJSON_AddBoolToObject(j,"recovery_pending",s_recovery_pending);
    cJSON_AddBoolToObject(j,"committed",p->committed);
    cJSON_AddBoolToObject(j,"accepted",p->error==ESP_OK && p->restore_error==ESP_OK && (p->restored || p->committed) && p->target_verified &&
                         p->target_ack && (!p->restore_attempted || p->restore_ack));
    cJSON_AddStringToObject(j,"reason",p->reason);cJSON_AddStringToObject(j,"error",esp_err_to_name(p->error));
    cJSON_AddStringToObject(j,"restore_error",esp_err_to_name(p->restore_error));
    hex_encode(hexbuf,p->expected_block,38);cJSON_AddStringToObject(j,"original_hex",hexbuf);
    hex_encode(hexbuf,p->target_block,38);cJSON_AddStringToObject(j,"target_hex",hexbuf);
    cJSON_AddNumberToObject(j,"current_a_before",p->before.current_a);cJSON_AddNumberToObject(j,"current_a_after",p->after.current_a);
    cJSON_AddNumberToObject(j,"bus_v_before",p->before.bus_v);cJSON_AddNumberToObject(j,"bus_v_after",p->after.bus_v);
    cJSON *steps=cJSON_AddArrayToObject(j,"steps");
    for (size_t i=0;i<p->steps_run;++i) cJSON_AddItemToArray(steps,step_json(&p->steps[i]));
    free(p);xSemaphoreGive(s_mutex);return send_json(req,j);
}

esp_err_t ptk_readonly_register(httpd_handle_t server)
{
    s_codec_ok=ptk_readonly_codec_selftest();
    if (!s_codec_ok) return ESP_FAIL;
    s_mutex=xSemaphoreCreateMutex();
    if (!s_mutex) return ESP_ERR_NO_MEM;
    const httpd_uri_t get={.uri="/api/ptk",.method=HTTP_GET,.handler=probe_get};
    const httpd_uri_t post={.uri="/api/ptk",.method=HTTP_POST,.handler=probe_post};
    const httpd_uri_t write={.uri="/api/ptk-write",.method=HTTP_POST,.handler=write_bench_post};
    esp_err_t err=httpd_register_uri_handler(server,&get);
    if (err==ESP_OK) err=httpd_register_uri_handler(server,&post);
    return err==ESP_OK ? httpd_register_uri_handler(server,&write) : err;
}
