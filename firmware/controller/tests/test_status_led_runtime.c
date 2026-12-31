/* Host doubles around the production LED owner: no physical GPIO is accessed. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE, ESP_ERR_INVALID_ARG, ESP_ERR_NO_MEM };
typedef void *httpd_handle_t;
typedef int gpio_num_t;
enum { GPIO_NUM_21 = 21, GPIO_NUM_38 = 38 };
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define pdMS_TO_TICKS(x) (x)
#define pdPASS 1
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
int fin_bench_light(uint8_t rgb[3], uint8_t peak, char token[33]);
void fin_bench_light_sent(int index, const char *token, uint64_t us);
#define RMT_CLK_SRC_DEFAULT 0
typedef void *rmt_channel_handle_t;
typedef void *rmt_encoder_handle_t;
typedef struct { unsigned level0, duration0, level1, duration1; } rmt_symbol_word_t;
typedef struct { int gpio_num, clk_src, resolution_hz, mem_block_symbols, trans_queue_depth; } rmt_tx_channel_config_t;
typedef struct { int unused; } rmt_copy_encoder_config_t;
typedef struct { int loop_count; struct { int eot_level; } flags; } rmt_transmit_config_t;
int64_t esp_timer_get_time(void);
void vTaskDelay(unsigned ms);
int xTaskCreate(void (*fn)(void *), const char *, unsigned, void *, unsigned, void *);
const char *esp_err_to_name(esp_err_t);
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *, rmt_channel_handle_t *);
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *, rmt_encoder_handle_t *);
esp_err_t rmt_enable(rmt_channel_handle_t);
esp_err_t rmt_disable(rmt_channel_handle_t);
esp_err_t rmt_del_channel(rmt_channel_handle_t);
esp_err_t rmt_del_encoder(rmt_encoder_handle_t);
esp_err_t rmt_transmit(rmt_channel_handle_t, rmt_encoder_handle_t, const void *, size_t, const rmt_transmit_config_t *);
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t, int);
#include "../main/status_led.c"
static servo_pool_trial_snapshot_t test_trial;
void servo_pool_trial_get(servo_pool_trial_snapshot_t *snapshot)
{*snapshot=test_trial;}
int fin_bench_light(uint8_t rgb[3], uint8_t peak, char token[33])
{(void)rgb;(void)peak;(void)token;return -1;}
void fin_bench_light_sent(int index, const char *token, uint64_t us)
{(void)index;(void)token;(void)us;}
static ps_run_t capture_test;
bool pool_sample_live(void){return ps_live(capture_test.phase);}
void pool_sample_summary(ps_run_t *out){*out=capture_test;}
void pool_sample_led_applied(uint32_t id,ps_phase_t shown,uint64_t emitted){ps_mark_led_start(&capture_test,id,shown,emitted);}
ps_phase_t pool_sample_tick(uint64_t now,const char *reason,uint64_t *remaining){
    if(reason)ps_freeze(&capture_test,PS_FAILED,now,reason);
    else ps_tick(&capture_test,now,false);
    *remaining=capture_test.phase==PS_DELAY&&capture_test.begin>now?capture_test.begin-now:0;
    return capture_test.phase;
}

static int64_t clock_us = 1000;
static bool ota_busy, servo_busy, imu_busy;
static servo_group_snapshot_t test_group;
static motion_snapshot_t test_motion;
static const char *servo_reason;
static unsigned step, sent[2], actual_green[2], actual_rgb[2][3];
static void (*owner_task)(void *);
static jmp_buf finished;
int64_t esp_timer_get_time(void) { return clock_us; }
bool ota_update_is_busy(void) { return ota_busy; }
void servo_test_get(servo_test_snapshot_t *s) { memset(s, 0, sizeof(*s)); s->enabled = servo_busy; s->reason=servo_reason; }
void servo_group_get(servo_group_snapshot_t *s) { *s = test_group; }
void servo_motion_get(motion_snapshot_t *s) { *s=test_motion; }
void navigation_get(navigation_snapshot_t *s) { memset(s, 0, sizeof(*s)); s->recording = imu_busy; }
void peripheral_probe_get(peripheral_probe_result_t *s) { memset(s, 0, sizeof(*s)); }
int xTaskCreate(void (*fn)(void *), const char *n, unsigned stack, void *a, unsigned p, void *h)
{ (void)n; (void)a; (void)p; (void)h; assert(stack >= 6144); owner_task = fn; return pdPASS; }
const char *esp_err_to_name(esp_err_t e) { (void)e; return "error"; }
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *c, rmt_channel_handle_t *h)
{ *h = (void *)(uintptr_t)(c->gpio_num == 21 ? 1 : 2); return ESP_OK; }
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *c, rmt_encoder_handle_t *h)
{ (void)c; *h = (void *)1; return ESP_OK; }
esp_err_t rmt_enable(rmt_channel_handle_t h) { (void)h; return ESP_OK; }
esp_err_t rmt_disable(rmt_channel_handle_t h) { (void)h; return ESP_OK; }
esp_err_t rmt_del_channel(rmt_channel_handle_t h) { (void)h; return ESP_OK; }
esp_err_t rmt_del_encoder(rmt_encoder_handle_t h) { (void)h; return ESP_OK; }
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t h, int wait) { (void)h; (void)wait; return ESP_OK; }
esp_err_t rmt_transmit(rmt_channel_handle_t h, rmt_encoder_handle_t e, const void *data,
                       size_t size, const rmt_transmit_config_t *cfg)
{
    (void)e; (void)cfg;
    assert(size == sizeof(rmt_symbol_word_t) * 25);
    unsigned pixel = (unsigned)(uintptr_t)h - 1;
    const rmt_symbol_word_t *symbols = data;
    for(unsigned color=0;color<3;color++) {
        unsigned offset=8*(pixel&&color<2?1-color:color),value=0;
        for(unsigned bit=0;bit<8;bit++)value=(value<<1)|(symbols[offset+bit].duration0==16);
        actual_rgb[pixel][color]=value;
    }
    actual_green[pixel] = actual_rgb[pixel][1];
    ++sent[pixel];
    return ESP_OK;
}

void vTaskDelay(unsigned ms)
{
    status_led_test_snapshot_t s;
    status_led_test_get(&s);
    if (s.active) assert(ms == (s.profile == STATUS_LED_TEST_FAST ? 2u : 5u));
    else assert(ms == (pool_sample_live()?10u:50u));
    switch (step++) {
    case 0:
        assert(!s.active && s.mode == STATUS_LED_TEST_RESTORE);
        assert(status_led_test_command(STATUS_LED_TEST_BOTH, 2, 1000) == ESP_OK);
        status_led_test_get(&s);
        assert(!s.phase_start_us && !s.output_command_id);
        break;
    case 1:
        assert(s.active && s.phase_start_us > 0 && s.output_command_id == s.command_id);
        assert(actual_green[0] == 2 && actual_green[1] == 2);
        clock_us = s.deadline_us - 1;
        return;
    case 2:
        assert(s.active);
        clock_us = s.deadline_us;
        return;
    case 3:
        assert(!s.active && !strcmp(s.reason, "lease_expired"));
        assert(status_led_test_command(STATUS_LED_TEST_LED1, 2, 1000) == ESP_OK);
        imu_busy = true;
        break;
    case 4:
        assert(!s.active && !strcmp(s.reason, "imu_busy"));
        assert(status_led_test_command(STATUS_LED_TEST_BOTH, 2, 1000) == ESP_ERR_INVALID_STATE);
        assert(status_led_test_command_profile(STATUS_LED_TEST_BOTH, 8, 1000, STATUS_LED_TEST_FAST) == ESP_ERR_INVALID_STATE);
        assert(status_led_test_command(STATUS_LED_TEST_RESTORE, 0, 0) == ESP_OK);
        imu_busy = false;
        assert(status_led_test_command(STATUS_LED_TEST_LED2, 3, 1000) == ESP_OK);
        break;
    case 5:
        assert(s.active && actual_green[0] == 0 && actual_green[1] == 3);
        servo_busy = true;
        break;
    case 6:
        assert(!s.active && !strcmp(s.reason, "servo_busy"));
        servo_busy = false;
        ota_busy = true;
        assert(status_led_test_command(STATUS_LED_TEST_BOTH, 2, 1000) == ESP_ERR_INVALID_STATE);
        assert(status_led_test_command(STATUS_LED_TEST_RESTORE, 0, 0) == ESP_OK);
        ota_busy = false;
        assert(status_led_test_command(STATUS_LED_TEST_BOTH, 2, 1000) == ESP_OK);
        break;
    case 7:
        assert(s.active);
        ota_busy = true;
        break;
    case 8:
        assert(!s.active && !strcmp(s.reason, "ota_busy"));
        ota_busy = false;
        assert(status_led_test_command(STATUS_LED_TEST_OFF, 2, 1000) == ESP_OK);
        break;
    case 9:
        assert(s.active && s.mode == STATUS_LED_TEST_OFF && s.remaining_ms > 0);
        assert(actual_green[0] == 0 && actual_green[1] == 0);
        assert(status_led_test_command_profile(STATUS_LED_TEST_BOTH, 256, 1000, STATUS_LED_TEST_FAST) == ESP_ERR_INVALID_ARG);
        assert(status_led_test_command_profile(STATUS_LED_TEST_BOTH, 8, 1000, STATUS_LED_TEST_FAST) == ESP_OK);
        break;
    case 10:
        assert(s.active && s.profile == STATUS_LED_TEST_FAST);
        assert(actual_green[0] == 8 && actual_green[1] == 8);
        clock_us = s.phase_start_us + 31250;
        return;
    case 11:
        assert(actual_green[0] == 4 && s.emitted_green[0] == 4 && s.updates[0] >= 2);
        assert(actual_green[1] == status_led_test_level(s.profile, s.mode, 1, s.peak, s.phase_start_us, clock_us));
        clock_us = s.phase_start_us + 62500;
        return;
    case 12:
        assert(actual_green[0] == 0 && s.emitted_green[0] == 0);
        assert(status_led_test_command_profile(STATUS_LED_TEST_LED2, 8, 1000, STATUS_LED_TEST_FAST) == ESP_OK);
        break;
    case 13:
        assert(s.active && actual_green[0] == 0 && actual_green[1] == 8);
        assert(status_led_test_refresh(s.command_id+1, 255, 120000) == ESP_ERR_INVALID_STATE);
        assert(status_led_test_refresh(s.command_id, 255, 120000) == ESP_OK);
        status_led_test_snapshot_t changed;
        status_led_test_get(&changed);
        assert(changed.phase_start_us == s.phase_start_us && changed.peak == 255);
        assert(changed.command_id == s.command_id+1 && changed.output_command_id == 0);
        assert(status_led_test_refresh(changed.command_id, 255, 120000) == ESP_OK);
        status_led_test_get(&changed);
        assert(changed.command_id == s.command_id+1 && changed.phase_start_us == s.phase_start_us);
        break;
    case 14:
        assert(s.active && s.peak == 255 && s.output_command_id == s.command_id);
        assert(actual_green[1] == status_led_test_level(s.profile,s.mode,1,255,s.phase_start_us,clock_us));
        s_pixels[1].ready = false;
        break;
    case 15:
        assert(!s.active && !strcmp(s.reason, "driver_error"));
        assert(status_led_test_command(STATUS_LED_TEST_LED1, 2, 1000) == ESP_ERR_INVALID_STATE);
        assert(sent[0] > 0 && sent[1] > 0);
        test_group.low_battery = test_group.battery_valid = true;
        test_group.cell_v[0]=3.79f;test_group.cell_v[1]=4.1f;
        clock_us = 2000000;
        return;
    case 16: {
        status_led_snapshot_t led; status_led_get(&led);
        assert(!strcmp(led.battery_state,"battery_low") && led.onboard_rgb[0]==BOARD_STATUS_LED_MAX_BRIGHTNESS && !led.onboard_rgb[1] && !strcmp(led.state,"idle"));
        clock_us = 2250000;
        return;
    }
    case 17: {
        status_led_snapshot_t led; status_led_get(&led);
        assert(!strcmp(led.battery_state,"battery_low") && led.onboard_rgb[0]==BOARD_STATUS_LED_MAX_BRIGHTNESS && !led.onboard_rgb[1]);
        test_group.low_battery = false;
        test_group.protection.latched = true;
        clock_us = 2400000;
        return;
    }
    case 18: {
        status_led_snapshot_t led; status_led_get(&led);
        assert(!strcmp(led.state, "motion_fault") && led.red == BOARD_STATUS_LED_MAX_BRIGHTNESS);
        s_pixels[1].ready=true;test_group.protection.latched=false;
        test_group.battery_valid=true;test_group.cell_v[0]=test_group.cell_v[1]=4.1f;
        servo_reason="motion_complete";clock_us=4000000;
        return;
    }
    case 19:
        assert(actual_rgb[0][0]==0&&actual_rgb[0][1]==204&&actual_rgb[0][2]==0);
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        servo_reason="motion_manual_stop";
        break;
    case 20:
        assert(actual_rgb[1][0]==0&&actual_rgb[1][1]==0&&actual_rgb[1][2]==204);
        servo_busy=test_group.enabled=true;
        break;
    case 21:
        assert(actual_rgb[1][0]==102&&actual_rgb[1][1]==0&&actual_rgb[1][2]==204);
        test_motion.active=true;test_motion.session_id=1;test_motion.end_ms=60000;test_motion.phase_rad=0;
        break;
    case 22:
        assert(actual_rgb[1][0]==0&&actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        test_motion.phase_rad=4;
        break;
    case 23:
        assert(actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        test_motion.config.stabilize=true;clock_us=6000000;
        return;
    case 24:
        assert(actual_rgb[1][0]==0&&actual_rgb[1][1]==204&&actual_rgb[1][2]==0);
        clock_us=6350000;
        return;
    case 25:
        assert(actual_rgb[1][0]==0&&actual_rgb[1][1]==204&&actual_rgb[1][2]==0);
        test_motion.config.autonomous=true;clock_us=7000000;
        return;
    case 26:
        assert(actual_rgb[1][1]==204&&!actual_rgb[1][0]&&!actual_rgb[1][2]);
        status_led_network_changed(false);clock_us=7350000;
        return;
    case 27:
        assert(actual_rgb[1][1]==204); /* Steady and independent of network. */
        status_led_network_changed(true);clock_us=7500000;
        return;
    case 28:
        assert(actual_rgb[1][1]==204);
        test_motion.saturated=true;clock_us=8000000;
        return;
    case 29:
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&!actual_rgb[1][2]);
        test_motion.saturated=false;clock_us=8350000;
        return;
    case 30: {
        status_led_snapshot_t led;status_led_get(&led);
        assert(!strcmp(led.state,"motion_limited")&&actual_rgb[1][0]==204);
        test_motion.config.autonomous=false;clock_us=9000000;return;
    }
    case 31: {
        status_led_snapshot_t led;status_led_get(&led);
        assert(!strcmp(led.state,"attitude_assist")&&actual_rgb[1][1]==204&&!actual_rgb[1][0]);
        test_trial.sequence.state=POOL_TRIAL_RUNNING;
        test_trial.water.session=test_motion.session_id;
        test_trial.water.task.wrist_grasp=test_trial.water.task.grasp_auto_release=test_trial.water.grasp_cue=true;
        test_motion.end_ms=12000;return;
    }
    case 32: {
        status_led_snapshot_t led;status_led_get(&led);
        assert(!strcmp(led.state,"grasp_release")&&actual_rgb[1][0]==204&&!actual_rgb[1][1]&&actual_rgb[1][2]==204);
        test_group.protection.latched=true;clock_us=9600000;return;
    }
    case 33:
        assert(actual_rgb[1][0]==204&&!actual_rgb[1][1]&&!actual_rgb[1][2]);
        assert(status_led_test_command(STATUS_LED_TEST_BOTH,2,1000)==ESP_ERR_INVALID_STATE);
        test_group.protection.latched=false;test_motion.active=false;servo_busy=test_group.enabled=false;
        servo_reason="motion_imu_busy";
        break;
    case 34:
        assert(actual_rgb[1][0]==204&&!actual_rgb[1][1]);
        assert(status_led_test_command(STATUS_LED_TEST_BOTH,2,1000)==ESP_ERR_INVALID_STATE);
        servo_reason=NULL;ota_busy=true;clock_us=10000000;return;
    case 35:
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        clock_us=10250000;return;
    case 36:
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        ota_busy=false;servo_reason="motion_complete";clock_us=12000000;return;
    case 37: {
        status_led_snapshot_t led;status_led_get(&led);
        assert(!strcmp(led.state,"motion_complete"));
        assert(actual_rgb[0][0]==0&&actual_rgb[0][1]==204&&actual_rgb[0][2]==0);
        assert(status_led_test_command(STATUS_LED_TEST_BOTH,2,1000)==ESP_OK);
        assert(status_led_test_command(STATUS_LED_TEST_RESTORE,0,0)==ESP_OK);
        servo_reason=NULL;clock_us=20000000;
        assert(ps_arm(&capture_test,clock_us));return;
    }
    case 38:
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&!actual_rgb[1][2]);
        assert(!capture_test.led_start_us);
        clock_us=capture_test.begin;return;
    case 39:
        assert(!actual_rgb[1][0]&&actual_rgb[1][1]==204&&!actual_rgb[1][2]);
        assert(capture_test.led_start_us==capture_test.begin&&capture_test.led_start_phase==PS_STARTING);
        capture_test.phase=PS_RECORDING;break;
    case 40:
        assert(actual_rgb[1][1]==204&&capture_test.led_start_us==capture_test.begin);
        capture_test.phase=PS_DIAGNOSTIC;break;
    case 41:
        assert(actual_rgb[1][0]==204&&!actual_rgb[1][1]&&actual_rgb[1][2]==204);
        capture_test.phase=PS_DONE;break;
    case 42:
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        clock_us+=700000;return;
    case 43:
        assert(actual_rgb[1][0]==204&&actual_rgb[1][1]==204&&actual_rgb[1][2]==204);
        capture_test.phase=PS_FAILED;break;
    case 44:
        assert(actual_rgb[1][0]==204&&!actual_rgb[1][1]&&!actual_rgb[1][2]);
        capture_test.phase=PS_CANCELLED;break;
    case 45:
        assert(!actual_rgb[1][0]&&!actual_rgb[1][1]&&actual_rgb[1][2]==204);
        longjmp(finished,1);
    default: assert(false);
    }
    clock_us += (int64_t)ms * 1000;
}

int main(void)
{
    assert(status_led_start() == ESP_OK);
    assert(status_led_test_command(STATUS_LED_TEST_BOTH, 2, 1000) == ESP_ERR_INVALID_STATE);
    if (!setjmp(finished)) owner_task(NULL);
    puts("LED owner: RGB/GRB output for every movement state, independent battery, 1s limit display, autonomous network independence, fault/OTA precedence, optical interlocks and legacy optical timing passed");
    return 0;
}
