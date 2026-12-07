#include "beacon_control.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_check.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static beacon_core_t s_core;
static beacon_command_t s_pending;
static bool s_pending_valid, s_locked, s_wifi_ready;
static uint32_t s_next_id, s_applied_id, s_completed_id, s_interrupts;
static beacon_result_t s_result;

static void IRAM_ATTR write_outputs(void)
{
    /* This application owns all software-driven outputs in GPIO bank 0.
     * Preserve unrelated pad latches and commit all ten R8 gates in ONE write. */
    uint32_t value = REG_READ(GPIO_OUT_REG);
    REG_WRITE(GPIO_OUT_REG, (value & ~BEACON_GPIO_MASK) | beacon_gpio_high_mask(s_core.light_mask));
}

static bool IRAM_ATTR on_tick(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *argument)
{
    (void)timer; (void)event; (void)argument;
    uint64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_mux);
    beacon_core_tick(&s_core, now);
    bool applied = false;
    if (s_pending_valid) {
        bool starts = s_pending.action == BEACON_START || s_pending.action == BEACON_IDENTIFY || s_pending.action == BEACON_OPT_START;
        s_result = ((s_locked && s_pending.action != BEACON_OFF && s_pending.action != BEACON_OPT_STOP) || (starts && !s_wifi_ready)) ? BEACON_LOCKED : beacon_core_apply(&s_core, &s_pending);
        applied = s_result == BEACON_OK;
    }
    write_outputs();
    /* Acknowledge only after the actual GPIO latch was written in this ISR. */
    if (s_pending_valid) {
        if (applied) s_applied_id = s_pending.command_id;
        s_completed_id = s_pending.command_id;
        s_pending_valid = false;
    }
    ++s_interrupts;
    portEXIT_CRITICAL_ISR(&s_mux);
    return false;
}

void beacon_control_snapshot(beacon_snapshot_t *out)
{
    portENTER_CRITICAL(&s_mux);
    out->core = s_core;
    out->applied_command_id = s_applied_id;
    out->completed_command_id = s_completed_id;
    out->last_result = s_result;
    out->locked = s_locked;
    out->interrupt_count = s_interrupts;
    out->gpio_high_mask = REG_READ(GPIO_OUT_REG) & BEACON_GPIO_MASK;
    portEXIT_CRITICAL(&s_mux);
}

void beacon_control_stop(beacon_stop_t reason)
{
    portENTER_CRITICAL(&s_mux);
    if (s_pending_valid) {
        s_completed_id = s_pending.command_id;
        s_result = BEACON_LOCKED;
        s_pending_valid = false;
    }
    beacon_core_stop(&s_core, reason);
    write_outputs();
    portEXIT_CRITICAL(&s_mux);
}

void beacon_control_wifi_connected(void)
{
    portENTER_CRITICAL(&s_mux); s_wifi_ready=true; portEXIT_CRITICAL(&s_mux);
}

void beacon_control_wifi_disconnected(void)
{
    portENTER_CRITICAL(&s_mux);
    s_wifi_ready=false;
    if (!(s_core.optical_active && s_core.optical_offline)) {
        if (s_pending_valid) { s_completed_id=s_pending.command_id; s_result=BEACON_LOCKED; s_pending_valid=false; }
        beacon_core_wifi_disconnected(&s_core); write_outputs();
    }
    portEXIT_CRITICAL(&s_mux);
}

void beacon_control_lock(bool locked)
{
    portENTER_CRITICAL(&s_mux);
    s_locked = locked;
    if (locked) {
        if (s_pending_valid) {
            s_completed_id = s_pending.command_id;
            s_result = BEACON_LOCKED;
            s_pending_valid = false;
        }
        beacon_core_stop(&s_core, BEACON_STOP_OTA);
        write_outputs();
    }
    portEXIT_CRITICAL(&s_mux);
}

esp_err_t beacon_control_command(beacon_command_t *cmd, beacon_result_t *result)
{
    portENTER_CRITICAL(&s_mux);
    if (s_pending_valid) { portEXIT_CRITICAL(&s_mux); return ESP_ERR_INVALID_STATE; }
    if (++s_next_id == 0) ++s_next_id;
    cmd->command_id = s_next_id;
    s_pending = *cmd;
    s_pending_valid = true;
    portEXIT_CRITICAL(&s_mux);
    for (unsigned i = 0; i < 100; ++i) {
        portENTER_CRITICAL(&s_mux);
        bool done = s_completed_id == cmd->command_id;
        *result = s_result;
        portEXIT_CRITICAL(&s_mux);
        if (done) return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    /* Never leave a timed-out HTTP command queued to turn lights on later. */
    beacon_control_stop(BEACON_STOP_COMMAND);
    return ESP_ERR_TIMEOUT;
}

bool beacon_control_healthy(void)
{
    beacon_snapshot_t s;
    beacon_control_snapshot(&s);
    return s.interrupt_count > 10 && !s.core.timing_fault &&
           (uint64_t)esp_timer_get_time() - s.core.now_us < 10000;
}

static void timer_watchdog(void *arg)
{
    (void)arg;
    uint64_t now=esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    if ((s_core.running || s_core.identifying || s_core.optical_active) && now>s_core.now_us && now-s_core.now_us>5000) {
        s_core.timing_fault=true; ++s_core.timing_faults;
        beacon_core_stop(&s_core, BEACON_STOP_TIMING); write_outputs();
        if (s_pending_valid) { s_completed_id=s_pending.command_id; s_result=BEACON_TIMING_FAULT; s_pending_valid=false; }
    }
    portEXIT_CRITICAL(&s_mux);
}

static void shutdown_outputs(void) { beacon_control_stop(BEACON_STOP_COMMAND); }

esp_err_t beacon_control_init(void)
{
    /* Preload HIGH BEFORE enabling any output pad. The R8 external gate pullups
     * hold OFF through reset; this is not a software power disconnect. */
    REG_WRITE(GPIO_OUT_W1TS_REG, BEACON_GPIO_MASK);
    gpio_config_t gpio = {.pin_bit_mask = BEACON_GPIO_MASK, .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE};
    ESP_RETURN_ON_ERROR(gpio_config(&gpio), "beacon", "GPIO configuration");
    beacon_core_init(&s_core);
    write_outputs();
    ESP_RETURN_ON_ERROR(esp_register_shutdown_handler(shutdown_outputs), "beacon", "Shutdown hook");
    gptimer_handle_t timer;
    const gptimer_config_t config = {.clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000, .intr_priority = 3};
    ESP_RETURN_ON_ERROR(gptimer_new_timer(&config, &timer), "beacon", "Timer creation");
    const gptimer_event_callbacks_t callbacks = {.on_alarm = on_tick};
    ESP_RETURN_ON_ERROR(gptimer_register_event_callbacks(timer, &callbacks, NULL), "beacon", "Timer callback");
    const gptimer_alarm_config_t alarm = {.alarm_count = BEACON_TICK_US, .reload_count = 0,
        .flags.auto_reload_on_alarm = true};
    ESP_RETURN_ON_ERROR(gptimer_set_alarm_action(timer, &alarm), "beacon", "Timer alarm");
    ESP_RETURN_ON_ERROR(gptimer_enable(timer), "beacon", "Timer enable");
    ESP_RETURN_ON_ERROR(gptimer_start(timer), "beacon", "Timer start");
    esp_timer_handle_t watchdog;
    const esp_timer_create_args_t watchdog_args={.callback=timer_watchdog,.name="beacon_guard"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&watchdog_args,&watchdog), "beacon", "Watchdog create");
    return esp_timer_start_periodic(watchdog,2000);
}
