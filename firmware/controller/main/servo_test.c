#include "parameter_store.h"
#include "fin_bench.h"
#include "fin_batch.h"
#include "installation_motion.h"
#include <math.h>
#include "board_config.h"
#include "imu_mount.h"
#include "servo_test.h"
#include "servo_pwm_rates.h"
#include "control_command.h"
#include "control_service.h"
#include "power_monitor.h"
#include "navigation.h"
#include "depth_sensor.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "cpu_load.h"

#define DUTY_COUNTS 16384U
#define SERVO_PROBE_STARTUP_GRACE_MS 350U
static const char *TAG = "servo_test";
static SemaphoreHandle_t s_mutex;
static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static servo_test_snapshot_t s_state = {.reason = "starting", .servo = 4, .pwm_frequency_hz = SERVO_PWM_DEFAULT_HZ};
static servo_test_snapshot_t s_snapshot = {.reason = "starting", .servo = 4, .pwm_frequency_hz = SERVO_PWM_DEFAULT_HZ};
static bool s_gpio8_claimed;
static unsigned s_claimed_index = 4;
static bool s_ota_locked;
static bool s_probe;
static float s_probe_contact_a;
static unsigned s_probe_hits;
static uint64_t s_probe_sample_ms;
static uint64_t s_probe_started_ms;
static servo_group_snapshot_t s_group, s_group_snapshot;
static uint64_t s_group_test_start_ms,s_group_test_next_ms,s_group_test_updated_ms;
static motion_snapshot_t s_motion = {.reason="idle"}, s_motion_snapshot = {.reason="idle"};
static servo_pool_trial_snapshot_t s_pool_trial, s_pool_trial_snapshot;
static bool s_pool_motion_started;
static uint32_t s_motion_sequence;
static uint64_t s_identification_ready_ms;
static yaw_probe_work_t s_yaw_probe_work;
static motion_config_t s_probe_backup,s_probe_input;
static bool s_yaw_probe_owner,s_probe_backup_saved;
static bool s_water_owner;
static bool s_water_power_gap;
static uint32_t s_plan_sequence;
static water_work_t s_water_work;
/* The 50 Hz log can contain held conversions. Bind the pressure mode for
 * the full trial and its adjacent identification pair. */
static bool water_pressure_ready(const depth_snapshot_t *d,bool ordinary)
{
    return d->valid && d->zeroed && d->age_ms<=MOTION_DEPTH_MAX_MS && isfinite(d->depth_m) &&
        (d->config.rate_hz==10 || d->config.rate_hz==20 || d->config.rate_hz==50) &&
        (ordinary || (isfinite(d->measured_rate_hz) && d->measured_rate_hz>=8));
}
static uint64_t s_water_return_ms,s_water_return_tick;
static uint16_t s_water_last_us[5];

static bool yaw_experiment_locked(void)
{ return s_water_owner || s_yaw_probe_owner || s_motion.config.unified_yaw_recheck; }
static uint64_t s_motion_next_ms;
static servo_program_snapshot_t s_program = {.reason="idle"}, s_program_snapshot = {.reason="idle"};
static uint32_t s_program_sequence;
static uint64_t s_program_next_ms;
static const int s_pins[5] = {BOARD_SERVO0_GPIO, BOARD_SERVO1_GPIO, BOARD_SERVO2_GPIO,
                              BOARD_SERVO3_GPIO, BOARD_SERVO4_GPIO};
/* Preserve channel zero for the existing S4 UART/LEDC restoration path. */
static const ledc_channel_t s_channels[5] = {LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
                                           LEDC_CHANNEL_4, LEDC_CHANNEL_0};

/* The module mutex already serializes set/update/stop. The IDF convenience
 * ledc_set_duty_and_update() additionally requires its fade service, which
 * is unnecessary for these fixed duties and software-limited target steps. */
static esp_err_t write_channel(unsigned int index, unsigned int pulse_us)
{
    const uint32_t period_us = 1000000U / s_state.pwm_frequency_hz;
    const uint32_t duty = (pulse_us * DUTY_COUNTS + period_us / 2) / period_us;
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, s_channels[index], duty);
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, s_channels[index]);
    return err;
}

static esp_err_t write_pulse(unsigned int pulse_us) { return write_channel(4, pulse_us); }

static void guard_samples(const power_snapshot_t *power, servo_guard_sample_t samples[5])
{
    for (unsigned i = 0; i < 5; ++i) samples[i] = (servo_guard_sample_t){
        .valid = power->samples && power->channels[i].error == ESP_OK,
        .updated_ms = power->channels[i].updated_ms,
        .current_a = power->channels[i].current_a, .bus_v = power->channels[i].bus_v};
}

static bool battery_fresh(const power_snapshot_t *power, uint64_t now)
{
    return power->samples && power->adc_valid[0] && power->adc_valid[1] &&
        power->battery_input_present && power->midpoint_connected &&
        now >= power->updated_ms && now - power->updated_ms <= 500;
}

static bool supply_fresh(const power_snapshot_t *power, uint64_t now)
{
    return power->samples && power->adc_valid[0] && power->battery_input_present &&
        isfinite(power->pack_v) && now >= power->updated_ms && now - power->updated_ms <= 500;
}

static bool policy_selftest(void)
{
    return SERVO_TEST_MIN_US == 0 && SERVO_TEST_MAX_US == 4096 &&
           SERVO_TEST_CENTER_US == 1500 && SERVO_TEST_MAX_LEASE_MS == 1500;
}

static void publish(void)
{
    s_state.updated_ms = esp_timer_get_time() / 1000;
    yaw_probe_result_t *r=&s_pool_trial.yaw_probe;
    if(r->stop_revision && (s_state.enabled || s_state.locked_out ||
       r->stop_revision!=s_motion.parameter_revision || r->session!=s_motion.session_id ||
       s_state.updated_ms>r->stopped_ms+300000)){
        r->stop_revision=0;r->paired_response=0;
    }
    s_group.ready = s_state.ready;
    s_group.enabled = s_state.enabled;
    s_group.updated_ms = s_state.updated_ms;
    s_group.deadline_ms = s_state.deadline_ms;
    s_pool_trial.rest_until_ms=s_identification_ready_ms;
    water_plan_t *pending=&s_pool_trial.pending;
    if(s_state.enabled || s_state.locked_out || s_water_owner)
        pending->plan_id=0;
    portENTER_CRITICAL(&s_snapshot_lock);
    s_snapshot = s_state;
    s_group_snapshot = s_group;
    s_motion_snapshot = s_motion;
    s_pool_trial_snapshot = s_pool_trial;
    s_program_snapshot = s_program;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_pool_trial_get(servo_pool_trial_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_pool_trial_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_motion_get(motion_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_motion_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_program_get(servo_program_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_program_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_group_get(servo_group_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_group_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

void servo_test_get(servo_test_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
}

/* All LEDC writes are serialized by this module's mutex. */
static void stop_locked(const char *reason)
{
    s_pool_trial.pending.plan_id=0;
    if(s_motion.end_ms && s_motion.config.unified_bench_frame &&
       s_motion.config.unified_identification_mode==U_IDENTIFICATION_FIXED) {
        s_identification_ready_ms=(esp_timer_get_time()+999)/1000+10000;
        s_motion.end_ms=0;
    }
    if(s_pool_trial.sequence.state==POOL_TRIAL_CENTERING) {
        s_pool_trial.sequence.state=POOL_TRIAL_CANCELLED;
        s_pool_trial.sequence.reason=reason;
        s_motion.reason=reason;
    }
    if (s_pool_trial.sequence.state == POOL_TRIAL_WAIT_PLACEMENT ||
        s_pool_trial.sequence.state == POOL_TRIAL_RUNNING) {
        pool_trial_cancel(&s_pool_trial.sequence);
        if(s_water_owner && reason)s_pool_trial.sequence.reason=reason;
    }
    s_pool_motion_started=false;
    control_invalidate_locked();
    s_program.active=false;s_program.reason=reason;++s_program.revision;
    esp_err_t err = ESP_OK;
    if (s_state.ready) for (unsigned i = 0; i < 5; ++i) {
        if (i == s_claimed_index && s_gpio8_claimed) continue;
        esp_err_t step = ledc_stop(LEDC_LOW_SPEED_MODE, s_channels[i], 0);
        if (step != ESP_OK) err = step;
    }
    if (s_state.enabled) {
        ++s_state.stops;
        ESP_LOGI(TAG, "S4 PWM stopped: %s", reason);
    }
    if (s_motion.active) { s_motion.active=false; s_motion.reason=reason; navigation_motion_stop(); }
    if(s_water_owner && !s_yaw_probe_owner){
        s_motion.config=s_probe_backup;s_motion.parameters_saved=s_probe_backup_saved;
        ++s_motion.parameter_revision;
        if(err!=ESP_OK){
            s_pool_trial.sequence.state=POOL_TRIAL_FAILED;
            s_pool_trial.sequence.reason="water_stop_failed";
        }
    }
    if(s_water_owner){
        s_water_return_ms=0;
        s_identification_ready_ms=(esp_timer_get_time()+999)/1000+10000;
        s_water_owner=false;
    }
    if(s_yaw_probe_owner){
        yaw_probe_result_t *r=&s_pool_trial.yaw_probe;
        s_motion.config=s_probe_backup;s_motion.parameters_saved=s_probe_backup_saved;
        ++s_motion.parameter_revision;
        s_motion.unified.probe_active=false;s_motion.unified.probe_level=0;
        s_yaw_probe_owner=false;
        r->stopped_ms=(esp_timer_get_time()+999)/1000;
        if(r->session)s_identification_ready_ms=r->stopped_ms+10000;
        if(err==ESP_OK && s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE &&
           (r->state==YP_ESTIMATE || r->state==YP_REJECT || r->state==YP_STABLE)){
            r->stop_revision=s_motion.parameter_revision;
            yaw_probe_pair(r);
        }else{
            if(r->state!=YP_ABORT)yaw_probe_abort(r,YP_STOP);
            if(err!=ESP_OK){
                s_pool_trial.sequence.state=POOL_TRIAL_FAILED;
                s_pool_trial.sequence.reason="yaw_probe_stop_failed";
            }
        }
    }else if(s_pool_trial.yaw_probe.stop_revision){
        s_pool_trial.yaw_probe.stop_revision=0;
        s_pool_trial.yaw_probe.paired_response=0;
    }
    if(s_motion.config.unified_yaw_recheck){
        s_motion.config.unified_yaw_recheck=false;
        ++s_motion.parameter_revision;s_motion.parameters_saved=false;
    }
    s_probe=false;
    /* Do not report all outputs off when a channel failed to stop. */
    s_state.enabled = s_group.enabled = err != ESP_OK;
    s_group.group_active = false;
    s_group.test_active = false;
    s_state.deadline_ms = 0;
    s_state.session_deadline_ms = 0;
    s_state.reason = err==ESP_OK ? reason : "pwm_stop_failed";
    s_state.last_error = err;
    fin_bench_stopped_locked(reason,err==ESP_OK);
}

/* Use the last applied integer commands, not a probe's final unissued sample.
 * All four axes approach zero along a segment inside the same angle box. */
static void water_return_locked(uint64_t now)
{
    const motion_config_t *c=&s_motion.config;
    if(now<s_water_return_tick || now-s_water_return_tick>MOTION_IMU_MAX_MS ||
       s_pool_trial.water.wrist!=s_water_work.wrist){
        stop_locked("water_return_invalid");return;
    }
    if(now-s_water_return_tick>20)s_water_return_ms+=now-s_water_return_tick-20;
    s_water_return_tick=now;
    bool full=s_pool_trial.water.task.c5 && s_pool_trial.water.task.wrist_assist;
    float t=fminf(1,(float)(now-s_water_return_ms)/(full?600u:WATER_RETURN_MS));
    float scale=1-t*t*(3-2*t);
    uint16_t pulses[5];
    for(unsigned i=0;i<5;i++){
        float center=c->center_us[i]+c->trim_us[i];
        pulses[i]=(uint16_t)lroundf(center+scale*(s_water_last_us[i]-center));
    }
    bool expanded=s_pool_trial.water.plan_id && s_pool_trial.water.id!=WATER_FORWARD;
    bool c5=s_pool_trial.water.task.c5;
    if(c5)pulses[2]=full?(uint16_t)lroundf(C5_OPEN_US+scale*((float)s_water_last_us[2]-C5_OPEN_US)):C5_OPEN_US;
    bool in_sweep=full;
    if(!(in_sweep?water_endpoint_pulses(c,pulses):
         c5?water_c5_pulses(c,pulses):water_pulses_allowed(s_water_work.wrist,expanded,c,pulses))){
        stop_locked("water_clearance");return;
    }
    for(unsigned i=0;i<5;i++){
        esp_err_t err=write_channel(i,pulses[i]);
        if(err!=ESP_OK){
            stop_locked("center_driver_error");s_state.last_error=err;return;
        }
        s_motion.output_us[i]=s_group.pulse_us[i]=pulses[i];
    }
    s_state.pulse_us=s_state.target_us=pulses[4];
    if(t>=1){
        s_water_return_ms=0;
        s_state.deadline_ms=(esp_timer_get_time()+999)/1000+POOL_TRIAL_CENTER_MS;
    }
}

/* End the gait, keep the guarded LEDC group live until its neutral deadline.
 * Never enter this path for a stop command or an aborted trial. */
static void pool_center_locked(void)
{
    const motion_config_t *c=&s_motion.config;
    if(s_water_owner){
        s_water_return_ms=s_water_return_tick=esp_timer_get_time()/1000;
        for(unsigned i=0;i<5;i++)s_water_last_us[i]=s_group.pulse_us[i];
    }else for(unsigned i=0;i<5;i++) {
        uint16_t pulse=(uint16_t)lroundf(c->center_us[i]+c->trim_us[i]);
        esp_err_t err=write_channel(i,pulse);
        if(err!=ESP_OK) {
            s_pool_trial.sequence.state=POOL_TRIAL_FAILED;
            s_pool_trial.sequence.reason="center_driver_error";
            stop_locked("center_driver_error");s_state.last_error=err;
            return;
        }
        s_motion.output_us[i]=s_group.pulse_us[i]=pulse;
    }
    control_invalidate_locked();
    s_motion.active=false;
    navigation_motion_stop();
    s_motion.current_frequency_hz=0;
    s_state.pulse_us=s_state.target_us=s_group.pulse_us[4];
    s_pool_trial.sequence.state=POOL_TRIAL_CENTERING;
    s_pool_trial.sequence.reason=s_state.reason=s_motion.reason="motion_centering";
    s_state.deadline_ms=(esp_timer_get_time()+999)/1000+POOL_TRIAL_CENTER_MS+(s_water_owner?WATER_RETURN_MS:0);
}

static bool manual_active_locked(void)
{
    return s_state.enabled && !s_motion.active && !s_program.active &&
        !s_group.group_active && !s_probe;
}

/* 2026-11-15: low cell voltage stops PWM but keeps Wi-Fi/debugging alive.
 * Independent of the optional current-protection switch. No auto restart. */
static bool battery_stop_required(const power_snapshot_t *power,uint64_t now)
{
    return !s_group.external_supply_mode && battery_fresh(power,now) &&
        servo_battery_level(power->midpoint_v,power->upper_cell_v)==2;
}

static bool battery_fault_latched(void)
{
    return s_group.protection.latched &&
        strcmp(s_group.protection.reason,"battery_low_pwm_stop")==0;
}

static bool battery_guard_locked(const power_snapshot_t *power,uint64_t now)
{
    if (!battery_stop_required(power,now)) return false;
    if (!battery_fault_latched()) {
        servo_current_guard_trip(&s_group.protection,5,"battery_low_pwm_stop");
        s_group.protection.reason="battery_low_pwm_stop";
        s_group.protection.fault_channel=5;
        stop_locked("battery_low_pwm_stop");
    }
    s_state.locked_out=true;
    return true;
}

esp_err_t servo_test_stop(const char *reason)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    stop_locked(reason);
    esp_err_t result=s_state.ready ? s_state.last_error : ESP_ERR_INVALID_STATE;
    publish();
    xSemaphoreGiveRecursive(s_mutex);
    return result;
}

void servo_test_lock_out(bool locked)
{
    if (!s_mutex) return;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    s_ota_locked = locked;
    s_state.locked_out = locked || s_gpio8_claimed || s_group.protection.latched;
    if (locked) stop_locked("ota");
    publish();
    xSemaphoreGiveRecursive(s_mutex);
}

esp_err_t servo_test_claim_channel(unsigned int index)
{
    if (index >= 5) return ESP_ERR_INVALID_ARG;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (manual_active_locked() && !s_state.locked_out && !s_gpio8_claimed)
        stop_locked("preempted_manual");
    if (s_state.ready && !s_state.enabled && !s_state.locked_out && !s_gpio8_claimed &&
        !yaw_experiment_locked()) {
        stop_locked("ptk_readonly");
        s_gpio8_claimed=true;
        s_claimed_index=index;
        s_state.locked_out=true;
        err=ESP_OK;
        publish();
    }
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

esp_err_t servo_test_release_channel(unsigned int index)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    if (!s_gpio8_claimed || index != s_claimed_index) { xSemaphoreGiveRecursive(s_mutex); return ESP_ERR_INVALID_STATE; }
    const ledc_channel_config_t channel={
        .gpio_num=s_pins[index],.speed_mode=LEDC_LOW_SPEED_MODE,
        .channel=s_channels[index],.timer_sel=LEDC_TIMER_0,
        .intr_type=LEDC_INTR_DISABLE,.duty=0,.hpoint=0,
    };
    esp_err_t err=ledc_channel_config(&channel);
    s_gpio8_claimed=false;
    s_state.locked_out=s_ota_locked || s_group.protection.latched;
    if (err==ESP_OK) stop_locked("ptk_finished");
    else {
        gpio_set_level(s_pins[index],0);
        gpio_set_direction(s_pins[index],GPIO_MODE_OUTPUT);
        s_state.ready=false; s_state.reason="ptk_restore_failed"; s_state.last_error=err;
    }
    publish();
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

esp_err_t servo_test_claim_gpio8(void) { return servo_test_claim_channel(4); }
esp_err_t servo_test_release_gpio8(void) { return servo_test_release_channel(4); }

esp_err_t servo_test_command(bool enable, unsigned int pulse_us, unsigned int lease_ms)
{ return servo_test_command_channel(4, enable, pulse_us, lease_ms); }

static esp_err_t channel_command(unsigned int index, bool enable, unsigned int pulse_us, unsigned int lease_ms, bool probe, float contact_a)
{
    if(probe && (lease_ms<200 || lease_ms>3000 || !isfinite(contact_a) || contact_a<.1f || contact_a>.8f))return ESP_ERR_INVALID_ARG;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    if (index >= 5 || pulse_us > SERVO_TEST_MAX_US)
        return ESP_ERR_INVALID_ARG;
    navigation_snapshot_t nav; navigation_get(&nav);
    power_snapshot_t power; power_monitor_get(&power);
    servo_guard_sample_t samples[5]; guard_samples(&power, samples);
    const uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    /* During the placement countdown PWM is off, but the confirmed trial
     * already owns the channels and its installation/protection settings. */
    if (!s_state.ready || s_state.locked_out || yaw_experiment_locked() ||
        s_group.group_active || s_program.active || nav.recording || nav.calibrating || nav.accel_calibrating)
        err = ESP_ERR_INVALID_STATE;
    else if ((enable && s_state.enabled) || (!enable && (!s_state.enabled || s_state.servo != index)))
        err = ESP_ERR_INVALID_STATE;
    if (err == ESP_OK) {
        if (battery_guard_locked(&power,now)) err=ESP_ERR_INVALID_STATE;
    }
    if (err == ESP_OK) {
        if (enable && !servo_current_guard_ready(&s_group.protection, samples, now, 1U << index)) {
            s_state.locked_out = true;
            s_state.reason = s_group.protection.reason;
            err = ESP_ERR_INVALID_STATE;
        }
    }
    if(err==ESP_OK && !enable && s_probe!=probe)err=ESP_ERR_INVALID_STATE;
    if (err == ESP_OK) {
        err = write_channel(index, pulse_us);
        if (err == ESP_OK) {
            s_state.enabled = true;
            s_state.servo = index;
            s_state.pulse_us = s_state.target_us = pulse_us;
            s_state.deadline_ms = probe ? now+lease_ms : 0;
            if(enable){s_probe=probe;s_probe_hits=0;s_probe_sample_ms=0;s_probe_started_ms=now;}
            s_probe_contact_a=contact_a;
            s_state.session_deadline_ms = 0;
            s_state.reason = "active";
            s_group.pulse_us[index] = pulse_us;
            if (enable) servo_current_guard_begin(&s_group.protection, now, 1U << index);
            ++s_state.accepted_commands;
        } else stop_locked("driver_error");
    }
    s_state.last_error = err;
    publish();
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

esp_err_t servo_test_command_channel(unsigned int index, bool enable, unsigned int pulse_us, unsigned int lease_ms)
{ return channel_command(index,enable,pulse_us,lease_ms,false,0); }

esp_err_t servo_test_set_channel(unsigned int index, unsigned int pulse_us)
{
    if(index>=5 || pulse_us>SERVO_TEST_MAX_US)return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t e=ESP_ERR_INVALID_STATE;
    if(!s_state.locked_out && !s_gpio8_claimed && !s_motion.active && !s_program.active &&
       !s_group.group_active && !s_probe) {
        if(s_state.enabled && s_state.servo!=index)stop_locked("preempted_manual");
        e=channel_command(index,!s_state.enabled,pulse_us,0,false,0);
    }
    xSemaphoreGiveRecursive(s_mutex);return e;
}

esp_err_t servo_probe_command(unsigned int index, bool enable, unsigned int pulse_us, unsigned int lease_ms, float contact_a)
{ return channel_command(index,enable,pulse_us,lease_ms,true,contact_a); }

esp_err_t servo_group_command(bool enable, const uint16_t pulses[5], unsigned int lease_ms)
{
    (void)lease_ms;
    if (!s_mutex || !pulses) return ESP_ERR_INVALID_ARG;
    for (unsigned i = 0; i < 5; ++i)
        if (pulses[i] > SERVO_GROUP_MAX_US) return ESP_ERR_INVALID_ARG;
    navigation_snapshot_t nav; navigation_get(&nav);
    power_snapshot_t power; power_monitor_get(&power);
    servo_guard_sample_t samples[5]; guard_samples(&power, samples);
    const uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (!s_state.ready || s_state.locked_out || s_motion.active || yaw_experiment_locked() ||
        s_pool_trial.sequence.state==POOL_TRIAL_CENTERING ||
        s_program.active || s_group.test_active || nav.recording || nav.calibrating || nav.accel_calibrating ||
        (enable && s_state.enabled) || (!enable && !s_group.group_active))
        err = ESP_ERR_INVALID_STATE;
    if (err == ESP_OK && enable && !servo_current_guard_ready(&s_group.protection, samples, now, 31)) {
        s_state.locked_out = true;
        s_state.reason = s_group.protection.reason;
        err = ESP_ERR_INVALID_STATE;
    }
    if (err == ESP_OK && battery_guard_locked(&power,now)) err=ESP_ERR_INVALID_STATE;
    if (err == ESP_OK) {
        for (unsigned i = 0; i < 5 && err == ESP_OK; ++i) err = write_channel(i, pulses[i]);
        if (err == ESP_OK) {
            s_state.enabled = s_group.group_active = true;
            s_state.pulse_us = s_state.target_us = pulses[4];
            s_state.deadline_ms = 0;
            s_state.reason = "group_active";
            for (unsigned i = 0; i < 5; ++i) s_group.pulse_us[i] = pulses[i];
            if (enable) servo_current_guard_begin(&s_group.protection, now, 31);
            ++s_group.accepted_commands;
            ++s_state.accepted_commands;
        } else stop_locked("group_driver_error");
    }
    s_state.last_error = err;
    publish();
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

esp_err_t servo_group_test_start(void)
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    const uint16_t center[5]={1500,1500,1500,1500,1500};
    if(manual_active_locked() && !s_state.locked_out && !s_gpio8_claimed)stop_locked("preempted_manual");
    esp_err_t err=servo_group_command(true,center,0);
    if(err==ESP_OK){
        s_group.test_active=true;s_group.test_elapsed_ms=0;
        s_group_test_start_ms=s_group_test_updated_ms=esp_timer_get_time()/1000;
        s_group_test_next_ms=s_group_test_start_ms+1000U/s_state.pwm_frequency_hz;
        s_state.reason="group_test";publish();
    }
    xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_group_configure(const float limits[5], unsigned int hold_ms)
{
    if (!s_mutex || !limits || hold_ms < 50 || hold_ms > 500) return ESP_ERR_INVALID_ARG;
    for (unsigned i = 0; i < 5; ++i)
        if (!isfinite(limits[i]) || limits[i] <= 0) return ESP_ERR_INVALID_ARG;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (!s_state.enabled && !s_ota_locked && !s_gpio8_claimed && !yaw_experiment_locked()) {
        for (unsigned i = 0; i < 5; ++i) s_group.protection.limit_a[i] = limits[i];
        s_group.protection.hold_ms = hold_ms;
        err = ESP_OK;
    }
    publish();
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

esp_err_t servo_group_set_external_supply(bool enabled)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (!s_state.enabled && !s_gpio8_claimed && !s_ota_locked && !s_group.shutdown_requested &&
        !yaw_experiment_locked()) {
        s_group.external_supply_mode=enabled;
        err=ESP_OK;
    }
    publish(); xSemaphoreGiveRecursive(s_mutex); return err;
}

esp_err_t servo_group_set_pwm_frequency(unsigned int hz)
{
    if (!servo_pwm_rate_supported(hz)) return ESP_ERR_INVALID_ARG;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if (s_state.ready && !s_state.enabled && !s_gpio8_claimed && !s_ota_locked && !yaw_experiment_locked()) {
        unsigned previous=s_state.pwm_frequency_hz;
        err=ledc_set_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0,hz);
        if(err==ESP_OK && ledc_get_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0)==hz) {
            s_state.pwm_frequency_hz=hz;
        } else {
            if(err==ESP_OK) err=ESP_FAIL;
            if(ledc_set_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0,previous)!=ESP_OK ||
               ledc_get_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0)!=previous) {
                stop_locked("pwm_frequency_restore_failed");
                s_state.ready=false;
            }
        }
    }
    s_state.last_error=err;
    publish();xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_group_set_current_protection(bool enabled)
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(!s_state.enabled && !s_ota_locked && !s_gpio8_claimed && !yaw_experiment_locked()) {
        s_group.protection.enabled=enabled;
        if(!enabled && !battery_fault_latched()) {
            s_group.protection.latched=false;
            s_group.protection.reason="disabled";
            s_state.locked_out=false;
        }
        err=ESP_OK;
    }
    publish();xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_group_reset_fault(void)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    power_snapshot_t power; power_monitor_get(&power);
    servo_guard_sample_t samples[5]; guard_samples(&power, samples);
    uint64_t now = esp_timer_get_time() / 1000;
    xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    servo_current_guard_t candidate = s_group.protection;
    candidate.latched = false;
    unsigned mask = candidate.active_mask ? candidate.active_mask : 31;
    bool voltage_reset_ok=!battery_fault_latched() || (s_group.external_supply_mode?
        supply_fresh(&power,now):(battery_fresh(&power,now) && !battery_stop_required(&power,now)));
    if (!s_state.enabled && !s_gpio8_claimed && !s_ota_locked &&
        voltage_reset_ok && !battery_stop_required(&power,now) &&
        servo_current_guard_ready(&candidate, samples, now, mask)) {
        candidate.reason = "none";
        candidate.fault_channel = 5;
        s_group.protection = candidate;
        s_state.locked_out = false;
        s_state.reason = "fault_reset";
        err = ESP_OK;
    }
    publish();
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

static bool motion_imu_fresh(const navigation_snapshot_t *nav, uint64_t now)
{
    return nav->sensor_ready && nav->samples && nav->driver_error == ESP_OK &&
        now >= nav->updated_ms && now-nav->updated_ms <= MOTION_IMU_MAX_MS &&
        !nav->calibrating && !nav->accel_calibrating;
}

/* The caller holds the output mutex. config must not alias s_motion:
 * motion_begin clears the snapshot before copying its input. */
static esp_err_t motion_output_begin_locked(const motion_config_t *config,const power_snapshot_t *power,
    const navigation_snapshot_t *nav,const depth_snapshot_t *depth,uint64_t now)
{
    esp_err_t err=ESP_OK;
    uint16_t initial[5];
    for(unsigned i=0;i<5;i++)initial[i]=(uint16_t)lroundf(config->center_us[i]+config->trim_us[i]);
    bool assist=s_water_owner && water_wrist_active(&s_pool_trial.water.task);
    bool c5=s_water_owner && s_pool_trial.water.task.c5;
    if(assist)initial[2]=wrist_pulse_us(&s_pool_trial.water.task,0);
    if(c5){
        initial[2]=C5_OPEN_US;
        if(!water_c5_pulses(config,initial))return ESP_ERR_INVALID_STATE;
    }
    for(unsigned i=0;i<5 && err==ESP_OK;i++)err=write_channel(i,initial[i]);
    if(err==ESP_OK) {
        uint32_t revision=s_motion.parameter_revision+1;
        bool saved=s_motion.parameters_saved && parameter_equal(&s_motion.config,config);
        motion_begin(&s_motion,config,now,++s_motion_sequence);
        s_motion.parameter_revision=revision;s_motion.parameters_saved=saved;
        if(config->depth_hold) {
            s_motion.depth_valid=true;
            s_motion.depth_target_m=s_motion.depth_m=(float)depth->depth_m;
            s_motion.depth_error_m=0;
            s_motion.depth_sample_ms=s_motion.depth_raw_ms=depth->sample_time_ms;
            s_motion.depth_raw_m=s_motion.depth_m;
        }
        if(config->stabilize && config->inertial_assist)
            s_motion.navigation_epoch=navigation_motion_reset();
        if(fin_bench_replay_enabled_locked()){
            for(unsigned i=0;i<5;i++)s_motion.output_us[i]=config->center_us[i]+config->trim_us[i];
            if(!fin_bench_replay_started_locked(esp_timer_get_time(),power)){
                stop_locked("bench_replay_start_failed");s_state.last_error=ESP_FAIL;
                return ESP_FAIL;
            }
        }else motion_advance(&s_motion,now,motion_imu_fresh(nav,now),nav->attitude_quaternion,nav->gyro_rps);
        s_motion_next_ms=now+(1000U/s_state.pwm_frequency_hz);
        s_state.enabled=s_group.group_active=true;
        if(config->unified_bench_frame && config->unified_identification_mode==U_IDENTIFICATION_FIXED)
            s_motion.end_ms=now+6000;
        s_state.deadline_ms=s_motion.deadline_ms;
        s_state.reason="motion_running";
        if(assist || c5){
            s_motion.output_us[2]=initial[2];
            s_pool_trial.water.wrist_pwm_us=initial[2];
            if(s_pool_trial.water.task.wrist_delay_s)s_pool_trial.water.wrist_phase="delay";
            s_pool_trial.water.wrist_trim_mn=s_pool_trial.water.weight_mn;
        }
        for(unsigned i=0;i<5;i++)s_group.pulse_us[i]=initial[i];
        s_state.pulse_us=s_state.target_us=s_group.pulse_us[4];
        servo_current_guard_begin(&s_group.protection,now,31);
        ++s_group.accepted_commands;
    } else {
        /* The placement caller fails the sequence and stops all channels
         * under this same mutex. Do not turn that failure into a cancel. */
        if(!s_water_owner)stop_locked("motion_driver_error");
        s_state.last_error=err;
    }
    return err;
}

/* Placement expiry runs inside the 200 Hz task. Reuse this tick's sensor
 * snapshots, never reenter the public command path or copy its full stack. */
static const char *water_capture_locked(const power_snapshot_t *power,const navigation_snapshot_t *nav,
                                        const depth_snapshot_t *depth,uint64_t now)
{
    if(!water_pressure_ready(depth,water_trial(s_pool_trial.water.id)) || depth->config.rate_hz!=s_pool_trial.water_pressure_hz)
        return "water_pressure";
    if(nav->recording)return "imu_recording";
    if(!motion_imu_fresh(nav,now))return "imu_invalid";
    if(s_gpio8_claimed)return "servo_uart_busy";
    if(!s_state.ready || s_state.enabled || s_state.locked_out || s_ota_locked ||
       s_motion.active || s_program.active || s_group.test_active || s_group.external_supply_mode ||
       (!water_trial(s_pool_trial.water.id) && (!s_group.battery_valid || !s_group.protection.enabled)) ||
       s_group.protection.latched ||
       s_state.pwm_frequency_hz!=200 || fin_bench_live() || fin_bench_replay_enabled_locked())
        return "water_output_busy";
    float mount[3],rpy[3],rate[3];
    imu_mount_get(mount,NULL);
    if(!parameter_equal(&s_motion.config,&s_probe_input) ||
       memcmp(mount,s_probe_input.mount_deg,sizeof mount) || !water_config(&s_probe_input) ||
       s_pool_trial.water.wrist!=s_water_work.wrist)return "water_config_changed";
    if(!motion_body(&s_probe_input,nav->attitude_quaternion,nav->gyro_rps,rpy,rate))return "imu_invalid";
    if(!water_trial(s_pool_trial.water.id) && fabsf(rpy[1])>=20)return "water_pitch";
    servo_guard_sample_t samples[5];guard_samples(power,samples);
    if(!servo_current_guard_ready(&s_group.protection,samples,now,31)){
        s_state.locked_out=true;
        return s_group.protection.reason;
    }
    return motion_output_begin_locked(&s_probe_input,power,nav,depth,now)==ESP_OK?NULL:"motion_driver_error";
}

esp_err_t servo_motion_start(const motion_config_t *config)
{
    if (!config) return ESP_ERR_INVALID_ARG;
    motion_config_t internal=*config;
    imu_mount_get(internal.mount_deg,NULL);
    config=&internal;
    if (!motion_config_valid(config)) return ESP_ERR_INVALID_ARG;
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    power_snapshot_t power; power_monitor_get(&power);
    navigation_snapshot_t nav; navigation_get(&nav);
    depth_snapshot_t depth; depth_snapshot(&depth);
    bool depth_ready=depth.valid && depth.zeroed && isfinite(depth.depth_m) && depth.age_ms<=MOTION_DEPTH_MAX_MS;
    servo_guard_sample_t samples[5]; guard_samples(&power,samples);
    uint64_t now=esp_timer_get_time()/1000;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    imu_mount_get(internal.mount_deg,NULL);
    installation_motion_preserve(&internal, &s_motion.config);
    if(s_water_owner){xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;}
    if(s_yaw_probe_owner && (s_pool_trial.sequence.state!=POOL_TRIAL_RUNNING ||
       !pool_trial_probe(s_pool_trial.sequence.trial_id) || s_pool_motion_started ||
       !yaw_probe_config(config) || !parameter_equal(config,&s_probe_input) ||
       memcmp(config->mount_deg,s_probe_input.mount_deg,sizeof config->mount_deg))){
        xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;
    }
    /* This motion can only start from the confirmed finite pool sequence. */
    if((config->unified_yaw_recheck || s_motion.config.unified_yaw_recheck) &&
       (!config->unified_yaw_recheck || !s_motion.config.unified_yaw_recheck ||
        s_pool_trial.sequence.state!=POOL_TRIAL_RUNNING || s_pool_motion_started ||
        (s_pool_trial.sequence.trial_id!=1 && s_pool_trial.sequence.trial_id!=3))) {
        xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;
    }
    if(!motion_config_valid(&internal) || (config->unified_bench_frame &&
       (!s_group.protection.enabled || !motion_imu_fresh(&nav,now) ||
        (config->unified_identification_mode==U_IDENTIFICATION_FIXED &&
         (now<s_identification_ready_ms || s_pool_trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT))))) {
        xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;
    }
    battery_guard_locked(&power,now);
    if(manual_active_locked() && !s_state.locked_out && !s_gpio8_claimed &&
       !nav.recording && !nav.calibrating && !nav.accel_calibrating)stop_locked("preempted_manual");
    if (s_state.ready && !s_state.enabled && !s_state.locked_out && !s_gpio8_claimed &&
        !nav.recording && !nav.calibrating && !nav.accel_calibrating &&
        (!config->inertial_assist || !config->stabilize || motion_imu_fresh(&nav,now)) &&
        (!config->depth_hold || depth_ready)) {
        if (servo_current_guard_ready(&s_group.protection,samples,now,31)) {
            err=motion_output_begin_locked(config,&power,&nav,&depth,now);
        } else if(s_state.ready && !s_state.enabled && config->depth_hold && !depth_ready) {
            s_state.reason="motion_depth_invalid";
        } else {
            s_state.locked_out=true;
            s_state.reason=s_group.protection.reason;
        }
    }
    s_state.last_error=err; publish(); xSemaphoreGiveRecursive(s_mutex); return err;
}

esp_err_t servo_water_start(unsigned id,unsigned wrist,unsigned weight_mn,unsigned w4_extra_um,
                            uint32_t revision,uint32_t session)
{
    return servo_water_task_start(id,wrist,weight_mn,w4_extra_um,revision,session,NULL);
}

/* The upload does not claim outputs, change the active configuration or arm a timer. */
esp_err_t servo_water_upload(const water_plan_t *plan)
{
    if(!plan || !water_task_allowed(&plan->task,plan->id,plan->wrist,plan->weight_mn,plan->w4_extra_um))
        return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    pool_trial_state_t state=s_pool_trial.sequence.state;
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if((!(plan->task.c5 || plan->task.grasp_c4) || (plan->revision==s_motion.parameter_revision && plan->session==s_motion.session_id)) &&
       !s_state.enabled && !s_motion.active && !s_program.active && !s_group.test_active &&
       !s_gpio8_claimed && !s_ota_locked && !s_state.locked_out && !yaw_experiment_locked() &&
       state!=POOL_TRIAL_WAIT_PLACEMENT && state!=POOL_TRIAL_RUNNING && state!=POOL_TRIAL_CENTERING){
        s_pool_trial.pending=*plan;
        s_pool_trial.pending.revision=s_motion.parameter_revision;
        s_pool_trial.pending.session=s_motion.session_id;
        if(!++s_plan_sequence)++s_plan_sequence;
        s_pool_trial.pending.plan_id=s_plan_sequence;
        publish();
        err=ESP_OK;
    }
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

static esp_err_t water_start_checked(unsigned id,unsigned wrist,unsigned weight_mn,unsigned w4_extra_um,
                                     uint32_t revision,uint32_t session,const water_task_t *task,uint32_t plan_id);

esp_err_t servo_water_launch(uint32_t plan_id,uint32_t revision,uint32_t session)
{
    if(!s_mutex || !plan_id)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    const water_plan_t plan=s_pool_trial.pending;
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(plan.plan_id==plan_id && (!(plan.task.c5 || plan.task.grasp_c4) || (plan.revision==revision && plan.session==session &&
       revision==s_motion.parameter_revision && session==s_motion.session_id))){
        err=water_start_checked(plan.id,plan.wrist,plan.weight_mn,plan.w4_extra_um,
                                plan.revision,plan.session,&plan.task,plan_id);
    }
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

esp_err_t servo_water_task_start(unsigned id,unsigned wrist,unsigned weight_mn,unsigned w4_extra_um,
                                 uint32_t revision,uint32_t session,const water_task_t *task)
{
    if(id==WATER_COORD || (task && (task->maneuver || task->fast_stroke)))return ESP_ERR_INVALID_ARG;
    return water_start_checked(id,wrist,weight_mn,w4_extra_um,revision,session,task,0);
}

static esp_err_t water_start_checked(unsigned id,unsigned wrist,unsigned weight_mn,unsigned w4_extra_um,
                                     uint32_t revision,uint32_t session,const water_task_t *task,uint32_t plan_id)
{
    if(task){
        if(((task->c5 || task->grasp_c4) && !plan_id) || !water_task_allowed(task,id,wrist,weight_mn,w4_extra_um))
            return ESP_ERR_INVALID_ARG;
    }else if(!water_clearance_valid(wrist,w4_extra_um) || !water_amplitude(wrist,id) ||
        weight_mn<60 || weight_mn>95 ||
        (id==WATER_DIRECT && !water_direct_preset(wrist,weight_mn,w4_extra_um)))
        return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    depth_snapshot_t depth;depth_snapshot(&depth);
    if(!water_pressure_ready(&depth,water_trial(id)))return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    uint64_t now_us=esp_timer_get_time(),now=now_us/1000;
    pool_trial_sequence_t *seq=&s_pool_trial.sequence;
    if(s_state.enabled || !s_state.ready || s_state.locked_out || s_gpio8_claimed || s_ota_locked ||
       s_motion.active || s_program.active || s_group.test_active || yaw_experiment_locked() ||
       fin_bench_live() || fin_bench_replay_enabled_locked() ||
       (!water_trial(id) && (now<s_identification_ready_ms || !s_group.protection.enabled)) ||
       s_group.protection.latched || s_group.external_supply_mode ||
       !s_group.battery_valid || s_state.pwm_frequency_hz!=200 ||
       seq->state==POOL_TRIAL_WAIT_PLACEMENT || seq->state==POOL_TRIAL_RUNNING ||
       seq->state==POOL_TRIAL_CENTERING)goto done;
    if(water_trial(id)){
        revision=s_motion.parameter_revision;
        session=s_motion.session_id;
    }else if(revision!=s_motion.parameter_revision || session!=s_motion.session_id)goto done;
    for(unsigned i=0;i<5;++i)
        if(!motion_range(s_group.protection.limit_a[i],.1f,5))goto done;
    motion_config_t input=motion_defaults();
    input.autonomous=input.stabilize=input.depth_hold=input.unified_bench_frame=true;
    input.inertial_assist=false;input.unified_net_weight_n=weight_mn/1000.f;
    water_gains(&input,task);
    installation_motion_preserve(&input,&s_motion.config);
    imu_mount_get(input.mount_deg,NULL);
    if(!motion_config_valid(&input) || !water_config(&input))goto done;
    if(task && task->c5 && (input.min_us[2]>C5_OPEN_US || input.max_us[2]<C5_OPEN_US))goto done;
    if(task && water_wrist_active(task) && (input.min_us[2]>500 || input.max_us[2]<2500))goto done;
    yaw_probe_result_t *r=&s_pool_trial.yaw_probe;
    bool same=(id==WATER_PAIR || id==WATER_LOCK) && seq->state==POOL_TRIAL_COMPLETE && s_pool_trial.water.id==WATER_PAIR &&
        s_pool_trial.water_pressure_hz==depth.config.rate_hz &&
        s_pool_trial.water.wrist==wrist && s_pool_trial.water.w4_extra_um==w4_extra_um &&
        r->axis==YAW_AXIS_K && r->state==YP_ESTIMATE && r->session && r->session==session &&
        r->stop_revision && r->stop_revision==revision && now>=r->stopped_ms && now-r->stopped_ms<=300000 &&
        parameter_equal(&input,&s_probe_input) &&
        !memcmp(input.mount_deg,s_probe_input.mount_deg,sizeof input.mount_deg);
    water_result_t water={.id=id,.wrist=wrist,.weight_mn=weight_mn,.w4_extra_um=w4_extra_um,
                          .plan_id=plan_id,.network=water_trial(id)};
    yaw_probe_result_t next={0};
    bool probe=id==WATER_ZERO || id==WATER_PAIR;
    if(id==WATER_LOCK){
        if(!same || !water_pair_ready(r))goto done;
        water.source_session=session;
        water.anchor=water.gain=r->paired_response;
        water.reference_hz=.5f*(r->mean_hz+r->previous_hz);
        water.lag=.5f*(r->lag+r->previous_lag);
    }else if(probe){
        next.state=YP_ARMED;next.axis=YAW_AXIS_K;
        next.profile=id==WATER_ZERO?YP_NEUTRAL:YP_SHORT;
        if(same && id==WATER_PAIR)yaw_probe_previous(&next,r);
    }
    if(!pool_trial_begin(seq,water_sequence(id),now_us,task?task->run_s:water_seconds(id),POOL_TRIAL_DEFAULT_TRAVEL_M,
                         POOL_TRIAL_DEFAULT_SPEED_MPS,POOL_TRIAL_DEFAULT_ACCEL_MPS2))goto done;
    seq->manual_stop_only=water_trial(id) && !(task && task->stop_at_end);
    if(task){
        water.task=*task;
        seq->placement_ms=(uint32_t)task->wait_s*1000u;
        if(task->route_kind)seq->surface_target_m=task->route_cm[0]/100.f;
        else if(task->wrist_assist)seq->surface_target_m=WRIST_SURFACE_M;
    }
    s_pool_trial.water=water;s_pool_trial.depth_control_enabled=true;
    s_pool_trial.water_pressure_hz=depth.config.rate_hz;
    memset(s_pool_trial.forward_force_n,0,sizeof s_pool_trial.forward_force_n);
    *r=next;memset(&s_yaw_probe_work,0,sizeof s_yaw_probe_work);
    memset(&s_water_work,0,sizeof s_water_work);
    s_water_work.wrist=wrist;
    s_water_work.w4_extra_um=w4_extra_um;
    s_probe_input=input;s_probe_backup=s_motion.config;s_probe_backup_saved=s_motion.parameters_saved;
    s_water_power_gap=false;
    s_water_owner=true;s_yaw_probe_owner=probe;s_pool_motion_started=false;
    s_motion.config=input;++s_motion.parameter_revision;s_motion.parameters_saved=false;
    s_state.reason="pool_trial_wait_placement";s_state.last_error=err=ESP_OK;
done:
    publish();xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_pool_trial_start(uint8_t trial_id, const motion_config_t *config,
                                 const float forward_force_n[POOL_TRIAL_FORWARD_LEVELS])
{
    if (!config || !config->stabilize || !config->depth_hold || !config->autonomous ||
        (config->unified_yaw_recheck && trial_id!=1 && trial_id!=3) ||
        (pool_trial_probe(trial_id) && !yaw_probe_config(config)) ||
        !motion_config_valid(config) || (trial_id==3 &&
        (!forward_force_n || config->unified_identification_mode!=U_IDENTIFICATION_OFF)))
        return ESP_ERR_INVALID_ARG;
    if (config->controller_id!=3 && !pool_trial_depth_gains_valid(config->depth_kp_us_per_m,
                                      config->depth_ki_us_per_m_s,
                                      config->depth_kd_us_per_mps))
        return ESP_ERR_INVALID_ARG;
    for(unsigned i=0;i<POOL_TRIAL_FORWARD_LEVELS && trial_id==3;i++)
        if(!isfinite(forward_force_n[i]) || forward_force_n[i]<0.0f ||
           forward_force_n[i]>10.0f || (i && forward_force_n[i]<=forward_force_n[i-1]))
            return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(!s_state.enabled && s_state.ready && !s_state.locked_out && !s_gpio8_claimed &&
       !s_program.active && !s_group.test_active && !s_yaw_probe_owner && !s_water_owner &&
       !(s_pool_trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT &&
         (pool_trial_probe(trial_id) || config->unified_yaw_recheck || s_motion.config.unified_yaw_recheck))) {
        motion_config_t internal=*config;
        installation_motion_preserve(&internal,&s_motion.config);
        if(!motion_config_valid(&internal) || (internal.unified_bench_frame && !s_group.protection.enabled)) {
            xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;
        }
        config=&internal;
        uint64_t now_us=esp_timer_get_time();
        if(now_us/1000<s_identification_ready_ms){
            xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;
        }
        if(pool_trial_probe(trial_id)){
            imu_mount_get(internal.mount_deg,NULL);
            if(!yaw_probe_config(config)){
                xSemaphoreGiveRecursive(s_mutex);return ESP_ERR_INVALID_STATE;
            }
        }
        if(pool_trial_begin(&s_pool_trial.sequence,trial_id,now_us,
             trial_id==1?POOL_TRIAL_DEFAULT_HOLD_S:POOL_TRIAL_FORWARD_S,
             POOL_TRIAL_DEFAULT_TRAVEL_M,POOL_TRIAL_DEFAULT_SPEED_MPS,
             POOL_TRIAL_DEFAULT_ACCEL_MPS2)) {
            s_pool_trial.sequence.reason="waiting_for_placement";
            s_pool_trial.water=(water_result_t){0};
            s_pool_trial.depth_control_enabled=config->controller_id==3 ?
                (config->unified_depth_kp!=0 || config->unified_depth_ki!=0 ||
                 config->unified_depth_kd!=0) :
                (config->depth_kp_us_per_m!=0 || config->depth_ki_us_per_m_s!=0 ||
                 config->depth_kd_us_per_mps!=0);
            for(unsigned i=0;i<POOL_TRIAL_FORWARD_LEVELS;i++)s_pool_trial.forward_force_n[i]=
                forward_force_n?forward_force_n[i]:0.0f;
            if(pool_trial_probe(trial_id)){
                yaw_probe_result_t *r=&s_pool_trial.yaw_probe;
                yaw_probe_result_t next={.state=YP_ARMED,.axis=yaw_axis(config),
                    .profile=trial_id==POOL_TRIAL_NEUTRAL?YP_NEUTRAL:
                             trial_id==POOL_TRIAL_SHORT_PROBE?YP_SHORT:YP_LONG};
                if(r->state==YP_ESTIMATE && r->session && r->session==s_motion.session_id &&
                   r->stop_revision && r->stop_revision==s_motion.parameter_revision &&
                   now_us/1000>=r->stopped_ms && now_us/1000-r->stopped_ms<=300000 &&
                   parameter_equal(config,&s_probe_input) &&
                   !memcmp(config->mount_deg,s_probe_input.mount_deg,sizeof config->mount_deg)){
                    yaw_probe_previous(&next,r);
                }
                *r=next;memset(&s_yaw_probe_work,0,sizeof s_yaw_probe_work);
                s_probe_input=*config;s_probe_backup=s_motion.config;
                s_probe_backup_saved=s_motion.parameters_saved;s_yaw_probe_owner=true;
                ++s_motion.parameter_revision;s_motion.parameters_saved=false;
            }else s_pool_trial.yaw_probe=(yaw_probe_result_t){0};
            s_motion.config=*config;
            if(config->unified_yaw_recheck){
                ++s_motion.parameter_revision;s_motion.parameters_saved=false;
            }
            s_motion.config.controller_id=3;
            s_motion.config.forward_force_n=0;
            /* Probe trials observe drift from this heading without correcting it. */
            s_motion.config.yaw_rate_dps=0.0f;
            s_motion.active=false;
            s_pool_motion_started=false;
            s_state.reason="pool_trial_wait_placement";
            s_state.last_error=ESP_OK;
            err=ESP_OK;
        }
    }
    publish();xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_motion_refresh(uint32_t session_id)
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(s_motion.active && s_state.enabled && !s_state.locked_out &&
       session_id==s_motion.session_id) {
        err=ESP_OK; /* Compatibility ACK; there is no renewal requirement. */
    }
    publish(); xSemaphoreGiveRecursive(s_mutex); return err;
}

esp_err_t servo_motion_set_frequency(uint32_t session_id, float target_hz)
{
    if(!isfinite(target_hz) || target_hz<=0)return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(s_motion.active && s_state.enabled && !s_state.locked_out && !s_yaw_probe_owner && !s_water_owner &&
       session_id==s_motion.session_id) {
        if(motion_set_frequency(&s_motion,target_hz)){err=ESP_OK;++s_motion.parameter_revision;s_motion.parameters_saved=false;}
    }
    /* Deliberately does not renew the lease or write PWM from the HTTP task. */
    publish(); xSemaphoreGiveRecursive(s_mutex); return err;
}

esp_err_t servo_pool_frequency(uint32_t session_id,uint32_t revision,uint64_t sample_ms,float hz)
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    bool ok=s_state.enabled && !s_state.locked_out && !s_yaw_probe_owner && !s_water_owner && s_group.protection.enabled &&
        motion_pool_request(&s_motion,session_id,revision,sample_ms,esp_timer_get_time()/1000,hz);
    publish();xSemaphoreGiveRecursive(s_mutex);
    return ok?ESP_OK:ESP_ERR_INVALID_STATE;
}

static void servo_task(void *argument)
{
    (void)argument;
    cpu_load_track_task(CPU_LOAD_CONTROL);
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        /* Single servo task. Keep its large read-only inputs off the stack
         * that is also used by the nested start and driver calls. */
        static power_snapshot_t power;
        static navigation_snapshot_t nav;
        power_monitor_get(&power);
        navigation_get(&nav);
        xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
        const uint64_t now = esp_timer_get_time() / 1000;
        if(fin_batch_live())fin_batch_imu(esp_timer_get_time(),&nav);
        s_group.pack_v = power.pack_v;
        s_group.cell_v[0] = power.midpoint_v;
        s_group.cell_v[1] = power.upper_cell_v;
        s_group.battery_valid=battery_fresh(&power,now);
        s_group.supply_valid=supply_fresh(&power,now);
        if (s_group.external_supply_mode) {
            s_group.low_battery=s_group.supply_valid && power.pack_v <= 7.6f;
        } else if (s_group.battery_valid) {
            unsigned battery_level = servo_battery_level(power.midpoint_v, power.upper_cell_v);
            s_group.low_battery = battery_level > 0;
        } else s_group.low_battery=false;
        battery_guard_locked(&power,now);
        /* Check from placement through return, before any motion writes. */
        if(s_water_owner && (s_pool_trial.water.w4_extra_um!=s_water_work.w4_extra_um ||
           !water_clearance_valid(s_water_work.wrist,s_water_work.w4_extra_um))){
            pool_trial_fail(&s_pool_trial.sequence,"water_clearance");
            stop_locked("water_clearance");
        }
        /* Battery readiness is checked before arming. Once armed, log one
         * warning per ADC outage for ordinary pool tasks, including placement.
         * Fresh low cells and overcurrent still have independent latches. */
        const bool ordinary_pool=s_water_owner && water_trial(s_pool_trial.water.id);
        const bool power_ok=s_group.external_supply_mode?s_group.supply_valid:s_group.battery_valid;
        if(power_ok)s_water_power_gap=false;
        if((s_yaw_probe_owner || s_water_owner) &&
           ((!ordinary_pool && !s_group.protection.enabled) || (!power_ok && (!ordinary_pool || !s_water_power_gap)))){
            if(ordinary_pool)s_water_power_gap=true;
            else{
                if(s_yaw_probe_owner)yaw_probe_abort(&s_pool_trial.yaw_probe,YP_SENSOR);
                pool_trial_fail(&s_pool_trial.sequence,"yaw_probe_power");
                stop_locked("yaw_probe_power");
            }
            s_pool_trial.power_fault=(servo_water_power_fault_t){
                .warning_only=ordinary_pool,
                .ms=now,.sample_ms=power.updated_ms,.session=s_motion.session_id,.samples=power.samples,
                .raw={power.adc_raw[0],power.adc_raw[1]},.valid={power.adc_valid[0],power.adc_valid[1]},
                .input=power.battery_input_present,.midpoint=power.midpoint_connected,
                .external=s_group.external_supply_mode,.guard=s_group.protection.enabled,
                .cell_v={power.midpoint_v,power.upper_cell_v}};
        }
        s_state.bus_v = power.channels[s_state.servo].bus_v;
        s_state.current_a = power.channels[s_state.servo].current_a;
        if(s_state.enabled && s_probe) {
            const power_channel_t *sample=&power.channels[s_state.servo];
            /* Idle monitoring can leave this channel's last sample older than
             * the 250 ms moving-probe limit. Allow one acquisition interval
             * after enabling, then require a fresh sample. */
            bool startup = now >= s_probe_started_ms &&
                now - s_probe_started_ms <= SERVO_PROBE_STARTUP_GRACE_MS;
            if(!power.samples || sample->error!=ESP_OK || !isfinite(sample->current_a) ||
               now<sample->updated_ms || (!startup && now-sample->updated_ms>250))
                stop_locked("servo_probe_sensor_fault");
            else if(fabsf(sample->current_a)>=1.0f)stop_locked("servo_probe_hard_limit");
            else if(sample->updated_ms!=s_probe_sample_ms) {
                s_probe_sample_ms=sample->updated_ms;
                s_probe_hits=fabsf(sample->current_a)>=s_probe_contact_a?s_probe_hits+1:0;
                if(s_probe_hits>=2)stop_locked("servo_probe_contact");
            }
        }
        if (s_state.enabled) {
            servo_guard_sample_t samples[5]; guard_samples(&power, samples);
            if (!servo_current_guard_step(&s_group.protection, samples, now)) {
                stop_locked(s_group.protection.reason);
                s_state.locked_out = true;
            }
        }
        if(s_motion.active && s_motion.end_ms && s_motion.config.unified_bench_frame &&
           s_motion.config.unified_identification_mode==U_IDENTIFICATION_FIXED) {
            if(!motion_imu_fresh(&nav,now))stop_locked("identification_imu_invalid");
            else if(now>=s_motion.end_ms)pool_center_locked();
        }
        if(s_water_owner && s_water_return_ms && s_pool_trial.sequence.state==POOL_TRIAL_CENTERING)
            water_return_locked(now);
        if(s_pool_trial.sequence.state==POOL_TRIAL_CENTERING && now>=s_state.deadline_ms) {
            s_pool_trial.sequence.state=POOL_TRIAL_COMPLETE;
            s_pool_trial.sequence.reason="complete";
            s_motion.reason="motion_complete";
            stop_locked("motion_complete");
        } else if (s_state.enabled && s_state.deadline_ms && now >= s_state.deadline_ms)
            stop_locked(s_motion.active && s_motion.config.autonomous ? "motion_complete" : "connection_timeout");
        if(s_pool_trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT ||
           s_pool_trial.sequence.state==POOL_TRIAL_RUNNING) {
            depth_snapshot_t trial_depth; depth_snapshot(&trial_depth);
            bool valid_depth=trial_depth.valid && trial_depth.zeroed &&
                trial_depth.age_ms<=MOTION_DEPTH_MAX_MS;
            /* No PWM during placement. Check the live sample at capture,
             * not a transient read failure while the robot is being placed. */
            bool ordinary=s_water_owner && water_trial(s_pool_trial.water.id);
            bool hold=ordinary && s_motion.active && trial_depth.zeroed &&
                now>=s_motion.depth_sample_ms && now-s_motion.depth_sample_ms<=MOTION_DEPTH_MAX_MS;
            /* Never forward a transient NaN to the outer sequencer either.
             * During placement there is no previous target to fall back to. */
            if(hold && (!valid_depth || !isfinite(trial_depth.depth_m))){
                trial_depth.depth_m=s_motion.depth_m;
                valid_depth=true;
            }
            if(s_water_owner && (s_pool_trial.sequence.state==POOL_TRIAL_RUNNING || s_yaw_probe_owner) &&
               ((!hold && !water_pressure_ready(&trial_depth,ordinary)) ||
               trial_depth.config.rate_hz!=s_pool_trial.water_pressure_hz))
                pool_trial_fail(&s_pool_trial.sequence,"water_pressure");
            if(yaw_experiment_locked() && !ordinary && !s_group.protection.enabled)
                pool_trial_fail(&s_pool_trial.sequence,"yaw_check_guard");
            if(s_pool_trial.sequence.state==POOL_TRIAL_RUNNING && !motion_imu_fresh(&nav,now))
                pool_trial_fail(&s_pool_trial.sequence,"imu_invalid");
            float target=s_pool_trial.sequence.target_m;
            uint64_t reference_now_us=esp_timer_get_time();
            if(s_water_owner && s_yaw_probe_owner && s_pool_trial.sequence.state==POOL_TRIAL_RUNNING &&
               reference_now_us-s_pool_trial.sequence.stage_start_us>=
                    (uint64_t)(water_seconds(s_pool_trial.water.id)*1000000))
                pool_trial_fail(&s_pool_trial.sequence,"yaw_probe_timeout");
            float reference_dt=(reference_now_us-s_pool_trial.sequence.last_update_us)*1e-6f;
            float previous_reference_rate=s_pool_trial.sequence.velocity_mps;
            pool_trial_state_t trial_state=pool_trial_update(&s_pool_trial.sequence,
                reference_now_us,valid_depth,(float)trial_depth.depth_m,&target);
            if(trial_state==POOL_TRIAL_RUNNING && !s_pool_motion_started) {
                const char *blocked=s_water_owner?water_capture_locked(&power,&nav,&trial_depth,now):
                    (servo_motion_start(&s_motion.config)==ESP_OK?NULL:"motion_start_rejected");
                if(blocked)pool_trial_fail(&s_pool_trial.sequence,blocked);
                else {
                    s_pool_motion_started=true;
                    if(s_water_owner)s_pool_trial.water.session=s_water_work.session=s_motion.session_id;
                    if(s_yaw_probe_owner){
                        s_pool_trial.yaw_probe.session=s_motion.session_id;
                        s_pool_trial.yaw_probe.revision=s_motion.parameter_revision;
                    }
                    s_state.reason="pool_trial_running";
                }
            }
            if(trial_state==POOL_TRIAL_RUNNING && s_pool_motion_started && s_motion.active) {
                if(!(s_water_owner && s_pool_trial.water.task.wrist_grasp))
                    s_motion.depth_target_m=target;
                if(s_pool_trial.sequence.surface_target_m>0)
                    s_motion.depth_error_m=s_motion.depth_m-target;
                s_motion.depth_target_rate_mps=s_pool_trial.sequence.velocity_mps;
                s_motion.depth_target_accel_mps2=reference_dt>0?
                    (s_motion.depth_target_rate_mps-previous_reference_rate)/reference_dt:0;
                if(s_pool_trial.sequence.trial_id==3 &&
                   s_pool_trial.sequence.stage==POOL_TRIAL_STAGE_FORWARD) {
                    uint64_t elapsed=esp_timer_get_time()-s_pool_trial.sequence.stage_start_us;
                    unsigned level=pool_trial_forward_level(elapsed);
                    /* Frequency remains a shared allocator variable; the test
                     * levels specify the requested heading force directly. */
                    s_motion.config.forward_force_n=pool_trial_forward_model_force(
                        s_pool_trial.forward_force_n[level],s_motion.config.unified_bench_frame);
                }
            }
            if(s_pool_trial.sequence.state==POOL_TRIAL_FAILED) {
                if(s_yaw_probe_owner && !strcmp(s_pool_trial.sequence.reason,"yaw_probe_timeout"))
                    yaw_probe_abort(&s_pool_trial.yaw_probe,YP_TIMEOUT);
                s_state.reason=s_pool_trial.sequence.reason;
                esp_err_t start_error=s_state.last_error;
                stop_locked(s_pool_trial.sequence.reason);
                if(start_error!=ESP_OK && s_state.last_error==ESP_OK)s_state.last_error=start_error;
            } else if(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE) {
                if(s_state.enabled && s_motion.active && s_pool_motion_started)pool_center_locked();
            }
        }
        if(s_group.test_active && now>=s_group_test_next_ms){
            uint64_t elapsed=now-s_group_test_start_ms;
            s_group.test_elapsed_ms=elapsed>4000?4000:(uint32_t)elapsed;
            if(elapsed>=4000)stop_locked("group_test_complete");
            else if(now-s_group_test_updated_ms>100)stop_locked("group_test_timing_fault");
            else {
                unsigned period_ms=1000U/s_state.pwm_frequency_hz;
                s_group_test_next_ms+=((now-s_group_test_next_ms)/period_ms+1)*period_ms;
                uint16_t pulse=(uint16_t)lround(1500+20*sin(2*MOTION_PI*elapsed/4000));
                esp_err_t err=ESP_OK;
                for(unsigned i=0;i<5&&err==ESP_OK;i++){err=write_channel(i,pulse);s_group.pulse_us[i]=pulse;}
                if(err!=ESP_OK)stop_locked("group_test_driver_error");
                else {s_state.pulse_us=s_state.target_us=pulse;s_group_test_updated_ms=now;}
            }
        }
        if(s_program.active && now>=s_program_next_ms) {
            unsigned period_ms=1000U/s_state.pwm_frequency_hz;
            uint64_t missed=(now-s_program_next_ms)/period_ms;
            s_program_next_ms+=(missed+1)*period_ms;
            s_program.missed_deadlines+=(uint32_t)missed;
            if(now-s_program.updated_ms>100)stop_locked("servo_program_timing_fault");
            else if(s_program.air_end_ms && (!s_group.protection.enabled ||
                    !(s_group.external_supply_mode?s_group.supply_valid:s_group.battery_valid)))
                stop_locked("air_guard_invalid");
            else if(s_program.air_end_ms && now>=s_program.air_end_ms)
                stop_locked("air_complete");
            else {
                if(s_program.air_end_ms)servo_air_advance(&s_program,now);
                else servo_program_advance(&s_program,now);
                esp_err_t err=write_channel(s_program.servo,s_program.pulse_us);
                if(err!=ESP_OK){s_state.last_error=err;stop_locked("servo_program_driver_error");}
                else {
                    s_state.pulse_us=s_state.target_us=s_program.pulse_us;
                    s_group.pulse_us[s_program.servo]=s_program.pulse_us;
                }
            }
        }
        if(fin_bench_live()){
            const char *reason=fin_bench_guard_locked(now,&power,&s_group,&s_motion);
            if(reason)stop_locked(reason);
        }
        if(s_motion.active && fin_bench_replay_enabled_locked()){
            uint16_t pulses[5];uint32_t index;
            int step=fin_bench_replay_next_locked(esp_timer_get_time(),pulses,&index);
            if(step<0)stop_locked("bench_replay_timing_fault");
            else if(step){
                esp_err_t err=ESP_OK;
                for(unsigned i=0;i<5&&err==ESP_OK;i++)err=write_channel(i,pulses[i]);
                if(err!=ESP_OK)stop_locked("bench_replay_driver_error");
                else if(!fin_bench_replay_written_locked(index,esp_timer_get_time(),&power))stop_locked("bench_replay_trace_fault");
                else{
                    for(unsigned i=0;i<5;i++){s_group.pulse_us[i]=pulses[i];s_motion.output_us[i]=pulses[i];}
                    s_motion.updated_ms=now;s_state.pulse_us=s_state.target_us=pulses[4];
                }
            }
        }else if (s_motion.active && now>=s_motion_next_ms) {
            unsigned period_ms=1000U/s_state.pwm_frequency_hz;
            uint64_t interval=now-s_motion.updated_ms;
            uint64_t missed=(now-s_motion_next_ms)/period_ms;
            s_motion_next_ms+=(missed+1)*period_ms;
            s_motion.missed_deadlines+=(uint32_t)missed;
            s_motion.inertial_valid=motion_imu_fresh(&nav,now) && nav.motion_ins_valid &&
                nav.motion_epoch==s_motion.navigation_epoch && s_motion.navigation_epoch!=0;
            s_motion.inertial_window_ready=s_motion.inertial_valid && nav.motion_window_ready;
            s_motion.mean_az=(float)nav.motion_mean_az;s_motion.inertial_vz=(float)nav.motion_vz;
            s_motion.inertial_z=(float)nav.motion_z;
            if(s_motion.config.depth_hold) {
                depth_snapshot_t depth; depth_snapshot(&depth);
                bool ordinary=s_water_owner && water_trial(s_pool_trial.water.id);
                bool gap=!depth.valid || !isfinite(depth.depth_m) || depth.age_ms>MOTION_DEPTH_MAX_MS ||
                         depth.sample_time_ms<s_motion.depth_raw_ms;
                if(ordinary && gap && depth.zeroed && s_motion.depth_valid &&
                   now>=s_motion.depth_sample_ms && now-s_motion.depth_sample_ms<=MOTION_DEPTH_MAX_MS){
                    s_motion.depth_rejected=true;
                }else{
                    motion_depth_sample(&s_motion,depth.depth_m,depth.sample_time_ms,depth.age_ms,
                                        depth.valid && depth.zeroed);
                }
            }
            if(s_motion.config.unified_yaw_response_dps!=0 || s_yaw_probe_owner || s_water_owner) {
                bool ordinary=s_water_owner && water_trial(s_pool_trial.water.id);
                unsigned max_age=ordinary?MOTION_IMU_MAX_MS:10;
                bool rejected=now<nav.updated_ms || now-nav.updated_ms>max_age;
                bool clipped=false;
                for(unsigned i=0;i<3;i++){
                    rejected=rejected || !isfinite(nav.raw_gyro_rps[i]);
                    clipped=clipped || fabs(nav.raw_gyro_rps[i])*57.29577951308232>=249;
                }
                if(ordinary){
                    /* A brief gyro full-scale hit during a push is not a
                     * sustained loss of feedback. Hold the rate filter. */
                    if(!clipped)s_water_work.gyro_clip_ms=0;
                    else if(!s_water_work.gyro_clip_ms)s_water_work.gyro_clip_ms=now;
                    else if(now-s_water_work.gyro_clip_ms>MOTION_IMU_MAX_MS)rejected=true;
                }else rejected=rejected || clipped;
                s_motion.unified.yaw_cycle.sensor_rejected=rejected || clipped;
                if((s_yaw_probe_owner || s_water_owner) && rejected){
                    if(s_yaw_probe_owner)yaw_probe_abort(&s_pool_trial.yaw_probe,YP_SENSOR);
                    const char *reason=ordinary?"water_imu":"yaw_probe_imu";
                    pool_trial_fail(&s_pool_trial.sequence,reason);
                    stop_locked(reason);
                }
            }
            const char *failure=s_motion.active && s_water_owner?
                water_advance(&s_water_work,&s_pool_trial.water,&s_motion,now,motion_imu_fresh(&nav,now),
                              nav.attitude_quaternion,nav.gyro_rps):NULL;
            if(failure){
                pool_trial_fail(&s_pool_trial.sequence,failure);stop_locked(failure);
            } else if (s_motion.active && !s_water_owner &&
                !motion_advance(&s_motion,now,motion_imu_fresh(&nav,now),nav.attitude_quaternion,nav.gyro_rps)) {
                stop_locked(s_motion.reason);
            } else if(s_yaw_probe_owner && !yaw_probe_tick(&s_yaw_probe_work,&s_pool_trial.yaw_probe,
                       &s_motion,(float)interval*.001f,true)){
                pool_trial_fail(&s_pool_trial.sequence,"yaw_probe_invalid");
                stop_locked("yaw_probe_invalid");
            } else if(s_yaw_probe_owner && (s_pool_trial.yaw_probe.state==YP_ESTIMATE ||
                       s_pool_trial.yaw_probe.state==YP_REJECT || s_pool_trial.yaw_probe.state==YP_STABLE)){
                s_pool_trial.sequence.stage=POOL_TRIAL_STAGE_FINISHED;
                pool_center_locked();
            } else if(s_motion.active) {
                esp_err_t err=ESP_OK;
                for(unsigned i=0;i<5 && err==ESP_OK;i++) {
                    uint16_t pulse=(uint16_t)lroundf(s_motion.output_us[i]);
                    err=write_channel(i,pulse); s_group.pulse_us[i]=pulse;
                }
                if(err!=ESP_OK){
                    if(s_water_owner)pool_trial_fail(&s_pool_trial.sequence,"motion_driver_error");
                    stop_locked("motion_driver_error");
                    s_state.last_error=err;
                }
                else {
                    if(s_water_owner && s_pool_trial.water.network)
                        water_coord_commit(&s_water_work,&s_pool_trial.water,&s_motion);
                    if(s_water_owner && (s_pool_trial.water.task.wrist_grasp || s_pool_trial.water.task.route_kind))
                        s_pool_trial.sequence.target_m=s_motion.depth_target_m;
                    uint32_t dt=(uint32_t)interval;
                    if(!s_motion.interval_count || dt<s_motion.interval_min_ms)s_motion.interval_min_ms=dt;
                    if(dt>s_motion.interval_max_ms)s_motion.interval_max_ms=dt;
                    if(dt>(period_ms==20?25:8))++s_motion.late_intervals;
                    s_motion.interval_total_ms+=dt; ++s_motion.interval_count;
                }
            }
        }
        if(fin_bench_live()){
            const char *reason=fin_bench_guard_locked(now,&power,&s_group,&s_motion);
            if(reason)stop_locked(reason);
        }
        publish();
        xSemaphoreGiveRecursive(s_mutex);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

esp_err_t servo_program_start(unsigned int index, const servo_program_config_t *config,
                              double seconds_up, double seconds_down,
                              double hold_a_seconds, double hold_b_seconds, uint32_t expected_revision)
{
    if(index>=5 || !servo_program_valid(config,seconds_up,seconds_down,hold_a_seconds,hold_b_seconds))return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    power_snapshot_t power;power_monitor_get(&power);
    navigation_snapshot_t nav;navigation_get(&nav);
    servo_guard_sample_t samples[5];guard_samples(&power,samples);
    uint64_t now=esp_timer_get_time()/1000;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    battery_guard_locked(&power,now);
    if(manual_active_locked() && !s_state.locked_out && !s_gpio8_claimed &&
       !nav.recording && !nav.calibrating && !nav.accel_calibrating && expected_revision==s_program.revision) {
        stop_locked("preempted_manual");expected_revision=s_program.revision;
    }
    if(s_state.ready && !s_state.enabled && !s_state.locked_out && !s_gpio8_claimed &&
       !yaw_experiment_locked() && !s_program.active &&
       !nav.recording && !nav.calibrating && !nav.accel_calibrating &&
       expected_revision==s_program.revision && servo_current_guard_ready(&s_group.protection,samples,now,1U<<index)) {
        uint32_t revision=s_program.revision+1;
        s_program=(servo_program_snapshot_t){.active=true,.servo=index,.session_id=++s_program_sequence,
            .revision=revision,.config=*config,.position=config->neutral,.direction=1,
            .half_period_s=seconds_up,.half_period_down_s=seconds_down,
            .hold_a_s=hold_a_seconds,.hold_b_s=hold_b_seconds,
            .holding=hold_a_seconds>0,.hold_until_ms=now+(uint64_t)llround(hold_a_seconds*1000),
            .updated_ms=now,.reason="running"};
        s_program.pulse_us=servo_program_pulse(&s_program);
        s_program_next_ms=now+(1000U/s_state.pwm_frequency_hz);
        err=write_channel(index,s_program.pulse_us);
        if(err==ESP_OK){
            s_state.enabled=true;s_state.servo=index;s_state.reason="servo_program_running";
            s_state.pulse_us=s_state.target_us=s_program.pulse_us;
            s_group.pulse_us[index]=s_program.pulse_us;
            s_state.deadline_ms=s_state.session_deadline_ms=0;s_probe=false;
            servo_current_guard_begin(&s_group.protection,now,1U<<index);
            ++s_state.accepted_commands;
        }else stop_locked("servo_program_driver_error");
    }
    s_state.last_error=err;publish();xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_air_direction(unsigned int index, uint32_t revision, uint32_t parameter_revision)
{
    if(index>=5)return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    const motion_config_t *c=&s_motion.config;
    float neutral=c->center_us[index]+c->trim_us[index];
    power_snapshot_t power;power_monitor_get(&power);
    uint64_t now=esp_timer_get_time()/1000;
    /* No preemption, raw pulses or client-selected duration for this operation. */
    if(!s_state.enabled && !s_ota_locked && !s_motion.active &&
       s_pool_trial.sequence.state!=POOL_TRIAL_WAIT_PLACEMENT &&
       s_pool_trial.sequence.state!=POOL_TRIAL_RUNNING &&
       s_pool_trial.sequence.state!=POOL_TRIAL_CENTERING &&
       s_motion.parameter_revision==parameter_revision && s_group.protection.enabled &&
       (s_group.external_supply_mode?supply_fresh(&power,now):battery_fresh(&power,now)) &&
       isfinite(neutral) && neutral>=1400 && neutral<=1600-AIR_DELTA_US &&
       neutral>=c->min_us[index] && neutral+AIR_DELTA_US<=c->max_us[index]){
        uint16_t center=(uint16_t)lroundf(neutral);
        servo_program_config_t shape={0,AIR_DELTA_US,2*AIR_DELTA_US,
            center-AIR_DELTA_US,center+AIR_DELTA_US,false};
        err=servo_program_start(index,&shape,.4,.4,0,0,revision);
        if(err==ESP_OK){
            s_program.air_end_ms=s_program.updated_ms+AIR_DIRECTION_MS;
            s_state.reason=s_program.reason="air_direction";
            publish();
        }
    }
    xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_program_set_speed(uint32_t session, uint32_t revision, double seconds_up, double seconds_down,
                                  double hold_a_seconds, double hold_b_seconds)
{
    if(!isfinite(seconds_up) || seconds_up<.02 || !isfinite(seconds_down) || seconds_down<.02 ||
       !isfinite(hold_a_seconds) || hold_a_seconds<0 || !isfinite(hold_b_seconds) || hold_b_seconds<0)return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(s_program.active && !s_program.air_end_ms && s_state.enabled && s_program.session_id==session && s_program.revision==revision){
        s_program.half_period_s=seconds_up;s_program.half_period_down_s=seconds_down;
        s_program.hold_a_s=hold_a_seconds;s_program.hold_b_s=hold_b_seconds;
        if(s_program.holding)s_program.hold_until_ms=s_program.updated_ms+(uint64_t)llround(
            s_program.direction<0?hold_b_seconds*1000:hold_a_seconds*1000);
        ++s_program.revision;err=ESP_OK;
    }
    publish();xSemaphoreGiveRecursive(s_mutex);return err;
}

esp_err_t servo_test_start(void)
{
    s_mutex = xSemaphoreCreateRecursiveMutex();
    if (!s_mutex) return ESP_ERR_NO_MEM;
    servo_current_guard_init(&s_group.protection);
    s_motion.config=motion_defaults();
    motion_config_t loaded;
    esp_err_t load=parameter_store_load(&loaded);
    if(load==ESP_OK) {s_motion.config=loaded;s_motion.parameters_saved=true;}
    s_motion.parameter_load_error=load;
    s_motion.parameter_revision=1;
    s_state.policy_selftest_passed = policy_selftest();
    if (!s_state.policy_selftest_passed) return ESP_FAIL;
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = SERVO_PWM_DEFAULT_HZ, .clk_cfg = LEDC_USE_APB_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err == ESP_OK && ledc_get_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0) != SERVO_PWM_DEFAULT_HZ)
        err = ESP_FAIL;
    for (unsigned i = 0; i < 5 && err == ESP_OK; ++i) {
        const ledc_channel_config_t channel = {
            .gpio_num = s_pins[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_channels[i], .timer_sel = LEDC_TIMER_0,
            .intr_type = LEDC_INTR_DISABLE, .duty = 0, .hpoint = 0,
        };
        err = ledc_channel_config(&channel);
    }
    /* Exercise the real update path at zero duty before declaring readiness. */
    if (err == ESP_OK) err = write_pulse(0);
    if (err != ESP_OK) { s_state.last_error = err; s_state.reason = "init_failed"; publish(); return err; }
    s_state.ready = true;
    stop_locked("disabled");
    publish();
    /* Keep the 5 ms control/protection loop independent of optical bus waits. */
    if (xTaskCreatePinnedToCore(servo_task, "servo_test", 8192, NULL, 8, NULL, 0) != pdPASS) {
        s_state.ready = false; s_state.last_error = ESP_ERR_NO_MEM; publish(); return ESP_ERR_NO_MEM;
    }
    esp_err_t command_err=control_service_start();
    if(command_err!=ESP_OK){s_state.ready=false;publish();return command_err;}
    ESP_LOGI(TAG, "S0..S4 initially LOW; asynchronous command service ready");
    return ESP_OK;
}

esp_err_t servo_imu_mount_save(const float angles[3])
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t err=ESP_ERR_INVALID_STATE;
    if(!s_state.enabled && !s_gpio8_claimed && !s_ota_locked && !yaw_experiment_locked()){
        err=imu_mount_save(angles);
        if(err==ESP_OK){
            s_pool_trial.yaw_probe.stop_revision=0;
            s_pool_trial.yaw_probe.paired_response=0;
            publish();
        }
    }
    xSemaphoreGiveRecursive(s_mutex);
    return err;
}

/* Apply a complete validated transaction at a control tick boundary. Never emits PWM. */
esp_err_t servo_parameters_apply(const motion_config_t *config,uint32_t revision)
{
    if(!config || config->unified_yaw_recheck || !motion_config_valid(config))return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t e=ESP_ERR_INVALID_STATE;
    if(s_state.ready && !s_ota_locked && !s_gpio8_claimed && !yaw_experiment_locked() &&
       revision==s_motion.parameter_revision &&
       (!s_state.enabled || (s_motion.active && parameter_live_compatible(&s_motion.config,config)))) {
        bool changed=!parameter_equal(&s_motion.config,config);
        s_motion.config=*config;imu_mount_get(s_motion.config.mount_deg,NULL);
        if(changed) {
            motion_pool_cancel(&s_motion);
            ++s_motion.parameter_revision;s_motion.parameters_saved=false;
            /* Old integrator belongs to old gains. Preserve phase/output/clocks. */
            controller_reset(&s_motion.controller);
        }
        e=ESP_OK;
    }
    publish();xSemaphoreGiveRecursive(s_mutex);return e;
}
esp_err_t servo_parameters_save(uint32_t revision)
{
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t e=ESP_ERR_INVALID_STATE;
    if(s_state.ready && !s_state.enabled && !s_gpio8_claimed && !s_ota_locked &&
       !yaw_experiment_locked() && revision==s_motion.parameter_revision) {
        e=parameter_store_save(&s_motion.config);
        if(e==ESP_OK)s_motion.parameters_saved=true;
    }
    publish();xSemaphoreGiveRecursive(s_mutex);return e;
}

esp_err_t servo_parameters_apply_save(const motion_config_t *config,uint32_t revision)
{
    if(!config || config->unified_yaw_recheck || !motion_config_valid(config))return ESP_ERR_INVALID_ARG;
    if(!s_mutex)return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY);
    esp_err_t e=ESP_ERR_INVALID_STATE;
    if(s_state.ready && !s_state.enabled && !s_gpio8_claimed && !s_ota_locked &&
       !yaw_experiment_locked() && revision==s_motion.parameter_revision) {
        motion_config_t saved=*config;imu_mount_get(saved.mount_deg,NULL);
        e=parameter_store_save(&saved);
        if(e==ESP_OK){e=servo_parameters_apply(&saved,revision);if(e==ESP_OK){s_motion.parameters_saved=true;publish();}}
    }
    xSemaphoreGiveRecursive(s_mutex);return e;
}

bool servo_control_enter(void)
{
    if(!s_mutex)return false;
    return xSemaphoreTakeRecursive(s_mutex,portMAX_DELAY)==pdTRUE;
}
void servo_control_leave(void) { xSemaphoreGiveRecursive(s_mutex); }
bool servo_installation_idle(void)
{
    return s_mutex && s_state.ready && !s_state.enabled && !s_gpio8_claimed && !s_ota_locked &&
           !yaw_experiment_locked();
}
