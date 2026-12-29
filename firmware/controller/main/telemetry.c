/* compact1 is a versioned transport encoding; the station expands named fields.
 * HTTP copies cached sensor snapshots only. No JSON allocation or peripheral I/O. */
#include "telemetry.h"
#include "depth_sensor.h"
#include "task_storage.h"
#include "navigation.h"
#include "servo_test.h"
#include "power_monitor.h"
#include "optical_eye.h"
#include "pool_sample.h"
#include "status_led.h"
#include "control_command.h"
#include "ptk_readonly.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

static double finite_value(double x) { return isfinite(x) ? x : 0; }
#define F(x) finite_value(x)
static const char *yes(bool b) { return b ? "true" : "false"; }

static esp_err_t telemetry_get(httpd_req_t *req)
{
    /* The HTTP server serializes its handlers. Static snapshots bound stack use. */
    static TASK_BUFFER navigation_snapshot_t nav;
    static TASK_BUFFER optical_snapshot_t eyes;
    static TASK_BUFFER motion_snapshot_t motion;
    static TASK_BUFFER depth_snapshot_t depth;
    depth_snapshot(&depth);
    static power_snapshot_t power;
    static servo_group_snapshot_t group;
    static servo_test_snapshot_t servo;
    static servo_program_snapshot_t sweep;
    static servo_pool_trial_snapshot_t trial;
    static status_led_snapshot_t leds;
    static ps_run_t pool;
    control_snapshot_t control;
    ptk_job_snapshot_t ptk;
    navigation_get(&nav); optical_eye_get(&eyes); power_monitor_get(&power);
    servo_test_get(&servo); servo_group_get(&group); servo_motion_get(&motion);
    servo_pool_trial_get(&trial);
    servo_program_get(&sweep); status_led_get(&leds); control_get(&control); pool_sample_summary(&pool);
    ptk_job_get_snapshot(&ptk);
    uint64_t now=(uint64_t)esp_timer_get_time()/1000;
    uint64_t age=nav.updated_ms && now>=nav.updated_ms ? now-nav.updated_ms : 999999;
    unsigned mask=0;
    for(unsigned i=0;i<5;i++) if(power.channels[i].error==ESP_OK && power.channels[i].updated_ms &&
        now>=power.channels[i].updated_ms && now-power.channels[i].updated_ms<=power_monitor_current_max_age_ms(&power) &&
        isfinite(power.channels[i].current_a) && isfinite(power.channels[i].bus_v)) mask|=1u<<i;
    bool pose=nav.sensor_ready && nav.samples && nav.driver_error==ESP_OK &&
        !nav.calibrating && !nav.accel_calibrating && age<=MOTION_IMU_MAX_MS && motion_body(&motion.config,nav.attitude_quaternion,nav.gyro_rps,
        motion.body_rpy_deg,motion.body_rate_dps);
    uint64_t end=pool.phase==PS_DELAY ? pool.begin : pool.end;
    uint64_t remaining=ps_live(pool.phase)&&end>now*1000 ? (end-now*1000)/1000 : 0;
    char id[13]; navigation_device_id(id);
    static TASK_BUFFER char body[2200];
    const yaw_cycle_t *yc=&motion.unified.yaw_cycle;
    char recovery[192]={0};
    if(motion.active && motion.config.unified_yaw_response_dps!=0) {
        int used=snprintf(recovery,sizeof(recovery),
            "\"yaw_recovery\":[%s,%u,%s,%u,%s,%.5f,%s,%s,%u],",
            yes(motion.config.unified_yaw_recovery),yc->recovery,yes(yc->lost),yc->losses,
            yes(yc->capped),F(yc->limit_n),yes(motion.config.unified_cruise_refine),yes(yc->refined),yc->weak_cycles);
        if(used<0 || (size_t)used>=sizeof(recovery))
            return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Recovery overflow");
        if(motion.config.unified_yaw_recheck){
            const yaw_recheck_t *t=&yc->check;
            size_t left=sizeof(recovery)-(size_t)used;
            int n=snprintf(recovery+used,left,"\"yaw_recheck\":[%u,%u,%u,%.4f,%.3f],",
                t->state,t->step,t->reason,F(t->ratio),F(t->drive));
            if(n<0 || (size_t)n>=left)
                return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Recheck overflow");
        }
    }
    /* Progress only. An estimate must come from an explicit full readback. */
    char progress[256]={0};
    if(trial.water.id && !recovery[0] && (trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT ||
       (!motion.active || trial.water.session==motion.session_id))){
        uint64_t start=trial.sequence.armed_us/1000+trial.sequence.placement_ms;
        unsigned wait=trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT && now<start?(unsigned)(start-now):0;
        unsigned rest=trial.rest_until_ms>now?(unsigned)(trial.rest_until_ms-now):0;
        int used=snprintf(progress,sizeof progress,
            "\"water_progress\":[%u,%u,%u,%u,%u,%.3f,%.3f,%u,%.2f,%.4f,%.4f,%.4f,%s,%u],",
            trial.water.id,(unsigned)trial.sequence.state,trial.yaw_probe.step,wait,rest,
            F(trial.water.gain),F(trial.water.effective),trial.water.updates,F(1000*trial.water.trim_n),
            F(motion.depth_m),F(motion.depth_target_m),F(motion.depth_rate_mps),
            yes(motion.active && motion.depth_valid && motion.session_id==trial.water.session),trial.water.wrist);
        if(used<0 || (size_t)used>=sizeof progress)
            return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Water overflow");
        /* Preserve the 14-field layout for older compact1 readers. */
        if(water_wrist_active(&trial.water.task) && motion.active && trial.sequence.state==POOL_TRIAL_RUNNING){
            size_t left=sizeof progress-(size_t)used;
            int n=snprintf(progress+used,left,"\"wrist_progress\":[\"%s\",%u,%u,%.2f],",
                trial.water.wrist_phase?trial.water.wrist_phase:"ready",trial.water.wrist_strokes,
                trial.water.wrist_pwm_us,F(trial.water.wrist_trim_mn));
            if(n<0 || (size_t)n>=left)
                return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Wrist overflow");
            if(trial.water.task.wrist_variable){
                used+=n;
                left-=(size_t)n;
                n=snprintf(progress+used,left,"\"wrist_timing\":[%u,%u,%.1f],",
                    trial.water.wrist_close_ms,trial.water.wrist_cycle_ms,F(trial.water.wrist_stroke_pct));
                if(n<0 || (size_t)n>=left)
                    return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Wrist timing overflow");
            }
        }
    }else if(!trial.water.id && pool_trial_probe(trial.sequence.trial_id) && !recovery[0] &&
       (trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT ||
        (trial.yaw_probe.session==motion.session_id && (!motion.active || trial.sequence.state==POOL_TRIAL_RUNNING)))){
        uint64_t start=trial.sequence.armed_us/1000+(uint64_t)(POOL_TRIAL_PLACEMENT_WAIT_S*1000);
        unsigned wait=trial.sequence.state==POOL_TRIAL_WAIT_PLACEMENT && now<start?(unsigned)(start-now):0;
        int used=snprintf(progress,sizeof progress,"\"%s\":[%u,\"%s\",%u,%u],",
            trial.sequence.trial_id==POOL_TRIAL_YAW_PROBE?"probe_progress":
            trial.sequence.trial_id==POOL_TRIAL_SHORT_PROBE?"short_progress":"neutral_progress",
            (unsigned)trial.sequence.state,trial.yaw_probe.axis==U_EQ?"EQ":"DW",trial.yaw_probe.step,wait);
        if(used<0 || (size_t)used>=sizeof progress)
            return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Probe overflow");
    }
    int n=snprintf(body,sizeof(body),
        "{\"protocol\":\"dumbo_telemetry_v1\",\"format\":\"compact1\",\"device_id\":\"%s\",\"boot_id\":%"PRIu32
        ",\"version\":\"%s\",\"server_ms\":%"PRIu64",\"rssi_dbm\":%d,\"mode\":\"%s\",\"control_revision\":%"PRIu32
        ",\"parameter_revision\":%"PRIu32",\"parameters_saved\":%s,"
        "\"z\":[%u,%.0f,%u],"
        "\"power\":[%s,%s,%s,%.3f,%.3f,%.3f,%u,[%.3f,%.3f,%.3f,%.3f,%.3f],[%.2f,%.2f,%.2f,%.2f,%.2f]],"
        "\"ocp\":0,\"protection\":[%s,%s,\"%s\",%u,[%g,%g,%g,%g,%g]],"
        "\"imu\":[%s,%s,%"PRIu64",[%.2f,%.2f,%.2f],[%.2f,%.2f,%.2f],%.2f,\"%s\"],"
        "\"actuators\":[%s,%u,%u,[%u,%u,%u,%u,%u],\"%s\"],"
        "\"motion\":[%s,%"PRIu32",%"PRIu64",%.3f,%.3f,%.3f,%s,\"%s\",%"PRIu32"],"
        "\"yaw_cycle\":[%s,%.3f,%.3f,%.4f,%s,%u,%.3f,%.3f,%.3f,%u,%.5f,%.5g],"
        "%s%s"
        "\"sweep\":[%s,%"PRIu32",%"PRIu32",%u,%.1f,%.3f,\"%s\"],"
        "\"leds\":[\"%s\",\"%s\",[%u,%u,%u],[%u,%u,%u]],"
        "\"eyes\":[[%s,%s],[%.1f,%.1f]],\"pool_sample\":[\"%s\",%"PRIu32",%"PRIu64",[%"PRIu32",%"PRIu32",%"PRIu32"]],"
        "\"ptk_job\":{\"busy\":%s,\"job_id\":%"PRIu32",\"servo\":%u,\"status\":\"%s\"}}",
        id,navigation_board_boot_id(),esp_app_get_description()->version,now,discovery_rssi(),
        control.mode?control.mode:"idle",control.revision,motion.parameter_revision,yes(motion.parameters_saved),
        !depth.zeroed?0u:depth.valid && isfinite(depth.depth_m) && depth.age_ms<=MOTION_DEPTH_MAX_MS?2u:1u,
        1000*F(depth.depth_m),depth.config.rate_hz,
        yes(group.external_supply_mode),yes(group.battery_valid),yes(group.supply_valid),F(group.pack_v),F(group.cell_v[0]),F(group.cell_v[1]),mask,
        F(power.channels[0].current_a),F(power.channels[1].current_a),F(power.channels[2].current_a),F(power.channels[3].current_a),F(power.channels[4].current_a),
        F(power.channels[0].bus_v),F(power.channels[1].bus_v),F(power.channels[2].bus_v),F(power.channels[3].bus_v),F(power.channels[4].bus_v),
        yes(group.protection.enabled),yes(group.protection.latched),group.protection.reason?group.protection.reason:"none",group.protection.fault_channel,
        F(group.protection.limit_a[0]),F(group.protection.limit_a[1]),F(group.protection.limit_a[2]),F(group.protection.limit_a[3]),F(group.protection.limit_a[4]),
        yes(nav.sensor_ready),yes(pose),age,F(motion.body_rpy_deg[0]),F(motion.body_rpy_deg[1]),F(motion.body_rpy_deg[2]),
        F(motion.body_rate_dps[0]),F(motion.body_rate_dps[1]),F(motion.body_rate_dps[2]),F(nav.temperature_c),nav.state?nav.state:"starting",
        yes(control.pwm_enabled),servo.pwm_frequency_hz,servo.servo,group.pulse_us[0],group.pulse_us[1],group.pulse_us[2],group.pulse_us[3],group.pulse_us[4],servo.reason?servo.reason:"idle",
        yes(motion.active),motion.session_id,motion.active&&now>=motion.started_ms?now-motion.started_ms:0,
        F(motion.current_frequency_hz),F(motion.config.frequency_hz),F(motion.phase_rad),yes(motion.saturated),
        trial.sequence.manual_stop_only && trial.sequence.state==POOL_TRIAL_RUNNING && trial.sequence.reason ?
            trial.sequence.reason : (motion.reason?motion.reason:"idle"),motion.missed_deadlines,
        yes(pose && motion.active && motion.heading_valid),F(motion.target_yaw_deg),F(motion.yaw_error_deg),
        F(motion.config.unified_yaw_response_dps),yes(!motion.config.unified_yaw_disable_eq),
        yc->state,F(yc->target_dps),F(yc->mean_rate_dps),F(yc->bias_dps),yc->updates,
        F(yc->command),F(motion.unified.forward_fraction),
        recovery,progress,
        yes(sweep.active),sweep.session_id,sweep.revision,sweep.servo,F(sweep.position),F(sweep.half_period_s),sweep.reason?sweep.reason:"idle",
        leds.state?leds.state:"idle",leds.battery_state?leds.battery_state:"unknown",leds.onboard_rgb[0],leds.onboard_rgb[1],leds.onboard_rgb[2],leds.external_rgb[0],leds.external_rgb[1],leds.external_rgb[2],
        yes(eyes.eyes[0].online),yes(eyes.eyes[1].online),F(eyes.eyes[0].frame_hz),F(eyes.eyes[1].frame_hz),
        ps_name(pool.phase),pool.id,remaining,pool.n[0],pool.n[1],pool.n[2],
        yes(ptk.busy),ptk.job_id,ptk.servo,ptk.status?ptk.status:"idle");
    if(n<0||(size_t)n>=sizeof(body))return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Telemetry overflow");
    httpd_resp_set_type(req,"application/json"); httpd_resp_set_hdr(req,"Cache-Control","no-store");
    return httpd_resp_send(req,body,n);
}

esp_err_t telemetry_register(httpd_handle_t server)
{
    const httpd_uri_t route={.uri="/api/telemetry",.method=HTTP_GET,.handler=telemetry_get};
    return httpd_register_uri_handler(server,&route);
}

