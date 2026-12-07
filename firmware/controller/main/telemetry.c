/* compact1 is a versioned transport encoding; the station expands named fields.
 * HTTP copies cached sensor snapshots only. No JSON allocation or peripheral I/O. */
#include "telemetry.h"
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
    static navigation_snapshot_t nav;
    static optical_snapshot_t eyes;
    static motion_snapshot_t motion;
    static power_snapshot_t power;
    static servo_group_snapshot_t group;
    static servo_test_snapshot_t servo;
    static servo_program_snapshot_t sweep;
    static status_led_snapshot_t leds;
    static ps_run_t pool;
    control_snapshot_t control;
    ptk_job_snapshot_t ptk;
    navigation_get(&nav); optical_eye_get(&eyes); power_monitor_get(&power);
    servo_test_get(&servo); servo_group_get(&group); servo_motion_get(&motion);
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
    char body[1800];
    int n=snprintf(body,sizeof(body),
        "{\"protocol\":\"dumbo_telemetry_v1\",\"format\":\"compact1\",\"device_id\":\"%s\",\"boot_id\":%"PRIu32
        ",\"version\":\"%s\",\"server_ms\":%"PRIu64",\"rssi_dbm\":%d,\"mode\":\"%s\",\"control_revision\":%"PRIu32
        ",\"parameter_revision\":%"PRIu32",\"parameters_saved\":%s,"
        "\"power\":[%s,%s,%s,%.3f,%.3f,%.3f,%u,[%.3f,%.3f,%.3f,%.3f,%.3f],[%.2f,%.2f,%.2f,%.2f,%.2f]],"
        "\"protection\":[%s,%s,\"%s\",%u,[%.1f,%.1f,%.1f,%.1f,%.1f]],"
        "\"imu\":[%s,%s,%"PRIu64",[%.2f,%.2f,%.2f],[%.2f,%.2f,%.2f],%.2f,\"%s\"],"
        "\"actuators\":[%s,%u,%u,[%u,%u,%u,%u,%u],\"%s\"],"
        "\"motion\":[%s,%"PRIu32",%"PRIu64",%.3f,%.3f,%.3f,%s,\"%s\",%"PRIu32"],"
        "\"sweep\":[%s,%"PRIu32",%"PRIu32",%u,%.1f,%.3f,\"%s\"],"
        "\"leds\":[\"%s\",\"%s\",[%u,%u,%u],[%u,%u,%u]],"
        "\"eyes\":[[%s,%s],[%.1f,%.1f]],\"pool_sample\":[\"%s\",%"PRIu32",%"PRIu64",[%"PRIu32",%"PRIu32",%"PRIu32"]],"
        "\"ptk_job\":{\"busy\":%s,\"job_id\":%"PRIu32",\"servo\":%u,\"status\":\"%s\"}}",
        id,navigation_board_boot_id(),esp_app_get_description()->version,now,discovery_rssi(),
        control.mode?control.mode:"idle",control.revision,motion.parameter_revision,yes(motion.parameters_saved),
        yes(group.external_supply_mode),yes(group.battery_valid),yes(group.supply_valid),F(group.pack_v),F(group.cell_v[0]),F(group.cell_v[1]),mask,
        F(power.channels[0].current_a),F(power.channels[1].current_a),F(power.channels[2].current_a),F(power.channels[3].current_a),F(power.channels[4].current_a),
        F(power.channels[0].bus_v),F(power.channels[1].bus_v),F(power.channels[2].bus_v),F(power.channels[3].bus_v),F(power.channels[4].bus_v),
        yes(group.protection.enabled),yes(group.protection.latched),group.protection.reason?group.protection.reason:"none",group.protection.fault_channel,
        F(group.protection.limit_a[0]),F(group.protection.limit_a[1]),F(group.protection.limit_a[2]),F(group.protection.limit_a[3]),F(group.protection.limit_a[4]),
        yes(nav.sensor_ready),yes(pose),age,F(motion.body_rpy_deg[0]),F(motion.body_rpy_deg[1]),F(motion.body_rpy_deg[2]),
        F(motion.body_rate_dps[0]),F(motion.body_rate_dps[1]),F(motion.body_rate_dps[2]),F(nav.temperature_c),nav.state?nav.state:"starting",
        yes(control.pwm_enabled),servo.pwm_frequency_hz,servo.servo,group.pulse_us[0],group.pulse_us[1],group.pulse_us[2],group.pulse_us[3],group.pulse_us[4],servo.reason?servo.reason:"idle",
        yes(motion.active),motion.session_id,motion.active&&now>=motion.started_ms?now-motion.started_ms:0,
        F(motion.current_frequency_hz),F(motion.config.frequency_hz),F(motion.phase_rad),yes(motion.saturated),motion.reason?motion.reason:"idle",motion.missed_deadlines,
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

