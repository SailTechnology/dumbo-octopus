#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "beacon_control.h"
#include "beacon_device.h"
#include "beacon_protocol.h"
#include "ota_update.h"
#include "beacon_status_led.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_timer.h"

extern const char index_start[] asm("_binary_index_html_start");
extern const char index_end[] asm("_binary_index_html_end");

static esp_err_t json_send(httpd_req_t *req, cJSON *object)
{
    if (!object) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
    char *body = cJSON_PrintUnformatted(object);
    cJSON_Delete(object);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    esp_err_t result = httpd_resp_sendstr(req, body);
    cJSON_free(body);
    return result;
}

static cJSON *identity(void)
{
    cJSON *root = cJSON_CreateObject();
    if (!root) return NULL;
    char id[13]; beacon_device_id(id);
    cJSON_AddStringToObject(root, "device_id", id);
    cJSON_AddStringToObject(root, "version", esp_app_get_description()->version);
    cJSON_AddStringToObject(root, "project", esp_app_get_description()->project_name);
#ifdef BOARD_PROFILE_N8R8
    cJSON_AddStringToObject(root, "board_profile", "n8r8");
#else
    cJSON_AddStringToObject(root, "board_profile", "fh4r2");
#endif
    cJSON_AddNumberToObject(root, "server_time_us", (double)esp_timer_get_time());
    return root;
}

static esp_err_t status_get(httpd_req_t *req)
{
    cJSON *root = identity();
    if (root) {
        cJSON_AddBoolToObject(root, "network_ready", beacon_network_ready());
        cJSON_AddBoolToObject(root, "timer_healthy", beacon_control_healthy());
        cJSON_AddBoolToObject(root, "boot_confirmed", ota_update_boot_confirmed());
        cJSON_AddBoolToObject(root, "ota_busy", ota_update_is_busy());
        beacon_status_led_snapshot_t led;
        beacon_status_led_get(&led);
        cJSON *status = cJSON_AddObjectToObject(root, "status_leds");
        cJSON_AddStringToObject(status, "state", led.state);
        cJSON_AddTrueToObject(status, "enabled");
        cJSON_AddNumberToObject(status, "onboard_gpio", BEACON_STATUS_LED_GPIO);
        cJSON_AddStringToObject(status, "onboard_color_order", "RGB");
        cJSON_AddNumberToObject(status, "max_brightness", BEACON_STATUS_LED_MAX_BRIGHTNESS);
        cJSON_AddNumberToObject(status, "brightness_percent", 40);
        cJSON_AddBoolToObject(status, "onboard_driver_ready", led.driver_ready);
        cJSON_AddNumberToObject(status, "frames_sent", led.frames_sent);
        cJSON_AddNumberToObject(status, "transmit_errors", led.transmit_errors);
        cJSON_AddNumberToObject(status, "red", led.red);
        cJSON_AddNumberToObject(status, "green", led.green);
        cJSON_AddNumberToObject(status, "blue", led.blue);
        cJSON_AddStringToObject(status, "last_error", esp_err_to_name(led.last_error));
    }
    return json_send(req, root);
}

static double remaining_ms(uint64_t deadline, uint64_t now)
{
    return deadline > now ? (double)(deadline - now) / 1000.0 : 0;
}

static esp_err_t beacons_get(httpd_req_t *req)
{
    beacon_snapshot_t s; beacon_control_snapshot(&s);
    uint64_t now = esp_timer_get_time();
    cJSON *root = identity();
    if (!root) return json_send(req, NULL);
    cJSON_AddStringToObject(root, "protocol", "dumbo_beacons_v1");
    cJSON_AddNumberToObject(root, "applied_command_id", s.applied_command_id);
    cJSON_AddNumberToObject(root, "completed_command_id", s.completed_command_id);
    cJSON_AddStringToObject(root, "last_command_result", beacon_result_name(s.last_result));
    cJSON_AddBoolToObject(root, "active", s.core.running || s.core.identifying || s.core.optical_active);
    cJSON_AddBoolToObject(root, "running", s.core.running);
    cJSON_AddBoolToObject(root, "identifying", s.core.identifying);
    cJSON_AddStringToObject(root, "mode", s.core.optical_active ? "optical_link" : s.core.identifying ? "identify" : s.core.running ? "modulation" : "off");
    cJSON_AddNumberToObject(root, "lease_remaining_ms", remaining_ms(s.core.run_deadline_us, now));
    cJSON_AddNumberToObject(root, "identify_remaining_ms", remaining_ms(s.core.identify_deadline_us, now));
    cJSON_AddBoolToObject(root, "outputs_locked", s.locked);
    cJSON_AddBoolToObject(root, "timing_fault", s.core.timing_fault);
    cJSON_AddNumberToObject(root, "timing_fault_count", s.core.timing_faults);
    cJSON_AddStringToObject(root, "last_stop", beacon_stop_name(s.core.last_stop));
    cJSON_AddNumberToObject(root, "gpio_high_mask", s.gpio_high_mask);
    cJSON_AddNumberToObject(root, "light_mask", s.core.light_mask);
    cJSON_AddNumberToObject(root, "snapshot_time_us", (double)s.core.now_us);
    cJSON_AddStringToObject(root, "output_feedback", "gpio_latch_only_no_current_or_temperature_sensor");
    cJSON_AddStringToObject(root, "clock", "device_monotonic_us_not_synchronized_to_receiver");
    cJSON *limits = cJSON_AddObjectToObject(root, "limits");
    cJSON_AddNumberToObject(limits, "channels", BEACON_CHANNELS);
    cJSON_AddNumberToObject(limits, "frequency_min_hz", 1);
    cJSON_AddNumberToObject(limits, "frequency_max_hz", 100);
    cJSON_AddNumberToObject(limits, "frequency_resolution_hz", .001);
    cJSON_AddNumberToObject(limits, "duty_min", .05);
    cJSON_AddNumberToObject(limits, "duty_max", .5);
    cJSON_AddNumberToObject(limits, "identify_max_lease_ms", 5000);
    cJSON_AddNumberToObject(limits, "run_max_lease_ms", BEACON_MAX_LEASE_MS);
    cJSON_AddNumberToObject(limits, "tick_us", BEACON_TICK_US);
    cJSON *channels = cJSON_AddArrayToObject(root, "channels");
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        const beacon_channel_t *cfg = &s.core.channels[i];
        bool selected = s.core.identifying && s.core.identify_channel == i;
        bool enabled = s.core.optical_active ? (s.core.optical_channel == i) : s.core.identifying ? selected : s.core.running && cfg->enabled;
        cJSON *channel = cJSON_CreateObject();
        cJSON_AddNumberToObject(channel, "channel", i + 1);
        cJSON_AddNumberToObject(channel, "gpio", i + 4);
        cJSON_AddNumberToObject(channel, "frequency_hz", selected ? 2 : cfg->frequency_millihz / 1000.0);
        cJSON_AddNumberToObject(channel, "duty", selected ? .25 : cfg->duty_permille / 1000.0);
        cJSON_AddBoolToObject(channel, "enabled", enabled);
        cJSON_AddBoolToObject(channel, "output_on", (s.core.light_mask & (1U << i)) != 0);
        cJSON_AddNumberToObject(channel, "phase_start_us", (double)(selected ? s.core.identify_start_us : s.core.phase_start_us[i]));
        cJSON_AddNumberToObject(channel, "configured_frequency_hz", cfg->frequency_millihz / 1000.0);
        cJSON_AddNumberToObject(channel, "configured_duty", cfg->duty_permille / 1000.0);
        cJSON_AddBoolToObject(channel, "configured_enabled", cfg->enabled);
        cJSON_AddItemToArray(channels, channel);
    }
    return json_send(req, root);
}

static bool same_origin(httpd_req_t *req)
{
    if (!httpd_req_get_hdr_value_len(req, "Origin")) return true; /* Ground station backend / CLI. */
    char origin[100], host[80], expected[100];
    if (httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) != ESP_OK ||
        httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) return false;
    snprintf(expected, sizeof(expected), "http://%s", host);
    return !strcmp(origin, expected);
}

static esp_err_t beacons_post(httpd_req_t *req)
{
    char type[64];
    if (!same_origin(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Same origin required");
    if (httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type)) != ESP_OK ||
        (strcmp(type, "application/json") && strcmp(type, "application/json; charset=utf-8")))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "JSON required");
    if (req->content_len < 2 || req->content_len > 4096)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Body must be 2..4096 bytes");
    char *body = malloc(req->content_len + 1);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
    size_t used = 0;
    while (used < req->content_len) {
        int n = httpd_req_recv(req, body + used, req->content_len - used);
        if (n <= 0) { free(body); return httpd_resp_send_err(req, HTTPD_408_REQ_TIMEOUT, "Incomplete JSON body"); }
        used += n;
    }
    body[used] = 0;
    beacon_snapshot_t s; beacon_control_snapshot(&s);
    beacon_command_t cmd;
    const char *error;
    bool valid = beacon_parse_command(body, used, &s.core, &cmd, &error);
    free(body);
    if (!valid) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, error);
    if ((cmd.action == BEACON_START || cmd.action == BEACON_IDENTIFY) &&
        (!beacon_network_ready() || !ota_update_boot_confirmed() || ota_update_is_busy())) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "Wait for healthy boot/network and OTA idle");
    }
    beacon_result_t result;
    esp_err_t sent = beacon_control_command(&cmd, &result);
    if (sent != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Command not acknowledged; outputs stopped");
    if (result != BEACON_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, beacon_result_name(result));
    }
    cJSON *root = identity();
    if (root) {
        cJSON_AddTrueToObject(root, "accepted");
        cJSON_AddNumberToObject(root, "command_id", cmd.command_id);
        cJSON_AddNumberToObject(root, "applied_command_id", cmd.command_id);
    }
    return json_send(req, root);
}

static esp_err_t optical_get(httpd_req_t *req)
{
    beacon_snapshot_t s; beacon_control_snapshot(&s); beacon_core_t *c=&s.core;
    uint64_t now=esp_timer_get_time(); cJSON *root=identity(); if(!root) return json_send(req,NULL);
    cJSON_AddStringToObject(root,"protocol","optical_xy_v1");
    cJSON_AddBoolToObject(root,"active",c->optical_active);
    cJSON_AddStringToObject(root,"mode",c->optical_test?"test":"live");
    cJSON_AddBoolToObject(root,"offline",c->optical_offline);
    cJSON_AddNumberToObject(root,"channel",c->optical_channel+1);
    cJSON_AddNumberToObject(root,"bitrate",c->optical_bitrate);
    cJSON_AddNumberToObject(root,"crc_bits",c->optical_crc_bits);
    cJSON_AddBoolToObject(root,"pool_crc8_supported",true);
    cJSON_AddNumberToObject(root,"period_ms",c->optical_period_ms);
    cJSON_AddNumberToObject(root,"expiry_ms",c->optical_expiry_ms);
    cJSON_AddNumberToObject(root,"lease_remaining_ms",remaining_ms(c->run_deadline_us,now));
    cJSON_AddNumberToObject(root,"next_sequence",c->optical_seq);
    cJSON_AddNumberToObject(root,"sent_count",c->optical_sent);
    cJSON_AddBoolToObject(root,"frame_active",c->optical_frame);
    cJSON_AddBoolToObject(root,"update_pending",c->optical_pending);
    cJSON_AddBoolToObject(root,"data_expired",!c->optical_test && (!c->optical_valid || now-c->optical_updated_us >= (uint64_t)c->optical_expiry_ms*1000));
    cJSON_AddBoolToObject(root,"timing_fault",c->timing_fault);
    cJSON_AddStringToObject(root,"last_stop",beacon_stop_name(c->last_stop));
    cJSON_AddNumberToObject(root,"applied_command_id",s.applied_command_id);
    cJSON_AddNumberToObject(root,"completed_command_id",s.completed_command_id);
    cJSON_AddStringToObject(root,"last_command_result",beacon_result_name(s.last_result));
    return json_send(req,root);
}

static esp_err_t optical_post(httpd_req_t *req)
{
    char type[64];
    if (!same_origin(req)) return httpd_resp_send_err(req,HTTPD_403_FORBIDDEN,"Same origin required");
    if (httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type)) != ESP_OK ||
        (strcmp(type,"application/json") && strcmp(type,"application/json; charset=utf-8")))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"JSON required");
    if (req->content_len<2 || req->content_len>1024) return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid body length");
    char body[1025]; size_t used=0;
    while(used<req->content_len) { int n=httpd_req_recv(req,body+used,req->content_len-used); if(n<=0) return httpd_resp_send_err(req,HTTPD_408_REQ_TIMEOUT,"Incomplete body"); used+=n; }
    body[used]=0; char id[13]; beacon_device_id(id); beacon_command_t cmd; const char *error;
    if (!beacon_parse_optical(body,used,id,&cmd,&error)) return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,error);
    if (cmd.action==BEACON_OPT_START && (!beacon_network_ready() || !ota_update_boot_confirmed() || ota_update_is_busy())) {
        httpd_resp_set_status(req,"409 Conflict"); return httpd_resp_sendstr(req,"Wait for healthy boot/network and OTA idle");
    }
    beacon_result_t result; esp_err_t sent=beacon_control_command(&cmd,&result);
    if(sent!=ESP_OK) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Command not acknowledged; outputs stopped");
    if(result!=BEACON_OK) { httpd_resp_set_status(req,"409 Conflict"); return httpd_resp_sendstr(req,beacon_result_name(result)); }
    cJSON *root=identity(); if(root) { cJSON_AddTrueToObject(root,"accepted"); cJSON_AddNumberToObject(root,"command_id",cmd.command_id); }
    return json_send(req,root);
}

static esp_err_t index_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, index_start, index_end - index_start - 1);
}

esp_err_t beacon_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_get},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get},
        {.uri = "/api/beacons", .method = HTTP_GET, .handler = beacons_get},
        {.uri = "/api/beacons", .method = HTTP_POST, .handler = beacons_post},
        {.uri = "/api/optical-link", .method = HTTP_GET, .handler = optical_get},
        {.uri = "/api/optical-link", .method = HTTP_POST, .handler = optical_post},
    };
    for (unsigned i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        esp_err_t result = httpd_register_uri_handler(server, &routes[i]);
        if (result != ESP_OK) return result;
    }
    return ESP_OK;
}
