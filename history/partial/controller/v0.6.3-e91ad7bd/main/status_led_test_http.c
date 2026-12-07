#include "status_led_test_http.h"
#include "status_led.h"
#include "board_config.h"
#include "navigation.h"
#include "esp_timer.h"
#include "cJSON.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static const char *const modes[] = {"off", "led1", "led2", "both", "restore"};

static esp_err_t test_get(httpd_req_t *req)
{
    status_led_test_snapshot_t test;
    status_led_test_get(&test);
    cJSON *root = cJSON_CreateObject();
    if (!root) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    char device[13]; navigation_device_id(device);
    cJSON_AddNumberToObject(root, "schema", 1);
    cJSON_AddStringToObject(root, "device_id", device);
    cJSON_AddNumberToObject(root, "server_time_us", esp_timer_get_time());
    cJSON_AddBoolToObject(root, "active", test.active);
    cJSON_AddStringToObject(root, "mode", modes[test.mode]);
    cJSON_AddStringToObject(root, "reason", test.reason ? test.reason : "unknown");
    cJSON_AddNumberToObject(root, "peak", test.peak);
    cJSON_AddStringToObject(root, "color", "green");
    cJSON_AddStringToObject(root, "waveform", "square_50_percent");
    cJSON_AddNumberToObject(root, "command_id", test.command_id);
    cJSON_AddNumberToObject(root, "output_command_id", test.output_command_id);
    cJSON_AddNumberToObject(root, "phase_start_us", test.phase_start_us);
    cJSON_AddNumberToObject(root, "deadline_us", test.deadline_us);
    cJSON_AddNumberToObject(root, "remaining_ms", test.remaining_ms);
    cJSON_AddNumberToObject(root, "max_peak", STATUS_LED_TEST_MAX_PEAK);
    cJSON_AddNumberToObject(root, "max_lease_ms", STATUS_LED_TEST_MAX_LEASE_MS);
    cJSON *leds = cJSON_AddArrayToObject(root, "leds");
    for (unsigned i = 0; i < 2; ++i) {
        cJSON *led = cJSON_CreateObject();
        cJSON_AddItemToArray(leds, led);
        cJSON_AddNumberToObject(led, "id", i + 1);
        cJSON_AddNumberToObject(led, "gpio", i ? BOARD_EXTERNAL_LED_GPIO : BOARD_ONBOARD_LED_GPIO);
        cJSON_AddNumberToObject(led, "frequency_hz", i ? 7 : 3);
        cJSON_AddBoolToObject(led, "driver_ready", test.driver_ready[i]);
        cJSON_AddBoolToObject(led, "emitted_on", test.emitted_on[i]);
        cJSON_AddNumberToObject(led, "updates", test.updates[i]);
        cJSON_AddNumberToObject(led, "edges", test.edges[i]);
        cJSON_AddNumberToObject(led, "last_emit_us", test.last_emit_us[i]);
    }
    char *body = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, body);
    free(body);
    return err;
}

static bool optional_unsigned(cJSON *root, const char *key, unsigned *value)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!item) return true;
    if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble) ||
        item->valuedouble < 0 || item->valuedouble > 120000 ||
        floor(item->valuedouble) != item->valuedouble) return false;
    *value = (unsigned)item->valuedouble;
    return true;
}

static esp_err_t test_post(httpd_req_t *req)
{
    char type[48] = {0}, body[192];
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strncmp(type, "application/json", 16) || req->content_len <= 0 ||
        req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Use bounded application/json");
    size_t received = 0;
    while (received < req->content_len) {
        int count = httpd_req_recv(req, body + received, req->content_len - received);
        if (count <= 0) return ESP_FAIL;
        received += count;
    }
    body[received] = 0;
    cJSON *root = cJSON_ParseWithOpts(body, NULL, true);
    const char *mode = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(root, "mode"));
    unsigned selected = 5, peak = 2, lease_ms = 30000;
    for (unsigned i = 0; mode && i < 5; ++i) if (!strcmp(mode, modes[i])) selected = i;
    bool valid = cJSON_IsObject(root) && selected < 5 &&
        optional_unsigned(root, "peak", &peak) && optional_unsigned(root, "lease_ms", &lease_ms);
    cJSON_Delete(root);
    if (!valid || (selected != STATUS_LED_TEST_RESTORE &&
        !status_led_test_parameters_valid((status_led_test_mode_t)selected, peak, lease_ms)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
            "mode=off/led1/led2/both/restore; peak=1..32; lease_ms=1000..120000");
    esp_err_t err = status_led_test_command((status_led_test_mode_t)selected, peak, lease_ms);
    if (err != ESP_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "LED drivers unavailable or stop OTA/servo/IMU recording/calibration first");
    }
    return test_get(req);
}

esp_err_t status_led_test_http_register(httpd_handle_t server)
{
    const httpd_uri_t routes[] = {
        {.uri = "/api/led-test", .method = HTTP_GET, .handler = test_get},
        {.uri = "/api/led-test", .method = HTTP_POST, .handler = test_post},
    };
    for (unsigned i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        esp_err_t err = httpd_register_uri_handler(server, &routes[i]);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}
