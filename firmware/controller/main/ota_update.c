#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_config.h"
#include "ota_update.h"
#include "optical_link.h"
#include "servo_test.h"
#include "navigation.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "mbedtls/sha256.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#if __has_include("ota_credentials.local.h")
#include "ota_credentials.local.h"
#else
#define DUMBO_OTA_TOKEN ""
#endif

_Static_assert(sizeof(DUMBO_OTA_TOKEN) == 65,
               "OTA credential required: use the private header described in SERVO_TEST.md");

#define PREFIX_SIZE (sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t))
static const char *TAG = "ota";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_busy, s_boot_confirmed;
static size_t s_received, s_total;
static esp_err_t s_last_error;
static esp_timer_handle_t s_restart_timer;
static esp_timer_handle_t s_verify_timer;
static SemaphoreHandle_t s_boot_mutex;
static bool s_core_healthy;
static int64_t s_restart_fallback_us;
#define BOOT_VERIFY_TIMEOUT_MS 90000LL
#define OTA_RESTART_DELAY_US 500000
#define OTA_RESTART_FALLBACK_US 2000000

static bool authenticated(httpd_req_t *req);

bool ota_update_boot_confirmed(void)
{
    portENTER_CRITICAL(&s_lock);
    bool confirmed = s_boot_confirmed;
    portEXIT_CRITICAL(&s_lock);
    return confirmed;
}

static void boot_confirmed(void)
{
    portENTER_CRITICAL(&s_lock);
    s_boot_confirmed = true;
    portEXIT_CRITICAL(&s_lock);
}

bool ota_update_is_busy(void)
{
    portENTER_CRITICAL(&s_lock);
    bool busy = s_busy;
    portEXIT_CRITICAL(&s_lock);
    return busy;
}

static void progress(bool busy, size_t received, size_t total, esp_err_t error)
{
    portENTER_CRITICAL(&s_lock);
    s_busy = busy; s_received = received; s_total = total; s_last_error = error;
    portEXIT_CRITICAL(&s_lock);
}

static void restart(void *argument)
{
    (void)argument;
    portENTER_CRITICAL(&s_lock);
    bool requested = s_restart_fallback_us != 0;
    s_restart_fallback_us = 0;
    portEXIT_CRITICAL(&s_lock);
    if (requested) esp_restart();
}

static esp_err_t schedule_restart(void)
{
    int64_t deadline = esp_timer_get_time() + OTA_RESTART_FALLBACK_US;
    portENTER_CRITICAL(&s_lock);
    s_restart_fallback_us = deadline;
    portEXIT_CRITICAL(&s_lock);
    esp_err_t err = esp_timer_start_once(s_restart_timer, OTA_RESTART_DELAY_US);
    if (err != ESP_OK) {
        portENTER_CRITICAL(&s_lock);
        s_restart_fallback_us = 0;
        portEXIT_CRITICAL(&s_lock);
    }
    return err;
}

static void verification_timeout(void *argument)
{
    (void)argument;
    if (!s_boot_mutex || !xSemaphoreTake(s_boot_mutex, portMAX_DELAY)) return;
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    if (!ota_update_boot_confirmed() && esp_timer_get_time() / 1000 >= BOOT_VERIFY_TIMEOUT_MS &&
        esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY) {
        ESP_LOGE(TAG, "No authenticated HTTP boot confirmation within 90s; rolling back");
        s_last_error = esp_ota_mark_app_invalid_rollback_and_reboot();
        /* A missing rollback candidate must remain an explicit error, never VALID. */
        ESP_LOGE(TAG, "Rollback returned: %s", esp_err_to_name(s_last_error));
    }
    xSemaphoreGive(s_boot_mutex);
}

esp_err_t ota_update_boot_init(void)
{
    if (s_boot_mutex) return ESP_OK;
    s_boot_mutex = xSemaphoreCreateMutex();
    if (!s_boot_mutex) {
        esp_ota_img_states_t failed_state = ESP_OTA_IMG_UNDEFINED;
        if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &failed_state) == ESP_OK &&
            failed_state == ESP_OTA_IMG_PENDING_VERIFY) esp_ota_mark_app_invalid_rollback_and_reboot();
        return ESP_ERR_NO_MEM;
    }
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    esp_err_t err = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state);
    if (err == ESP_OK && state == ESP_OTA_IMG_VALID) { boot_confirmed(); return ESP_OK; }
    if (err != ESP_OK || state != ESP_OTA_IMG_PENDING_VERIFY) return ESP_OK;
    /* Independent of HTTP and peripheral initialization, including a hung business route. */
    const esp_timer_create_args_t timer = {.callback = verification_timeout, .name = "ota_verify"};
    err = esp_timer_create(&timer, &s_verify_timer);
    int64_t remaining_us = (int64_t)(BOOT_VERIFY_TIMEOUT_MS * 1000) - esp_timer_get_time();
    if (err == ESP_OK) err = esp_timer_start_once(s_verify_timer, remaining_us > 0 ? remaining_us : 1);
    if (err != ESP_OK) {
        s_last_error = err;
        /* Fail closed if the independent timeout cannot be armed. */
        esp_ota_mark_app_invalid_rollback_and_reboot();
    }
    return err;
}

void ota_update_boot_check(bool peripherals_healthy)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    s_core_healthy = peripherals_healthy;
    const bool restart_due = s_restart_fallback_us && now >= s_restart_fallback_us;
    portEXIT_CRITICAL(&s_lock);
    /* The heartbeat's RTOS delay is independent of the esp_timer callback.
     * Both paths claim the same request before rebooting. */
    if (restart_due) restart(NULL);
    if (!ota_update_boot_confirmed() && now / 1000 >= BOOT_VERIFY_TIMEOUT_MS)
        verification_timeout(NULL);
}

static void confirm_from_http(void)
{
    if (!s_boot_mutex || !xSemaphoreTake(s_boot_mutex, pdMS_TO_TICKS(50))) return;
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_err_t query = esp_ota_get_state_partition(running, &state);
    portENTER_CRITICAL(&s_lock);
    bool healthy = s_core_healthy;
    portEXIT_CRITICAL(&s_lock);
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip = {0};
    bool online = sta && esp_netif_get_ip_info(sta, &ip) == ESP_OK && ip.ip.addr != 0;
    if (query == ESP_OK && state == ESP_OTA_IMG_VALID) boot_confirmed();
    else if (healthy && online && !ota_update_is_busy() &&
             (((query == ESP_OK || query == ESP_ERR_NOT_FOUND) && state == ESP_OTA_IMG_UNDEFINED) ||
              (query == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY &&
               esp_timer_get_time() / 1000 < BOOT_VERIFY_TIMEOUT_MS))) {
        /* Erased otadata during wired provisioning also requires authenticated HTTP. */
        esp_err_t err = ESP_OK;
        if (query != ESP_OK || state == ESP_OTA_IMG_UNDEFINED) err = esp_ota_set_boot_partition(running);
        if (err == ESP_OK) err = esp_ota_mark_app_valid_cancel_rollback();
        if (err == ESP_OK) {
            boot_confirmed();
            if (s_verify_timer) esp_timer_stop(s_verify_timer);
            ESP_LOGI(TAG, "Authenticated HTTP boot confirmation: %s VALID", running->label);
        } else s_last_error = err;
    }
    xSemaphoreGive(s_boot_mutex);
}

static esp_err_t ota_get(httpd_req_t *req)
{
    if (authenticated(req)) {
        char target[13] = {0}, id[13]; navigation_device_id(id);
        if (!httpd_req_get_hdr_value_len(req, "X-Device-ID") ||
            (httpd_req_get_hdr_value_str(req, "X-Device-ID", target, sizeof(target)) == ESP_OK && !strcmp(target, id)))
            confirm_from_http();
    }
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    const esp_partition_t *boot = esp_ota_get_boot_partition();
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    esp_ota_get_state_partition(running, &state);
    cJSON *json = cJSON_CreateObject();
    if (!json) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
    char id[13]; navigation_device_id(id);
    cJSON_AddStringToObject(json, "device_id", id);
    cJSON_AddStringToObject(json, "version", esp_app_get_description()->version);
    char elf_hash[65];
    for (unsigned int i = 0; i < 32; ++i) snprintf(elf_hash + 2*i, 3, "%02x", esp_app_get_description()->app_elf_sha256[i]);
    cJSON_AddStringToObject(json, "app_elf_sha256", elf_hash);
    cJSON_AddStringToObject(json, "running_partition", running->label);
    cJSON_AddStringToObject(json, "boot_partition", boot ? boot->label : "unknown");
    cJSON_AddStringToObject(json, "update_partition", next ? next->label : "unavailable");
    cJSON_AddNumberToObject(json, "max_image_bytes", next ? next->size : 0);
    cJSON_AddBoolToObject(json, "authentication_required", true);
    cJSON_AddBoolToObject(json, "credential_configured", sizeof(DUMBO_OTA_TOKEN) > 32);
    cJSON_AddBoolToObject(json, "boot_confirmed", ota_update_boot_confirmed());
    cJSON_AddNumberToObject(json, "image_state", state);
#ifdef CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    cJSON_AddTrueToObject(json, "rollback_enabled");
#else
    cJSON_AddFalseToObject(json, "rollback_enabled");
#endif
    portENTER_CRITICAL(&s_lock);
    bool busy = s_busy; size_t received = s_received, total = s_total; esp_err_t error = s_last_error;
    portEXIT_CRITICAL(&s_lock);
    cJSON_AddBoolToObject(json, "busy", busy);
    cJSON_AddNumberToObject(json, "received_bytes", received);
    cJSON_AddNumberToObject(json, "total_bytes", total);
    cJSON_AddStringToObject(json, "last_error", esp_err_to_name(error));
    char *body = cJSON_PrintUnformatted(json); cJSON_Delete(json);
    if (!body) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, body); cJSON_free(body); return err;
}

static bool authenticated(httpd_req_t *req)
{
    char supplied[sizeof(DUMBO_OTA_TOKEN) + 8], expected[sizeof(DUMBO_OTA_TOKEN) + 8];
    if (sizeof(DUMBO_OTA_TOKEN) <= 32 ||
        httpd_req_get_hdr_value_str(req, "Authorization", supplied, sizeof(supplied)) != ESP_OK) return false;
    snprintf(expected, sizeof(expected), "Bearer %s", DUMBO_OTA_TOKEN);
    return !strcmp(supplied, expected);
}

static esp_err_t ota_confirm(httpd_req_t *req)
{
    if (!authenticated(req)) return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "OTA credential required");
    char target[13] = {0}, id[13]; navigation_device_id(id);
    if (httpd_req_get_hdr_value_str(req, "X-Device-ID", target, sizeof(target)) != ESP_OK || strcmp(target, id))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Matching device ID required");
    confirm_from_http();
    if (!ota_update_boot_confirmed()) httpd_resp_set_status(req, "409 Conflict");
    return ota_get(req);
}

static esp_err_t receive_exact(httpd_req_t *req, void *buffer, size_t count)
{
    size_t offset = 0;
    while (offset < count) {
        int n = httpd_req_recv(req, (char *)buffer + offset, count - offset);
        if (n <= 0) return ESP_FAIL;
        offset += n;
    }
    return ESP_OK;
}

static bool valid_prefix(const uint8_t *data)
{
    esp_image_header_t header; memcpy(&header, data, sizeof(header));
    esp_app_desc_t app;
    memcpy(&app, data + sizeof(header) + sizeof(esp_image_segment_header_t), sizeof(app));
    if (header.magic != ESP_IMAGE_HEADER_MAGIC || header.chip_id != ESP_CHIP_ID_ESP32S3 ||
        app.magic_word != ESP_APP_DESC_MAGIC_WORD || !memchr(app.project_name, 0, sizeof(app.project_name)) ||
        !memchr(app.version, 0, sizeof(app.version)) ||
        strcmp(app.project_name, esp_app_get_description()->project_name)) return false;
#ifdef BOARD_PROFILE_N8R8
    const size_t length = strlen(app.version);
    if (length < 5 || strcmp(app.version + length - 5, "-n8r8")) return false;
#else
    if (strstr(app.version, "-n8r8")) return false;
#endif
    return true;
}

static esp_err_t ota_post(httpd_req_t *req)
{
    if (!authenticated(req)) return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "OTA credential required");
    char type[48] = {0}, hash_header[65] = {0}, device[13] = {0}, expected_device[13];
    navigation_device_id(expected_device);
    httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type));
    if (strcmp(type, "application/octet-stream") ||
        httpd_req_get_hdr_value_str(req, "X-Firmware-SHA256", hash_header, sizeof(hash_header)) != ESP_OK ||
        httpd_req_get_hdr_value_str(req, "X-Device-ID", device, sizeof(device)) != ESP_OK ||
        strcmp(device, expected_device) || strlen(hash_header) != 64)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Binary, device ID and SHA256 required");
    for (unsigned int i = 0; i < 64; ++i) {
        if (!isxdigit((unsigned char)hash_header[i])) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid SHA256");
        hash_header[i] = tolower((unsigned char)hash_header[i]);
    }
    const esp_partition_t *partition = esp_ota_get_next_update_partition(NULL);
    const esp_partition_t *running = esp_ota_get_running_partition();
    navigation_snapshot_t nav; navigation_get(&nav);
    if (ota_update_is_busy() || optical_link_busy() || !ota_update_boot_confirmed() || nav.recording || nav.calibrating || nav.accel_calibrating) {
        httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_sendstr(req, "Stop navigation; download and release optical recording; wait for boot confirmation");
    }
    if (!partition || partition->address == running->address || req->content_len < PREFIX_SIZE || req->content_len > partition->size)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Image does not fit inactive application slot");
    uint8_t *chunk = malloc(4096);
    if (!chunk) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No upload buffer");
    esp_err_t err = receive_exact(req, chunk, PREFIX_SIZE);
    if (err != ESP_OK || !valid_prefix(chunk)) {
        free(chunk); return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid image, chip, project or board profile");
    }
    servo_test_lock_out(true);
    progress(true, 0, req->content_len, ESP_OK);
    esp_ota_handle_t handle = 0;
    bool opened = false;
    mbedtls_sha256_context hash; mbedtls_sha256_init(&hash);
    err = esp_ota_begin(partition, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (err == ESP_OK) opened = true;
    if (err == ESP_OK && mbedtls_sha256_starts(&hash, 0)) err = ESP_FAIL;
    size_t received = 0, count = PREFIX_SIZE;
    while (err == ESP_OK && received < req->content_len) {
        if (received) {
            count = req->content_len - received;
            if (count > 4096) count = 4096;
            err = receive_exact(req, chunk, count);
        }
        if (err == ESP_OK && mbedtls_sha256_update(&hash, chunk, count)) err = ESP_FAIL;
        if (err == ESP_OK) err = esp_ota_write(handle, chunk, count);
        if (err == ESP_OK) received += count;
        progress(true, received, req->content_len, err);
    }
    uint8_t digest[32]; char actual_hash[65];
    if (err == ESP_OK && mbedtls_sha256_finish(&hash, digest)) err = ESP_FAIL;
    if (err == ESP_OK) {
        for (unsigned int i = 0; i < 32; ++i) snprintf(actual_hash + 2 * i, 3, "%02x", digest[i]);
        if (strcmp(actual_hash, hash_header)) err = ESP_ERR_INVALID_CRC;
    }
    mbedtls_sha256_free(&hash); free(chunk);
    if (err == ESP_OK) { err = esp_ota_end(handle); opened = false; }
    if (err == ESP_OK) err = esp_ota_set_boot_partition(partition);
    if (err == ESP_OK) err = schedule_restart();
    if (err != ESP_OK) {
        if (opened) esp_ota_abort(handle);
        /* Restore the running boot selection if committing or scheduling failed. */
        const esp_partition_t *boot = esp_ota_get_boot_partition();
        if (boot && boot->address != running->address) {
            esp_ota_set_boot_partition(running);
            esp_ota_mark_app_valid_cancel_rollback();
        }
        progress(false, received, req->content_len, err);
        servo_test_lock_out(false);
        ESP_LOGE(TAG, "Update rejected: %s", esp_err_to_name(err));
        httpd_resp_set_status(req, "400 Bad Request"); return httpd_resp_sendstr(req, "OTA rejected; running application retained");
    }
    ESP_LOGI(TAG, "Validated %u bytes in %s; rebooting", (unsigned int)received, partition->label);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"accepted\":true,\"rebooting\":true}");
}

esp_err_t ota_update_register(httpd_handle_t server)
{
    const esp_timer_create_args_t timer = {.callback = restart, .name = "ota_restart"};
    esp_err_t err = esp_timer_create(&timer, &s_restart_timer);
    const httpd_uri_t get = {.uri = "/api/ota", .method = HTTP_GET, .handler = ota_get};
    const httpd_uri_t post = {.uri = "/api/ota", .method = HTTP_POST, .handler = ota_post};
    const httpd_uri_t confirm = {.uri = "/api/ota/confirm", .method = HTTP_POST, .handler = ota_confirm};
    if (err == ESP_OK) err = httpd_register_uri_handler(server, &get);
    if (err == ESP_OK) err = httpd_register_uri_handler(server, &post);
    if (err == ESP_OK) err = httpd_register_uri_handler(server, &confirm);
    return err;
}
