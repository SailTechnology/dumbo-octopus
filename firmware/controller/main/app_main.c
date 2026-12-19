#include "movement_log.h"
#include "pool_sample.h"
#include "crash_record.h"
#include "cJSON.h"
#include <inttypes.h>

#include "board_config.h"
#include "debug_console.h"
#include "peripheral_probe.h"
#include "status_led.h"
#include "power_monitor.h"
#include "navigation.h"
#include "servo_test.h"
#include "ota_update.h"
#include "optical_eye.h"
#include "depth_sensor.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "dumbo";

#ifdef BOARD_PROFILE_N8R8
static void *json_alloc(size_t n)
{
    /* Even a small status response creates many short-lived nodes. */
    return heap_caps_malloc(n,MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}
#endif

void app_main(void)
{
    crash_record_boot_init();
#ifdef BOARD_PROFILE_N8R8
    cJSON_Hooks json_hooks={.malloc_fn=json_alloc,.free_fn=heap_caps_free};
    cJSON_InitHooks(&json_hooks);
#endif
    ESP_ERROR_CHECK(board_init_safe());
    esp_err_t ota_boot_err = ota_update_boot_init();
    if (ota_boot_err != ESP_OK) ESP_LOGE(TAG, "OTA boot watchdog: %s", esp_err_to_name(ota_boot_err));
    debug_console_capture_logs();
    esp_err_t led_err = status_led_start();
    if (led_err != ESP_OK) {
        ESP_LOGW(TAG, "Status LED initialization: %s", esp_err_to_name(led_err));
    }

    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash_bytes = 0;
    ESP_ERROR_CHECK(esp_flash_get_size(NULL, &flash_bytes));
    ESP_LOGI(TAG, "%s, IDF %s", BOARD_NAME, esp_get_idf_version());
    ESP_LOGI(TAG, "cores=%u revision=%u flash=%" PRIu32 " bytes reset_reason=%d",
             (unsigned int)chip.cores, (unsigned int)chip.revision,
             flash_bytes, (int)esp_reset_reason());
    ESP_LOGI(TAG, "PSRAM=%s, size=%u bytes",
             esp_psram_is_initialized() ? "ready" : "unavailable",
             (unsigned int)esp_psram_get_size());
    ESP_LOGW(TAG, "BRINGUP: servo GPIO4..8 initially LOW; S4 requires explicit bench enable");
    ESP_LOGI(TAG, "IMU CS=10 SPI=11/12/13 INT=9; I2C SDA=17 SCL=18 (0x40,0x41)");
    ESP_LOGI(TAG, "Battery pack=GPIO1 (x5.99), midpoint=GPIO2 (x3.00); LED=GPIO38");

    esp_err_t network_err = debug_console_start();
    if (network_err != ESP_OK) {
        ESP_LOGW(TAG, "Wireless console unavailable: %s; bring-up continues", esp_err_to_name(network_err));
    }

    peripheral_probe_run();
    esp_err_t power_err = power_monitor_start();
    if (power_err != ESP_OK) ESP_LOGW(TAG, "Power monitor initialization: %s", esp_err_to_name(power_err));
    esp_err_t nav_err = navigation_start();
    if (nav_err != ESP_OK) ESP_LOGW(TAG, "Navigation initialization: %s", esp_err_to_name(nav_err));
    esp_err_t servo_err = servo_test_start();
    if (servo_err != ESP_OK) ESP_LOGW(TAG, "Servo bench initialization: %s", esp_err_to_name(servo_err));
    esp_err_t eye_err = optical_eye_start();
    if (eye_err != ESP_OK) ESP_LOGW(TAG, "Optical eye initialization: %s", esp_err_to_name(eye_err));
    esp_err_t depth_err = depth_start();
    if (depth_err != ESP_OK) ESP_LOGW(TAG, "Depth I2C initialization: %s", esp_err_to_name(depth_err));

    esp_err_t log_err=movement_log_start();
    if(log_err!=ESP_OK) ESP_LOGW(TAG,"Movement logger: %s",esp_err_to_name(log_err));

    while (true) {
        pool_sample_maintenance();
        static servo_test_snapshot_t servo; servo_test_get(&servo);
        ota_update_boot_check(network_err == ESP_OK && servo_err == ESP_OK && servo.policy_selftest_passed);
        ESP_LOGI(TAG, "heartbeat uptime_ms=%" PRId64 " internal_heap=%u",
                 esp_timer_get_time() / 1000,
                 (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
