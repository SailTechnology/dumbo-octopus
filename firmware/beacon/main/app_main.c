#include "beacon_control.h"
#include "beacon_device.h"
#include "ota_update.h"
#include "beacon_status_led.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void)
{
    /* First application action is to hold all power-head gate outputs OFF. */
    ESP_ERROR_CHECK(beacon_control_init());
    esp_err_t led_error = beacon_status_led_start();
    if (led_error != ESP_OK)
        ESP_LOGW("beacon", "Status LED unavailable: %s; OTA remains available", esp_err_to_name(led_error));
    ESP_ERROR_CHECK(beacon_network_start());
    ESP_LOGI("beacon", "R8 ten-channel beacon ready; outputs default OFF");
    while (true) {
        ota_update_boot_check(beacon_control_healthy());
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
