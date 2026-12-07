#include "beacon_control.h"
#include "beacon_device.h"
#include "ota_update.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void)
{
    /* First application action is to hold all power-head gate outputs OFF. */
    ESP_ERROR_CHECK(beacon_control_init());
    ESP_ERROR_CHECK(beacon_network_start());
    ESP_LOGI("beacon", "R8 ten-channel beacon ready; outputs default OFF");
    while (true) {
        ota_update_boot_check(beacon_control_healthy());
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
