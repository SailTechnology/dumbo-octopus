#include "board_config.h"

esp_err_t board_init_safe(void)
{
    gpio_deep_sleep_hold_dis();
    const gpio_num_t low_outputs[] = {
        BOARD_SERVO0_GPIO, BOARD_SERVO1_GPIO, BOARD_SERVO2_GPIO,
        BOARD_SERVO3_GPIO, BOARD_SERVO4_GPIO, BOARD_EXTERNAL_LED_GPIO,
    };
    uint64_t output_mask = 1ULL << BOARD_IMU_CS_GPIO;
    for (unsigned int i = 0; i < sizeof(low_outputs) / sizeof(low_outputs[0]); ++i) {
        gpio_hold_dis(low_outputs[i]);
        /* Set output latches before enabling drivers to avoid a software glitch. */
        esp_err_t err = gpio_set_level(low_outputs[i], 0);
        if (err != ESP_OK) {
            return err;
        }
        output_mask |= 1ULL << low_outputs[i];
    }
    esp_err_t err = gpio_set_level(BOARD_IMU_CS_GPIO, 1);
    if (err != ESP_OK) {
        return err;
    }
    const gpio_config_t outputs = {
        .pin_bit_mask = output_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&outputs);
}
