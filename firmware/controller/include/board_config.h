#pragma once

#include "driver/gpio.h"
#include "esp_err.h"

/* GPIO numbers, NOT U5's 26-pad module numbers. See hardware/README.md. */
#ifdef BOARD_PROFILE_N8R8
#define BOARD_NAME "Waveshare ESP32-S3-Zero-N8R8 / dumbo mainboard"
#else
#define BOARD_NAME "Waveshare ESP32-S3-Zero FH4R2 / dumbo mainboard"
#endif
#define BOARD_SERVO_COUNT 5
#define BOARD_SERVO0_GPIO GPIO_NUM_4
#define BOARD_SERVO1_GPIO GPIO_NUM_5
#define BOARD_SERVO2_GPIO GPIO_NUM_6
#define BOARD_SERVO3_GPIO GPIO_NUM_7
#define BOARD_SERVO4_GPIO GPIO_NUM_8
#define BOARD_IMU_INT_GPIO GPIO_NUM_9
#define BOARD_IMU_CS_GPIO GPIO_NUM_10
#define BOARD_SPI_MOSI_GPIO GPIO_NUM_11
#define BOARD_SPI_SCK_GPIO GPIO_NUM_12
#define BOARD_SPI_MISO_GPIO GPIO_NUM_13
#define BOARD_I2C_SDA_GPIO GPIO_NUM_17
#define BOARD_I2C_SCL_GPIO GPIO_NUM_18
#define BOARD_BATTERY_PACK_GPIO GPIO_NUM_1
#define BOARD_BATTERY_MID_GPIO GPIO_NUM_2
#define BOARD_EXTERNAL_LED_GPIO GPIO_NUM_38
#define BOARD_ONBOARD_LED_GPIO GPIO_NUM_21
#define BOARD_STATUS_LED_MAX_BRIGHTNESS 204
/* Steady status indication at 80% for camera-visible recording boundaries. */
#define BOARD_STATUS_LEDS_ENABLED 1
#define BOARD_INA3221_0_ADDRESS 0x40
#define BOARD_INA3221_1_ADDRESS 0x41
#define BOARD_CURRENT_SHUNT_OHMS 0.010f
#define BOARD_BATTERY_PACK_DIVIDER 5.99f
/* ac276ed30abc: 7.912 V measured at the battery, 1306 mV at ADC, 2026-11-03. */
#define BOARD_BATTERY_PACK_CALIBRATION 1.01138447f
#define BOARD_BATTERY_MID_DIVIDER 3.00f

/* The unchanged depth harness is software-remapped from UART2 to I2C_NUM_1. */
#define BOARD_DEPTH_I2C_SDA_GPIO GPIO_NUM_44
#define BOARD_DEPTH_I2C_SCL_GPIO GPIO_NUM_43

/* Boot default: hold all servo signals low before explicit S4 bench enable. */
esp_err_t board_init_safe(void);
