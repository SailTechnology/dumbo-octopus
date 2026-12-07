idf_component_register(
    SRCS "app_main.c" "board.c" "board_i2c.c" "debug_console.c" "peripheral_probe.c" "status_led.c" "power_monitor.c" "navigation.cpp" "servo_test.c" "ota_update.c" "pool_sample.c"
         "optical_calibration.c" "optical_eye.c" "optical_eye_http.c" "status_led_test_http.c" "navigation_http.c" "ptk_readonly.c" "motion_http.c" "servo_profile.c" "imu_mount.c" "parameter_codec.c" "parameter_store.c" "movement_log.c" "servo_program_http.c" "control_command.c" "control_codec.c" "control_http.c" "control_service.c"
         "telemetry.c" "discovery_udp.c" "depth_i2c_protocol.c" "depth_sensor.c" "depth_http.c"
    INCLUDE_DIRS "../include"
    REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2c esp_driver_rmt esp_driver_ledc esp_timer esp_psram spi_flash esp_wifi esp_netif esp_event esp_hw_support
             esp_http_server nvs_flash json esp_app_format app_update mbedtls esp_adc esp_driver_usb_serial_jtag esp_driver_uart tdk_icm45686 vqf
    EMBED_TXTFILES "web/index.html"
)
