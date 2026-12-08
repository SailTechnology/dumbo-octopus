idf_component_register(
    SRCS "app_main.c" "board.c" "board_i2c.c" "debug_console.c" "peripheral_probe.c" "status_led.c" "power_monitor.c" "navigation.cpp" "servo_test.c" "ota_update.c" "pool_sample.c"
         "optical_calibration.c" "optical_eye.c" "optical_eye_http.c" "status_led_test_http.c" "navigation_http.c" "ptk_readonly.c" "motion_http.c" "servo_profile.c" "imu_mount.c" "parameter_codec.c" "parameter_store.c" "movement_log.c" "servo_program_http.c" "control_command.c" "control_codec.c" "control_http.c" "control_service.c"
         "telemetry.c" "discovery_udp.c" "depth_i2c_protocol.c" "depth_sensor.c" "depth_http.c" "cpu_load.c" "eye_clock.c"
         "hardware_installation.c" "hardware_installation_http.c" "crash_record.c" "fin_bench.c"
         "optical_link.c" "optical_link_decoder.c" "optical_link_pool.c" "optical_link_strength.c"
    INCLUDE_DIRS "../include"
    REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2c esp_driver_rmt esp_driver_ledc esp_driver_gptimer esp_timer esp_psram spi_flash esp_wifi esp_netif esp_event esp_hw_support
             esp_http_server nvs_flash json esp_app_format app_update mbedtls esp_adc esp_driver_usb_serial_jtag esp_driver_uart tdk_icm45686 vqf
    EMBED_TXTFILES "web/index.html"
)

# Generate one checked ISR-entry hook without modifying the installed SDK.
# Short FIFO transactions use the same interrupt and bus mutex as stock I2C.
if(CMAKE_BUILD_EARLY_EXPANSION)
    return()
endif()
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
idf_component_get_property(i2c_library esp_driver_i2c COMPONENT_LIB)
idf_component_get_property(i2c_source_dir esp_driver_i2c COMPONENT_DIR)
set(irq_hook_script "${CMAKE_CURRENT_LIST_DIR}/../tools/prepare_i2c_irq_hook.py")
set(irq_hook_source "${CMAKE_CURRENT_BINARY_DIR}/i2c_irq_hook/i2c_master.c")
execute_process(COMMAND "${PYTHON}" "${irq_hook_script}"
                "${i2c_source_dir}/i2c_master.c" "${irq_hook_source}"
                RESULT_VARIABLE irq_hook_result)
if(NOT irq_hook_result EQUAL 0)
    message(FATAL_ERROR "Could not verify the I2C IRQ hook")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             "${irq_hook_script}" "${i2c_source_dir}/i2c_master.c")
get_target_property(i2c_sources ${i2c_library} SOURCES)
set(i2c_replaced FALSE)
set(i2c_hook_sources)
foreach(source IN LISTS i2c_sources)
    if(source MATCHES "(^|/)i2c_master\\.c$")
        list(APPEND i2c_hook_sources "${irq_hook_source}")
        set(i2c_replaced TRUE)
    else()
        list(APPEND i2c_hook_sources "${source}")
    endif()
endforeach()
if(NOT i2c_replaced)
    message(FATAL_ERROR "I2C source target was not found")
endif()
set_property(TARGET ${i2c_library} PROPERTY SOURCES "${i2c_hook_sources}")
target_include_directories(${i2c_library} PRIVATE "${i2c_source_dir}")
