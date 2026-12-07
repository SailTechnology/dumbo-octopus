file(TO_CMAKE_PATH "$ENV{USERPROFILE}/.cache/dumbo-controller/private" PRIVATE_INCLUDE)
idf_component_register(SRCS "main.c" INCLUDE_DIRS "." "${PRIVATE_INCLUDE}"
    REQUIRES esp_partition spi_flash esp_psram esp_timer esp_hw_support
    esp_driver_usb_serial_jtag esp_driver_tsens esp_app_format
    esp_wifi esp_netif esp_event esp_http_server nvs_flash)

