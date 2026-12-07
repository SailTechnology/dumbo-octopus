idf_component_register(
    SRCS "app_main.c" "beacon_core.c" "beacon_protocol.c" "beacon_control.c" "beacon_network.c" "beacon_http.c" "ota_update.c" "beacon_status_led.c"
    INCLUDE_DIRS "../include"
    REQUIRES esp_driver_gpio esp_driver_gptimer esp_driver_rmt esp_timer esp_wifi esp_netif esp_event
             esp_http_server nvs_flash json esp_app_format app_update mbedtls
    EMBED_TXTFILES "web/index.html"
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
