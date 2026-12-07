#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "beacon_control.h"
#include "beacon_device.h"
#include "ota_update.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "wifi_credentials.local.h"

_Static_assert(sizeof(DUMBO_WIFI_SSID) > 1 && sizeof(DUMBO_WIFI_SSID) <= 33, "Private Wi-Fi SSID required");
_Static_assert(sizeof(DUMBO_WIFI_PASSWORD) >= 9 && sizeof(DUMBO_WIFI_PASSWORD) <= 64, "WPA2 passphrase required");
static atomic_bool s_ready;
static esp_timer_handle_t s_reconnect;

void beacon_device_id(char id[13])
{
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    snprintf(id, 13, "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool beacon_network_ready(void) { return atomic_load(&s_ready); }

static void reconnect(void *argument)
{
    (void)argument;
    if (esp_wifi_connect() != ESP_OK) esp_timer_start_once(s_reconnect, 3000000);
}

static void network_event(void *argument, esp_event_base_t base, int32_t id, void *data)
{
    (void)argument;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) reconnect(NULL);
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        atomic_store(&s_ready, false);
        /* 用户 2026-11-27 明确要求：断线保持输出，避免热点抖动导致实验中灯灭。
         * 仅明确关闭、OTA、租约到期或重启时停灯。 */
        esp_timer_stop(s_reconnect);
        esp_timer_start_once(s_reconnect, 3000000);
        ESP_LOGW("beacon", "Wi-Fi disconnected; outputs kept, reconnecting");
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        atomic_store(&s_ready, true);
        esp_timer_stop(s_reconnect);
        const ip_event_got_ip_t *event = data;
        char device[13]; beacon_device_id(device);
        ESP_LOGI("beacon", "device_id=%s http://" IPSTR "/", device, IP2STR(&event->ip_info.ip));
    }
}

esp_err_t beacon_network_start(void)
{
    /* Never erase NVS automatically on initialization errors. */
    ESP_RETURN_ON_ERROR(nvs_flash_init(), "beacon", "NVS initialization");
    ESP_RETURN_ON_ERROR(esp_netif_init(), "beacon", "Network initialization");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), "beacon", "Event loop");
    esp_netif_t *station = esp_netif_create_default_wifi_sta();
    if (!station) return ESP_ERR_NO_MEM;
    ESP_RETURN_ON_ERROR(esp_netif_set_hostname(station, "dumbo-beacon"), "beacon", "Hostname");
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), "beacon", "Wi-Fi initialization");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), "beacon", "Wi-Fi storage");
    const esp_timer_create_args_t timer = {.callback = reconnect, .name = "beacon_wifi"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&timer, &s_reconnect), "beacon", "Reconnect timer");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, network_event, NULL), "beacon", "Wi-Fi events");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, network_event, NULL), "beacon", "IP events");
    wifi_config_t config = {0};
    memcpy(config.sta.ssid, DUMBO_WIFI_SSID, sizeof(DUMBO_WIFI_SSID) - 1);
    memcpy(config.sta.password, DUMBO_WIFI_PASSWORD, sizeof(DUMBO_WIFI_PASSWORD) - 1);
    config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    config.sta.pmf_cfg.capable = true;
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), "beacon", "Wi-Fi station mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &config), "beacon", "Wi-Fi configuration");
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), "beacon", "Wi-Fi latency");
    httpd_handle_t server;
    httpd_config_t http = HTTPD_DEFAULT_CONFIG();
    http.stack_size = 8192;
    http.max_open_sockets = 4;
    http.max_uri_handlers = 8;
    http.recv_wait_timeout = http.send_wait_timeout = 3;
    http.lru_purge_enable = true;
    ESP_RETURN_ON_ERROR(httpd_start(&server, &http), "beacon", "HTTP server");
    ESP_RETURN_ON_ERROR(beacon_http_register(server), "beacon", "Beacon endpoints");
    ESP_RETURN_ON_ERROR(ota_update_register(server), "beacon", "OTA endpoints");
    return esp_wifi_start();
}
