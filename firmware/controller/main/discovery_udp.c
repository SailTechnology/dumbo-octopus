#include "telemetry.h"
#include "navigation.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
static int s_rssi;
int discovery_rssi(void) { return __atomic_load_n(&s_rssi,__ATOMIC_RELAXED); }
static void discovery_worker(void *argument)
{
    (void)argument;
    for(;;){
        int fd=socket(AF_INET,SOCK_DGRAM,IPPROTO_IP);
        if(fd<0){vTaskDelay(pdMS_TO_TICKS(1500));continue;}
        int one=1;setsockopt(fd,SOL_SOCKET,SO_BROADCAST,&one,sizeof(one));setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&one,sizeof(one));
        struct timeval timeout={.tv_sec=0,.tv_usec=250000};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
        struct sockaddr_in local={.sin_family=AF_INET,.sin_port=htons(48870),.sin_addr.s_addr=htonl(INADDR_ANY)};
        if(bind(fd,(struct sockaddr*)&local,sizeof(local))<0){close(fd);vTaskDelay(pdMS_TO_TICKS(1500));continue;}
        int64_t sent=0;
        for(;;){
            esp_netif_t *sta=esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");esp_netif_ip_info_t ip={0};wifi_ap_record_t ap={0};
            bool ready=sta&&esp_netif_get_ip_info(sta,&ip)==ESP_OK&&ip.ip.addr&&esp_wifi_sta_get_ap_info(&ap)==ESP_OK;
            __atomic_store_n(&s_rssi,ready?ap.rssi:0,__ATOMIC_RELAXED);
            char id[13],reply[256];navigation_device_id(id);
            int n=snprintf(reply,sizeof(reply),"{\"protocol\":\"dumbo_discover_v1\",\"role\":\"controller\",\"device_id\":\"%s\",\"boot_id\":%"PRIu32",\"ip\":\""IPSTR"\",\"http_port\":80,\"version\":\"%s\",\"rssi\":%d}",
                id,navigation_board_boot_id(),IP2STR(&ip.ip),esp_app_get_description()->version,ap.rssi);
            int64_t now=esp_timer_get_time();
            if(ready&&n>0&&(size_t)n<sizeof(reply)&&now-sent>=1500000){
                struct sockaddr_in broadcast={.sin_family=AF_INET,.sin_port=htons(48870),.sin_addr.s_addr=ip.ip.addr|~ip.netmask.addr};
                sendto(fd,reply,n,0,(struct sockaddr*)&broadcast,sizeof(broadcast));sent=now;
            }
            char probe[64];struct sockaddr_in peer;socklen_t len=sizeof(peer);
            int got=recvfrom(fd,probe,sizeof(probe),0,(struct sockaddr*)&peer,&len);
            if(got>=14&&ready&&n>0&&(size_t)n<sizeof(reply)&&!memcmp(probe,"dumbo_probe_v1",14))sendto(fd,reply,n,0,(struct sockaddr*)&peer,len);
            if(got<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR)break;
        }
        close(fd);vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

esp_err_t discovery_udp_start(void)
{
    return xTaskCreate(discovery_worker,"discovery_udp",3072,NULL,2,NULL)==pdPASS?ESP_OK:ESP_ERR_NO_MEM;
}
