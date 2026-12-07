/* Exercise production OTA HTTP and boot code with SDK/flash doubles. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_NO_MEM, ESP_ERR_INVALID_CRC, ESP_ERR_NOT_FOUND };
typedef int esp_ota_img_states_t;
enum { ESP_OTA_IMG_NEW, ESP_OTA_IMG_PENDING_VERIFY, ESP_OTA_IMG_VALID, ESP_OTA_IMG_INVALID,
       ESP_OTA_IMG_ABORTED, ESP_OTA_IMG_UNDEFINED };
typedef struct { const char *label; unsigned address, size; } esp_partition_t;
typedef struct { uint32_t magic_word; char project_name[32], version[32]; uint8_t app_elf_sha256[32]; } esp_app_desc_t;
typedef struct { uint8_t magic; uint16_t chip_id; } esp_image_header_t;
typedef struct { unsigned size; } esp_image_segment_header_t;
typedef unsigned esp_ota_handle_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define pdMS_TO_TICKS(x) (x)
#define portMAX_DELAY 0xffffffff
#define ESP_LOGE(...) ((void)0)
#define ESP_LOGI(...) ((void)0)
#define ESP_IMAGE_HEADER_MAGIC 0xe9
#define ESP_CHIP_ID_ESP32S3 9
#define ESP_APP_DESC_MAGIC_WORD 0xabcd5432
#define OTA_WITH_SEQUENTIAL_WRITES 1
#define CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE 1
#define BOARD_PROFILE_N8R8 1
typedef void *SemaphoreHandle_t;
static SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
static int xSemaphoreTake(SemaphoreHandle_t x, unsigned t) { return x != NULL; }
static void xSemaphoreGive(SemaphoreHandle_t x) { (void)x; }
typedef struct { void (*callback)(void *); const char *name; } esp_timer_create_args_t;
typedef esp_timer_create_args_t *esp_timer_handle_t;
static esp_timer_create_args_t timers[4];
static int timer_count, valid_calls, rollback_calls, restart_calls, mark_error, timer_error, timer_start_error;
static int64_t now_us, deadline_us;
static int state_value, query_error;
static bool has_ip;
static int64_t esp_timer_get_time(void) { return now_us; }
static int esp_timer_create(const esp_timer_create_args_t *t, esp_timer_handle_t *out)
{ if (timer_error) return ESP_FAIL; timers[timer_count] = *t; *out = &timers[timer_count++]; return ESP_OK; }
static int esp_timer_start_once(esp_timer_handle_t t, uint64_t us)
{ if (timer_start_error) return ESP_FAIL; deadline_us=now_us+us; return ESP_OK; }
static int esp_timer_stop(esp_timer_handle_t t) { return ESP_OK; }
static void esp_restart(void) { restart_calls++; }
static const esp_partition_t running = {"ota_1", 0x320000, 0x300000};
static const esp_partition_t next = {"ota_0", 0x20000, 0x300000};
static const esp_app_desc_t desc = {.project_name="dumbo_controller", .version="1.0.0-n8r8"};
static const esp_app_desc_t *esp_app_get_description(void) { return &desc; }
static const esp_partition_t *esp_ota_get_running_partition(void) { return &running; }
static const esp_partition_t *esp_ota_get_next_update_partition(void *x) { return &next; }
static const esp_partition_t *esp_ota_get_boot_partition(void) { return &running; }
static int esp_ota_get_state_partition(const esp_partition_t *p, esp_ota_img_states_t *s)
{ *s=state_value; return query_error; }
static int esp_ota_mark_app_valid_cancel_rollback(void)
{ valid_calls++; if (!mark_error) state_value=ESP_OTA_IMG_VALID; return mark_error; }
static int esp_ota_mark_app_invalid_rollback_and_reboot(void) { rollback_calls++; return ESP_FAIL; }
static int esp_ota_set_boot_partition(const esp_partition_t *p) { return ESP_OK; }
static int esp_ota_begin(const esp_partition_t *p, int n, esp_ota_handle_t *h) { *h=1; return ESP_OK; }
static int esp_ota_write(esp_ota_handle_t h, const void *b, size_t n) { return ESP_OK; }
static int esp_ota_end(esp_ota_handle_t h) { return ESP_OK; }
static int esp_ota_abort(esp_ota_handle_t h) { return ESP_OK; }
static const char *esp_err_to_name(int n) { return n ? "error" : "ESP_OK"; }
typedef int esp_netif_t;
typedef struct { struct { uint32_t addr; } ip; } esp_netif_ip_info_t;
static esp_netif_t *esp_netif_get_handle_from_ifkey(const char *k) { static int n; return &n; }
static int esp_netif_get_ip_info(esp_netif_t *n, esp_netif_ip_info_t *ip) { ip->ip.addr=has_ip; return ESP_OK; }
typedef struct { bool recording, calibrating, accel_calibrating; } navigation_snapshot_t;
static void navigation_get(navigation_snapshot_t *s) { memset(s,0,sizeof(*s)); }
static void navigation_device_id(char id[13]) { memcpy(id,"abcdef123456",13); }
static void servo_test_lock_out(bool b) { (void)b; }
static bool optical_busy;
static bool optical_link_busy(void) { return optical_busy; }
typedef int mbedtls_sha256_context;
static void mbedtls_sha256_init(mbedtls_sha256_context *c) { *c=0; }
static void mbedtls_sha256_free(mbedtls_sha256_context *c) { (void)c; }
static int mbedtls_sha256_starts(mbedtls_sha256_context *c,int n) { return 0; }
static int mbedtls_sha256_update(mbedtls_sha256_context *c,const void *d,size_t n) { return 0; }
static int mbedtls_sha256_finish(mbedtls_sha256_context *c,uint8_t *d) { memset(d,0,32); return 0; }
typedef void *httpd_handle_t;
typedef struct { const char *auth,*device,*type,*hash; size_t content_len; int status; char response[2048]; } httpd_req_t;
typedef struct { const char *uri; int method; int (*handler)(httpd_req_t *); } httpd_uri_t;
enum { HTTP_GET, HTTP_POST, HTTPD_400_BAD_REQUEST=400, HTTPD_401_UNAUTHORIZED=401, HTTPD_500_INTERNAL_SERVER_ERROR=500 };
static size_t httpd_req_get_hdr_value_len(httpd_req_t *r,const char *k)
{ const char *v=!strcmp(k,"Authorization")?r->auth:r->device; return v?strlen(v):0; }
static int httpd_req_get_hdr_value_str(httpd_req_t *r,const char *k,char *out,size_t n)
{ const char *v=!strcmp(k,"Authorization")?r->auth:!strcmp(k,"Content-Type")?r->type:!strcmp(k,"X-Firmware-SHA256")?r->hash:r->device; if (!v||strlen(v)>=n)return ESP_FAIL; strcpy(out,v); return ESP_OK; }
static unsigned body_reads;
static int httpd_req_recv(httpd_req_t *r,char *b,size_t n) { ++body_reads;return -1; }
static int httpd_resp_set_type(httpd_req_t *r,const char *s) { return ESP_OK; }
static int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v) { return ESP_OK; }
static int httpd_resp_set_status(httpd_req_t *r,const char *s) { r->status=atoi(s); return ESP_OK; }
static int httpd_resp_sendstr(httpd_req_t *r,const char *s) { snprintf(r->response,sizeof(r->response),"%s",s); return ESP_OK; }
static int httpd_resp_send_err(httpd_req_t *r,int s,const char *v) { r->status=s;return httpd_resp_sendstr(r,v); }
static int httpd_register_uri_handler(httpd_handle_t s,const httpd_uri_t *r) { return ESP_OK; }
#include "../main/ota_update.c"
static void fresh(int state)
{
    s_busy=s_boot_confirmed=s_core_healthy=false; s_boot_mutex=NULL; s_verify_timer=s_restart_timer=NULL;
    timer_count=valid_calls=rollback_calls=restart_calls=mark_error=timer_error=timer_start_error=query_error=0;
    s_restart_fallback_us=0;
    now_us=100000; state_value=state; has_ip=false; assert(ota_update_boot_init()==ESP_OK);
}
int main(void)
{
    fresh(ESP_OTA_IMG_VALID); assert(ota_update_boot_confirmed()); assert(!valid_calls&&!timer_count);
    fresh(ESP_OTA_IMG_PENDING_VERIFY); assert(deadline_us==90000000); has_ip=true;
    ota_update_boot_check(true); now_us=5000000; ota_update_boot_check(true); assert(!valid_calls);
    httpd_req_t r={.status=200}; ota_get(&r); assert(!valid_calls);
    r.auth="Bearer wrong"; ota_get(&r); assert(!valid_calls);
    r.auth="Bearer " DUMBO_OTA_TOKEN; r.device="wrong"; ota_get(&r); assert(!valid_calls);
    r.device="abcdef123456"; has_ip=false; ota_get(&r); assert(!valid_calls);
    has_ip=true; ota_update_boot_check(false); ota_get(&r); assert(!valid_calls);
    ota_update_boot_check(true); ota_get(&r);
    assert(valid_calls==1&&ota_update_boot_confirmed()&&strstr(r.response,"\"image_state\":2"));
    ota_get(&r); assert(valid_calls==1); now_us=91000000; verification_timeout(NULL); assert(!rollback_calls);
    fresh(ESP_OTA_IMG_PENDING_VERIFY); has_ip=true; ota_update_boot_check(true);
    now_us=90000000; ota_get(&r); assert(!valid_calls); timers[0].callback(NULL);
    assert(rollback_calls==1&&!ota_update_boot_confirmed());
    fresh(ESP_OTA_IMG_PENDING_VERIFY); has_ip=true; ota_update_boot_check(true); mark_error=ESP_FAIL;
    ota_get(&r); assert(valid_calls==1&&!ota_update_boot_confirmed());
    now_us=90000000; timers[0].callback(NULL); assert(rollback_calls==1);
    fresh(ESP_OTA_IMG_PENDING_VERIFY); r.auth=NULL; ota_confirm(&r); assert(r.status==401&&!valid_calls);
    r.auth="Bearer " DUMBO_OTA_TOKEN; r.device=NULL; ota_confirm(&r); assert(r.status==400&&!valid_calls);
    fresh(ESP_OTA_IMG_PENDING_VERIFY); s_boot_mutex=NULL; timer_error=1;
    assert(ota_update_boot_init()!=ESP_OK&&rollback_calls==1);
    fresh(ESP_OTA_IMG_VALID);
    assert(ota_update_register(NULL)==ESP_OK && schedule_restart()==ESP_OK);
    now_us=deadline_us;
    timers[0].callback(NULL);
    now_us+=OTA_RESTART_FALLBACK_US;
    ota_update_boot_check(true);
    assert(restart_calls==1);
    fresh(ESP_OTA_IMG_VALID);
    assert(ota_update_register(NULL)==ESP_OK && schedule_restart()==ESP_OK);
    now_us=s_restart_fallback_us-1;
    ota_update_boot_check(true);
    assert(!restart_calls);
    ++now_us;
    ota_update_boot_check(true);
    timers[0].callback(NULL);
    assert(restart_calls==1 && !s_restart_fallback_us);
    timer_start_error=1;
    assert(schedule_restart()!=ESP_OK && !s_restart_fallback_us);
    now_us+=OTA_RESTART_FALLBACK_US;
    ota_update_boot_check(true);
    assert(restart_calls==1);
    puts("PASS OTA reboot: independent heartbeat when timer callback is lost, one reboot claim, failed scheduling disarmed");
    fresh(ESP_OTA_IMG_VALID);
    optical_busy=true;body_reads=0;
    r=(httpd_req_t){.auth="Bearer " DUMBO_OTA_TOKEN,.device="abcdef123456",.type="application/octet-stream",
        .hash="0000000000000000000000000000000000000000000000000000000000000000",.content_len=PREFIX_SIZE,.status=200};
    assert(ota_post(&r)==ESP_OK && r.status==409 && body_reads==0 && !s_busy);
    optical_busy=false;
    puts("PASS OTA rejects retained optical session before reading or writing firmware");
    puts("PASS production OTA: VALID offline boot; HTTP credential/identity/core/IP guards; 90s independent timeout; late/failed confirmation never VALID; watchdog allocation failure rolls back");
    return 0;
}
