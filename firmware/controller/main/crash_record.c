#include "crash_record.h"
#include "navigation.h"
#include "crash_record_state.h"
#include "esp_attr.h"
#include "esp_app_desc.h"
#include "esp_idf_version.h"
#include "esp_memory_utils.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "xtensa/xtensa_context.h"
#include "cJSON.h"
#include <string.h>

/* This private panic ABI is checked against the project's pinned SDK. A future
 * SDK upgrade must review this wrapper instead of silently reusing it. */
#if ESP_IDF_VERSION != ESP_IDF_VERSION_VAL(5, 5, 3)
#error Review crash_record panic ABI when upgrading ESP-IDF
#endif
static RTC_NOINIT_ATTR volatile crash_record_t retained;
static RTC_NOINIT_ATTR volatile uint32_t armed;
static crash_record_t previous;
static bool previous_valid;

void __real_esp_panic_handler(panic_info_t *info);
void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info)
{
    if (armed == CRASH_RECORD_MAGIC) {
        armed = 0; /* Do not replace the first fault on re-entrant panic. */
        retained.magic = 0;
        retained.core = (uint32_t)info->core;
        retained.exception = (uint32_t)info->exception;
        retained.pc = (uint32_t)(uintptr_t)info->addr;
        retained.sp = retained.return_pc = retained.exc_cause = retained.exc_vaddr = 0;
        const XtExcFrame *frame = info->frame;
        if (frame && !((uintptr_t)frame & 3) && esp_ptr_internal(frame) &&
            esp_ptr_internal((const char *)frame + sizeof(*frame) - 1)) {
            retained.pc = frame->pc;
            retained.sp = frame->a1;
            retained.return_pc = frame->a0;
            retained.exc_cause = frame->exccause;
            retained.exc_vaddr = frame->excvaddr;
        }
        retained.checksum = crash_record_checksum(&retained);
        retained.magic = CRASH_RECORD_MAGIC; /* Publish only a complete record. */
    }
    __real_esp_panic_handler(info); /* Preserve the SDK's dump/reset/rollback. */
}

void crash_record_boot_init(void)
{
    esp_reset_reason_t reason = esp_reset_reason();
    previous_valid = (reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
                      reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT) &&
                     crash_record_valid(&retained);
    if (previous_valid) previous = retained;
    armed = retained.magic = 0;
    retained.version = CRASH_RECORD_VERSION;
    const esp_app_desc_t *app = esp_app_get_description();
    for (unsigned i = 0; i < 8; ++i) {
        uint32_t word;
        memcpy(&word, app->app_elf_sha256 + 4*i, sizeof(word));
        retained.elf_sha256[i] = word;
    }
    armed = CRASH_RECORD_MAGIC;
}

static esp_err_t crash_get(httpd_req_t *req)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return httpd_resp_send_500(req);
    char id[13];navigation_device_id(id);
    cJSON_AddStringToObject(o, "device_id", id);
    cJSON_AddNumberToObject(o, "boot_id", navigation_board_boot_id());
    cJSON_AddNumberToObject(o, "schema", CRASH_RECORD_VERSION);
    cJSON_AddBoolToObject(o, "available", previous_valid);
    cJSON_AddStringToObject(o, "storage", "rtc_last_panic_volatile_on_power_loss");
    cJSON_AddNumberToObject(o, "http_stack_min_free_bytes", uxTaskGetStackHighWaterMark(NULL));
    cJSON_AddNumberToObject(o, "internal_largest_block_bytes",
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
    const char *const workers[]={"servo_test","control_cmd","movement_log"};
    cJSON *stacks=cJSON_AddObjectToObject(o,"stack_min_free_bytes");
    for(unsigned i=0;i<sizeof(workers)/sizeof(workers[0]);i++){
        TaskHandle_t task=xTaskGetHandle(workers[i]);
        if(task)cJSON_AddNumberToObject(stacks,workers[i],uxTaskGetStackHighWaterMark(task));
    }
    if (previous_valid) {
        cJSON_AddNumberToObject(o, "core", previous.core);
        cJSON_AddNumberToObject(o, "exception", previous.exception);
        cJSON_AddNumberToObject(o, "pc", previous.pc);
        cJSON_AddNumberToObject(o, "sp", previous.sp);
        cJSON_AddNumberToObject(o, "return_pc", previous.return_pc);
        cJSON_AddNumberToObject(o, "exc_cause", previous.exc_cause);
        cJSON_AddNumberToObject(o, "exc_vaddr", previous.exc_vaddr);
        static const char digits[] = "0123456789abcdef";
        const unsigned char *bytes = (const unsigned char *)previous.elf_sha256;
        char sha[65];
        for (unsigned i = 0; i < 32; ++i) {
            sha[2*i] = digits[bytes[i] >> 4]; sha[2*i+1] = digits[bytes[i] & 15];
        }
        sha[64] = 0;
        cJSON_AddStringToObject(o, "elf_sha256", sha);
    }
    char *body = cJSON_PrintUnformatted(o); cJSON_Delete(o);
    if (!body) return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, body); cJSON_free(body); return err;
}
esp_err_t crash_record_http_register(httpd_handle_t server)
{
    const httpd_uri_t route = {.uri="/api/crash", .method=HTTP_GET, .handler=crash_get};
    return httpd_register_uri_handler(server, &route);
}
