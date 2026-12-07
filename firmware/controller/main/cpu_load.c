#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cpu_load.h"
#include "navigation.h"
#include "esp_timer.h"
#include <inttypes.h>
#include <stdio.h>

#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_tasks[CPU_LOAD_TASK_COUNT];
static const char *const s_names[] = {"optical", "navigation", "control", "power", "depth"};

void cpu_load_track_task(cpu_load_task_t role)
{
    if ((unsigned)role >= CPU_LOAD_TASK_COUNT) return;
    TaskHandle_t task = xTaskGetCurrentTaskHandle();
    portENTER_CRITICAL(&s_lock);
    s_tasks[role] = task;
    portEXIT_CRITICAL(&s_lock);
}
#endif

static esp_err_t cpu_get(httpd_req_t *req)
{
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    const int64_t before = esp_timer_get_time();
    TaskHandle_t tasks[CPU_LOAD_TASK_COUNT];
    TaskStatus_t status[CPU_LOAD_TASK_COUNT];
    uint64_t idle[configNUMBER_OF_CORES];
    portENTER_CRITICAL(&s_lock);
    for (unsigned i=0;i<CPU_LOAD_TASK_COUNT;++i) tasks[i]=s_tasks[i];
    portEXIT_CRITICAL(&s_lock);
    for (unsigned core=0;core<configNUMBER_OF_CORES;++core)
        idle[core]=ulTaskGetIdleRunTimeCounterForCore(core);
    for (unsigned i=0;i<CPU_LOAD_TASK_COUNT;++i) if (tasks[i]) {
        /* No stack high-water scan or task-state list traversal. These handles
         * belong to permanent workers, registered after their failure exits. */
        vTaskGetInfo(tasks[i],&status[i],pdFALSE,eRunning);
    }
    const int64_t captured=esp_timer_get_time();
    char device[13]; navigation_device_id(device);
    char buffer[2048];
    int n=snprintf(buffer,sizeof(buffer),
        "{\"schema\":1,\"available\":true,\"device_id\":\"%s\",\"board_boot_id\":%" PRIu32
        ",\"clock\":\"esp_timer_us\",\"counter_bits\":%u,\"now_us\":%" PRId64
        ",\"snapshot_us\":%" PRId64 ",\"current_slices_included\":false,"
        "\"interrupts_separately_accounted\":false,\"idle\":[",
        device,navigation_board_boot_id(),(unsigned)(8*sizeof(configRUN_TIME_COUNTER_TYPE)),captured,captured-before);
    if (n<0 || (size_t)n>=sizeof(buffer)) return ESP_FAIL;
    size_t used=(size_t)n;
    for (unsigned core=0;core<configNUMBER_OF_CORES;++core) {
        n=snprintf(buffer+used,sizeof(buffer)-used,"%s{\"core\":%u,\"runtime_us\":%" PRIu64 "}",core?",":"",core,idle[core]);
        if (n<0 || (size_t)n>=sizeof(buffer)-used) return ESP_FAIL;
        used+=(size_t)n;
    }
    n=snprintf(buffer+used,sizeof(buffer)-used,"],\"tasks\":[");
    if (n<0 || (size_t)n>=sizeof(buffer)-used) return ESP_FAIL;
    used+=(size_t)n;
    bool comma=false;
    for (unsigned i=0;i<CPU_LOAD_TASK_COUNT;++i) if (tasks[i]) {
        int core=-1;
#if configTASKLIST_INCLUDE_COREID
        if (status[i].xCoreID!=tskNO_AFFINITY) core=status[i].xCoreID;
#endif
        n=snprintf(buffer+used,sizeof(buffer)-used,
            "%s{\"role\":\"%s\",\"task_number\":%u,\"core\":%d,\"priority\":%u,\"runtime_us\":%" PRIu64 "}",
            comma?",":"",s_names[i],(unsigned)status[i].xTaskNumber,core,
            (unsigned)status[i].uxCurrentPriority,(uint64_t)status[i].ulRunTimeCounter);
        if (n<0 || (size_t)n>=sizeof(buffer)-used) return ESP_FAIL;
        used+=(size_t)n; comma=true;
    }
    n=snprintf(buffer+used,sizeof(buffer)-used,"]}");
    if (n<0 || (size_t)n>=sizeof(buffer)-used) return ESP_FAIL;
    used+=(size_t)n;
    httpd_resp_set_type(req,"application/json");
    httpd_resp_set_hdr(req,"Cache-Control","no-store");
    return httpd_resp_send(req,buffer,used);
#else
    httpd_resp_set_type(req,"application/json");
    return httpd_resp_sendstr(req,"{\"schema\":1,\"available\":false}");
#endif
}

esp_err_t cpu_load_http_register(httpd_handle_t server)
{
    const httpd_uri_t route={.uri="/api/cpu",.method=HTTP_GET,.handler=cpu_get};
    return httpd_register_uri_handler(server,&route);
}
