#pragma once
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef struct {
    esp_timer_handle_t handle;
    TaskHandle_t owner;
} sample_timer_t;

static void IRAM_ATTR sample_timer_notify(void *arg)
{
    const sample_timer_t *timer = arg;
#if CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(timer->owner, &woken);
    if (woken) esp_timer_isr_dispatch_need_yield();
#else
    xTaskNotifyGive(timer->owner);
#endif
}

static inline esp_err_t sample_timer_create(sample_timer_t *timer, const char *name)
{
    const esp_timer_create_args_t args = {
        .callback = sample_timer_notify, .arg = timer, .name = name,
#if CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD
        .dispatch_method = ESP_TIMER_ISR,
#endif
    };
    return esp_timer_create(&args, &timer->handle);
}

/* Only the owning worker arms this one-shot and uses its task notification.
 * A delayed/lost notification must not suspend sampling forever. The hardware
 * clock, rather than a notification count, decides whether conversion is done. */
static inline void sample_timer_wait(sample_timer_t *timer, int64_t deadline_us)
{
    (void)esp_timer_stop(timer->handle);
    (void)ulTaskNotifyTake(pdTRUE, 0);
    int64_t remaining;
    while ((remaining = deadline_us - esp_timer_get_time()) > 0) {
        if (esp_timer_start_once(timer->handle, (uint64_t)remaining) == ESP_OK) {
            /* Round up and allow one tick for dispatch. Every wait is finite. */
            uint32_t ms = (uint32_t)((remaining + 999) / 1000);
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms) + 1);
            (void)esp_timer_stop(timer->handle);
        } else {
            (void)esp_timer_stop(timer->handle);
            vTaskDelay(1);
        }
    }
}
