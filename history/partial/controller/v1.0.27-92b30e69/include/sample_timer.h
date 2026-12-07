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
 * Check the actual deadline on return, including when the timer fails. */
static inline void sample_timer_wait(sample_timer_t *timer, int64_t deadline_us)
{
    int64_t remaining;
    while ((remaining = deadline_us - esp_timer_get_time()) > 0) {
        if (esp_timer_start_once(timer->handle, (uint64_t)remaining) == ESP_OK) {
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        } else {
            vTaskDelay(1);
        }
    }
}
