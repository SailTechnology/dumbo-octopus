#pragma once
/* Host doubles for PTK control flow. They do not model electrical UART timing. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_STATE, ESP_ERR_INVALID_ARG, ESP_ERR_TIMEOUT, ESP_ERR_NO_MEM };
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0xffffffffU
#define pdMS_TO_TICKS(x) (x)
typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
#define GPIO_NUM_8 8
#define BOARD_SERVO_COUNT 5
#define BOARD_SERVO0_GPIO 4
#define BOARD_SERVO1_GPIO 5
#define BOARD_SERVO2_GPIO 6
#define BOARD_SERVO3_GPIO 7
#define BOARD_SERVO4_GPIO 8
#define SERVO_TEST_INDEX 4
#define SERVO_TEST_CURRENT_LIMIT_A 0.6f
#define GPIO_MODE_INPUT 1
#define GPIO_PULLUP_ONLY 1
#define UART_NUM_1 1
#define UART_PIN_NO_CHANGE -1
#define UART_DATA_8_BITS 8
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_2 2
#define UART_STOP_BITS_1 1
#define UART_INTR_FRAM_ERR 8
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_DEFAULT 0
enum { UART_DATA, UART_FRAME_ERR, UART_PARITY_ERR, UART_BREAK, UART_FIFO_OVF, UART_BUFFER_FULL };
typedef struct { int type; size_t size; bool timeout_flag; } uart_event_t;
typedef struct { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; } uart_config_t;
typedef struct { int unused; } uart_dev_t;
typedef struct { int unused; } gpio_dev_t;
extern uart_dev_t fake_uart;
extern gpio_dev_t GPIO;
#define UART_LL_GET_HW(n) (&fake_uart)
typedef struct { esp_err_t error; uint64_t updated_ms; float bus_v, current_a; } power_channel_t;
typedef struct { unsigned int samples; power_channel_t channels[5]; } power_snapshot_t;
typedef struct { bool recording, calibrating, accel_calibrating; } navigation_snapshot_t;

typedef struct httpd_req {
    size_t content_len, offset;
    const char *body, *content_type, *query;
    int status;
    char *response;
} httpd_req_t;
typedef void *httpd_handle_t;
typedef struct { const char *uri; int method; esp_err_t (*handler)(httpd_req_t *); } httpd_uri_t;
#define HTTP_GET 0
#define HTTP_POST 1
#define HTTPD_400_BAD_REQUEST 400
#define HTTPD_500_INTERNAL_SERVER_ERROR 500

int64_t esp_timer_get_time(void);
void esp_rom_delay_us(unsigned int us);
void vTaskDelay(unsigned int ticks);
bool ota_update_is_busy(void);
void power_monitor_get(power_snapshot_t *p);
void navigation_get(navigation_snapshot_t *n);
void navigation_device_id(char id[13]);
uint32_t navigation_board_boot_id(void);
esp_err_t servo_test_claim_channel(unsigned index);
esp_err_t servo_test_release_channel(unsigned index);
esp_err_t servo_test_claim_gpio8(void);
esp_err_t servo_test_release_gpio8(void);
const char *esp_err_to_name(esp_err_t err);
SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t semaphore, unsigned int ticks);
void xSemaphoreGive(SemaphoreHandle_t semaphore);
int xQueueReceive(QueueHandle_t queue, void *out, unsigned int ticks);
int xQueueReset(QueueHandle_t queue);
QueueHandle_t xQueueCreate(unsigned count,unsigned size);
int xQueueSend(QueueHandle_t queue,const void *item,unsigned ticks);
int xTaskCreate(void (*fn)(void *),const char *name,unsigned stack,void *arg,unsigned priority,void *handle);
void vTaskDelete(void *task);
int httpd_req_get_url_query_str(httpd_req_t *req,char *out,size_t size);
int httpd_query_key_value(const char *query,const char *key,char *out,size_t size);

esp_err_t gpio_set_direction(int pin, int mode);
esp_err_t gpio_set_pull_mode(int pin, int mode);
int gpio_get_level(int pin);
void gpio_ll_output_enable(gpio_dev_t *dev, int pin);
void gpio_ll_output_disable(gpio_dev_t *dev, int pin);
void gpio_ll_set_output_enable_ctrl(gpio_dev_t *dev, int pin, bool peripheral, bool inverted);
void gpio_ll_od_disable(gpio_dev_t *dev, int pin);
void uart_ll_write_txfifo(uart_dev_t *dev, const uint8_t *data, unsigned int size);
bool uart_ll_is_tx_idle(uart_dev_t *dev);
unsigned int uart_ll_get_rxfifo_len(uart_dev_t *dev);
esp_err_t uart_driver_install(int port, int rx, int tx, int queue_len, QueueHandle_t *queue, int flags);
esp_err_t uart_driver_delete(int port);
esp_err_t uart_param_config(int port, const uart_config_t *config);
esp_err_t uart_set_pin(int port, int tx, int rx, int rts, int cts);
esp_err_t uart_set_rx_full_threshold(int port, int threshold);
esp_err_t uart_set_rx_timeout(int port, uint8_t threshold);
esp_err_t uart_enable_intr_mask(int port, uint32_t mask);
esp_err_t uart_get_baudrate(int port, uint32_t *baud);
esp_err_t uart_flush_input(int port);
int uart_read_bytes(int port, void *data, uint32_t size, unsigned int ticks);
esp_err_t uart_get_buffered_data_len(int port, size_t *size);

esp_err_t httpd_resp_send_err(httpd_req_t *req, int code, const char *message);
esp_err_t httpd_resp_set_type(httpd_req_t *req, const char *value);
esp_err_t httpd_resp_set_hdr(httpd_req_t *req, const char *key, const char *value);
esp_err_t httpd_resp_sendstr(httpd_req_t *req, const char *body);
esp_err_t httpd_resp_set_status(httpd_req_t *req, const char *status);
esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *req, const char *name, char *out, size_t capacity);
int httpd_req_recv(httpd_req_t *req, char *out, size_t size);
esp_err_t httpd_register_uri_handler(httpd_handle_t server, const httpd_uri_t *uri);
