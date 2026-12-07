#include "test_depth_sdk.h"
#include "depth_i2c_protocol.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define portMAX_DELAY 0xffffffffu
#define pdPASS 1
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(n) (n)
#define ESP_LOGI(tag, format, ...) ((void)(tag))
typedef void *SemaphoreHandle_t;
typedef void *esp_timer_handle_t;
typedef void *TaskHandle_t;
typedef int BaseType_t;
enum { ESP_TIMER_ISR = 1 };
typedef struct {
  void (*callback)(void *);
  void *arg;
  int dispatch_method;
  const char *name;
} esp_timer_create_args_t;
static int64_t clock_us = 1000000;
static jmp_buf stop_worker;
static unsigned pairs, stop_after, pressure_reads;
static int64_t ready_us, first_pair_us, last_pair_us;
static uint8_t pending, expect_d1 = 0x48, expect_d2 = 0x56, zero_on;
static esp_timer_create_args_t timer_args;
static int64_t alarm_us;
static unsigned notifications;
static bool drop_timer_notification, early_timer_notification;
static unsigned fail_transfers, zero_reads;
static unsigned inject_failures_after_pair;
static esp_err_t transfer_error = ESP_ERR_TIMEOUT;
static unsigned device_adds, device_removes;
static bool remove_fail;
int64_t esp_timer_get_time(void) { return clock_us; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (void *)3; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out) {
  assert(args->dispatch_method == ESP_TIMER_ISR);
  timer_args = *args;
  *out = (void *)4;
  return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t delay_us) {
  assert(timer == (void *)4 && !alarm_us && delay_us);
  alarm_us = clock_us + (int64_t)delay_us;
  return ESP_OK;
}
esp_err_t esp_timer_delete(esp_timer_handle_t timer) {
  assert(timer == (void *)4 && !alarm_us);
  return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t timer) {
  assert(timer == (void *)4);
  alarm_us = 0;
  return ESP_OK;
}
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken) {
  assert(task == (void *)3);
  ++notifications;
  *woken = pdTRUE;
}
void esp_timer_isr_dispatch_need_yield(void) {}
uint32_t ulTaskNotifyTake(int clear, unsigned wait) {
  assert(clear == pdTRUE);
  if (!wait || notifications) {
    unsigned n = notifications; notifications = 0; return n;
  }
  assert(wait != portMAX_DELAY && alarm_us);
  if (drop_timer_notification) {
    clock_us += (int64_t)wait * 1000;
    alarm_us = 0;
    return 0;
  }
  if (early_timer_notification) {
    early_timer_notification = false;
    clock_us += 100;
    return 1;
  }
  clock_us = alarm_us + (pairs % 5) * 40;
  alarm_us = 0;
  timer_args.callback(timer_args.arg);
  assert(notifications == 1);
  notifications = 0;
  if (stop_after && pairs == stop_after)
    longjmp(stop_worker, 1);
  return 1;
}
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
int xSemaphoreTake(SemaphoreHandle_t s, unsigned ticks) {
  (void)s;
  (void)ticks;
  return 1;
}
void xSemaphoreGive(SemaphoreHandle_t s) { (void)s; }
void vSemaphoreDelete(SemaphoreHandle_t s) { (void)s; }
void vTaskDelay(unsigned ticks) {
  assert(ticks);
  clock_us = (clock_us / 1000 + ticks) * 1000;
  if (stop_after && pairs == stop_after)
    longjmp(stop_worker, 1);
}
int xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, unsigned size,
                           void *arg, int priority, void *handle, int core) {
  (void)fn;
  (void)name;
  (void)size;
  (void)arg;
  (void)handle;
  assert(priority == 6 && core == 0);
  return pdPASS;
}
static int bus_object, device_object;
static int line_sda = 1, line_scl = 1;
int gpio_get_level(gpio_num_t pin) { return pin == GPIO_NUM_44 ? line_sda : line_scl; }
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *cfg,
                             i2c_master_bus_handle_t *out) {
  assert(cfg && cfg->i2c_port == I2C_NUM_1);
  assert(cfg->sda_io_num == GPIO_NUM_44 && cfg->scl_io_num == GPIO_NUM_43);
  *out = (i2c_master_bus_handle_t)&bus_object;
  return ESP_OK;
}
esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t value) {
  assert(value == (i2c_master_bus_handle_t)&bus_object);
  return ESP_OK;
}
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus_value,
                                    const i2c_device_config_t *cfg,
                                    i2c_master_dev_handle_t *out) {
  assert(bus_value == (i2c_master_bus_handle_t)&bus_object && cfg && out);
  *out = (i2c_master_dev_handle_t)&device_object;
  ++device_adds;
  return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t value) {
  assert(value == (i2c_master_dev_handle_t)&device_object);
  if(remove_fail)return ESP_ERR_INVALID_STATE;
  ++device_removes;
  return ESP_OK;
}
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t value) {
  assert(value == (i2c_master_bus_handle_t)&bus_object);
  return ESP_OK;
}
esp_err_t i2c_master_probe(i2c_master_bus_handle_t value, uint16_t address,
                           int timeout_ms) {
  (void)value; (void)address; (void)timeout_ms;
  return ESP_OK;
}
static int selected_read=-1;
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t value, const uint8_t *data,
                              size_t length, int timeout_ms) {
  (void)value;
  assert(timeout_ms > 0 && timeout_ms <= 10);
  if (fail_transfers) { --fail_transfers; clock_us += timeout_ms*1000; return transfer_error; }
  assert(length == 1 && selected_read<0);
  if(*data==DEPTH_MS5837_ADC_READ || *data>=0xa0) {selected_read=*data;return ESP_OK;}
  assert(!pending);
  clock_us += 200;
  if (*data == DEPTH_MS5837_RESET)
    return ESP_OK;
  assert(*data == expect_d1 || *data == expect_d2);
  pending = *data;
  /* Worst conversion times across the supported 02BA and 30BA variants. */
  ready_us = clock_us + (pending == 0x48 ? 9040 : pending == 0x56 ? 4540 : 18080);
  return ESP_OK;
}
esp_err_t i2c_master_receive(i2c_master_dev_handle_t value,
                                      uint8_t *rx, size_t rx_length,
                                      int timeout_ms) {
  (void)value; (void)timeout_ms;
  assert(selected_read>=0);uint8_t address=(uint8_t)selected_read;const uint8_t *tx=&address;selected_read=-1;
  if (*tx >= 0xA0 && *tx <= 0xAC && !(*tx & 1)) {
    static const uint16_t p[] = {32768, 46372, 43981, 29059, 27842, 31553, 28165};
    assert(rx_length == 2);
    uint16_t word = p[(*tx - 0xA0) / 2];
    rx[0] = (uint8_t)(word >> 8);
    rx[1] = (uint8_t)word;
    clock_us += 490;
    return ESP_OK;
  }
  assert(*tx == DEPTH_MS5837_ADC_READ && rx_length == 3 && pending);
  assert(clock_us >= ready_us);
  clock_us += 570;
  uint32_t adc = pending == expect_d1 ? 6465444u : 8077636u;
  if (pending == zero_on || zero_reads)
    adc = 0;
  if (zero_reads) --zero_reads;
  rx[0] = (uint8_t)(adc >> 16);
  rx[1] = (uint8_t)(adc >> 8);
  rx[2] = (uint8_t)adc;
  if (pending == expect_d1)
    ++pressure_reads;
  else {
    if (!pairs) first_pair_us = clock_us;
    last_pair_us = clock_us;
    ++pairs;
    if(pairs==inject_failures_after_pair)fail_transfers=6;
  }
  pending = 0;
  return ESP_OK;
}
const char *esp_err_to_name(esp_err_t err) { (void)err; return "test"; }
bool pool_sample_live(void){return false;}
static bool optical_busy;
bool optical_link_busy(void){return optical_busy;}
void optical_link_depth(uint64_t t,uint32_t s,int32_t p,int32_t c,uint32_t d1,uint32_t d2)
{(void)t;(void)s;(void)p;(void)c;(void)d1;(void)d2;}
void pool_sample_depth(uint64_t us,uint32_t seq,int32_t pa,int32_t temp,uint32_t d1,uint32_t d2){
    (void)us;(void)seq;(void)pa;(void)temp;(void)d1;(void)d2;
}
#include "../main/depth_sensor.c"
int main(void) {
  depth_snapshot_t s;
  depth_snapshot(&s);
  assert(!s.started && !s.valid && s.age_ms == UINT64_MAX);
  assert(s.config.rate_hz == 10 && s.config.rho == 1000 &&
         s.config.timeout_ms == 1000 && s.i2c_address == 0x76 &&
         s.scl_hz == 100000);
  depth_config_t before = cfg;
  assert(depth_configure(&before) == ESP_ERR_INVALID_STATE);
  assert(depth_start() == ESP_OK);
  assert(depth_start() == ESP_ERR_INVALID_STATE);
  pressure_pa = 100353;
  sample_us = 1000000;
  have_sample = true;
  depth_snapshot(&s);
  assert(s.started && s.valid && s.age_ms == 0);
  assert(s.idle_sda == 1 && s.idle_scl == 1);
  assert(depth_zero() == ESP_OK);
  depth_config_t c = cfg;
  c.rho = 1025;
  assert(depth_configure(&c) == ESP_OK);
  depth_snapshot(&s);
  assert(!s.valid && s.zeroed && s.age_ms == UINT64_MAX &&
         s.config.rho == 1025);
  uint32_t g = generation;
  c.rate_hz = 5;
  c.timeout_ms = 500;
  assert(depth_configure(&c) == ESP_OK && generation == g + 1);
  sample_us = 1000000;
  have_sample = true;
  clock_us = 2500000;
  depth_snapshot(&s);
  assert(!s.valid && s.age_ms == 1500);
  c.rate_hz = 6;
  assert(depth_configure(&c) == ESP_ERR_INVALID_ARG);
  c.rate_hz = 10;
  c.timeout_ms = 100;
  assert(depth_configure(&c) == ESP_ERR_INVALID_ARG);
  c.timeout_ms = 1000;
  c.rate_hz = 50;
  assert(depth_configure(&c) == ESP_OK);
  stop_after = 3001;
  if (!setjmp(stop_worker))
    worker(NULL);
  stop_after = 0;
  depth_snapshot(&s);
  assert(s.valid && s.sample_count == 3001 && pairs == pressure_reads);
  assert(s.pressure_pa == 110002 && s.temperature_centi_c == 2000 && !s.i2c_errors);
  assert(s.sample_time_ms == (uint64_t)last_pair_us / 1000);
  assert(s.sample_time_us == (uint64_t)last_pair_us);
  assert(s.measured_rate_hz > 49.9 && s.measured_rate_hz < 50.1);
  assert(s.sample_interval_us >= 19500 && s.sample_interval_us <= 20500);
  assert(!s.missed_sample_slots);
  /* The timer double injects up to 160 us of wake latency. */
  assert(llabs(last_pair_us - first_pair_us - 60000000) <= 1000);
  printf("mock 50 Hz: %u intervals, %.3f s, %.3f Hz\n", pairs-1,
         (last_pair_us-first_pair_us)/1e6, (pairs-1)*1e6/(last_pair_us-first_pair_us));
  assert(next_sample_slot(100000, 20000, 121000) == 140000);
  assert(next_sample_slot(100000, 20000, 160000) == 160000);
  c.rate_hz = 20;
  assert(depth_configure(&c) == ESP_OK);
  const unsigned fast_pairs = pairs;
  stop_after = fast_pairs + 401;
  if (!setjmp(stop_worker))
    worker(NULL);
  stop_after = 0;
  depth_snapshot(&s);
  assert(s.valid && pairs == fast_pairs + 401 && pairs == pressure_reads);
  assert(s.sample_count == pairs && s.measured_rate_hz > 19.9 &&
         s.measured_rate_hz < 20.1 && !s.i2c_errors && !s.missed_sample_slots);
  assert(s.sample_interval_us >= 49500 && s.sample_interval_us <= 50500);
  for (unsigned rate = 5; rate <= 10; rate += 5) {
    c.rate_hz = rate;
    assert(depth_configure(&c) == ESP_OK);
    expect_d1 = 0x4A; expect_d2 = 0x5A;
    assert(read_sample(c, generation) == ESP_OK);
  }
  uint32_t before_bad = sample_count;
  optical_busy=true;
  assert(depth_configure(&c)==ESP_ERR_INVALID_STATE && depth_zero()==ESP_ERR_INVALID_STATE);
  optical_busy=false;
  zero_on = expect_d2;
  assert(read_sample(c, generation) == ESP_ERR_INVALID_RESPONSE);
  assert(sample_count == before_bad && last_error_stage == DEPTH_STAGE_D2_READ);
  zero_on = 0;
  /* One zero ADC result restarts the pair without dropping the sensor handle. */
  unsigned added = device_adds, removed = device_removes;
  zero_reads = 1;
  assert(sample_with_retry(c, generation) == ESP_OK);
  assert(sample_count == before_bad + 1 && read_retries == 1 && recovered_reads == 1);
  assert(device_adds == added && device_removes == removed && prom_valid);
  /* Transport wait stays 10 ms even when freshness is configured to 60 s. */
  c.timeout_ms = 60000;
  fail_transfers = 1;
  assert(sample_with_retry(c, generation) == ESP_OK);
  assert(recovered_reads == 2 && bus_resets == 1 && !recovering);
  assert(device_adds == added && device_removes == removed);
  before_bad = sample_count;
  fail_transfers = 2;
  assert(sample_with_retry(c, generation) == ESP_ERR_TIMEOUT);
  assert(sample_count == before_bad && recovering);
  clock_us += 1001000;
  depth_snapshot(&s);
  assert(!s.valid && s.recovering && s.read_retries == 3 && s.last_fault_stage == DEPTH_STAGE_D1_CONVERT);
  assert(sample_with_retry(c, generation) == ESP_OK);
  depth_snapshot(&s); assert(s.valid && !s.recovering && s.sample_count == before_bad + 1);
  /* Stale, early and lost timer signals cannot complete a conversion early
   * or block the worker forever, and leave no armed one-shot behind. */
  notifications = 1; early_timer_notification = true;
  int64_t deadline = clock_us + 14000;
  sample_timer_wait(&sample_timer, deadline);
  assert(clock_us >= deadline && !alarm_us);
  drop_timer_notification = true; deadline = clock_us + 8000;
  sample_timer_wait(&sample_timer, deadline);
  assert(clock_us >= deadline && clock_us < deadline + 2000 && !alarm_us);
  drop_timer_notification = false;
  /* Repeated communication failures reach rediscovery; a failed detach keeps
   * ownership so the driver never accumulates duplicate device handles. */
  unsigned reinits=sensor_reinitializations;
  unsigned before_pairs=pairs;
  unsigned before_worker_samples=sample_count;
  inject_failures_after_pair=before_pairs+1;stop_after=before_pairs+2;
  if(!setjmp(stop_worker))worker(NULL);
  stop_after=0;
  assert(sensor_reinitializations==reinits+1 && sample_count==before_worker_samples+2);
  assert(prom_valid && !recovering && zeroed);
  i2c_master_dev_handle_t owned=device;
  remove_fail=true;assert(!forget_sensor() && device==owned);
  remove_fail=false;assert(forget_sensor() && !device);
  puts("PASS depth recovery: three failed cycles rediscover, zero retained, failed detach retains handle");
  puts("PASS depth faults: zero ADC, transient timeout, repeated failure, stale validity, recovery, bounded/lost/early timer wake");
  puts("depth state OK");
}
