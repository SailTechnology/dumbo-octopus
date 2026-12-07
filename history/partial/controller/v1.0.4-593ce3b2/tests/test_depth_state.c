#include "test_depth_sdk.h"
#include "depth_i2c_protocol.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define portMAX_DELAY 0xffffffffu
#define pdPASS 1
#define pdMS_TO_TICKS(n) (n)
#define ESP_LOGI(tag, format, ...) ((void)(tag))
typedef void *SemaphoreHandle_t;
static int64_t clock_us = 1000000;
static jmp_buf stop_worker;
static unsigned pairs, stop_after, pressure_reads;
static int64_t ready_us, first_pair_us, last_pair_us;
static uint8_t pending, expect_d1 = 0x48, expect_d2 = 0x56, zero_on;
int64_t esp_timer_get_time(void) { return clock_us; }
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
int xTaskCreate(void (*fn)(void *), const char *name, unsigned size, void *arg,
                int priority, void *handle) {
  (void)fn;
  (void)name;
  (void)size;
  (void)arg;
  (void)priority;
  (void)handle;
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
  return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t value) {
  assert(value == (i2c_master_dev_handle_t)&device_object);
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
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t value, const uint8_t *data,
                              size_t length, int timeout_ms) {
  (void)value; (void)timeout_ms;
  assert(length == 1 && !pending);
  clock_us += 200;
  if (*data == DEPTH_MS5837_RESET)
    return ESP_OK;
  assert(*data == (pressure_reads == pairs ? expect_d1 : expect_d2));
  pending = *data;
  /* Worst conversion times across the supported 02BA and 30BA variants. */
  ready_us = clock_us + (pending == 0x48 ? 9040 : pending == 0x56 ? 4540 : 18080);
  return ESP_OK;
}
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t value,
                                      const uint8_t *tx, size_t tx_length,
                                      uint8_t *rx, size_t rx_length,
                                      int timeout_ms) {
  (void)value; (void)timeout_ms;
  assert(tx_length == 1);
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
  if (pending == zero_on)
    adc = 0;
  rx[0] = (uint8_t)(adc >> 16);
  rx[1] = (uint8_t)(adc >> 8);
  rx[2] = (uint8_t)adc;
  if (pending == expect_d1)
    ++pressure_reads;
  else {
    if (!pairs) first_pair_us = clock_us;
    last_pair_us = clock_us;
    ++pairs;
  }
  pending = 0;
  return ESP_OK;
}
const char *esp_err_to_name(esp_err_t err) { (void)err; return "test"; }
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
  sample_ms = 1000;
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
  sample_ms = 1000;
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
  /* The first-start phase may move by up to one scheduler tick. */
  assert(llabs(last_pair_us - first_pair_us - 60000000) <= 1000);
  printf("mock 50 Hz: %u intervals, %.3f s, %.3f Hz\n", pairs-1,
         (last_pair_us-first_pair_us)/1e6, (pairs-1)*1e6/(last_pair_us-first_pair_us));
  assert(next_sample_slot(100000, 50, 121000) == 140000);
  assert(next_sample_slot(100000, 50, 160000) == 160000);
  for (unsigned rate = 5; rate <= 10; rate += 5) {
    c.rate_hz = rate;
    assert(depth_configure(&c) == ESP_OK);
    expect_d1 = 0x4A; expect_d2 = 0x5A;
    assert(read_sample(c, generation) == ESP_OK);
  }
  uint32_t before_bad = sample_count;
  zero_on = expect_d2;
  assert(read_sample(c, generation) == ESP_ERR_INVALID_RESPONSE);
  assert(sample_count == before_bad && last_error_stage == DEPTH_STAGE_D2_READ);
  puts("depth state OK");
}
