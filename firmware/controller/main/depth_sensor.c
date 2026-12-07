#include "depth_sensor.h"

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "sample_timer.h"
#include "freertos/semphr.h"
#include "cpu_load.h"
#include "pool_sample.h"
#include "optical_link.h"

#include <math.h>
#include <string.h>

#define DEPTH_I2C_PORT I2C_NUM_1
#define DEPTH_I2C_SCL_HZ 100000
#define DEPTH_RESET_WAIT_MS 20
#define DEPTH_RETRY_DELAY_MS 500
/* Sample freshness and a single wire transaction are different deadlines. */
#define DEPTH_TRANSFER_TIMEOUT_MS 10
#define DEPTH_REINIT_FAILURES 3

static const char *TAG = "depth_i2c";
static SemaphoreHandle_t lock;
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t device;
static sample_timer_t sample_timer;
static depth_config_t cfg = {10, 1000.0f, 1000};
static int32_t pressure_pa;
static int32_t temperature_centi_c;
static uint16_t prom[7];
static uint8_t prom_crc_read;
static uint8_t prom_crc_calculated;
static uint8_t active_address = DEPTH_MS5837_I2C_ADDRESS_PRIMARY;
static depth_model_t model = DEPTH_MODEL_UNKNOWN;
static uint64_t sample_us, sample_interval_us, rate_start_us;
static uint32_t rate_start_count;
static uint32_t missed_sample_slots;
static double measured_rate_hz;
static uint32_t generation;
static uint32_t surface_pa;
static uint32_t i2c_errors;
static uint32_t bus_resets;
static uint32_t sample_count;
static uint32_t consecutive_errors;
static uint32_t read_retries, recovered_reads, sensor_reinitializations;
static uint64_t max_sample_gap_us;
static bool recovering;
static uint32_t period_count;
static uint32_t last_period_ms;
static uint32_t min_period_ms;
static uint32_t max_period_ms;
static uint64_t last_reply_ms;
static esp_err_t last_error;
static depth_stage_t last_error_stage, last_fault_stage;
static esp_err_t last_fault_error;
static uint64_t last_fault_us;
static bool have_sample;
static bool zeroed;
static bool device_ack;
static bool prom_valid;

static uint64_t now_ms(void) { return (uint64_t)esp_timer_get_time() / 1000; }

static int64_t next_sample_slot(int64_t slot_us, int64_t period,
                                int64_t finished_us) {
  int64_t next = slot_us + period;
  if (next < finished_us)  /* Skip missed slots; never burst to catch up. */
    next += ((finished_us - next + period - 1) / period) * period;
  return next;
}

static bool valid_locked(uint64_t now) {
  const uint64_t sample_ms = sample_us / 1000;
  return have_sample && now >= sample_ms && now - sample_ms <= cfg.timeout_ms;
}

const char *depth_stage_name(depth_stage_t stage) {
  switch (stage) {
  case DEPTH_STAGE_BUS_INIT:
    return "bus_init";
  case DEPTH_STAGE_DEVICE_PROBE:
    return "device_probe";
  case DEPTH_STAGE_DEVICE_ADD:
    return "device_add";
  case DEPTH_STAGE_RESET:
    return "reset";
  case DEPTH_STAGE_PROM_READ:
    return "prom_read";
  case DEPTH_STAGE_PROM_CRC:
    return "prom_crc";
  case DEPTH_STAGE_D1_CONVERT:
    return "d1_convert";
  case DEPTH_STAGE_D1_READ:
    return "d1_read";
  case DEPTH_STAGE_D2_CONVERT:
    return "d2_convert";
  case DEPTH_STAGE_D2_READ:
    return "d2_read";
  case DEPTH_STAGE_CALCULATE:
    return "calculate";
  case DEPTH_STAGE_BUS_RECOVERY:
    return "bus_recovery";
  default:
    return "none";
  }
}

static void record_error(depth_stage_t stage, esp_err_t err,
                         bool communication_error) {
  if (!lock)
    return;
  xSemaphoreTake(lock, portMAX_DELAY);
  last_error = err;
  last_error_stage = stage;
  last_fault_stage = stage;
  last_fault_error = err;
  last_fault_us = esp_timer_get_time();
  ++consecutive_errors;
  if (communication_error) {
    ++i2c_errors;
    device_ack = false;
  }
  xSemaphoreGive(lock);
}

static void record_reply(void) {
  if (!lock)
    return;
  xSemaphoreTake(lock, portMAX_DELAY);
  device_ack = true;
  last_reply_ms = now_ms();
  xSemaphoreGive(lock);
}

static esp_err_t transmit(const uint8_t *data, size_t length,
                          depth_stage_t stage, unsigned timeout_ms) {
  esp_err_t err = i2c_master_transmit(device, data, length, (int)timeout_ms);
  if (err == ESP_OK)
    record_reply();
  else
    record_error(stage, err, true);
  return err;
}

static esp_err_t transmit_receive(const uint8_t *tx, size_t tx_length,
                                  uint8_t *rx, size_t rx_length,
                                  depth_stage_t stage, unsigned timeout_ms) {
  /* MS5837 command and answer are separate transfers with a STOP between.
   * I2C1 has one owner; a new command cannot intervene before the read. */
  esp_err_t err = i2c_master_transmit(device, tx, tx_length, (int)timeout_ms);
  if (err == ESP_OK)
    err = i2c_master_receive(device, rx, rx_length, (int)timeout_ms);
  if (err == ESP_OK)
    record_reply();
  else
    record_error(stage, err, true);
  return err;
}

static esp_err_t read_conversion(uint8_t command, unsigned wait_us, uint32_t *raw,
                                 depth_stage_t conversion_stage,
                                 depth_stage_t read_stage,
                                 unsigned timeout_ms) {
  esp_err_t err = transmit(&command, 1, conversion_stage, timeout_ms);
  if (err != ESP_OK)
    return err;
  sample_timer_wait(&sample_timer, esp_timer_get_time() + wait_us);
  uint8_t adc_command = DEPTH_MS5837_ADC_READ;
  uint8_t bytes[3];
  err = transmit_receive(&adc_command, 1, bytes, sizeof(bytes), read_stage,
                         timeout_ms);
  if (err != ESP_OK)
    return err;
  *raw = depth_i2c_u24(bytes);
  if (!*raw) {  /* MS5837 returns zero on early or repeated ADC reads. */
    record_error(read_stage, ESP_ERR_INVALID_RESPONSE, false);
    return ESP_ERR_INVALID_RESPONSE;
  }
  return ESP_OK;
}

static esp_err_t read_prom(uint16_t out_prom[7], uint8_t *crc_read,
                           uint8_t *crc_calculated, unsigned timeout_ms) {
  for (unsigned i = 0; i < 7; ++i) {
    uint8_t command = (uint8_t)(DEPTH_MS5837_PROM_READ + 2u * i);
    uint8_t bytes[2];
    esp_err_t err = transmit_receive(&command, 1, bytes, sizeof(bytes),
                                     DEPTH_STAGE_PROM_READ, timeout_ms);
    if (err != ESP_OK)
      return err;
    out_prom[i] = depth_i2c_u16(bytes);
  }
  *crc_read = (uint8_t)(out_prom[0] >> 12);
  *crc_calculated = depth_prom_crc4(out_prom);
  return ESP_OK;
}

static void publish_prom(const uint16_t values[7], uint8_t crc_read,
                         uint8_t crc_calculated, uint8_t address,
                         bool valid) {
  xSemaphoreTake(lock, portMAX_DELAY);
  memcpy(prom, values, sizeof(prom));
  prom_crc_read = crc_read;
  prom_crc_calculated = crc_calculated;
  active_address = address;
  prom_valid = valid;
  model = valid ? depth_model_identify(values) : DEPTH_MODEL_UNKNOWN;
  xSemaphoreGive(lock);
}

static bool forget_sensor(void) {
  if (device) {
    esp_err_t err = i2c_master_bus_rm_device(device);
    if (err != ESP_OK) {
      record_error(DEPTH_STAGE_BUS_RECOVERY, err, true);
      return false; /* Keep the live handle; never leak it and add a duplicate. */
    }
    device = NULL;
  }
  if (!lock)
    return true;
  xSemaphoreTake(lock, portMAX_DELAY);
  device_ack = false;
  prom_valid = false;
  model = DEPTH_MODEL_UNKNOWN;
  xSemaphoreGive(lock);
  return true;
}

static esp_err_t add_candidate(uint8_t address) {
  const i2c_device_config_t device_cfg = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = address,
      .scl_speed_hz = DEPTH_I2C_SCL_HZ,
      .scl_wait_us = 0,
      .flags.disable_ack_check = false,
  };
  esp_err_t err = i2c_master_bus_add_device(bus, &device_cfg, &device);
  if (err != ESP_OK)
    record_error(DEPTH_STAGE_DEVICE_ADD, err, true);
  else
    record_reply();
  return err;
}

static esp_err_t initialize_sensor(unsigned timeout_ms) {
  static const uint8_t candidates[] = {
      DEPTH_MS5837_I2C_ADDRESS_PRIMARY,
      DEPTH_MS5837_I2C_ADDRESS_ALTERNATE,
  };
  for (size_t i = 0; i < sizeof(candidates); ++i) {
    uint8_t address = candidates[i];
    esp_err_t err = i2c_master_probe(bus, address, (int)timeout_ms);
    if (err != ESP_OK) {
      record_error(DEPTH_STAGE_DEVICE_PROBE, err, true);
      continue;
    }
    record_reply();
    err = add_candidate(address);
    if (err != ESP_OK)
      return err;

    uint8_t reset = DEPTH_MS5837_RESET;
    err = transmit(&reset, 1, DEPTH_STAGE_RESET, timeout_ms);
    if (err != ESP_OK)
      return err;
    vTaskDelay(pdMS_TO_TICKS(DEPTH_RESET_WAIT_MS));

    uint16_t values[7] = {0};
    uint8_t crc_read = 0, crc_calculated = 0;
    err = read_prom(values, &crc_read, &crc_calculated, timeout_ms);
    if (err != ESP_OK)
      return err;
    bool valid = depth_prom_check(values);
    publish_prom(values, crc_read, crc_calculated, address, valid);
    if (!valid) {
      record_error(DEPTH_STAGE_PROM_CRC, ESP_ERR_INVALID_CRC, false);
      return ESP_ERR_INVALID_CRC;
    }

    return ESP_OK;
  }
  return ESP_ERR_NOT_FOUND;
}

static esp_err_t read_sample(depth_config_t config, uint32_t frame_generation) {
  uint32_t d1 = 0, d2 = 0;
  const bool fast = config.rate_hz >= DEPTH_MEDIUM_RATE_HZ;
  const bool at_20_hz = config.rate_hz == DEPTH_MEDIUM_RATE_HZ;
  /* 10/5 ms cover the maximum 4096/2048 conversion times of both variants. */
  esp_err_t err = read_conversion(
      fast ? DEPTH_MS5837_CONVERT_D1_OSR4096 : DEPTH_MS5837_CONVERT_D1_OSR8192,
      at_20_hz ? 14000 : fast ? 10000 : 20000, &d1, DEPTH_STAGE_D1_CONVERT, DEPTH_STAGE_D1_READ,
      DEPTH_TRANSFER_TIMEOUT_MS);
  if (err != ESP_OK)
    return err;
  err = read_conversion(
      fast ? DEPTH_MS5837_CONVERT_D2_OSR2048 : DEPTH_MS5837_CONVERT_D2_OSR8192,
      at_20_hz ? 8000 : fast ? 5000 : 20000, &d2, DEPTH_STAGE_D2_CONVERT, DEPTH_STAGE_D2_READ,
      DEPTH_TRANSFER_TIMEOUT_MS);
  if (err != ESP_OK)
    return err;

  depth_i2c_result_t result;
  depth_model_t current_model;
  uint16_t current_prom[7];
  xSemaphoreTake(lock, portMAX_DELAY);
  current_model = model;
  memcpy(current_prom, prom, sizeof(current_prom));
  xSemaphoreGive(lock);
  if (!depth_calculate(current_model, current_prom, d1, d2, &result)) {
    record_error(DEPTH_STAGE_CALCULATE, ESP_ERR_INVALID_RESPONSE, false);
    return ESP_ERR_INVALID_RESPONSE;
  }

  uint64_t recorded_us = 0;
  uint32_t recorded_seq = 0;
  xSemaphoreTake(lock, portMAX_DELAY);
  if (frame_generation == generation) {
    const uint64_t completed_us = esp_timer_get_time();
    sample_interval_us = have_sample ? completed_us - sample_us : 0;
    if (sample_interval_us > max_sample_gap_us) max_sample_gap_us = sample_interval_us;
    pressure_pa = result.pressure_pa;
    temperature_centi_c = result.temperature_centi_c;
    sample_us = completed_us;
    have_sample = true;
    recorded_us = completed_us;
    recorded_seq = ++sample_count;
    if (!rate_start_us || completed_us - rate_start_us >= 1000000) {
      if (rate_start_us)
        measured_rate_hz = (sample_count - rate_start_count) * 1e6 /
                           (completed_us - rate_start_us);
      rate_start_us = completed_us;
      rate_start_count = sample_count;
    }
  }
  device_ack = true;
  consecutive_errors = 0;
  recovering = false;
  last_error = ESP_OK;
  last_error_stage = DEPTH_STAGE_NONE;
  xSemaphoreGive(lock);
  if (recorded_us && pool_sample_live())
    pool_sample_depth(recorded_us, recorded_seq, result.pressure_pa, result.temperature_centi_c, d1, d2);
  if (recorded_us)
    optical_link_depth(recorded_us, recorded_seq, result.pressure_pa, result.temperature_centi_c, d1, d2);
  return ESP_OK;
}

static void record_timing(uint32_t period_ms, uint32_t skipped) {
  xSemaphoreTake(lock, portMAX_DELAY);
  missed_sample_slots += skipped;
  last_period_ms = period_ms;
  if (!period_count || period_ms < min_period_ms)
    min_period_ms = period_ms;
  if (period_ms > max_period_ms)
    max_period_ms = period_ms;
  ++period_count;
  xSemaphoreGive(lock);
}

static void recover_bus(void) {
  esp_err_t err = i2c_master_bus_reset(bus);
  if (err != ESP_OK)
    record_error(DEPTH_STAGE_BUS_RECOVERY, err, true);
  xSemaphoreTake(lock, portMAX_DELAY);
  ++bus_resets;
  device_ack = false;
  recovering = true;
  xSemaphoreGive(lock);
}

/* Restart the complete D1/D2 pair after one transient error. Never publish a
 * partial pair, reuse an old pressure as a fresh sample, or relax the gap gate. */
static esp_err_t sample_with_retry(depth_config_t config, uint32_t gen) {
  esp_err_t err = read_sample(config, gen);
  if (err == ESP_OK) return ESP_OK;
  xSemaphoreTake(lock, portMAX_DELAY);
  ++read_retries;
  recovering = true;
  xSemaphoreGive(lock);
  if (err == ESP_ERR_TIMEOUT) recover_bus();
  err = read_sample(config, gen);
  if (err == ESP_OK) {
    xSemaphoreTake(lock, portMAX_DELAY);
    ++recovered_reads;
    xSemaphoreGive(lock);
  }
  return err;
}

static void worker(void *unused) {
  cpu_load_track_task(CPU_LOAD_DEPTH);
  (void)unused;
  sample_timer.owner = xTaskGetCurrentTaskHandle();
  bool sensor_ready = false;
  unsigned failed_cycles = 0;
  int64_t slot_us = esp_timer_get_time();
  for (;;) {
    depth_config_t config;
    uint32_t frame_generation;
    xSemaphoreTake(lock, portMAX_DELAY);
    config = cfg;
    frame_generation = generation;
    xSemaphoreGive(lock);

    uint64_t cycle_start_ms = now_ms();
    esp_err_t err = ESP_OK;
    if (!sensor_ready) {
      /* A failed remove leaves the old handle owned until removal succeeds. */
      err = device && !forget_sensor() ? ESP_ERR_INVALID_STATE :
            initialize_sensor(DEPTH_TRANSFER_TIMEOUT_MS);
      sensor_ready = err == ESP_OK;
      if (!sensor_ready) {
        recover_bus();
        if (device) (void)forget_sensor();
        record_timing((uint32_t)(now_ms() - cycle_start_ms), 0);
        vTaskDelay(pdMS_TO_TICKS(DEPTH_RETRY_DELAY_MS));
        continue;
      }
      slot_us = esp_timer_get_time();
    }

    err = sample_with_retry(config, frame_generation);
    if (err != ESP_OK) {
      recover_bus();
      if (++failed_cycles >= DEPTH_REINIT_FAILURES) {
        sensor_ready = false;
        failed_cycles = 0;
        xSemaphoreTake(lock, portMAX_DELAY);
        ++sensor_reinitializations;
        xSemaphoreGive(lock);
      }
    } else {
      failed_cycles = 0;
    }

    const int64_t finished_us = esp_timer_get_time();
    const int64_t period_us = 1000000 / config.rate_hz;
    const int64_t next = next_sample_slot(slot_us, period_us, finished_us);
    record_timing((uint32_t)(finished_us / 1000 - cycle_start_ms),
                  (uint32_t)((next - slot_us) / period_us - 1));
    slot_us = next;
    sample_timer_wait(&sample_timer, slot_us);
  }
}

esp_err_t depth_configure(const depth_config_t *c) {
  if (optical_link_busy()) return ESP_ERR_INVALID_STATE;
  if (!lock)
    return ESP_ERR_INVALID_STATE;
  if (!c || !depth_rate_supported(c->rate_hz) || !isfinite(c->rho) ||
      c->rho < 100 || c->rho > 3000 || c->timeout_ms < 200 ||
      c->timeout_ms > 60000)
    return ESP_ERR_INVALID_ARG;
  xSemaphoreTake(lock, portMAX_DELAY);
  bool changed = c->rate_hz != cfg.rate_hz || c->rho != cfg.rho ||
                 c->timeout_ms != cfg.timeout_ms;
  if (changed) {
    ++generation;
    have_sample = false;
    rate_start_us = 0;
    measured_rate_hz = 0;
    sample_interval_us = 0;
    cfg = *c;
  }
  xSemaphoreGive(lock);
  return ESP_OK;
}

esp_err_t depth_zero(void) {
  if (optical_link_busy()) return ESP_ERR_INVALID_STATE;
  if (!lock)
    return ESP_ERR_INVALID_STATE;
  xSemaphoreTake(lock, portMAX_DELAY);
  bool ok = valid_locked(now_ms());
  if (ok) {
    surface_pa = (uint32_t)pressure_pa;
    zeroed = true;
  }
  xSemaphoreGive(lock);
  return ok ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void depth_snapshot(depth_snapshot_t *out) {
  if (!out)
    return;
  memset(out, 0, sizeof(*out));
  out->age_ms = UINT64_MAX;
  out->last_error = ESP_OK;
  out->last_error_stage = DEPTH_STAGE_NONE;
  out->idle_sda = -1;
  out->idle_scl = -1;
  out->i2c_address = active_address;
  out->scl_hz = DEPTH_I2C_SCL_HZ;
  if (!lock) {
    out->config = cfg;
    out->rho = cfg.rho;
    return;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  uint64_t now = now_ms();
  const uint64_t sample_ms = sample_us / 1000;
  out->started = true;
  out->config = cfg;
  out->rho = cfg.rho;
  out->valid = valid_locked(now);
  out->zeroed = zeroed;
  out->device_ack = device_ack;
  out->prom_valid = prom_valid;
  out->i2c_address = active_address;
  out->model = model;
  memcpy(out->prom, prom, sizeof(out->prom));
  out->prom_crc_read = prom_crc_read;
  out->prom_crc_calculated = prom_crc_calculated;
  if (have_sample && now >= sample_ms) {
    out->age_ms = now - sample_ms;
    out->sample_time_ms = sample_ms;
    out->sample_time_us = sample_us;
  }
  out->pressure_pa = pressure_pa;
  out->temperature_centi_c = temperature_centi_c;
  out->surface_pa = surface_pa;
  out->i2c_errors = i2c_errors;
  out->bus_resets = bus_resets;
  out->read_retries = read_retries;
  out->recovered_reads = recovered_reads;
  out->sensor_reinitializations = sensor_reinitializations;
  out->recovering = recovering;
  out->max_sample_gap_us = max_sample_gap_us;
  out->sample_count = sample_count;
  out->sample_interval_us = sample_interval_us;
  out->missed_sample_slots = missed_sample_slots;
  out->measured_rate_hz = out->valid ? measured_rate_hz : 0;
  out->consecutive_errors = consecutive_errors;
  out->last_reply_ms = last_reply_ms;
  out->last_period_ms = last_period_ms;
  out->min_period_ms = min_period_ms;
  out->max_period_ms = max_period_ms;
  out->last_error = last_error;
  out->last_error_stage = last_error_stage;
  out->last_fault_us = last_fault_us;
  out->last_fault_error = last_fault_error;
  out->last_fault_stage = last_fault_stage;
  out->idle_sda = gpio_get_level(BOARD_DEPTH_I2C_SDA_GPIO);
  out->idle_scl = gpio_get_level(BOARD_DEPTH_I2C_SCL_GPIO);
  if (out->valid && zeroed)
    out->depth_m = ((double)pressure_pa - surface_pa) / (cfg.rho * 9.80665);
  xSemaphoreGive(lock);
}

esp_err_t depth_start(void) {
  if (lock)
    return ESP_ERR_INVALID_STATE;
  lock = xSemaphoreCreateMutex();
  if (!lock)
    return ESP_ERR_NO_MEM;

  const i2c_master_bus_config_t bus_cfg = {
      .i2c_port = DEPTH_I2C_PORT,
      .sda_io_num = BOARD_DEPTH_I2C_SDA_GPIO,
      .scl_io_num = BOARD_DEPTH_I2C_SCL_GPIO,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .flags.enable_internal_pullup = true,
  };
  esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
  if (err != ESP_OK) {
    record_error(DEPTH_STAGE_BUS_INIT, err, true);
    vSemaphoreDelete(lock);
    lock = NULL;
    return err;
  }
  ESP_LOGI(TAG, "I2C%d SDA=GPIO%d SCL=GPIO%d address=0x%02x/0x%02x",
           DEPTH_I2C_PORT, BOARD_DEPTH_I2C_SDA_GPIO,
           BOARD_DEPTH_I2C_SCL_GPIO, DEPTH_MS5837_I2C_ADDRESS_PRIMARY,
           DEPTH_MS5837_I2C_ADDRESS_ALTERNATE);
  err = sample_timer_create(&sample_timer, "depth_sample");
  if (err == ESP_OK) {
    /* Keep pressure conversion scheduling away from the optical and IMU tasks.
     * It waits on the timer and I2C driver, below the Wi-Fi/lwIP tasks. */
    if (xTaskCreatePinnedToCore(worker, "depth_i2c", 4096, NULL, 6, NULL, 0) == pdPASS)
      return ESP_OK;
    esp_timer_delete(sample_timer.handle);
    sample_timer.handle = NULL;
    err = ESP_ERR_NO_MEM;
  }
  i2c_del_master_bus(bus);
  bus = NULL;
  vSemaphoreDelete(lock);
  lock = NULL;
  return err;
}
