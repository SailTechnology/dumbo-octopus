#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include "board_config.h"
#include "navigation.h"
#include "cpu_load.h"
#include "pool_sample.h"
#include "strapdown.hpp"
#include "motion_inertial.hpp"
#include "navigation_attitude.hpp"
#include "accel_calibration.hpp"
#include "startup_alignment.hpp"
#include "imu_timebase.hpp"
#include "imu_intrinsics.hpp"
#include "nvs.h"
#include "vqf.hpp"
#include "imu/inv_imu_driver.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static constexpr double PI = 3.14159265358979323846;
static constexpr unsigned int RATE = 800;
static_assert(sizeof(vqf_real_t) == 4, "VQF quaternion path must use the ESP32-S3 float FPU");
// This branch runs the A55 offline batch. Its compact, whole-batch IMU log
// lives in fin_batch; retaining the normal 60 s full-rate navigation arena
// would consume ~7.3 MiB and leave no room for the 83-group batch.
static constexpr size_t CAPACITY = 2;
static const char *TAG = "navigation";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static navigation_snapshot_t s_snapshot = [] { navigation_snapshot_t value{}; value.state = "starting"; return value; }();
static navigation_timebase_trace_t s_timebase_trace = {};
static_assert(ImuTimebase::capacity == NAVIGATION_TIMEBASE_TRACE_CAPACITY, "Trace capacity must match the clock fit");
static navigation_record_t *s_records;
static navigation_frame_t *s_stream;
static uint64_t s_stream_seq;
static uint32_t s_board_boot_id, s_stream_epoch = 1;
static uint32_t s_motion_epoch;
static bool s_motion_enabled;
static portMUX_TYPE s_stream_lock = portMUX_INITIALIZER_UNLOCKED;
static unsigned int s_command;
static bool s_command_in_progress;
static bool s_exporting;
static bool s_pool_lease;
static spi_device_handle_t s_spi;
static inv_imu_device_t s_imu;
static TaskHandle_t s_nav_task;
static volatile uint32_t s_irq_count;
static uint32_t s_spi_transactions;
static uint8_t s_fifo_cache[64];
static size_t s_cache_pos, s_cache_length;
static uint8_t s_filter_registers[4], s_config_registers[3];
static navigation_intrinsics_t s_pending_intrinsics;
static constexpr unsigned int SET_INTRINSICS = 5, CLEAR_INTRINSICS = 6;
static volatile double s_intrinsics_benchmark_sink;
static_assert(sizeof(navigation_record_t) == 144, "Keep full raw gyro without growing PSRAM records");

void navigation_device_id(char result[13])
{
    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac) != ESP_OK) { result[0] = 0; return; }
    snprintf(result, 13, "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

esp_err_t navigation_intrinsics_validate(const navigation_intrinsics_t *model)
{
    if (!model || !ImuIntrinsics::valid(*model)) return ESP_ERR_INVALID_ARG;
    char device[13]; navigation_device_id(device);
    return !strcmp(device, model->source_device_id) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t navigation_intrinsics_update(const navigation_intrinsics_t *model)
{
    if (model && navigation_intrinsics_validate(model) != ESP_OK) return ESP_ERR_INVALID_ARG;
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_lock);
    if (!s_snapshot.sensor_ready || s_exporting || s_pool_lease || s_command || s_command_in_progress || s_snapshot.calibrating ||
        s_snapshot.recording || s_snapshot.accel_calibrating) err = ESP_ERR_INVALID_STATE;
    else {
        if (model) s_pending_intrinsics = *model;
        s_command = model ? SET_INTRINSICS : CLEAR_INTRINSICS;
    }
    portEXIT_CRITICAL(&s_lock);
    return err;
}

void navigation_get(navigation_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
}

uint32_t navigation_motion_reset(void)
{
    portENTER_CRITICAL(&s_lock);
    if(++s_motion_epoch==0)++s_motion_epoch;
    s_motion_enabled=true;
    const uint32_t epoch=s_motion_epoch;
    portEXIT_CRITICAL(&s_lock);
    return epoch;
}

void navigation_motion_stop(void)
{
    portENTER_CRITICAL(&s_lock);
    s_motion_enabled=false;
    portEXIT_CRITICAL(&s_lock);
}

uint32_t navigation_board_boot_id(void) { return s_board_boot_id; }

size_t navigation_frames(uint64_t after, bool tail, navigation_frame_t *out, size_t limit,
                         navigation_stream_info_t *info)
{
    if (!info || !out || !limit) return 0;
    limit = std::min<size_t>(limit, NAVIGATION_STREAM_BATCH);
    *info = {};
    // Copy only metadata while holding the spinlock; each frame is copied under
    // its own short lock so HTTP pagination cannot stall the 800 Hz producer.
    portENTER_CRITICAL(&s_stream_lock);
    info->available = s_stream != nullptr;
    info->board_boot_id = s_board_boot_id;
    info->clock_epoch = s_stream_epoch;
    info->latest_seq = s_stream_seq;
    info->oldest_seq = s_stream_seq ? (s_stream_seq > NAVIGATION_STREAM_CAPACITY ?
        s_stream_seq-NAVIGATION_STREAM_CAPACITY+1 : 1) : 0;
    portEXIT_CRITICAL(&s_stream_lock);
    info->board_now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    info->sensor_ready = s_snapshot.sensor_ready;
    portEXIT_CRITICAL(&s_lock);
    if (!info->available || !info->latest_seq) return 0;
    if (tail) after = info->latest_seq > limit ? info->latest_seq-limit : 0;
    info->lost = after+1 < info->oldest_seq ? info->oldest_seq-after-1 : 0;
    uint64_t first = std::max(after+1, info->oldest_seq);
    size_t count = 0;
    for (uint64_t seq = first; seq <= info->latest_seq && count < limit; ++seq) {
        portENTER_CRITICAL(&s_stream_lock);
        const navigation_frame_t row = s_stream[(seq-1)%NAVIGATION_STREAM_CAPACITY];
        portEXIT_CRITICAL(&s_stream_lock);
        if (row.seq != seq) { ++info->lost; continue; }
        out[count++] = row;
    }
    return count;
}

static void stream_discontinuity(void)
{
    portENTER_CRITICAL(&s_stream_lock);
    ++s_stream_epoch;
    portEXIT_CRITICAL(&s_stream_lock);
}

static void stream_frame(const navigation_snapshot_t &data, const ImuTimebase &timebase,
                         uint64_t fifo_read_us, bool saturated, uint32_t calibration_revision)
{
    if (!s_stream) return;
    navigation_frame_t row{};
    row.sensor_time_us = data.sensor_time_us;
    row.fifo_read_us = fifo_read_us;
    row.dt_us = static_cast<uint32_t>(data.dt_us);
    row.calibration_revision = calibration_revision;
    const double mapped = timebase.mapToHostUs(row.sensor_time_us);
    row.timebase_scale = timebase.estimatedScale();
    row.timebase_rms_us = timebase.residualRmsUs();
    if (timebase.ready() && std::isfinite(mapped) && mapped > 0) {
        row.board_time_us = static_cast<uint64_t>(std::llround(mapped));
        row.flags |= NAV_FRAME_TIMEBASE_READY;
    }
    if (saturated) row.flags |= NAV_FRAME_SATURATED;
    if (data.accel_calibrated_saved) row.flags |= NAV_FRAME_ACCEL_CALIBRATED;
    if (data.intrinsics_active) row.flags |= NAV_FRAME_INTRINSICS_ACTIVE;
    if (data.imu_quiet) row.flags |= NAV_FRAME_IMU_QUIET;
    for (unsigned i=0; i<3; ++i) {
        row.accel_mps2[i] = data.accel_mps2[i]; row.gyro_rps[i] = data.gyro_rps[i];
        row.raw_accel_mps2[i] = data.raw_accel_mps2[i]; row.raw_gyro_rps[i] = data.raw_gyro_rps[i];
    }
    for (unsigned i=0; i<4; ++i) row.attitude_quaternion[i] = data.attitude_quaternion[i];
    portENTER_CRITICAL(&s_stream_lock);
    row.seq = ++s_stream_seq;
    row.clock_epoch = s_stream_epoch;
    s_stream[(row.seq-1)%NAVIGATION_STREAM_CAPACITY] = row;
    portEXIT_CRITICAL(&s_stream_lock);
    if (pool_sample_live()) pool_sample_imu(&row);
}

void navigation_get_timebase_trace(navigation_timebase_trace_t *trace)
{
    if (!trace) return;
    portENTER_CRITICAL(&s_lock);
    *trace = s_timebase_trace;
    portEXIT_CRITICAL(&s_lock);
}

static void publish_timebase_trace(const ImuTimebase &timebase, const navigation_snapshot_t &data)
{
    const int64_t started = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    ++s_timebase_trace.generation;
    s_timebase_trace.count = timebase.copyObservations(s_timebase_trace.sensor_us,
        s_timebase_trace.host_us, NAVIGATION_TIMEBASE_TRACE_CAPACITY, s_timebase_trace.processed_host_us);
    s_timebase_trace.ready = timebase.ready();
    s_timebase_trace.estimated_scale = timebase.estimatedScale();
    s_timebase_trace.residual_rms_us = timebase.residualRmsUs();
    s_timebase_trace.residual_max_us = timebase.residualMaxUs();
    s_timebase_trace.window_s = timebase.windowSeconds();
    s_timebase_trace.sample_count = data.samples;
    s_timebase_trace.temperature_c = data.temperature_c;
    s_timebase_trace.published_host_us = esp_timer_get_time();
    s_timebase_trace.copy_cost_us = static_cast<uint32_t>(esp_timer_get_time()-started);
    portEXIT_CRITICAL(&s_lock);
}

esp_err_t navigation_command(navigation_command_t command)
{
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_lock);
    if (!s_snapshot.sensor_ready || s_exporting || s_pool_lease || s_command || s_command_in_progress || command < NAV_CALIBRATE || command > NAV_ACCEL_CALIBRATE) {
        err = ESP_ERR_INVALID_STATE;
    } else if (command == NAV_RECORD && (!s_snapshot.calibrated || s_snapshot.calibrating || s_snapshot.accel_calibrating || s_snapshot.recording || !s_records)) {
        err = ESP_ERR_INVALID_STATE;
    } else if (command == NAV_CALIBRATE && (s_snapshot.recording || s_snapshot.accel_calibrating)) {
        err = ESP_ERR_INVALID_STATE;
    } else if (command == NAV_ACCEL_CALIBRATE && (s_snapshot.recording || s_snapshot.calibrating || s_snapshot.accel_calibrating || s_snapshot.intrinsics_active)) {
        err = ESP_ERR_INVALID_STATE;
    } else {
        s_command = command;
    }
    portEXIT_CRITICAL(&s_lock);
    return err;
}

esp_err_t navigation_export_begin(const navigation_record_t **records, size_t *count)
{
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_lock);
    if (s_snapshot.recording || s_snapshot.calibrating || s_snapshot.accel_calibrating || s_exporting || s_pool_lease || s_command || s_command_in_progress || !s_snapshot.record_count) {
        err = ESP_ERR_INVALID_STATE;
    } else {
        s_exporting = true;
        *records = s_records;
        *count = s_snapshot.record_count;
    }
    portEXIT_CRITICAL(&s_lock);
    return err;
}

void navigation_export_end(void)
{
    portENTER_CRITICAL(&s_lock);
    s_exporting = false;
    portEXIT_CRITICAL(&s_lock);
}

size_t navigation_pool_bytes(void) { return s_records && s_stream ? CAPACITY*sizeof(*s_records) : 0; }
bool navigation_pool_borrow(void **arena,size_t *bytes)
{
    portENTER_CRITICAL(&s_lock);
    bool ok=s_records && s_stream && s_snapshot.sensor_ready && !s_pool_lease && !s_exporting &&
        !s_command && !s_command_in_progress && !s_snapshot.record_count && !s_snapshot.recording &&
        !s_snapshot.calibrating && !s_snapshot.accel_calibrating;
    if(ok){s_pool_lease=true; *arena=s_records; *bytes=CAPACITY*sizeof(*s_records);}
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

void navigation_pool_release(void)
{
    portENTER_CRITICAL(&s_lock);
    s_pool_lease=false;
    portEXIT_CRITICAL(&s_lock);
}

static int spi_read(uint8_t reg, uint8_t *data, uint32_t length)
{
    spi_transaction_t transaction = {};
    transaction.cmd = reg | 0x80;
    transaction.length = length * 8;
    transaction.rx_buffer = data;
    ++s_spi_transactions;
    return spi_device_polling_transmit(s_spi, &transaction) == ESP_OK ? 0 : INV_IMU_ERROR_TRANSPORT;
}

static int imu_read(void *context, uint8_t reg, uint8_t *data, uint32_t length)
{
    if (reg == FIFO_DATA && length == 16 && s_cache_pos + length <= s_cache_length) {
        std::memcpy(data, s_fifo_cache + s_cache_pos, length);
        s_cache_pos += length;
        return 0;
    }
    return spi_read(reg, data, length);
}

static int imu_write(void *context, uint8_t reg, const uint8_t *data, uint32_t length)
{
    spi_transaction_t transaction = {};
    transaction.cmd = reg & 0x7f;
    transaction.length = length * 8;
    transaction.tx_buffer = data;
    ++s_spi_transactions;
    return spi_device_polling_transmit(s_spi, &transaction) == ESP_OK ? 0 : INV_IMU_ERROR_TRANSPORT;
}

static void IRAM_ATTR imu_interrupt(void *argument)
{
    s_irq_count = s_irq_count + 1;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_nav_task, &woken);
    if (woken) portYIELD_FROM_ISR();
}

static void imu_sleep(uint32_t us)
{
    // A task blocked for one tick can resume at the very next tick edge.
    // The IMU instead requires the full delay after a register write/reset.
    if (us >= 1000) vTaskDelay(pdMS_TO_TICKS((us + 999) / 1000) + 1);
    else esp_rom_delay_us(us);
}

static int initialize_imu()
{
    spi_bus_config_t bus = {};
    bus.mosi_io_num = BOARD_SPI_MOSI_GPIO;
    bus.miso_io_num = BOARD_SPI_MISO_GPIO;
    bus.sclk_io_num = BOARD_SPI_SCK_GPIO;
    bus.quadwp_io_num = bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 64;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK) return INV_IMU_ERROR_TRANSPORT;
    spi_device_interface_config_t config = {};
    config.command_bits = 8;
    config.clock_speed_hz = 8000000;
    config.mode = 0;
    config.spics_io_num = BOARD_IMU_CS_GPIO;
    config.queue_size = 1;
    if (spi_bus_add_device(SPI2_HOST, &config, &s_spi) != ESP_OK) return INV_IMU_ERROR_TRANSPORT;
    s_imu.transport.read_reg = imu_read;
    s_imu.transport.write_reg = imu_write;
    s_imu.transport.serif_type = UI_SPI4;
    s_imu.transport.sleep_us = imu_sleep;
    int err = INV_IMU_ERROR;
    for (unsigned int attempt = 1; attempt <= 3; ++attempt) {
        uint8_t who = 0;
        err = inv_imu_get_who_am_i(&s_imu, &who);
        if (!err && who != INV_IMU_WHOAMI) err = INV_IMU_ERROR;
        if (!err) err = inv_imu_soft_reset(&s_imu);
        if (!err) break;
        ESP_LOGW(TAG, "IMU identification/reset attempt %u: WHO_AM_I=0x%02x error=%d", attempt, who, err);
        if (attempt < 3) imu_sleep(20000);
    }
    if (err) return err;
    if ((err = inv_imu_set_accel_fsr(&s_imu, ACCEL_CONFIG0_ACCEL_UI_FS_SEL_2_G))) return err;
    if ((err = inv_imu_set_gyro_fsr(&s_imu, GYRO_CONFIG0_GYRO_UI_FS_SEL_250_DPS))) return err;
    if ((err = inv_imu_set_accel_frequency(&s_imu, ACCEL_CONFIG0_ACCEL_ODR_800_HZ))) return err;
    if ((err = inv_imu_set_gyro_frequency(&s_imu, GYRO_CONFIG0_GYRO_ODR_800_HZ))) return err;
    /* DS-000577 section 5 / 21.7 / 22.7: reset leaves AAF FIR bypassed.
     * No external clock is wired, so enable FIR with the interpolator OFF. */
    ipreg_sys1_reg_166_t gyro_source = {};
    ipreg_sys2_reg_123_t accel_source = {};
    if ((err = inv_imu_read_reg(&s_imu, IPREG_SYS1_REG_166, 1, reinterpret_cast<uint8_t *>(&gyro_source)))) return err;
    if ((err = inv_imu_read_reg(&s_imu, IPREG_SYS2_REG_123, 1, reinterpret_cast<uint8_t *>(&accel_source)))) return err;
    gyro_source.gyro_src_ctrl = IPREG_SYS1_REG_166_GYRO_SRC_CTRL_INTERPOLATOR_OFF_FIR_ON;
    accel_source.accel_src_ctrl = IPREG_SYS2_REG_123_ACCEL_SRC_CTRL_INTERPOLATOR_OFF_FIR_ON;
    if ((err = inv_imu_write_reg(&s_imu, IPREG_SYS1_REG_166, 1, reinterpret_cast<uint8_t *>(&gyro_source)))) return err;
    if ((err = inv_imu_write_reg(&s_imu, IPREG_SYS2_REG_123, 1, reinterpret_cast<uint8_t *>(&accel_source)))) return err;
    if ((err = inv_imu_set_accel_ln_bw(&s_imu, IPREG_SYS2_REG_131_ACCEL_UI_LPFBW_DIV_8))) return err;
    if ((err = inv_imu_set_gyro_ln_bw(&s_imu, IPREG_SYS1_REG_172_GYRO_UI_LPFBW_DIV_8))) return err;
    const uint32_t filter_addresses[] = {IPREG_SYS1_REG_166, IPREG_SYS2_REG_123, IPREG_SYS1_REG_172, IPREG_SYS2_REG_131};
    for (unsigned int i = 0; i < 4; ++i) if ((err = inv_imu_read_reg(&s_imu, filter_addresses[i], 1, &s_filter_registers[i]))) return err;
    if (((s_filter_registers[0] >> 5) & 3) != 1 || (s_filter_registers[1] & 3) != 1 ||
        (s_filter_registers[2] & 7) != 2 || (s_filter_registers[3] & 7) != 2) return INV_IMU_ERROR;
    tmst_wom_config_t timestamp = {};
    if ((err = inv_imu_read_reg(&s_imu, TMST_WOM_CONFIG, 1, reinterpret_cast<uint8_t *>(&timestamp)))) return err;
    timestamp.tmst_resol = TMST_WOM_CONFIG_TMST_RESOL_1_US;
    timestamp.tmst_delta_en = 0;
    if ((err = inv_imu_write_reg(&s_imu, TMST_WOM_CONFIG, 1, reinterpret_cast<uint8_t *>(&timestamp)))) return err;
    inv_imu_fifo_config_t fifo = {};
    fifo.accel_en = fifo.gyro_en = 1;
    fifo.hires_en = 0;
    fifo.fifo_wm_th = 2;
    fifo.fifo_mode = FIFO_CONFIG0_FIFO_MODE_SNAPSHOT;
    fifo.fifo_depth = FIFO_CONFIG0_FIFO_DEPTH_MAX;
    if ((err = inv_imu_set_fifo_config(&s_imu, &fifo))) return err;
    gpio_config_t input = {};
    input.pin_bit_mask = 1ULL << BOARD_IMU_INT_GPIO;
    input.mode = GPIO_MODE_INPUT;
    input.intr_type = GPIO_INTR_POSEDGE;
    if (gpio_config(&input) != ESP_OK) return INV_IMU_ERROR;
    esp_err_t gpio_err = gpio_install_isr_service(0);
    if (gpio_err != ESP_OK && gpio_err != ESP_ERR_INVALID_STATE) return INV_IMU_ERROR;
    if (gpio_isr_handler_add(BOARD_IMU_INT_GPIO, imu_interrupt, NULL) != ESP_OK) return INV_IMU_ERROR;
    inv_imu_int_pin_config_t pin = {};
    pin.int_polarity = INTX_CONFIG2_INTX_POLARITY_HIGH;
    pin.int_mode = INTX_CONFIG2_INTX_MODE_PULSE;
    pin.int_drive = INTX_CONFIG2_INTX_DRIVE_PP;
    if ((err = inv_imu_set_pin_config_int(&s_imu, INV_IMU_INT1, &pin))) return err;
    inv_imu_int_state_t interrupt = {};
    interrupt.INV_FIFO_THS = INV_IMU_ENABLE;
    if ((err = inv_imu_set_config_int(&s_imu, INV_IMU_INT1, &interrupt))) return err;
    if ((err = inv_imu_set_accel_mode(&s_imu, PWR_MGMT0_ACCEL_MODE_LN))) return err;
    if ((err = inv_imu_set_gyro_mode(&s_imu, PWR_MGMT0_GYRO_MODE_LN))) return err;
    const uint32_t config_addresses[] = {PWR_MGMT0, GYRO_CONFIG0, ACCEL_CONFIG0};
    for (unsigned int i = 0; i < 3; ++i) if ((err = inv_imu_read_reg(&s_imu, config_addresses[i], 1, &s_config_registers[i]))) return err;
    if ((s_config_registers[0] & 15) != 15 || s_config_registers[1] != 0x46 || s_config_registers[2] != 0x46) return INV_IMU_ERROR;
    imu_sleep(100000);
    return inv_imu_flush_fifo(&s_imu);
}

static bool numerical_selftest()
{
    if (!accel_calibration_selftest()) return false;
    if (!startup_alignment_selftest()) return false;
    /* Public VQF float implementation: known 90-degree yaw in one second. */
    NavigationAttitude rotation_filter;
    VQF &rotation_test = rotation_filter.filter;
    rotation_test.setRestBiasEstEnabled(false);
    rotation_test.setMotionBiasEstEnabled(false);
    const vqf_real_t rotation_rate[] = {0, 0, static_cast<vqf_real_t>(PI / 2)};
    const vqf_real_t vertical[] = {0, 0, 9.80665f};
    for (unsigned int i = 0; i < RATE; ++i) rotation_filter.update(rotation_rate, vertical);
    vqf_real_t rotated[4];
    rotation_test.getQuat6D(rotated);
    if (std::fabs(rotated[0] - std::sqrt(.5)) > 3e-4 || std::fabs(rotated[3] - std::sqrt(.5)) > 3e-4 ||
        std::fabs(rotated[1]) > 1e-5 || std::fabs(rotated[2]) > 1e-5) return false;
    constexpr double clock_scale = 1.0081543008;
    rotation_filter.setTimeScale(clock_scale);
    vqf_real_t preserved[4]; rotation_test.getQuat6D(preserved);
    for (unsigned int i = 0; i < 4; ++i)
        if (std::fabs(preserved[i]-rotated[i]) > 1e-6) return false;
    rotation_test.resetState();
    rotation_test.setRestBiasEstEnabled(false);
    rotation_test.setMotionBiasEstEnabled(false);
    const vqf_real_t scaled_rotation_rate[] = {0, 0, static_cast<vqf_real_t>(PI/(2*clock_scale))};
    for (unsigned int i = 0; i < RATE; ++i) rotation_filter.update(scaled_rotation_rate, vertical);
    rotation_test.getQuat6D(rotated);
    if (std::fabs(rotated[0]-std::sqrt(.5)) > 3e-4 || std::fabs(rotated[3]-std::sqrt(.5)) > 3e-4) return false;
    Strapdown test;
    const double q[] = {1, 0, 0, 0}, zero[] = {0, 0, 0};
    double acc[] = {1, 0, 9.80665};
    test.reset(q, zero, 9.80665, acc, zero);
    for (int i = 0; i < 400; ++i) test.update(acc, zero, .0025);
    if (std::fabs(test.position[0] - .5) > 1e-9 || std::fabs(test.velocity[0] - 1) > 1e-9 || std::fabs(test.position[2]) > 1e-9) return false;
    test.reset(q, zero, 9.80665, acc, zero);
    for (unsigned int i = 0; i < RATE; ++i) test.update(acc, zero, clock_scale/RATE);
    if (std::fabs(test.position[0]-.5*clock_scale*clock_scale) > 1e-9) return false;
    /* A fixed 90-degree yaw must rotate +body-X acceleration to +local-Y. */
    const double yaw[] = {std::sqrt(.5), 0, 0, std::sqrt(.5)};
    test.reset(yaw, zero, 9.80665, acc, zero);
    for (int i = 0; i < 400; ++i) test.update(acc, zero, .0025);
    if (std::fabs(test.position[0]) > 1e-9 || std::fabs(test.position[1] - .5) > 1e-9) return false;
    test.reset(yaw, zero, 9.80665, acc, zero);
    for (int i = 0; i < 400; ++i) test.updateOriented(acc, yaw, .0025);
    if (std::fabs(test.position[0]) > 1e-9 || std::fabs(test.position[1] - .5) > 1e-9) return false;
    /* Known gyro offset must be removed once, not twice. */
    const double bias[] = {.01, -.02, .03};
    acc[0] = 0;
    test.reset(q, bias, 9.80665, acc, bias);
    for (int i = 0; i < 400; ++i) test.update(acc, bias, .0025);
    if (std::fabs(test.position[0]) > 1e-9 || std::fabs(test.position[1]) > 1e-9 || std::fabs(test.position[2]) > 1e-9) return false;
    // A changing known bias must cancel at both endpoints, including the first
    // interval after an estimate changes. Never reinterpret the previous rate.
    for (unsigned int i = 1; i <= RATE; ++i) {
        const double changing_bias[] = {.01 + .001*i/RATE, -.02 - .002*i/RATE, .03 + .003*i/RATE};
        test.updateWithBias(acc, changing_bias, changing_bias, 1.0/RATE);
    }
    if (std::fabs(test.q[0] - 1) > 1e-12 || std::fabs(test.q[1]) > 1e-12 ||
        std::fabs(test.q[2]) > 1e-12 || std::fabs(test.q[3]) > 1e-12) return false;
    // Very slow rotation at a nontrivial orientation must accumulate. Direct
    // float quaternion updates can round away increments of this magnitude.
    const double micro_q[] = {.5, .5, .5, .5};
    const double micro_rate[] = {1e-5, -2e-5, 3e-5};
    test.reset(micro_q, zero, 9.80665, acc, micro_rate);
    for (unsigned int i = 0; i < RATE; ++i) test.update(acc, micro_rate, 1.0/RATE);
    const double micro_angle = std::sqrt(14e-10), micro_factor = std::sin(micro_angle/2)/micro_angle;
    const double micro_step[] = {std::cos(micro_angle/2), micro_factor*micro_rate[0], micro_factor*micro_rate[1], micro_factor*micro_rate[2]};
    double micro_reference[4];
    Strapdown::multiply(micro_q, micro_step, micro_reference);
    for (unsigned int i = 0; i < 4; ++i) if (std::fabs(test.q[i] - micro_reference[i]) > 1e-11) return false;
    /* Constant jerk: a_x=t gives v_x=1/2, p_x=1/6 at t=1. */
    test.reset(q, zero, 9.80665, acc, zero);
    for (unsigned int i = 1; i <= RATE; ++i) {
        acc[0] = i/static_cast<double>(RATE);
        test.updateOriented(acc, q, 1.0/RATE);
    }
    if (std::fabs(test.position[0] - 1.0/6) > 1e-9 || std::fabs(test.velocity[0] - .5) > 1e-9) return false;
    /* Rotating in place: transform endpoint gravity before interpolation. */
    acc[0] = 0;
    const double pitch_rate[] = {0, PI/2, 0};
    test.reset(q, zero, 9.80665, acc, pitch_rate);
    for (unsigned int i = 1; i <= RATE; ++i) {
        const double pitch = PI*.5*i/RATE;
        acc[0] = -9.80665*std::sin(pitch); acc[2] = 9.80665*std::cos(pitch);
        test.update(acc, pitch_rate, 1.0/RATE);
    }
    if (std::fabs(test.position[0]) > 1e-8 || std::fabs(test.position[2]) > 1e-8 ||
        std::fabs(test.q[0] - std::sqrt(.5)) > 1e-9 || std::fabs(test.q[2] - std::sqrt(.5)) > 1e-9) return false;
    /* Independent RK4 reference (5000 substeps) for linearly changing body rate,
     * w(t)=[.3+.2t,-.1+.4t,.2-.3t], t=0..0.05 s; checks coning sign. */
    const double before[] = {.3, -.1, .2}, after[] = {.31, -.08, .185};
    const double reference[] = {.999956818670257, .007624629770872095, -.002249290527962281, .004813159860169963};
    test.reset(q, zero, 9.80665, acc, before);
    test.update(acc, after, .05);
    for (unsigned int i = 0; i < 4; ++i) if (std::fabs(test.q[i] - reference[i]) > 1e-8) return false;
    /* Sustained acceleration must remain in the navigation output. Known zero
     * bias, 3s stationary initialization, then 0.1m/s2 for 10s -> x=5m.
     * This exercises VQF bias estimation plus the double strapdown path. */
    NavigationAttitude translation_attitude;
    translation_attitude.filter.setRestBiasEstEnabled(false);
    vqf_real_t no_rotation[] = {0, 0, 0}, stationary_accel[] = {0, 0, 9.80665f};
    translation_attitude.filter.setBiasEstimate(no_rotation, .0001f);
    for (unsigned int i = 0; i < 3*RATE; ++i) translation_attitude.update(no_rotation, stationary_accel);
    const double start_accel[] = {0, 0, 9.80665};
    test.reset(q, zero, 9.80665, start_accel, zero);
    vqf_real_t moving_accel[] = {.1f, 0, 9.80665f};
    const double moving_force[] = {.1, 0, 9.80665};
    for (unsigned int i = 0; i < 10*RATE; ++i) {
        vqf_real_t estimated[3];
        translation_attitude.filter.getBiasEstimate(estimated);
        double estimated_bias[3];
        for (unsigned int j = 0; j < 3; ++j) estimated_bias[j] = estimated[j];
        translation_attitude.update(no_rotation, moving_accel);
        test.updateWithBias(moving_force, zero, estimated_bias, 1.0/RATE);
    }
    if (std::fabs(test.position[0] - 5) > .02 || std::fabs(test.position[2]) > .001) return false;
    return true;
}

static void publish_startup_calibration(navigation_snapshot_t &data, const StartupStatistics &stats)
{
    double gravity2 = 0;
    for (unsigned int i = 0; i < 3; ++i) {
        data.gyro_bias_rps[i] = stats.mean_g[i];
        data.calibration_accel_mean_mps2[i] = stats.mean_a[i];
        data.gyro_std_rps[i] = std::sqrt(std::max(0.0, stats.m2_g[i])/(stats.count - 1));
        data.accel_std_mps2[i] = std::sqrt(std::max(0.0, stats.m2_a[i])/(stats.count - 1));
        gravity2 += stats.mean_a[i]*stats.mean_a[i];
    }
    data.gravity_mps2 = std::sqrt(gravity2);
    data.calibration_temperature_c = stats.temperature;
    data.calibration_reference_time_us = data.sensor_time_us;
    data.calibration_window_seconds = stats.count*data.timebase_applied_scale/RATE;
}

static void publish_accel_calibration(navigation_snapshot_t &data, const AccelCalibration &model)
{
    std::memcpy(data.accel_bias_mps2, model.bias, sizeof(model.bias));
    std::memcpy(data.accel_scale, model.scale, sizeof(model.scale));
    std::memcpy(data.accel_calibration_poses, model.poses, sizeof(model.poses));
    data.accel_calibration_temperature_c = model.temperature;
}

static bool load_accel_calibration(AccelCalibration &model)
{
    nvs_handle_t handle;
    if (nvs_open("imu_cal", NVS_READONLY, &handle) != ESP_OK) return false;
    AccelCalibration candidate;
    size_t size = sizeof(candidate);
    esp_err_t err = nvs_get_blob(handle, "accel_v1", &candidate, &size);
    nvs_close(handle);
    if (err != ESP_OK || size != sizeof(candidate) || !candidate.valid()) return false;
    for (const auto &pose : candidate.poses) {
        double corrected[3]; candidate.apply(pose, corrected);
        double norm2 = 0;
        for (double value : corrected) norm2 += value*value;
        if (!std::isfinite(norm2) || std::fabs(std::sqrt(norm2) - AccelCalibration::g) > .005) return false;
    }
    model = candidate;
    return true;
}

static esp_err_t save_accel_calibration(const AccelCalibration &model)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("imu_cal", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(handle, "accel_v1", &model, sizeof(model));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

static bool load_full_intrinsics(navigation_intrinsics_t &model)
{
    nvs_handle_t handle;
    if (nvs_open("imu_cal", NVS_READONLY, &handle) != ESP_OK) return false;
    navigation_intrinsics_t candidate{}; size_t size = sizeof(candidate);
    const esp_err_t err = nvs_get_blob(handle, "intr_v1", &candidate, &size);
    nvs_close(handle);
    if (err != ESP_OK || size != sizeof(candidate) || navigation_intrinsics_validate(&candidate) != ESP_OK) return false;
    model = candidate; return true;
}

static esp_err_t persist_full_intrinsics(const navigation_intrinsics_t *model)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("imu_cal", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = model ? nvs_set_blob(handle, "intr_v1", model, sizeof(*model)) : nvs_erase_key(handle, "intr_v1");
    if (err == ESP_ERR_NVS_NOT_FOUND && !model) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle); return err;
}

static void benchmark_intrinsics(navigation_snapshot_t &data)
{
    // Pure software before the IMU starts: no stillness/motion assumption.
    constexpr unsigned int iterations = 4096;
    navigation_intrinsics_t model = ImuIntrinsics::example();
    AccelCalibration diagonal;
    diagonal.bias[0] = .08; diagonal.scale[0] = 1.01;
    double a[] = {.1,-.2,9.8}, w[] = {.3,-.4,.7}, out[3], gout[3], checksum = 0;
    int64_t start = esp_timer_get_time();
    for (unsigned int i = 0; i < iterations; ++i) {
        a[0] += 1e-9;
        diagonal.apply(a, out); checksum += out[i%3];
    }
    data.diagonal_benchmark_us = double(esp_timer_get_time()-start)/iterations;
    start = esp_timer_get_time();
    for (unsigned int i = 0; i < iterations; ++i) {
        a[0] += 1e-9; w[2] -= 1e-10;
        ImuIntrinsics::accel(model, a, out); ImuIntrinsics::multiply(model.gyro_matrix, w, gout);
        checksum += out[i%3]+gout[i%3];
    }
    data.intrinsics_pair_benchmark_us = double(esp_timer_get_time()-start)/iterations;
    s_intrinsics_benchmark_sink = checksum;
}

static void navigation_task(void *argument)
{
    s_nav_task = xTaskGetCurrentTaskHandle();
    navigation_snapshot_t data = {};
    data.state = "starting";
    data.gravity_mps2 = 9.80665;
    data.timebase_estimated_scale = data.timebase_applied_scale = data.record_timebase_scale = 1;
    data.timebase_selftest_passed = imu_timebase_selftest();
    data.intrinsics_selftest_passed = ImuIntrinsics::selftest();
    data.numerical_selftest_passed = numerical_selftest() && data.timebase_selftest_passed && data.intrinsics_selftest_passed;
    benchmark_intrinsics(data);
    data.driver_error = initialize_imu();
    std::memcpy(data.filter_registers, s_filter_registers, sizeof(s_filter_registers));
    std::memcpy(data.config_registers, s_config_registers, sizeof(s_config_registers));
    if (data.driver_error || !data.numerical_selftest_passed) {
        data.state = "fault";
        data.spi_transactions = s_spi_transactions;
        portENTER_CRITICAL(&s_lock);
        s_snapshot = data;
        portEXIT_CRITICAL(&s_lock);
        ESP_LOGE(TAG, "Initialization failed: driver=%d math=%d", data.driver_error, data.numerical_selftest_passed);
        ESP_LOGE(TAG, "Filter registers=%02x/%02x/%02x/%02x mode/range=%02x/%02x/%02x", s_filter_registers[0], s_filter_registers[1], s_filter_registers[2], s_filter_registers[3], s_config_registers[0], s_config_registers[1], s_config_registers[2]);
        vTaskDelete(NULL);
        return;
    }
    cpu_load_track_task(CPU_LOAD_NAVIGATION);
    data.sensor_ready = true;
    data.gyro_aaf_enabled = data.accel_aaf_enabled = data.hardware_lpf_enabled = true;
    std::memcpy(data.filter_registers, s_filter_registers, sizeof(s_filter_registers));
    std::memcpy(data.config_registers, s_config_registers, sizeof(s_config_registers));
    data.state = "uncalibrated";
    NavigationAttitude attitude_filter;
    VQF &attitude = attitude_filter.filter;
    Strapdown ins;
    Strapdown aided;
    Strapdown tilt_aided;
    // Only this task uses the 1200-sample ring. Leave internal RAM for ISR, task stacks and Wi-Fi.
    static EXT_RAM_BSS_ATTR MotionInertial motion_ins;
    // Static storage avoids adding ~3.5 KiB to the 8 KiB navigation task stack.
    static StartupWindow<RATE, 30> startup_window;
    static ImuTimebase timebase;
    AccelCalibration accel_model;
    SixFaceCapture accel_capture;
    data.accel_face_current = -1;
    data.accel_calibrated_saved = load_accel_calibration(accel_model);
    data.accel_face_mask = data.accel_calibrated_saved ? 63 : 0;
    publish_accel_calibration(data, accel_model);
    data.intrinsics_active = data.intrinsics_saved = load_full_intrinsics(data.intrinsics);
    ImuIntrinsics::identity(data.record_gyro_matrix);
    bool have_timestamp = false;
    uint16_t last_timestamp = 0;
    uint64_t record_start_us = 0;
    uint64_t last_good_host_us = esp_timer_get_time();
    uint64_t last_sensor_read_host_us = last_good_host_us;
    uint64_t cache_read_host_us = last_good_host_us;
    uint32_t last_stack_check = UINT32_MAX;
    uint32_t stream_calibration_revision = 0;
    bool stream_gap = false;
    const auto invalidate_timebase = [&]() {
        motion_ins.invalidate();data.motion_ins_valid=data.motion_window_ready=false;
        if (!stream_gap) stream_discontinuity();
        stream_gap = true;
        timebase.clear();
        publish_timebase_trace(timebase, data);
        data.timebase_ready = data.timebase_applied = false;
        startup_window.clear();
        data.calibrated = false;
    };
    ESP_LOGI(TAG, "TDK+VQF: 800Hz FIFO/INT1, AAF FIR ON, 100Hz LPF, SPI 8MHz; math selftest=PASS");
    while (true) {
        unsigned int command;
        navigation_intrinsics_t queued_intrinsics{};
        portENTER_CRITICAL(&s_lock);
        command = s_command;
        if (command == SET_INTRINSICS) queued_intrinsics = s_pending_intrinsics;
        s_command = 0;
        s_command_in_progress = command != 0;
        portEXIT_CRITICAL(&s_lock);
        if (command == SET_INTRINSICS || command == CLEAR_INTRINSICS) {
            data.intrinsics_last_error = persist_full_intrinsics(command == SET_INTRINSICS ? &queued_intrinsics : nullptr);
            ++data.intrinsics_update_seq;
            if (data.intrinsics_last_error == ESP_OK) {
                ++stream_calibration_revision;
                data.intrinsics_active = data.intrinsics_saved = command == SET_INTRINSICS;
                data.intrinsics = queued_intrinsics;
                data.calibrated = data.calibrating = data.startup_window_tracking = false;
                data.record_count = 0; data.elapsed_seconds = 0;
                data.calibration_seconds = data.calibration_window_seconds = 0;
                startup_window.clear(); attitude.resetState(); attitude_filter.clearPending();
                for (unsigned int i = 0; i < 3; ++i) data.position_m[i] = data.velocity_mps[i] = 0;
                data.state = "uncalibrated";
                ESP_LOGI(TAG, "Full intrinsic model %s; record cleared, explicit fixed-board calibration required", data.intrinsics_active ? "installed" : "disabled");
            }
        } else if (command == NAV_CALIBRATE) {
            if (timebase.ready()) {
                data.timebase_applied_scale = timebase.estimatedScale();
                attitude_filter.setTimeScale(data.timebase_applied_scale);
                data.timebase_applied = true;
                startup_window.setSamplesPerBlock(static_cast<unsigned int>(std::ceil(RATE/data.timebase_applied_scale)));
            }
            attitude.setRestBiasEstEnabled(true);
            data.calibrated = false;
            data.calibrating = true;
            data.startup_window_tracking = true;
            data.state = "calibrating";
            data.record_count = 0;
            data.calibration_seconds = data.calibration_window_seconds = 0;
            startup_window.clear();
            ESP_LOGI(TAG, "Calibration started: hold IMU fixed until recording starts; recent 30-31s window");
        } else if (command == NAV_ACCEL_CALIBRATE) {
            accel_capture = SixFaceCapture{};
            data.accel_calibrating = true;
            data.startup_window_tracking = false;
            data.calibrated = false;
            data.accel_face_mask = 0;
            data.accel_face_seconds = 0;
            data.accel_calibration_error = 0;
            data.record_count = 0;
            data.state = "accel_calibrating";
            ESP_LOGI(TAG, "Six-face calibration: hold each orientation fixed for 2s; axes detected automatically");
        } else if (command == NAV_RECORD) {
            const StartupStatistics current_calibration = startup_window.summary();
            if (!data.timebase_applied || !timebase.ready() || !data.startup_window_tracking || !startup_window.full() || !current_calibration.stable() ||
                !startup_gravity_alignment(current_calibration.mean_a, data.attitude_quaternion,
                                           data.initial_alignment_quaternion, data.gravity_mps2)) {
                data.calibrated = false;
                data.state = "uncalibrated";
                ESP_LOGW(TAG, "Record start rejected: a fresh fixed-board calibration is required");
            } else {
            publish_startup_calibration(data, current_calibration);
            std::memcpy(data.applied_gyro_bias_rps, data.gyro_bias_rps, sizeof(data.applied_gyro_bias_rps));
            std::memcpy(data.record_start_accel_mps2, data.accel_mps2, sizeof(data.record_start_accel_mps2));
            std::memcpy(data.record_start_gyro_rps, data.gyro_rps, sizeof(data.record_start_gyro_rps));
            vqf_real_t bias[3];
            for (unsigned int i = 0; i < 3; ++i) bias[i] = data.gyro_bias_rps[i];
            attitude.setBiasEstimate(bias, .0001f);
            ins.reset(data.initial_alignment_quaternion, data.gyro_bias_rps, data.gravity_mps2,
                      data.accel_mps2, data.gyro_rps);
            aided.reset(data.initial_alignment_quaternion, data.gyro_bias_rps, data.gravity_mps2,
                        data.accel_mps2, data.gyro_rps);
            tilt_aided.reset(data.attitude_quaternion, data.gyro_bias_rps, data.gravity_mps2,
                             data.accel_mps2, data.gyro_rps);
            /* VQF estimates the bias, but navigation integrates its own double
             * quaternion. Do not inherit float accumulation or subsequent
             * accQuat inclination corrections that can erase translation. */
            /* Continuous motion: never assume quiet gyro means zero rotation.
             * Inclination-based motion bias estimation remains active. */
            attitude.setRestBiasEstEnabled(false);
            data.startup_window_tracking = false;
            data.record_timebase_scale = data.timebase_applied_scale;
            if (data.intrinsics_active) std::memcpy(data.record_gyro_matrix, data.intrinsics.gyro_matrix, sizeof(data.record_gyro_matrix));
            else ImuIntrinsics::identity(data.record_gyro_matrix);
            record_start_us = data.sensor_time_us;
            data.record_count = 0;
            data.record_processing_us = 0;
            data.record_processing_count = 0;
            data.record_max_processing_us = 0;
            data.recording = true;
            data.state = "recording";
            data.elapsed_seconds = 0;
            ESP_LOGI(TAG, "60s inertial recording started: initial v=0 assumed; NO automatic ZUPT");
            }
        } else if (command == NAV_STOP) {
            data.calibrating = data.recording = false;
            data.accel_calibrating = false;
            data.startup_window_tracking = data.calibrated = false;
            data.state = data.record_count ? "stopped" : "uncalibrated";
        }
        uint16_t frames = 0;
        int err = inv_imu_get_frame_count(&s_imu, &frames);
        if (err || frames > 512) {
            invalidate_timebase();
            if (!err) err = INV_IMU_ERROR;
            ++data.spi_errors;
            data.driver_error = err ? err : INV_IMU_ERROR;
            data.recording = false;
            data.state = "fault";
            inv_imu_flush_fifo(&s_imu);
            have_timestamp = false;
        }
        data.fifo_high_water_frames = std::max(data.fifo_high_water_frames, frames);
        for (unsigned int index = 0; !err && index < std::min<unsigned int>(frames, 512); ++index) {
            uint64_t processing_start = esp_timer_get_time();
            const uint32_t count_before = data.record_count;
            if (index % 4 == 0) {
                s_cache_pos = s_cache_length = 0;
                size_t batch = std::min<unsigned int>(4, frames - index);
                err = spi_read(FIFO_DATA, s_fifo_cache, batch * 16);
                cache_read_host_us = esp_timer_get_time();
                if (err) { invalidate_timebase(); ++data.spi_errors; data.recording = false; data.state = "fault"; break; }
                s_cache_length = batch * 16;
            }
            inv_imu_fifo_data_t frame = {};
            err = inv_imu_get_fifo_frame(&s_imu, &frame);
            if (err) { invalidate_timebase(); ++data.spi_errors; data.driver_error = err; data.recording = false; data.state = "fault"; break; }
            if (!frame.header.bits.accel_bit || !frame.header.bits.gyro_bit || !frame.header.bits.timestamp_bit) {
                invalidate_timebase();
                ++data.invalid_frames;
                if (data.recording) { data.recording = false; data.state = "invalid_frame"; }
                continue;
            }
            uint16_t timestamp = frame.byte_16.timestamp;
            uint16_t dt_us = timestamp - last_timestamp; // modulo-65536 wrap is intentional
            last_timestamp = timestamp;
            if (!have_timestamp) { have_timestamp = true; continue; }
            bool valid = true, saturated = false;
            for (unsigned int axis = 0; axis < 3; ++axis) {
                int a = frame.byte_16.accel_data[axis], g = frame.byte_16.gyro_data[axis];
                valid &= a != INVALID_VALUE_FIFO && g != INVALID_VALUE_FIFO;
                saturated |= std::abs(a) >= 32112 || std::abs(g) >= 32112;
                data.raw_accel_mps2[axis] = a * (2.0 * 9.80665 / 32768);
                data.raw_gyro_rps[axis] = g * (250.0 * PI / (180 * 32768));
            }
            if (!valid) { invalidate_timebase(); ++data.invalid_frames; if (data.recording) { data.recording = false; data.state = "invalid_frame"; } continue; }
            if (data.intrinsics_active) {
                ImuIntrinsics::accel(data.intrinsics, data.raw_accel_mps2, data.accel_mps2);
                ImuIntrinsics::multiply(data.intrinsics.gyro_matrix, data.raw_gyro_rps, data.gyro_rps);
            } else {
                accel_model.apply(data.raw_accel_mps2, data.accel_mps2);
                std::memcpy(data.gyro_rps, data.raw_gyro_rps, sizeof(data.gyro_rps));
            }
            if (saturated) { ++data.saturation_events; if (data.recording) { data.recording = false; data.state = "saturated"; } }
            if (dt_us < 1000 || dt_us > 1500) {
                invalidate_timebase();
                ++data.timing_errors;
                if (data.recording) { data.recording = false; data.state = "timing_fault"; }
                startup_window.clear();
                if (data.startup_window_tracking) {
                    data.calibrated = false;
                    data.calibrating = true;
                    data.calibration_seconds = 0;
                }
                accel_capture.resetWindow();
                attitude_filter.clearPending();
                continue;
            }
            ++data.samples;
            data.dt_us = dt_us;
            data.sensor_time_us += dt_us;
            if (!data.temperature_high_resolution) data.temperature_c = 25.0f + frame.byte_16.temp_data / 2.0f;
            if (data.samples % 80 == 0) {
                inv_imu_sensor_data_t registers;
                if (inv_imu_get_register_data(&s_imu, &registers) == 0 && registers.temp_data != INVALID_VALUE_FIFO) {
                    data.temperature_c = 25.0f + registers.temp_data/128.0f;
                    data.temperature_high_resolution = true;
                } else ++data.temperature_read_errors;
            }
            last_good_host_us = esp_timer_get_time();
            last_sensor_read_host_us = cache_read_host_us;
            vqf_real_t gyr[3], acc[3], orientation[4];
            for (unsigned int i = 0; i < 3; ++i) { gyr[i] = data.gyro_rps[i]; acc[i] = data.accel_mps2[i]; }
            if (data.recording) {
                // Use the same causal estimate available to this VQF gyro step;
                // the current acceleration update may refine the next estimate.
                vqf_real_t estimated[3];
                attitude.getBiasEstimate(estimated);
                for (unsigned int i = 0; i < 3; ++i) data.applied_gyro_bias_rps[i] = estimated[i];
            }
            attitude_filter.update(gyr, acc);
            attitude.getQuat6D(orientation);
            double norm2 = 0;
            for (unsigned int i = 0; i < 4; ++i) norm2 += static_cast<double>(orientation[i]) * orientation[i];
            const double inverse_norm = 1.0 / std::sqrt(norm2);
            for (unsigned int i = 0; i < 4; ++i) data.attitude_quaternion[i] = orientation[i] * inverse_norm;
            data.imu_quiet = attitude.getRestDetected(); // quiet IMU is NOT proof of zero velocity
            if (data.samples % 16 == 0) {
                const double *q = data.attitude_quaternion;
                data.euler_deg[0] = std::atan2(2*(q[0]*q[1]+q[2]*q[3]), 1-2*(q[1]*q[1]+q[2]*q[2])) * 180 / PI;
                data.euler_deg[1] = std::asin(std::clamp(2*(q[0]*q[2]-q[3]*q[1]), -1.0, 1.0)) * 180 / PI;
                data.euler_deg[2] = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3])) * 180 / PI;
            }
            if (data.accel_calibrating) {
                if (accel_capture.add(data.raw_accel_mps2, data.gyro_rps, data.temperature_c)) {
                    data.accel_face_mask = accel_capture.mask;
                    ESP_LOGI(TAG, "Six-face pose %d accepted; mask=0x%02x", accel_capture.face, accel_capture.mask);
                    if (accel_capture.mask == 63) {
                        const bool solved = accel_capture.result.solve();
                        const esp_err_t saved = solved ? save_accel_calibration(accel_capture.result) : ESP_ERR_INVALID_ARG;
                        data.accel_calibration_error = saved;
                        data.accel_calibrating = false;
                        if (saved == ESP_OK) {
                            ++stream_calibration_revision;
                            accel_model = accel_capture.result;
                            data.accel_calibrated_saved = true;
                            publish_accel_calibration(data, accel_model);
                            attitude.resetState();
                            attitude_filter.clearPending();
                            data.state = "uncalibrated";
                            ESP_LOGI(TAG, "Accelerometer calibration saved; bias %.6f %.6f %.6f; scale %.8f %.8f %.8f; run stationary gyro calibration next", accel_model.bias[0], accel_model.bias[1], accel_model.bias[2], accel_model.scale[0], accel_model.scale[1], accel_model.scale[2]);
                        } else {
                            data.state = "accel_calibration_failed";
                            ESP_LOGW(TAG, "Six-face calibration rejected/save failed: %s", esp_err_to_name(saved));
                        }
                    }
                }
                data.accel_face_current = accel_capture.face;
                data.accel_face_seconds = accel_capture.count/static_cast<float>(RATE);
            }
            if (data.startup_window_tracking) {
                double a_norm = 0, g_norm = 0;
                for (unsigned int i = 0; i < 3; ++i) { a_norm += data.accel_mps2[i]*data.accel_mps2[i]; g_norm += data.gyro_rps[i]*data.gyro_rps[i]; }
                bool block_completed = false;
                if (std::fabs(std::sqrt(a_norm) - 9.80665) > .5 || std::sqrt(g_norm) > .01745 || saturated) {
                    startup_window.clear();
                    data.calibrated = false;
                    data.calibrating = true;
                    data.state = "calibrating";
                } else if (data.timebase_applied) block_completed = startup_window.add(data.accel_mps2, data.gyro_rps, data.temperature_c);
                data.calibration_seconds = std::min(30.0, startup_window.count()*data.timebase_applied_scale/RATE);
                if (block_completed && startup_window.full()) {
                    const StartupStatistics stats = startup_window.summary();
                    if (stats.stable()) {
                        const bool newly_ready = !data.calibrated;
                        publish_startup_calibration(data, stats);
                        vqf_real_t bias[3];
                        for (unsigned int i = 0; i < 3; ++i) bias[i] = data.gyro_bias_rps[i];
                        attitude.setBiasEstimate(bias, .0001f);
                        data.calibrated = true;
                        data.calibrating = false;
                        data.state = "ready";
                        if (newly_ready) ESP_LOGI(TAG, "30s calibration ready; keep fixed until start. Gravity %.8fm/s2; gyro %.8f,%.8f,%.8frad/s", data.gravity_mps2, data.gyro_bias_rps[0], data.gyro_bias_rps[1], data.gyro_bias_rps[2]);
                    } else {
                        startup_window.clear();
                        data.calibrated = false;
                        data.calibrating = true;
                        data.state = "calibrating";
                        data.calibration_seconds = 0;
                        ESP_LOGW(TAG, "Calibration motion/noise too large; restarting stationary window");
                    }
                }
            }
            uint32_t motion_epoch; bool motion_enabled;
            portENTER_CRITICAL(&s_lock);
            motion_epoch=s_motion_epoch; motion_enabled=s_motion_enabled;
            portEXIT_CRITICAL(&s_lock);
            if(motion_enabled && motion_epoch!=data.motion_epoch) {
                motion_ins.reset(data.attitude_quaternion,data.gyro_bias_rps,data.gravity_mps2,
                                 data.accel_mps2,data.gyro_rps);
                data.motion_epoch=motion_epoch;
            } else if(motion_enabled) {
                vqf_real_t estimated[3]; attitude.getBiasEstimate(estimated);
                double live_bias[3]={estimated[0],estimated[1],estimated[2]};
                motion_ins.update(data.accel_mps2,data.gyro_rps,live_bias,
                                  dt_us*1e-6*data.timebase_applied_scale);
            }
            if(!motion_enabled || stream_gap || saturated || data.calibrating || data.accel_calibrating)
                motion_ins.invalidate();
            data.motion_ins_valid=motion_enabled && motion_ins.valid;
            data.motion_window_ready=data.motion_ins_valid && motion_ins.window_ready;
            data.motion_mean_az=motion_ins.mean_az;
            data.motion_vz=motion_ins.ins.velocity[2];data.motion_z=motion_ins.ins.position[2];
            data.motion_elapsed_s=motion_ins.elapsed;
            if (data.recording) {
                const double integration_dt = dt_us * 1e-6 * data.record_timebase_scale;
                ins.update(data.accel_mps2, data.gyro_rps, integration_dt);
                aided.updateWithBias(data.accel_mps2, data.gyro_rps, data.applied_gyro_bias_rps, integration_dt);
                tilt_aided.updateOriented(data.accel_mps2, data.attitude_quaternion, integration_dt);
                data.elapsed_seconds = (data.sensor_time_us - record_start_us) * 1e-6 * data.record_timebase_scale;
                std::memcpy(data.ins_quaternion, aided.q, sizeof(aided.q));
                std::memcpy(data.position_m, aided.position, sizeof(aided.position));
                std::memcpy(data.velocity_mps, aided.velocity, sizeof(aided.velocity));
                std::memcpy(data.linear_accel_mps2, aided.acceleration, sizeof(aided.acceleration));
                std::memcpy(data.unaided_position_m, ins.position, sizeof(ins.position));
                std::memcpy(data.unaided_velocity_mps, ins.velocity, sizeof(ins.velocity));
                std::memcpy(data.tilt_aided_position_m, tilt_aided.position, sizeof(tilt_aided.position));
                std::memcpy(data.tilt_aided_velocity_mps, tilt_aided.velocity, sizeof(tilt_aided.velocity));
                if (data.record_count < CAPACITY) {
                    navigation_record_t &row = s_records[data.record_count++];
                    row.time_us = data.sensor_time_us - record_start_us;
                    row.dt_us = dt_us;
                    row.temperature = data.temperature_c;
                    for (unsigned int i = 0; i < 3; ++i) {
                        row.accel[i] = data.accel_mps2[i]; row.raw_gyro[i] = data.raw_gyro_rps[i];
                        row.raw_accel[i] = data.raw_accel_mps2[i];
                        row.applied_gyro_bias[i] = data.applied_gyro_bias_rps[i];
                        row.velocity[i] = data.velocity_mps[i]; row.position[i] = data.position_m[i];
                        row.unaided_position[i] = data.unaided_position_m[i];
                        row.tilt_aided_position[i] = data.tilt_aided_position_m[i];
                    }
                    for (unsigned int i = 0; i < 4; ++i) {
                        row.quaternion[i] = data.attitude_quaternion[i];
                        row.navigation_quaternion[i] = data.ins_quaternion[i];
                    }
                }
                if (data.elapsed_seconds >= 60 || data.record_count >= CAPACITY) {
                    data.recording = false;
                    data.state = "complete";
                    ESP_LOGI(TAG, "Recording finished; raw data frozen for CSV export");
                }
            }
            stream_frame(data, timebase, cache_read_host_us, saturated, stream_calibration_revision);
            stream_gap = false;
            uint32_t processing_us = esp_timer_get_time() - processing_start;
            data.max_processing_us = std::max(data.max_processing_us, processing_us);
            data.total_processing_us += processing_us;
            ++data.processing_count;
            if (data.record_count != count_before) {
                data.record_processing_us += processing_us;
                ++data.record_processing_count;
                data.record_max_processing_us = std::max(data.record_max_processing_us, processing_us);
            }
        }
        if (esp_timer_get_time() - last_good_host_us > 200000) {
            invalidate_timebase();
            data.sensor_ready = false;
            data.recording = false;
            data.state = "stale";
        } else data.sensor_ready = true;
        if (data.samples/RATE != last_stack_check) {
            // ESP-IDF reports this watermark in bytes, including the boot
            // selftests and infrequent VQF coefficient reinitialization.
            data.stack_min_free_bytes = uxTaskGetStackHighWaterMark(NULL);
            last_stack_check = data.samples/RATE;
        }
        if (data.samples && data.sensor_ready && timebase.observe(data.sensor_time_us, last_sensor_read_host_us, last_good_host_us)) {
            data.timebase_estimated_scale = timebase.estimatedScale();
            data.timebase_observed_hz = timebase.relativeRateHz();
            data.timebase_residual_rms_us = timebase.residualRmsUs();
            data.timebase_residual_max_us = timebase.residualMaxUs();
            data.timebase_window_s = timebase.windowSeconds();
            publish_timebase_trace(timebase, data);
        }
        data.timebase_ready = timebase.ready();
        // No motion assumption. Never change the applied scale in a mission.
        if (!data.timebase_applied && timebase.ready() && !data.recording && !data.accel_calibrating) {
            data.timebase_applied_scale = timebase.estimatedScale();
            attitude_filter.setTimeScale(data.timebase_applied_scale);
            data.timebase_applied = true;
            startup_window.setSamplesPerBlock(static_cast<unsigned int>(std::ceil(RATE/data.timebase_applied_scale)));
            data.calibration_seconds = data.calibration_window_seconds = 0;
            ESP_LOGI(TAG, "Relative timebase ready: %.6fHz, dt scale %.9f, RMS %.1fus", data.timebase_observed_hz, data.timebase_applied_scale, data.timebase_residual_rms_us);
        }
        if (!data.recording && !data.startup_window_tracking) data.calibrated = false;
        data.updated_ms = last_good_host_us / 1000;
        data.irq_count = s_irq_count;
        data.spi_transactions = s_spi_transactions;
        portENTER_CRITICAL(&s_lock);
        s_snapshot = data;
        s_command_in_progress = false;
        portEXIT_CRITICAL(&s_lock);
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    }
}

esp_err_t navigation_start(void)
{
    s_board_boot_id = esp_random();
    if (!s_board_boot_id) s_board_boot_id = 1;
    s_records = static_cast<navigation_record_t *>(heap_caps_calloc(CAPACITY, sizeof(navigation_record_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!s_records) return ESP_ERR_NO_MEM;
    s_stream = static_cast<navigation_frame_t *>(heap_caps_calloc(NAVIGATION_STREAM_CAPACITY, sizeof(navigation_frame_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    // Streaming is optional for existing navigation/OTA safety. The endpoint
    // reports unavailable if PSRAM is exhausted; never shrink saved recordings.
    if (!s_stream) ESP_LOGW(TAG, "Read-only IMU stream unavailable: PSRAM allocation failed");
    // ELF stack frames alone reached ~8 KiB along the startup-test path.
    // Keep SPI FIFO service and attitude processing independent of optical I2C.
    if (xTaskCreatePinnedToCore(navigation_task, "navigation", 12288, NULL, 6, NULL, 0) != pdPASS) return ESP_ERR_NO_MEM;
    return ESP_OK;
}
