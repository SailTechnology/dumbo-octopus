#include <inttypes.h>
#include <string.h>

#include "board_config.h"
#include "peripheral_probe.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* TDK DS-000577 rev 1.0, sections 10.5 and 17.79. */
#define ICM45686_WHO_AM_I 0x72
#define ICM45686_EXPECTED_ID 0xe9
/* TI INA3221 datasheet, Manufacturer ID and Die ID registers. */
#define INA3221_MANUFACTURER_REG 0xfe
#define INA3221_DIE_REG 0xff
#define INA3221_MANUFACTURER_ID 0x5449
#define INA3221_DIE_ID 0x3220

static const char *TAG = "peripheral";
static peripheral_probe_result_t s_result;
static portMUX_TYPE s_result_lock = portMUX_INITIALIZER_UNLOCKED;

void peripheral_probe_get(peripheral_probe_result_t *result)
{
    portENTER_CRITICAL(&s_result_lock);
    memcpy(result, &s_result, sizeof(*result));
    portEXIT_CRITICAL(&s_result_lock);
}

static void check_imu(peripheral_id_result_t *result)
{
    const spi_bus_config_t bus = {
        .mosi_io_num = BOARD_SPI_MOSI_GPIO,
        .miso_io_num = BOARD_SPI_MISO_GPIO,
        .sclk_io_num = BOARD_SPI_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16,
    };
    const spi_device_interface_config_t device = {
        .clock_speed_hz = 500000,
        .mode = 0,
        .spics_io_num = BOARD_IMU_CS_GPIO,
        .queue_size = 1,
    };
    result->error = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    if (result->error != ESP_OK) {
        return;
    }
    spi_device_handle_t handle;
    result->error = spi_bus_add_device(SPI2_HOST, &device, &handle);
    if (result->error == ESP_OK) {
        for (unsigned int i = 0; i < PERIPHERAL_ID_CHECK_COUNT; ++i) {
            spi_transaction_t transaction = {
                .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
                .length = 16,
                .tx_data = {ICM45686_WHO_AM_I | 0x80, 0},
            };
            esp_err_t err = spi_device_polling_transmit(handle, &transaction);
            ++result->reads_attempted;
            if (err == ESP_OK) {
                result->device_id = transaction.rx_data[1];
                result->matching_reads += result->device_id == ICM45686_EXPECTED_ID;
            } else {
                result->error = err;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        spi_bus_remove_device(handle);
    }
    spi_bus_free(SPI2_HOST);
    /* Keep the IMU deselected after the temporary SPI driver is released. */
    gpio_set_level(BOARD_IMU_CS_GPIO, 1);
    gpio_set_direction(BOARD_IMU_CS_GPIO, GPIO_MODE_OUTPUT);
}

static esp_err_t read_ina_id(i2c_master_dev_handle_t device, uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    esp_err_t err = i2c_master_transmit_receive(device, &reg, 1, data, sizeof(data), 50);
    if (err == ESP_OK) {
        *value = ((uint16_t)data[0] << 8) | data[1];
    }
    return err;
}

static void check_ina(i2c_master_bus_handle_t bus, uint8_t address, peripheral_id_result_t *result)
{
    if (!result->address_ack) {
        result->error = ESP_ERR_NOT_FOUND;
        return;
    }
    const i2c_device_config_t configuration = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t device;
    result->error = i2c_master_bus_add_device(bus, &configuration, &device);
    if (result->error != ESP_OK) {
        return;
    }
    for (unsigned int i = 0; i < PERIPHERAL_ID_CHECK_COUNT; ++i) {
        esp_err_t manufacturer_error = read_ina_id(device, INA3221_MANUFACTURER_REG, &result->manufacturer_id);
        esp_err_t die_error = read_ina_id(device, INA3221_DIE_REG, &result->device_id);
        ++result->reads_attempted;
        if (manufacturer_error == ESP_OK && die_error == ESP_OK) {
            result->matching_reads += result->manufacturer_id == INA3221_MANUFACTURER_ID && result->device_id == INA3221_DIE_ID;
        } else {
            result->error = manufacturer_error != ESP_OK ? manufacturer_error : die_error;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    i2c_master_bus_rm_device(device);
}

static void check_i2c(peripheral_probe_result_t *result)
{
    const i2c_master_bus_config_t configuration = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        /* The current PCB has external 4.7k pull-ups R24/R25 to 3V3. */
        .flags.enable_internal_pullup = false,
    };
    i2c_master_bus_handle_t bus;
    result->i2c_bus_error = i2c_new_master_bus(&configuration, &bus);
    if (result->i2c_bus_error != ESP_OK) {
        result->ina[0].error = result->ina[1].error = result->i2c_bus_error;
        return;
    }
    result->sda_idle = gpio_get_level(BOARD_I2C_SDA_GPIO);
    result->scl_idle = gpio_get_level(BOARD_I2C_SCL_GPIO);
    /* Address-only ACK probes, excluding reserved 7-bit addresses. */
    for (uint16_t address = 0x08; address <= 0x77; ++address) {
        esp_err_t err = i2c_master_probe(bus, address, 10);
        if (err == ESP_OK) {
            result->i2c_addresses[result->i2c_address_count++] = address;
            result->ina[0].address_ack |= address == BOARD_INA3221_0_ADDRESS;
            result->ina[1].address_ack |= address == BOARD_INA3221_1_ADDRESS;
            ESP_LOGI(TAG, "I2C ACK address=0x%02x", address);
        } else if (err != ESP_ERR_NOT_FOUND) {
            result->i2c_bus_error = err;
            ESP_LOGW(TAG, "I2C scan stopped at 0x%02x: %s", address, esp_err_to_name(err));
            break;
        }
    }
    if (result->i2c_bus_error == ESP_OK) {
        check_ina(bus, BOARD_INA3221_0_ADDRESS, &result->ina[0]);
        check_ina(bus, BOARD_INA3221_1_ADDRESS, &result->ina[1]);
    } else {
        result->ina[0].error = result->ina[1].error = result->i2c_bus_error;
    }
    i2c_del_master_bus(bus);
}

void peripheral_probe_run(void)
{
    peripheral_probe_result_t result = {0};
    result.sda_idle = result.scl_idle = -1;
    ESP_LOGI(TAG, "Read-only startup ID check; PWM remains disabled");
    check_imu(&result.imu);
    check_i2c(&result);
    result.checked_at_ms = esp_timer_get_time() / 1000;
    result.complete = true;
    ESP_LOGI(TAG, "ICM45686 WHO_AM_I=0x%02x expected=0xe9 matches=%u/%u error=%s",
             result.imu.device_id, result.imu.matching_reads, result.imu.reads_attempted,
             esp_err_to_name(result.imu.error));
    for (unsigned int i = 0; i < 2; ++i) {
        ESP_LOGI(TAG, "INA3221 0x%02x ACK=%u manufacturer=0x%04x die=0x%04x matches=%u/%u error=%s",
                 i == 0 ? BOARD_INA3221_0_ADDRESS : BOARD_INA3221_1_ADDRESS,
                 result.ina[i].address_ack, result.ina[i].manufacturer_id, result.ina[i].device_id,
                 result.ina[i].matching_reads, result.ina[i].reads_attempted,
                 esp_err_to_name(result.ina[i].error));
    }
    ESP_LOGI(TAG, "I2C idle SDA=%d SCL=%d discovered=%u bus_error=%s",
             result.sda_idle, result.scl_idle, result.i2c_address_count, esp_err_to_name(result.i2c_bus_error));
    portENTER_CRITICAL(&s_result_lock);
    memcpy(&s_result, &result, sizeof(result));
    portEXIT_CRITICAL(&s_result_lock);
}
