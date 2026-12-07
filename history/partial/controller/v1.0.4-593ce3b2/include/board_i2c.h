#pragma once
#include "driver/i2c_master.h"
#include <stdint.h>
#include <stddef.h>

/* Software arbitration expired; no transaction was submitted. */
#define BOARD_I2C_ERR_BUSY ((esp_err_t)0x7A01)

/* Called during sequential startup, after the temporary peripheral probe. */
esp_err_t board_i2c_init(void);
i2c_master_bus_handle_t board_i2c_bus(void);

typedef struct {
    uint32_t calls, lock_timeouts, transfer_timeouts, transfer_errors;
    uint32_t max_wait_us, max_transfer_us;
    uint8_t last_fault_address;
    int64_t last_fault_us;
    esp_err_t last_error;
    int fault_sda, fault_scl;
} board_i2c_snapshot_t;
void board_i2c_get(board_i2c_snapshot_t *out);
esp_err_t board_i2c_add_device(const i2c_device_config_t *config, i2c_master_dev_handle_t *out);
esp_err_t board_i2c_remove_device(i2c_master_dev_handle_t device, uint8_t address);
esp_err_t board_i2c_probe(uint8_t address, int timeout_ms);
esp_err_t board_i2c_transmit(i2c_master_dev_handle_t device, uint8_t address,
    const uint8_t *data, size_t length, int timeout_ms);
/* Two addressed writes separated by repeated START, with a single final STOP.
 * Normal addressed handle: IDF inserts the address on each START. */
esp_err_t board_i2c_transmit_pair(i2c_master_dev_handle_t device, uint8_t address,
    const uint8_t *first, size_t first_length, const uint8_t *second, size_t second_length,
    int timeout_ms);
esp_err_t board_i2c_transmit_receive(i2c_master_dev_handle_t device, uint8_t address,
    const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length, int timeout_ms);
