#pragma once
#include "driver/i2c_master.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Software arbitration expired; no transaction was submitted. */
#define BOARD_I2C_ERR_BUSY ((esp_err_t)0x7A01)

/* Called during sequential startup, after the temporary peripheral probe. */
esp_err_t board_i2c_init(void);
i2c_master_bus_handle_t board_i2c_bus(void);

typedef struct {
    uint32_t calls, lock_timeouts, transfer_timeouts, transfer_errors;
    uint32_t max_wait_us, max_transfer_us;
    uint32_t optical_direct_calls, optical_direct_errors, optical_direct_max_us;
    uint32_t optical_direct_last_fault_flags, optical_direct_hardware_timeouts, optical_direct_deadlines;
    uint32_t optical_direct_read_retries, optical_direct_last_command_done_mask;
    uint32_t optical_direct_irq_calls, optical_direct_irq_events, optical_direct_missed_irqs;
    uint32_t optical_chained_reads, optical_chained_starts;
    uint64_t optical_direct_blocked_us;
    uint64_t optical_direct_total_us;
    esp_err_t optical_direct_init_error;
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
/* ESP32-S3 I2C0, 400 kHz, using the same lock and physical bus as the IDF driver. */
bool board_i2c_optical_direct_available(void);
esp_err_t board_i2c_optical_irq_wait(bool enabled);
esp_err_t board_i2c_direct_read(uint8_t address, uint8_t command, uint8_t *data, uint8_t size);
esp_err_t board_i2c_optical_direct_start(uint8_t address, uint8_t mux);
/* Observed hardware completion, before task wake-up/return overhead. */
esp_err_t board_i2c_direct_read_timed(uint8_t address, uint8_t command,
    uint8_t *data, uint8_t size, int64_t *completed_us);
esp_err_t board_i2c_optical_direct_start_timed(uint8_t address, uint8_t mux, int64_t *completed_us);

typedef struct {
    uint8_t data[4]; /* Hardware conversion counter followed by signed 24-bit data. */
    bool start_submitted;
    int64_t read_us, started_us;
} board_i2c_eye_visit_t;
/* Switch MUX and start only when RDATA completed with the expected next counter. */
esp_err_t board_i2c_optical_visit(uint8_t address, uint8_t previous_counter,
    uint8_t next_mux, board_i2c_eye_visit_t *result);
