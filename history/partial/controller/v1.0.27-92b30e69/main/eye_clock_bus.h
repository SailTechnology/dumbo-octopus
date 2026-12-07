#pragma once
#include "eye_clock.h"

/* I2C0 is reserved while the clock is running. The regular mutex serializes
 * entry. Only these bounded FIFO operations run from the timer and bus ISRs. */
esp_err_t eye_clock_bus_claim(void);
void eye_clock_bus_release(bool reset);
void eye_clock_bus_read(uint8_t address, uint8_t command, uint8_t size);
void eye_clock_bus_start(uint8_t address, uint8_t mux);
void eye_clock_bus_done(esp_err_t error, const uint8_t data[4], unsigned size,
    int64_t completed_us, uint32_t flags);
