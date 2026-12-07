#pragma once
#include "driver/i2c_master.h"

/* Called during sequential startup, after the temporary peripheral probe. */
esp_err_t board_i2c_init(void);
i2c_master_bus_handle_t board_i2c_bus(void);
