#pragma once
#include "beacon_core.h"
#include "esp_err.h"

typedef struct {
    beacon_core_t core;
    uint32_t applied_command_id, completed_command_id, gpio_high_mask, interrupt_count;
    beacon_result_t last_result;
    bool locked;
} beacon_snapshot_t;

esp_err_t beacon_control_init(void);
esp_err_t beacon_control_command(beacon_command_t *cmd, beacon_result_t *result);
void beacon_control_snapshot(beacon_snapshot_t *snapshot);
void beacon_control_stop(beacon_stop_t reason);
void beacon_control_lock(bool locked);
void beacon_control_wifi_disconnected(void);
void beacon_control_wifi_connected(void);
bool beacon_control_healthy(void);
