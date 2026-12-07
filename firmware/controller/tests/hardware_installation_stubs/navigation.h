#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct {bool recording,calibrating,accel_calibrating;} navigation_snapshot_t;
void navigation_get(navigation_snapshot_t *);
void navigation_device_id(char *);
uint32_t navigation_board_boot_id(void);
