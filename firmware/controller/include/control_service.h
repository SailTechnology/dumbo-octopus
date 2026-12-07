#pragma once
#include "control_command.h"
#define CONTROL_QUEUE_CAPACITY 8
esp_err_t control_service_start(void);
esp_err_t control_service_submit(const control_command_t *command,control_receipt_t *receipt);
bool control_service_lookup(const char *command_id,control_receipt_t *receipt);
unsigned control_service_pending(void);
void control_service_step(void);
