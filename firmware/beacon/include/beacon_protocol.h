#pragma once
#include <stddef.h>
#include "beacon_core.h"

/* Parse/validate without mutating either the current configuration or outputs. */
bool beacon_parse_command(const char *body, size_t length, const beacon_core_t *current,
                          beacon_command_t *command, const char **error);

bool beacon_parse_optical(const char *body, size_t length, const char *device_id, beacon_command_t *command, const char **error);
