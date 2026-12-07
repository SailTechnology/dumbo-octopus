#pragma once
#include "cJSON.h"
#include "control_command.h"
bool control_decode(const char *route,const cJSON *body,control_command_t *command);
