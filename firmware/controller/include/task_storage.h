#pragma once
/* Only plain, task-owned data. Never use for stacks, ISR/DMA buffers,
 * panic state, locks or objects accessed while the flash cache is off. */
#if defined(ESP_PLATFORM) && defined(BOARD_PROFILE_N8R8)
#include "esp_attr.h"
#if !CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY
#error "N8R8 pool profile needs the current sdkconfig.n8r8.defaults"
#endif
#define TASK_BUFFER EXT_RAM_BSS_ATTR
#else
#define TASK_BUFFER
#endif
