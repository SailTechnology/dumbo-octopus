#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "optical_link_wire.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define BEACON_IRAM IRAM_ATTR
#else
#define BEACON_IRAM
#endif

#define BEACON_CHANNELS 10
#define BEACON_TICK_US 500U
#define BEACON_PHASE_SCALE 1000000000U
#define BEACON_MAX_GAP_US 2000U
#define BEACON_MAX_LEASE_MS 3600000U
#define BEACON_GPIO_MASK 0x00003ff0U

typedef struct {
    uint32_t frequency_millihz; /* 1000..100000: 1..100 Hz */
    uint16_t duty_permille;    /* 50..500: 5..50 percent ON */
    bool enabled;
} beacon_channel_t;

typedef enum { BEACON_OFF, BEACON_CONFIGURE, BEACON_START, BEACON_IDENTIFY, BEACON_OPT_START, BEACON_OPT_UPDATE, BEACON_OPT_STOP } beacon_action_t;
typedef enum {
    BEACON_OK, BEACON_INVALID, BEACON_RUNNING, BEACON_NO_CHANNELS,
    BEACON_TIMING_FAULT, BEACON_LOCKED
} beacon_result_t;
typedef enum {
    BEACON_STOP_BOOT, BEACON_STOP_COMMAND, BEACON_STOP_LEASE,
    BEACON_STOP_WIFI, BEACON_STOP_OTA, BEACON_STOP_TIMING
} beacon_stop_t;

typedef struct {
    beacon_action_t action;
    uint32_t command_id, lease_ms;
    uint8_t identify_channel; /* zero based */
    beacon_channel_t channels[BEACON_CHANNELS];
    uint16_t bitrate, source_ms16, x_mm, y_mm, expiry_ms;
    uint8_t optical_channel, crc_bits;
    bool optical_test, offline;
} beacon_command_t;

typedef struct {
    beacon_channel_t channels[BEACON_CHANNELS];
    uint32_t phase[BEACON_CHANNELS];
    uint64_t phase_start_us[BEACON_CHANNELS];
    uint64_t now_us, previous_us, run_deadline_us, identify_deadline_us;
    uint64_t identify_start_us;
    uint32_t identify_phase, timing_faults;
    uint16_t light_mask;
    uint8_t identify_channel;
    bool running, identifying, timing_fault;
    beacon_stop_t last_stop;
    bool optical_active, optical_test, optical_offline, optical_frame, optical_valid, optical_pending;
    uint8_t optical_channel, optical_seq, optical_bit, optical_crc_bits, optical_frame_bytes, optical_frame_data[OL_FRAME_BYTES];
    uint16_t optical_bitrate, optical_expiry_ms, optical_source_ms, optical_x, optical_y;
    uint16_t optical_pending_source, optical_pending_x, optical_pending_y;
    uint32_t optical_period_ms, optical_bit_period_us, optical_sent;
    uint64_t optical_next_us, optical_bit_us, optical_updated_us, optical_pending_us;
} beacon_core_t;

void beacon_core_init(beacon_core_t *core);
beacon_result_t beacon_validate_channels(const beacon_channel_t channels[BEACON_CHANNELS]);
void beacon_core_tick(beacon_core_t *core, uint64_t now_us);
beacon_result_t beacon_core_apply(beacon_core_t *core, const beacon_command_t *cmd);
void beacon_core_stop(beacon_core_t *core, beacon_stop_t reason);
void beacon_core_wifi_disconnected(beacon_core_t *core);
uint32_t beacon_gpio_high_mask(uint16_t light_mask);
const char *beacon_result_name(beacon_result_t result);
const char *beacon_stop_name(beacon_stop_t reason);
