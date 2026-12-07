#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    const char *state;
    bool onboard_driver_ready;
    bool external_driver_ready;
    uint32_t frames_sent;
    uint32_t transmit_errors;
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} status_led_snapshot_t;

esp_err_t status_led_start(void);
void status_led_network_changed(bool has_ip);
void status_led_get(status_led_snapshot_t *snapshot);

typedef enum {
    STATUS_LED_TEST_OFF = 0, STATUS_LED_TEST_LED1 = 1,
    STATUS_LED_TEST_LED2 = 2, STATUS_LED_TEST_BOTH = 3,
    STATUS_LED_TEST_RESTORE = 4
} status_led_test_mode_t;

#define STATUS_LED_TEST_MAX_PEAK 32
#define STATUS_LED_TEST_MAX_LEASE_MS 120000

typedef struct {
    bool active, driver_ready[2], emitted_on[2];
    status_led_test_mode_t mode;
    uint8_t peak;
    uint32_t command_id, output_command_id, updates[2], edges[2];
    uint32_t remaining_ms;
    int64_t phase_start_us, deadline_us, last_emit_us[2];
    const char *reason;
} status_led_test_snapshot_t;

/* Production timing policy also exercised by host tests. Zero phase means that
 * the LED owner has not yet applied the command. Frequencies are fixed IDs. */
static inline bool status_led_test_parameters_valid(status_led_test_mode_t mode,
                                                    unsigned peak, unsigned lease_ms)
{
    return mode >= STATUS_LED_TEST_OFF && mode <= STATUS_LED_TEST_BOTH &&
           peak >= 1 && peak <= STATUS_LED_TEST_MAX_PEAK &&
           lease_ms >= 1000 && lease_ms <= STATUS_LED_TEST_MAX_LEASE_MS;
}

static inline bool status_led_test_phase_on(status_led_test_mode_t mode,
                                           unsigned pixel, int64_t phase_start_us,
                                           int64_t now_us)
{
    if (pixel >= 2 || mode < STATUS_LED_TEST_OFF || mode > STATUS_LED_TEST_BOTH || phase_start_us <= 0 ||
        now_us < phase_start_us || !(mode & (1u << pixel))) return false;
    uint64_t elapsed = (uint64_t)(now_us - phase_start_us);
    unsigned frequency = pixel ? 7 : 3;
    /* Reduce to one second first: fixed integer-Hz IDs have no accumulated drift. */
    return (((elapsed % 1000000u) * (2u * frequency) / 1000000u) & 1u) == 0;
}

static inline bool status_led_test_lease_expired(int64_t deadline_us, int64_t now_us)
{
    return deadline_us <= 0 || now_us >= deadline_us;
}

esp_err_t status_led_test_command(status_led_test_mode_t mode, unsigned peak,
                                  unsigned lease_ms);
void status_led_test_get(status_led_test_snapshot_t *snapshot);
