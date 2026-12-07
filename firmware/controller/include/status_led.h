#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    const char *state;
    const char *battery_state;
    uint8_t onboard_rgb[3], external_rgb[3];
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

typedef enum {
    STATUS_LED_TEST_SLOW = 0, STATUS_LED_TEST_FAST = 1
} status_led_test_profile_t;

#define STATUS_LED_TEST_MAX_PEAK 255
#define STATUS_LED_TEST_FAST_MIN_PEAK 0
#define STATUS_LED_TEST_MAX_LEASE_MS 120000

typedef struct {
    bool active, driver_ready[2], emitted_on[2];
    status_led_test_mode_t mode;
    status_led_test_profile_t profile;
    uint8_t peak, emitted_green[2];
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
           peak <= STATUS_LED_TEST_MAX_PEAK &&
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

static inline bool status_led_test_profile_valid(status_led_test_profile_t profile)
{
    return profile == STATUS_LED_TEST_SLOW || profile == STATUS_LED_TEST_FAST;
}

static inline unsigned status_led_test_frequency(status_led_test_profile_t profile, unsigned pixel)
{
    if (pixel >= 2 || !status_led_test_profile_valid(profile)) return 0;
    return profile == STATUS_LED_TEST_FAST ? (pixel ? 13 : 8) : (pixel ? 7 : 3);
}

static inline bool status_led_test_profile_parameters_valid(status_led_test_mode_t mode,
    unsigned peak, unsigned lease_ms, status_led_test_profile_t profile)
{
    return status_led_test_profile_valid(profile) && status_led_test_parameters_valid(mode, peak, lease_ms);
}

/* Fast mode uses a quantized cosine envelope, 0..peak, rather than a square.
 * Square-wave odd harmonics can alias into the other optical ID at the current
 * 40-70 Hz per-quadrant rate. The 64-point Q15 table avoids run-time trig and
 * never accumulates phase error. PWM quantization and scheduler jitter remain
 * physical effects to verify; this is not an ideal analog sine generator. */
static inline uint8_t status_led_test_level(status_led_test_profile_t profile,
    status_led_test_mode_t mode, unsigned pixel, unsigned peak, int64_t phase_start_us, int64_t now_us)
{
    static const int16_t cosine[64] = {
        32767,32609,32137,31356,30273,28898,27245,25329,23170,20787,18204,15446,12539,9512,6393,3212,
        0,-3212,-6393,-9512,-12539,-15446,-18204,-20787,-23170,-25329,-27245,-28898,-30273,-31356,-32137,-32609,
        -32767,-32609,-32137,-31356,-30273,-28898,-27245,-25329,-23170,-20787,-18204,-15446,-12539,-9512,-6393,-3212,
        0,3212,6393,9512,12539,15446,18204,20787,23170,25329,27245,28898,30273,31356,32137,32609
    };
    unsigned frequency = status_led_test_frequency(profile, pixel);
    if (!frequency || mode < STATUS_LED_TEST_OFF || mode > STATUS_LED_TEST_BOTH ||
        !(mode & (1u << pixel)) || !peak || peak > STATUS_LED_TEST_MAX_PEAK ||
        phase_start_us <= 0 || now_us < phase_start_us) return 0;
    if (profile == STATUS_LED_TEST_SLOW)
        return status_led_test_phase_on(mode, pixel, phase_start_us, now_us) ? peak : 0;
    uint64_t elapsed = (uint64_t)(now_us - phase_start_us);
    unsigned phase = (unsigned)(((elapsed % 1000000u) * frequency) % 1000000u);
    unsigned index = (phase * 64u) / 1000000u;
    return (uint8_t)((peak * (unsigned)(32767 + cosine[index]) + 32767u) / 65534u);
}

static inline bool status_led_test_lease_expired(int64_t deadline_us, int64_t now_us)
{
    return deadline_us <= 0 || now_us >= deadline_us;
}

esp_err_t status_led_test_command(status_led_test_mode_t mode, unsigned peak,
                                  unsigned lease_ms);
esp_err_t status_led_test_command_profile(status_led_test_mode_t mode, unsigned peak,
    unsigned lease_ms, status_led_test_profile_t profile);
/* Refresh only a command owned by the caller, retaining its optical phase. */
esp_err_t status_led_test_refresh(uint32_t command_id, unsigned peak, unsigned lease_ms);
void status_led_test_get(status_led_test_snapshot_t *snapshot);
