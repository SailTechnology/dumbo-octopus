#include <string.h>
#include "status_led.h"
#include "status_led_policy.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    status_indicator_t light=battery_indicator(true,4.1f,4.0f,0,102);
    assert(!strcmp(light.state,"battery_good") && light.rgb[1]==102);
    light=battery_indicator(true,4.1f,3.9f,0,102);
    assert(!strcmp(light.state,"battery_mid") && light.rgb[0]==102 && light.rgb[1]==51);
    light=battery_indicator(true,4.2f,3.8f,0,102);
    assert(!strcmp(light.state,"battery_low") && light.rgb[0]==102);
    light=battery_indicator(true,4.2f,3.8f,300,102);assert(!light.rgb[0]);
    light=battery_indicator(false,4.1f,4.1f,0,102);assert(!strcmp(light.state,"battery_unknown"));
    light=movement_indicator(false,false,false,false,false,0,1000,102);assert(light.rgb[2]==102);
    light=movement_indicator(false,false,true,true,false,0,0,102);assert(!strcmp(light.state,"fin_generator")&&light.rgb[1]&&light.rgb[2]);
    light=movement_indicator(false,false,true,true,true,0,0,102);assert(!strcmp(light.state,"attitude_assist")&&light.rgb[1]&&!light.rgb[2]);
    light=movement_indicator(true,true,true,true,true,0,0,102);assert(!strcmp(light.state,"motion_fault")&&light.rgb[0]&&!light.rgb[1]);
    puts("Battery and movement indicators: independent voltage bands, unknown sample, idle, generator, assist and fault priority passed");
    assert(status_led_test_parameters_valid(STATUS_LED_TEST_OFF, 1, 1000));
    assert(status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 32, 120000));
    assert(status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 0, 1000));
    assert(status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 255, 1000));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 256, 1000));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 2, 999));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 2, 120001));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_RESTORE, 2, 1000));
    assert(!status_led_test_parameters_valid((status_led_test_mode_t)-1, 2, 1000));
    assert(status_led_test_profile_parameters_valid(STATUS_LED_TEST_BOTH, 4, 1000, STATUS_LED_TEST_FAST));
    assert(status_led_test_profile_parameters_valid(STATUS_LED_TEST_BOTH, 0, 1000, STATUS_LED_TEST_FAST));
    assert(status_led_test_profile_parameters_valid(STATUS_LED_TEST_BOTH, 255, 1000, STATUS_LED_TEST_FAST));
    assert(!status_led_test_profile_parameters_valid(STATUS_LED_TEST_BOTH, 8, 1000, (status_led_test_profile_t)2));
    assert(status_led_test_frequency(STATUS_LED_TEST_SLOW, 0) == 3);
    assert(status_led_test_frequency(STATUS_LED_TEST_SLOW, 1) == 7);
    assert(status_led_test_frequency(STATUS_LED_TEST_FAST, 0) == 8);
    assert(status_led_test_frequency(STATUS_LED_TEST_FAST, 1) == 13);
    assert(status_led_test_frequency(STATUS_LED_TEST_FAST, 2) == 0);
    const int64_t start = 100000000000LL;
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 255, start, start) == 255);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 255, start, start+62500) == 0);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 0, start, start) == 0);
    assert(!status_led_test_phase_on(STATUS_LED_TEST_BOTH, 0, 0, start));
    assert(!status_led_test_phase_on(STATUS_LED_TEST_BOTH, 0, start, start - 1));
    assert(!status_led_test_phase_on(STATUS_LED_TEST_OFF, 0, start, start));
    assert(!status_led_test_phase_on(STATUS_LED_TEST_LED1, 1, start, start));
    assert(!status_led_test_phase_on(STATUS_LED_TEST_LED2, 0, start, start));
    assert(status_led_test_phase_on(STATUS_LED_TEST_LED1, 0, start, start));
    assert(status_led_test_phase_on(STATUS_LED_TEST_LED2, 1, start, start));
    assert(status_led_test_phase_on(STATUS_LED_TEST_BOTH, 0, start, start + 166666));
    assert(!status_led_test_phase_on(STATUS_LED_TEST_BOTH, 0, start, start + 166667));
    assert(status_led_test_phase_on(STATUS_LED_TEST_BOTH, 1, start, start + 71428));
    assert(!status_led_test_phase_on(STATUS_LED_TEST_BOTH, 1, start, start + 71429));
    for (unsigned pixel = 0; pixel < 2; ++pixel) {
        unsigned edges = 0, on_us = 0;
        bool previous = true;
        /* One full second: 50% duty and exactly 6/14 edges including wrap. */
        for (int64_t dt = 0; dt <= 1000000; ++dt) {
            bool on = status_led_test_phase_on(STATUS_LED_TEST_BOTH, pixel, start, start + dt);
            if (on != previous) ++edges;
            previous = on;
            if (dt < 1000000 && on) ++on_us;
        }
        assert(edges == (pixel ? 14u : 6u));
        assert(on_us >= 499995 && on_us <= 500005);
        /* Absolute timestamps may exceed 32-bit micros; phase stays repeatable. */
        for (int64_t dt = 0; dt < 1000000; dt += 12347)
            assert(status_led_test_phase_on(STATUS_LED_TEST_BOTH, pixel, start, start + dt) ==
                   status_led_test_phase_on(STATUS_LED_TEST_BOTH, pixel, start, start + dt + 119000000));
        /* Verify the actual integer-brightness waveform, not just its label.
         * At peak 8 the 3rd/5th/7th components must be small compared with the
         * fundamental; a square has 33/20/14 percent before analog filtering.
         * This checks generated levels only, not real LED PWM or optical gain. */
        double real[4] = {0}, imag[4] = {0}, sum = 0;
        unsigned frequency = status_led_test_frequency(STATUS_LED_TEST_FAST, pixel);
        const unsigned harmonics[] = {1, 3, 5, 7};
        for (unsigned n = 0; n < 1000; ++n) {
            int64_t now = start + (int64_t)n * 1000;
            unsigned value = status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, pixel, 8, start, now);
            assert(value <= 8);
            assert(value == status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH,
                                                  pixel, 8, start, now + 119000000));
            sum += value;
            for (unsigned h = 0; h < 4; ++h) {
                double phase = 6.2831853071795864769 * frequency * harmonics[h] * n / 1000;
                real[h] += value * cos(phase);
                imag[h] += value * sin(phase);
            }
        }
        assert(fabs(sum / 1000 - 4) < .1);
        double fundamental = hypot(real[0], imag[0]);
        assert(fundamental * 2 / 1000 > 3.5 && fundamental * 2 / 1000 < 4.5);
        for (unsigned h = 1; h < 4; ++h) assert(hypot(real[h], imag[h]) < .05 * fundamental);
    }
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 8, start, start) == 8);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 8, start, start + 31250) == 4);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 8, start, start + 62500) == 0);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_LED1, 1, 8, start, start) == 0);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_OFF, 0, 8, start, start) == 0);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 8, 0, start) == 0);
    assert(status_led_test_level(STATUS_LED_TEST_FAST, STATUS_LED_TEST_BOTH, 0, 8, start, start - 1) == 0);
    assert(!status_led_test_lease_expired(start + 1000000, start + 999999));
    assert(status_led_test_lease_expired(start + 1000000, start + 1000000));
    assert(status_led_test_lease_expired(0, start));
    puts("LED policy: legacy 3/7 Hz square, fast 8/13 Hz quantized cosine, amplitude/harmonics, bounds, long uptime and lease expiry passed");
    return 0;
}
