#include "status_led.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(status_led_test_parameters_valid(STATUS_LED_TEST_OFF, 1, 1000));
    assert(status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 32, 120000));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 0, 1000));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 33, 1000));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 2, 999));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_BOTH, 2, 120001));
    assert(!status_led_test_parameters_valid(STATUS_LED_TEST_RESTORE, 2, 1000));
    assert(!status_led_test_parameters_valid((status_led_test_mode_t)-1, 2, 1000));
    const int64_t start = 100000000000LL;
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
    }
    assert(!status_led_test_lease_expired(start + 1000000, start + 999999));
    assert(status_led_test_lease_expired(start + 1000000, start + 1000000));
    assert(status_led_test_lease_expired(0, start));
    puts("LED policy: parameter bounds, independent 3/7 Hz phases, 50% duty, long uptime, exact lease expiry passed");
    return 0;
}
