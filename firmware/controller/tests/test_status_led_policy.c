#include <string.h>
#include "status_led.h"
#include "status_led_policy.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    const movement_status_t modes[]={
        {0},{.enabled=true},{.enabled=true,.generator=true},
        {.enabled=true,.generator=true,.stabilize=true},
        {.enabled=true,.generator=true,.autonomous=true,.remaining_ms=10000},
        {.enabled=true,.generator=true,.autonomous=true,.remaining_ms=2000},
        {.enabled=true,.generator=true,.saturated=true},
        {.stop_reason="motion_complete"},{.stop_reason="manual_stop"},
        {.ota=true},{.fault=true,.ota=true},{.fault=true,.stop_reason="depth_safety_limit"}
    };
    const unsigned colors[][3]={{0,0,204},{102,0,204},{0,204,204},{0,204,0},
        {0,204,0},{204,204,0},{204,204,0},{204,204,204},{0,0,204},
        {204,204,204},{204,0,0},{204,0,0}};
    for(unsigned t=0;t<10000;t+=17){
        for(unsigned i=0;i<sizeof(modes)/sizeof(modes[0]);i++){
            status_indicator_t v=movement_indicator(&modes[i],t,204);
            for(unsigned c=0;c<3;c++)assert(v.rgb[c]==colors[i][c]);
        }
        for(unsigned i=0;i<4;i++){
            float cell=3.7f+i*.15f;
            status_indicator_t online=battery_indicator(true,true,cell,cell,t,204);
            status_indicator_t offline=battery_indicator(true,false,cell,cell,t,204);
            assert(!memcmp(online.rgb,offline.rgb,3));
            assert(online.rgb[0]||online.rgb[1]);
        }
        status_indicator_t unknown=battery_indicator(false,false,0,0,t,204);
        assert(unknown.rgb[0]==204&&unknown.rgb[1]==204&&!unknown.rgb[2]);
        for(ps_phase_t phase=PS_IDLE;phase<=PS_DIAGNOSTIC;phase++){
            status_indicator_t a=sample_indicator(phase,10000000,0,204);
            status_indicator_t b=sample_indicator(phase,1,t,204);
            assert(!memcmp(a.rgb,b.rgb,3));
        }
    }
    assert(!movement_fault_reason(NULL)&&!movement_fault_reason("fault_reset")&&!movement_fault_reason("motion_complete"));
    const char *faults[]={"motion_imu_stale","motion_tilt_limit","motion_timing_fault","motion_driver_error","motion_lease_expired","connection_timeout","battery_shutdown","motion_imu_busy","tilt_safety_limit","depth_safety_limit"};
    for(unsigned i=0;i<10;i++)assert(movement_fault_reason(faults[i]));
    puts("Status policy v3: steady movement/battery/sample colors across all phases; fault/OTA priority passed");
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
