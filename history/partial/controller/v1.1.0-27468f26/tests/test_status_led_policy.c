#include <string.h>
#include "status_led.h"
#include "status_led_policy.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    status_indicator_t light=battery_indicator(true,true,4.1f,4.0f,0,102);
    assert(!strcmp(light.state,"battery_good") && light.rgb[1]==102);
    light=battery_indicator(true,true,4.1f,3.9f,0,102);
    assert(!strcmp(light.state,"battery_mid") && light.rgb[0]==102 && light.rgb[1]==51);
    light=battery_indicator(true,true,4.2f,3.8f,0,102);
    assert(!strcmp(light.state,"battery_low") && light.rgb[0]==102);
    light=battery_indicator(true,true,4.2f,3.8f,300,102);assert(light.rgb[0]==102);
    for(unsigned i=0;i<3;i++){float v=3.8f+i*.15f;
        light=battery_indicator(true,false,v,v,750,102);assert(!light.rgb[0]&&!light.rgb[1]);
        light=battery_indicator(true,false,v,v,250,102);assert(light.rgb[0]||light.rgb[1]);
    }
    light=battery_indicator(false,true,4.1f,4.1f,0,102);assert(!strcmp(light.state,"battery_unknown"));
    movement_status_t m={0};
    light=movement_indicator(&m,1000,102);assert(!strcmp(light.state,"idle")&&light.rgb[2]==102);
    light=movement_indicator(&m,0,102);assert(light.rgb[2]==2);
    m.enabled=true;light=movement_indicator(&m,0,102);
    assert(!strcmp(light.state,"servo_manual")&&light.rgb[0]==51&&light.rgb[2]==102);
    m.generator=true;m.remaining_ms=15000;
    light=movement_indicator(&m,0,102);assert(!strcmp(light.state,"fin_generator")&&light.rgb[1]==102&&light.rgb[2]==102);
    m.phase_rad=4;light=movement_indicator(&m,0,102);assert(light.rgb[1]==20&&light.rgb[2]==20);
    m.stabilize=true;unsigned single_on=0,double_on=0,ending_on=0;
    for(unsigned ms=0;ms<2000;ms++) {
        m.autonomous=false;light=movement_indicator(&m,ms,102);
        assert(!strcmp(light.state,"attitude_assist")&&!light.rgb[0]&&!light.rgb[2]);
        single_on+=light.rgb[1]>0;
        m.autonomous=true;light=movement_indicator(&m,ms,102);
        assert(!strcmp(light.state,"autonomous_stabilize")&&!light.rgb[0]&&!light.rgb[2]);
        double_on+=light.rgb[1]>0;
        m.remaining_ms=3000;light=movement_indicator(&m,ms,102);
        assert(!strcmp(light.state,"motion_finishing")&&light.rgb[0]==light.rgb[1]&&!light.rgb[2]);
        ending_on+=light.rgb[0]>0;m.remaining_ms=15000;
    }
    assert(single_on==400&&double_on==600&&ending_on==600);
    m.autonomous=false;light=movement_indicator(&m,350,102);assert(!light.rgb[1]);
    m.autonomous=true;light=movement_indicator(&m,350,102);assert(light.rgb[1]==102);
    m.saturated=true;light=movement_indicator(&m,0,102);
    assert(!strcmp(light.state,"motion_limited")&&light.rgb[0]==102&&light.rgb[1]==102);
    m.remaining_ms=3000;light=movement_indicator(&m,0,102);assert(!strcmp(light.state,"motion_finishing"));
    m.ota=true;light=movement_indicator(&m,0,102);assert(!strcmp(light.state,"updating")&&light.rgb[2]==102);
    m.fault=true;light=movement_indicator(&m,0,102);assert(!strcmp(light.state,"motion_fault")&&light.rgb[0]==102&&!light.rgb[1]&&!light.rgb[2]);
    m=(movement_status_t){.stop_reason="motion_complete"};
    light=movement_indicator(&m,0,102);assert(!strcmp(light.state,"motion_complete")&&light.rgb[0]==102&&light.rgb[1]==102&&light.rgb[2]==102);
    light=movement_indicator(&m,500,102);assert(!light.rgb[0]&&!light.rgb[1]&&!light.rgb[2]);
    light=movement_indicator(&m,1900,102);assert(!light.rgb[0]);
    light=movement_indicator(&m,2000,102);assert(light.rgb[0]==102);
    const char *stops[]={"manual","manual_stop","motion_manual_stop","manual_group_stop"};
    for(unsigned i=0;i<4;i++){m.stop_reason=stops[i];light=movement_indicator(&m,700,102);assert(!strcmp(light.state,"motion_stopped")&&light.rgb[2]==102&&!light.rgb[0]&&!light.rgb[1]);}
    assert(!movement_fault_reason(NULL)&&!movement_fault_reason("fault_reset")&&!movement_fault_reason("motion_complete"));
    const char *faults[]={"motion_imu_stale","motion_tilt_limit","motion_timing_fault","motion_driver_error","motion_lease_expired","connection_timeout","battery_shutdown","motion_imu_busy"};
    for(unsigned i=0;i<8;i++)assert(movement_fault_reason(faults[i]));
    m.stop_reason="fault_reset";light=movement_indicator(&m,0,102);assert(!strcmp(light.state,"idle"));
    puts("Movement policy v2: independent battery, modes, single/double cadence, last 3s, output limit, persistent end/manual stop and fault/OTA priority passed");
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
