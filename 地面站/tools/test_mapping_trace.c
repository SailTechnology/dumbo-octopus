/* Host-only roll, flap and PWM trace from the controller's actual 5 ms tick. */
#include <stdio.h>
#include "../../firmware/controller/include/motion_control.h"

static void vector(const float *a, unsigned n) {
    putchar('[');
    for (unsigned i = 0; i < n; i++) printf("%s%.9g", i ? "," : "", a[i]);
    putchar(']');
}

int main(void) {
    const uint8_t channels[] = {1, 0, 4, 3};
    const double pose[] = {1, 0, 0, 0}, gyro[] = {0, 0, 0};
    for (unsigned mode = 0; mode < 3; mode++) {
        motion_config_t c = motion_defaults();
        c.controller_id = 3;
        c.depth_hold = c.stabilize = true;
        c.forward_force_n = mode == 1 ? .12f : 0;
        c.yaw_rate_dps = mode == 2 ? 8 : 0;
        for (unsigned i = 0; i < 4; i++) {
            c.channel[i] = channels[i];
            c.direction[i] = mode == 2 && (i % 2) ? 1 : -1;
            c.trim_us[channels[i]] = mode == 2 ? 7.25f * (i + 1) : 0;
        }
        motion_snapshot_t s;
        motion_begin(&s, &c, 0, mode + 1);
        s.depth_valid = true;
        s.depth_m = s.depth_target_m = 1;
        for (unsigned k = 1; k <= 400; k++) {
            if (!motion_advance(&s, k * 5, true, pose, gyro)) return 1;
            printf("[%u,%u,%.9g,%.9g,", mode, k, s.ramp, s.phase_rad);
            vector(s.unified.q, UQ_COUNT);
            putchar(',');
            vector(s.unified.angles_deg, 4);
            putchar(',');
            vector(s.logical_us, 4);
            printf(",[");
            for (unsigned i = 0; i < 5; i++) printf("%s%ld", i ? "," : "", lroundf(s.output_us[i]));
            puts("]]");
        }
    }
}
