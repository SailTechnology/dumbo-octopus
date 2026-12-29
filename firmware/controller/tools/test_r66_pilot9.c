/* Standalone C11 driver for test_r66_pilot9.py. */
#include "r66_pilot9_model.h"
#include <stdio.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)

static int check_inputs(void)
{
    const pilot9_gait_t seed = {1.1f, 42, 40, 0, 0, 0.8f, 1.2f, 1, 1};
    pilot9_gait_t g = seed;
    const float sentinel[4] = {11, 22, 33, 44};
    float result[4] = {11, 22, 33, 44};
    CHECK(!pilot9_inverse(0, 0, 0, 1, NULL));
    CHECK(!pilot9_forward(NULL, 1, result) && !pilot9_forward(&g, 1, NULL));
    CHECK(!pilot9_angles(NULL, 0, result) && !pilot9_angles(&g, 0, NULL));

    const float invalid[] = {NAN, INFINITY, -INFINITY};
    for (int i = 0; i < 3; ++i) {
        const float v = invalid[i];
        CHECK(!pilot9_inverse(v, 0, 0, 1, &g));
        CHECK(!pilot9_inverse(0, v, 0, 1, &g));
        CHECK(!pilot9_inverse(0, 0, v, 1, &g));
        CHECK(!pilot9_inverse(0, 0, 0, v, &g));
        CHECK(!pilot9_forward(&seed, v, result));
        CHECK(!pilot9_angles(&seed, v, result));
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        const float s = (float)sign;
        CHECK(!pilot9_inverse(s * nextafterf(280, INFINITY), 0, 0, 1, &g));
        CHECK(!pilot9_inverse(0, s * nextafterf(345, INFINITY), 0, 1, &g));
        CHECK(!pilot9_inverse(0, 0, s * nextafterf(34, INFINITY), 1, &g));
        CHECK(!pilot9_inverse(0, 0, 0, s * nextafterf(1, INFINITY), &g));
        CHECK(!pilot9_forward(&seed, s * nextafterf(1, INFINITY), result));
    }
    CHECK(memcmp(&seed, &g, sizeof g) == 0);
    float *fields[] = {&g.f, &g.a, &g.b, &g.c, &g.d, &g.r0, &g.rp, &g.l0, &g.lp};
    const float bad[] = {NAN, INFINITY, -INFINITY, 0, -1};
    for (int j = 0; j < 9; ++j) {
        for (int i = 0; i < (j < 5 ? 3 : 5); ++i) {
            g = seed;
            *fields[j] = bad[i];
            CHECK(!pilot9_forward(&g, 1, result) && !pilot9_angles(&g, 0, result));
        }
    }
    CHECK(memcmp(sentinel, result, sizeof result) == 0);

    /* Transition only: no intermediate wrist labels exist in pilot9.mjs.
     * For this fixed, unrotated gait each unclipped log gain is affine in s. */
    float prev = 0, folded[3], open[3];
    CHECK(pilot9_forward(&seed, -1, folded) && pilot9_forward(&seed, 1, open));
    for (int i = -2; i <= 2; ++i) {
        const float s = 0.5f * (float)i;
        CHECK(pilot9_inverse(80, -70, 6, s, &g));
        CHECK(i == -2 || g.a != prev);
        prev = g.a;
        CHECK(pilot9_angles(&g, 0.7f, result) && pilot9_forward(&g, s, result));
        CHECK(pilot9_forward(&seed, s, result));
        for (int j = 0; j < 3; ++j) {
            const float expected = folded[j] * powf(open[j] / folded[j], 0.5f * (s + 1.0f));
            CHECK(fabsf(result[j] - expected) < 0.0001f);
        }
    }
    return 0;
}

int main(void)
{
    const int line = check_inputs();
    if (line) {
        fprintf(stderr, "Input or transition check failed on line %d\n", line);
        return 1;
    }
    puts(PILOT9_SHA);
    int count;
    while (scanf("%d", &count) == 1) {
        float wrist, phase, v[9], wrench[3], angles[4];
        if ((count != 3 && count != 9) || scanf("%f%f", &wrist, &phase) != 2) return 2;
        for (int i = 0; i < count; ++i)
            if (scanf("%f", &v[i]) != 1) return 2;
        pilot9_gait_t g;
        if (count == 3) {
            if (!pilot9_inverse(v[0], v[1], v[2], wrist, &g)) return 3;
        } else {
            g = (pilot9_gait_t){v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]};
        }
        if (!pilot9_forward(&g, wrist, wrench) || !pilot9_angles(&g, phase, angles)) return 4;
        const float gait[] = {g.f, g.a, g.b, g.c, g.d, g.r0, g.rp, g.l0, g.lp};
        for (int i = 0; i < 9; ++i) printf("%.9g ", (double)gait[i]);
        for (int i = 0; i < 3; ++i) printf("%.9g ", (double)wrench[i]);
        for (int i = 0; i < 4; ++i) printf("%.9g%c", (double)angles[i], i == 3 ? '\n' : ' ');
    }
    return feof(stdin) ? 0 : 2;
}
