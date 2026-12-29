#ifndef R66_PILOT9_MODEL_H
#define R66_PILOT9_MODEL_H

#include <math.h>
#include <stdbool.h>
#include "r66_pilot9_weights.h"

/* 1.7.3 candidate, offline math only. Original pilot9_checks.json:
 * required 5/5, extended 31/31 (simulation, not validation of this C port).
 * force_validated=false, wet_release=false, allow_pwm=false.
 * pilot9.mjs SHA-256: 8d0b26475b33d27ff14c0327322229bf8086332fd59331b3e0bfeb2529385893
 * PILOT9_SHA is the SHA-256 of the full pilot9.json, not its payload hash. */
#define PILOT9_SHA "016f844238b2fe0c7b393323f39b26a0d0545ba19c63527aeda175a86af11a9d"

/* Hz, signed A and B/C/D in degrees, right/left phase rates at 0 and pi.
 * Wrist: +1 OPEN, -1 FOLDED_D120 proxy. Intermediate codes are for
 * transitions only, not measurements. On failure outputs stay untouched. */
typedef struct {float f,a,b,c,d,r0,rp,l0,lp;} pilot9_gait_t;

static inline bool pilot9_valid_gait(const pilot9_gait_t *g)
{
    return g && isfinite(g->f) && isfinite(g->a) && isfinite(g->b) &&
        isfinite(g->c) && isfinite(g->d) &&
        isfinite(g->r0) && g->r0 > 0.0f && isfinite(g->rp) && g->rp > 0.0f &&
        isfinite(g->l0) && g->l0 > 0.0f && isfinite(g->lp) && g->lp > 0.0f;
}

static inline float pilot9_sigmoid(float x)
{
    return 1.0f / (1.0f + expf(-x));
}

static inline float pilot9_dot(const float *row, const float *v, int n, float sum)
{
    for (int k = 0; k < n; ++k) sum += row[k] * v[k];
    return sum;
}

/* inverse9: research domain, not a claim of achievable force. */
static inline bool pilot9_inverse(float fx_mn,float fz_mn,float mz_mnm,float wrist,pilot9_gait_t *out)
{
    if (!out || !isfinite(fx_mn) || !isfinite(fz_mn) || !isfinite(mz_mnm) ||
        !isfinite(wrist) || fabsf(wrist) > 1.0f) return false;
    const float tx = fabsf(fx_mn), tz = fabsf(fz_mn), tm = fabsf(mz_mnm);
    if (tx > 280.0f || tz > 345.0f || tm > 34.0f) return false;

    /* Reuse a for inputs and the second hidden layer, z for layer 1 and logits. */
    float a[32], z[32];
    a[0] = sqrtf(tz / 100.0f + 0.01f);
    a[1] = asinhf(tx / 35.0f);
    a[2] = asinhf(tm / 4.0f);
    a[3] = wrist;
    for (int j = 0; j < 32; ++j)
        z[j] = tanhf(pilot9_dot(pilot9_w0[j], a, 4, pilot9_b0[j]));
    for (int j = 0; j < 32; ++j)
        a[j] = tanhf(pilot9_dot(pilot9_w1[j], z, 32, pilot9_b1[j]));
    for (int j = 0; j < 9; ++j)
        z[j] = pilot9_dot(pilot9_w2[j], a, 32, pilot9_b2[j]);

    const float active = 1.0f - expf(-(tx + tz + 8.0f * tm) / 1.5f);
    const float vertical = tanhf(fz_mn / 6.0f);
    const float u = fmaxf(0.0f, fminf(1.0f, (tx - PILOT9_KNEE_MN) /
                                              (PILOT9_ENDPOINT_MN - PILOT9_KNEE_MN)));
    const float fast = u * u * (3.0f - 2.0f * u);
    const float f = 0.2f + 1.3f * active * (fast + (1.0f - fast) * pilot9_sigmoid(z[0]));
    const float A = vertical * 44.8f * pilot9_sigmoid(z[1] + 1.0f);
    const float B = active * (31.0f + 9.0f * pilot9_sigmoid(z[2]));
    const float room = 46.75f - 0.75f * wrist - 0.15f - fabsf(A);
    const float fx_dir = tanhf(fx_mn / 45.0f), mz_dir = tanhf(mz_mnm / 2.0f);
    const float C = room * vertical * fx_dir * pilot9_sigmoid(z[3]);
    const float D = (room - fabsf(C)) * vertical * mz_dir * pilot9_sigmoid(z[4]);
    const float h = 0.23f + 0.32f * tanhf(z[5]);
    const float skew = 0.03f * tanhf(z[6]) * fx_dir * mz_dir;
    const float rate = 6.283185307179586f * f * fmaxf(1.0f, fmaxf(fabsf(A), B)) *
                       (1.0f + fabsf(h) + fabsf(skew));
    const float lim = fminf(1.15f, logf(870.0f / rate));
    const float X = fx_mn / (tz + 35.0f) * 2.5f * pilot9_sigmoid(z[7]);
    const float M = mz_mnm / (tz + 35.0f) * 25.0f * pilot9_sigmoid(z[8]);
    const float r = lim * tanhf((X + M) / lim), l = lim * tanhf((X - M) / lim);
    const pilot9_gait_t gait = {
        f, A, B, C, D,
        (1.0f + h + skew) * expf(-r), (1.0f + h + skew) * expf(r),
        (1.0f + h - skew) * expf(-l), (1.0f + h - skew) * expf(l)
    };
    if (!pilot9_valid_gait(&gait)) return false;
    *out = gait;
    return true;
}

/* forward9: static estimate from the supplied gait only. Fx, Fz (mN), Mz (mN m). */
static inline bool pilot9_forward(const pilot9_gait_t *g,float wrist,float out[3])
{
    if (!out || !pilot9_valid_gait(g) || !isfinite(wrist) || fabsf(wrist) > 1.0f)
        return false;
    const float r = 0.5f * logf(g->rp / g->r0), l = 0.5f * logf(g->lp / g->l0);
    const float x = 0.5f * (r + l), yaw = 0.5f * (r - l);
    const float h = (sqrtf(g->r0 * g->rp) + sqrtf(g->l0 * g->lp)) * 0.5f - 1.0f;
    if (!isfinite(x) || !isfinite(yaw) || !isfinite(h)) return false;
    const float terms[11] = {
        1.0f, wrist, fabsf(x), fabsf(yaw), fabsf(g->d) / 6.0f, h * 2.0f,
        (fabsf(g->a) - 42.25f) / 8.0f, (g->b - 40.0f) / 8.0f,
        (1.5f - g->f) * 0.5f * (1.0f + wrist), wrist * fabsf(x), x * x
    };
    const float fn = g->f / 1.5f, bn = g->b / 40.0f;
    const float scale = (fn * fn) * (bn * bn);
    float v[3] = {265.0f * x, 250.0f * g->a / 42.25f,
                  30.0f * yaw + 0.35f * g->d * g->a / 42.25f};
    for (int j = 0; j < 3; ++j) {
        float gain = 0.0f;
        for (int k = 0; k < 11; ++k) gain += terms[k] * pilot9_forward_coeff[k][j];
        v[j] = v[j] * scale * expf(fmaxf(-1.25f, fminf(gain, 0.65f)));
    }
    const float theta = g->c * 0.017453292519943295f;
    const float co = cosf(theta), si = sinf(theta);
    const float fx = v[0] * co + v[1] * si, fz = v[1] * co - v[0] * si;
    if (!isfinite(fx) || !isfinite(fz) || !isfinite(v[2])) return false;
    out[0] = fx;
    out[1] = fz;
    out[2] = v[2];
    return true;
}

static inline bool pilot9_side(const pilot9_gait_t *g, float phase, float sign,
                               float v0, float vp, float out[2])
{
    const float u = phase + 0.5f * (sqrtf(v0 * vp) - 1.0f) * sinf(2.0f * phase);
    const float ratio = sqrtf(v0 / vp);
    if (!isfinite(u) || !isfinite(ratio) || ratio <= 0.0f) return false;
    const float k = (ratio - 1.0f) / (ratio + 1.0f);
    const float p = u + 2.0f * atan2f(k * sinf(u), 1.0f - k * cosf(u));
    out[0] = g->d + sign * (g->c + g->a * cosf(p - 0.5235987755982989f));
    out[1] = sign * g->b * sinf(p);
    return isfinite(out[0]) && isfinite(out[1]);
}

/* angles9: phase in radians; right A/B then left A/B in degrees. */
static inline bool pilot9_angles(const pilot9_gait_t *g,float phase,float out[4])
{
    if (!out || !pilot9_valid_gait(g) || !isfinite(phase)) return false;
    float angles[4];
    if (!pilot9_side(g, phase, 1.0f, g->r0, g->rp, angles) ||
        !pilot9_side(g, phase, -1.0f, g->l0, g->lp, angles + 2)) return false;
    for (int j = 0; j < 4; ++j) out[j] = angles[j];
    return true;
}

#endif
