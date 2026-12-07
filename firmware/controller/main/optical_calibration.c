#include "optical_calibration.h"
#include "ads122c04_protocol.h"
#include <math.h>
#include <string.h>

const uint8_t optical_quadrant_channel[4] = {1, 0, 3, 2};
static const double radians = 0.017453292519943295;

void optical_calibration_default(optical_calibration_t *c)
{
    memset(c, 0, sizeof(*c));
    c->version = OPTICAL_CAL_VERSION;
    c->mapping = OPTICAL_MAPPING_ID;
    for (int i = 0; i < 4; ++i) c->gain[i] = 1;
}

bool optical_calibration_valid(const optical_calibration_t *c)
{
    if (c->version != OPTICAL_CAL_VERSION || c->mapping != OPTICAL_MAPPING_ID ||
        (c->flags & ~7u) || c->hull_count > OPTICAL_POINTS_MAX) return false;
    if ((c->flags & OPTICAL_FLAT_VALID) && !(c->flags & OPTICAL_DARK_VALID)) return false;
    if ((c->flags & OPTICAL_ANGLE_VALID) && (!(c->flags & OPTICAL_DARK_VALID) || c->hull_count < 3)) return false;
    for (int i = 0; i < 4; ++i) {
        if (!isfinite(c->dark[i]) || !isfinite(c->noise[i]) || !isfinite(c->gain[i]) ||
            c->noise[i] < 0 || c->noise[i] > .005 || c->gain[i] < .25 || c->gain[i] > 4) return false;
        if ((c->flags & OPTICAL_DARK_VALID) && (c->dark[i] < .2 || c->dark[i] > 2.6)) return false;
    }
    for (int a = 0; a < 2; ++a) for (int i = 0; i < 3; ++i)
        if (!isfinite(c->tangent[a][i]) || fabs(c->tangent[a][i]) > 50) return false;
    for (unsigned i = 0; i < c->hull_count; ++i) for (int a = 0; a < 2; ++a)
        if (!isfinite(c->hull[i][a]) || fabs(c->hull[i][a]) > 1.001) return false;
    if (!isfinite(c->fit_rms_deg) || !isfinite(c->fit_max_deg) ||
        c->fit_rms_deg < 0 || c->fit_rms_deg > 2 || c->fit_max_deg < 0 || c->fit_max_deg > 4) return false;
    if (c->flags & OPTICAL_ANGLE_VALID) {
        double area = 0;
        for (unsigned i = 0; i < c->hull_count; ++i) {
            unsigned j = (i + 1) % c->hull_count;
            area += c->hull[i][0]*c->hull[j][1] - c->hull[j][0]*c->hull[i][1];
        }
        if (area < .01) return false;
    }
    return true;
}

static double cross(const double *a, const double *b, const double *p)
{
    return (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0]);
}

void optical_measure(const optical_calibration_t *c, const int32_t raw[4], optical_measurement_t *m)
{
    memset(m, 0, sizeof(*m));
    double noise2 = 0;
    bool negative = false;
    for (int q = 0; q < 4; ++q) {
        m->voltage[q] = ads122_nominal_volts(raw[optical_quadrant_channel[q]]);
        m->near_rail |= m->voltage[q] < .05 || m->voltage[q] > 2.75;
        /* Reverse-biased PD injects current into the inverting node: Vdark-Vlit. */
        m->signal[q] = (c->dark[q] - m->voltage[q]) * c->gain[q];
        double noise = c->noise[q] * c->gain[q];
        noise2 += noise*noise;
        negative |= m->signal[q] < -fmax(.005, 6*noise);
        m->sum += fmax(0, m->signal[q]);
    }
    m->light_valid = (c->flags & OPTICAL_DARK_VALID) && !m->near_rail && !negative &&
                     m->sum > fmax(.02, 10*sqrt(noise2));
    if (!m->light_valid) return;
    double a = fmax(0, m->signal[0]), b = fmax(0, m->signal[1]);
    double cc = fmax(0, m->signal[2]), d = fmax(0, m->signal[3]);
    m->u = (a+b-cc-d)/m->sum;
    m->v = (b+cc-a-d)/m->sum;
    if (!(c->flags & OPTICAL_ANGLE_VALID)) return;
    const double p[2] = {m->u, m->v};
    for (unsigned i = 0; i < c->hull_count; ++i)
        if (cross(c->hull[i], c->hull[(i+1)%c->hull_count], p) < -1e-8) return;
    double t[2];
    for (int k = 0; k < 2; ++k) t[k] = c->tangent[k][0] + c->tangent[k][1]*m->u + c->tangent[k][2]*m->v;
    m->x_deg = atan(t[0])/radians; m->y_deg = atan(t[1])/radians;
    double norm = sqrt(t[0]*t[0] + t[1]*t[1] + 1);
    m->bearing[0] = t[0]/norm; m->bearing[1] = t[1]/norm; m->bearing[2] = 1/norm;
    m->angle_valid = true;
}

bool optical_calibrate_dark(optical_calibration_t *c, const double mean[4], const double sd[4])
{
    for (int q = 0; q < 4; ++q)
        if (!isfinite(mean[q]) || !isfinite(sd[q]) || mean[q] < .2 || mean[q] > 2.6 || sd[q] < 0 || sd[q] > .005) return false;
    /* New offsets invalidate gains and direction fit built on the old offsets. */
    optical_calibration_default(c);
    memcpy(c->dark, mean, sizeof(c->dark)); memcpy(c->noise, sd, sizeof(c->noise));
    c->flags = OPTICAL_DARK_VALID;
    return true;
}

bool optical_calibrate_flat(optical_calibration_t *c, const double mean[4], const double sd[4])
{
    if (!(c->flags & OPTICAL_DARK_VALID)) return false;
    double delta[4], average = 0, gains[4];
    for (int q = 0; q < 4; ++q) {
        delta[q] = c->dark[q] - mean[q];
        if (!isfinite(mean[q]) || !isfinite(sd[q]) || mean[q] < .05 || mean[q] > 2.75 ||
            delta[q] < fmax(.01, 8*c->noise[q]) || sd[q] < 0 || sd[q] > fmax(.005, .05*delta[q])) return false;
        average += delta[q]/4;
    }
    for (int q = 0; q < 4; ++q) {
        gains[q] = average/delta[q];
        if (gains[q] < .25 || gains[q] > 4) return false;
    }
    memcpy(c->gain, gains, sizeof(gains));
    c->flags = OPTICAL_DARK_VALID | OPTICAL_FLAT_VALID;
    c->hull_count = 0; memset(c->tangent, 0, sizeof(c->tangent));
    c->fit_rms_deg = c->fit_max_deg = 0;
    return true;
}

bool optical_calibrate_angles(optical_calibration_t *c, const optical_point_t *p, unsigned count)
{
    if (!(c->flags & OPTICAL_DARK_VALID) || count < 5 || count > OPTICAL_POINTS_MAX) return false;
    double aug[3][5] = {{0}}, sorted[OPTICAL_POINTS_MAX][2];
    for (unsigned n = 0; n < count; ++n) {
        if (!isfinite(p[n].u) || !isfinite(p[n].v) || fabs(p[n].u) > 1 || fabs(p[n].v) > 1 ||
            !isfinite(p[n].x_deg) || !isfinite(p[n].y_deg) || fabs(p[n].x_deg) > 60 || fabs(p[n].y_deg) > 60) return false;
        double f[3] = {1, p[n].u, p[n].v};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) aug[i][j] += f[i]*f[j];
            aug[i][3] += f[i]*tan(p[n].x_deg*radians);
            aug[i][4] += f[i]*tan(p[n].y_deg*radians);
        }
        sorted[n][0] = p[n].u; sorted[n][1] = p[n].v;
    }
    for (int k = 0; k < 3; ++k) {
        int pivot = k;
        for (int i = k+1; i < 3; ++i) if (fabs(aug[i][k]) > fabs(aug[pivot][k])) pivot = i;
        if (fabs(aug[pivot][k]) < count*1e-4) return false;
        for (int j = k; j < 5; ++j) { double t=aug[k][j]; aug[k][j]=aug[pivot][j]; aug[pivot][j]=t; }
        double divisor = aug[k][k];
        for (int j = k; j < 5; ++j) aug[k][j] /= divisor;
        for (int i = 0; i < 3; ++i) if (i != k) {
            double factor = aug[i][k];
            for (int j = k; j < 5; ++j) aug[i][j] -= factor*aug[k][j];
        }
    }
    optical_calibration_t candidate = *c;
    for (int a = 0; a < 2; ++a) for (int k = 0; k < 3; ++k) candidate.tangent[a][k] = aug[k][a+3];
    double error2 = 0, max_error = 0;
    for (unsigned i = 0; i < count; ++i) {
        double ex = atan(aug[0][3]+aug[1][3]*p[i].u+aug[2][3]*p[i].v)/radians-p[i].x_deg;
        double ey = atan(aug[0][4]+aug[1][4]*p[i].u+aug[2][4]*p[i].v)/radians-p[i].y_deg;
        double e = hypot(ex, ey); error2 += e*e; max_error = fmax(max_error,e);
    }
    candidate.fit_rms_deg = sqrt(error2/count); candidate.fit_max_deg = max_error;
    /* Convex hull bounds the usable interpolation region; no silent extrapolation. */
    for (unsigned i = 1; i < count; ++i) for (unsigned j = i; j > 0; --j) {
        if (sorted[j][0] > sorted[j-1][0] || (sorted[j][0] == sorted[j-1][0] && sorted[j][1] >= sorted[j-1][1])) break;
        for (int a=0; a<2; ++a) { double t=sorted[j][a]; sorted[j][a]=sorted[j-1][a]; sorted[j-1][a]=t; }
    }
    double hull[2*OPTICAL_POINTS_MAX][2]; unsigned n = 0;
    for (unsigned i = 0; i < count; ++i) {
        while (n >= 2 && cross(hull[n-2], hull[n-1], sorted[i]) <= 1e-10) --n;
        memcpy(hull[n++], sorted[i], sizeof(hull[0]));
    }
    unsigned lower = n+1;
    for (int i = (int)count-2; i >= 0; --i) {
        while (n >= lower && cross(hull[n-2], hull[n-1], sorted[i]) <= 1e-10) --n;
        memcpy(hull[n++], sorted[i], sizeof(hull[0]));
    }
    candidate.hull_count = n-1;
    if (candidate.hull_count > OPTICAL_POINTS_MAX) return false;
    memcpy(candidate.hull, hull, candidate.hull_count*sizeof(hull[0]));
    candidate.flags |= OPTICAL_ANGLE_VALID;
    if (!optical_calibration_valid(&candidate)) return false;
    *c = candidate;
    return true;
}
