#pragma once
#include <stdbool.h>
#include <stdint.h>

#define OPTICAL_POINTS_MAX 24
#define OPTICAL_CAL_VERSION 1
#define OPTICAL_MAPPING_ID 0x01000302u
#define OPTICAL_DARK_VALID 1u
#define OPTICAL_FLAT_VALID 2u
#define OPTICAL_ANGLE_VALID 4u

/* Physical optical face, pin 1 at lower right: C B / D A.
 * Values and coefficients are in PHYSICAL A,B,C,D order, never net-label order. */
extern const uint8_t optical_quadrant_channel[4];
typedef struct {
    uint32_t version, mapping, flags, hull_count;
    double dark[4], noise[4], gain[4];
    double tangent[2][3]; /* tan(axis angle) = c0 + c1*u + c2*v */
    double hull[OPTICAL_POINTS_MAX][2];
    double fit_rms_deg, fit_max_deg;
} optical_calibration_t;

typedef struct { double u, v, x_deg, y_deg; } optical_point_t;
typedef struct {
    double voltage[4], signal[4], sum, u, v, x_deg, y_deg, bearing[3];
    bool near_rail, light_valid, angle_valid;
} optical_measurement_t;

void optical_calibration_default(optical_calibration_t *cal);
bool optical_calibration_valid(const optical_calibration_t *cal);
void optical_measure(const optical_calibration_t *cal, const int32_t raw[4], optical_measurement_t *out);
/* Failed calibration leaves cal unchanged. mean/sd arrays are in A,B,C,D order. */
bool optical_calibrate_dark(optical_calibration_t *cal, const double mean[4], const double sd[4]);
bool optical_calibrate_flat(optical_calibration_t *cal, const double mean[4], const double sd[4]);
bool optical_calibrate_angles(optical_calibration_t *cal, const optical_point_t *points, unsigned count);
