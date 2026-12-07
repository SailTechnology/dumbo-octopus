#pragma once
#include <cmath>
#include <cstring>
#include "navigation.h"

/* Coefficients use ESP32-relative seconds and a shared, upper-triangular
 * accelerometer gauge. Gyro bias is freshly estimated in that SAME frame:
 * M*w - mean(M*w_static) == M*(w - mean(w_static)). Never subtract it twice. */
namespace ImuIntrinsics {
inline void identity(double matrix[9]) {
    for (unsigned int i = 0; i < 9; ++i) matrix[i] = i%4 == 0 ? 1 : 0;
}

template<class T>
inline void multiply(const double matrix[9], const T raw[3], double result[3]) {
    const double x = raw[0], y = raw[1], z = raw[2];
    for (unsigned int i = 0; i < 3; ++i)
        result[i] = matrix[3*i]*x + matrix[3*i+1]*y + matrix[3*i+2]*z;
}

inline void accel(const navigation_intrinsics_t &m, const double raw[3], double result[3]) {
    const double centered[] = {raw[0]-m.accel_bias_mps2[0], raw[1]-m.accel_bias_mps2[1],
                               raw[2]-m.accel_bias_mps2[2]};
    multiply(m.accel_matrix, centered, result);
}

inline double determinant(const double m[9]) {
    return m[0]*(m[4]*m[8]-m[5]*m[7])-m[1]*(m[3]*m[8]-m[5]*m[6])+m[2]*(m[3]*m[7]-m[4]*m[6]);
}

inline bool valid(const navigation_intrinsics_t &m) {
    if (m.version != 1 || !std::isfinite(m.timebase_scale_at_calibration) ||
        m.timebase_scale_at_calibration < .95 || m.timebase_scale_at_calibration > 1.05 ||
        !std::isfinite(m.calibration_temperature_c) || m.calibration_temperature_c < -40 ||
        m.calibration_temperature_c > 85 || m.source_device_id[12] != 0) return false;
    for (unsigned int i = 0; i < 12; ++i)
        if (!((m.source_device_id[i] >= '0' && m.source_device_id[i] <= '9') ||
              (m.source_device_id[i] >= 'a' && m.source_device_id[i] <= 'f'))) return false;
    double gyro_distance2 = 0;
    for (unsigned int i = 0; i < 9; ++i) {
        const double a = m.accel_matrix[i], g = m.gyro_matrix[i];
        if (!std::isfinite(a) || !std::isfinite(g)) return false;
        if (i%4 == 0) {
            if (a < .95 || a > 1.05 || g < .9 || g > 1.1) return false;
        } else if (std::fabs(a) > .05 || std::fabs(g) > .1) return false;
        const double d = g-(i%4 == 0 ? 1 : 0); gyro_distance2 += d*d;
    }
    if (std::fabs(m.accel_matrix[3]) > 1e-12 || std::fabs(m.accel_matrix[6]) > 1e-12 ||
        std::fabs(m.accel_matrix[7]) > 1e-12 || gyro_distance2 > .04) return false;
    for (double b : m.accel_bias_mps2) if (!std::isfinite(b) || std::fabs(b) > .5) return false;
    const double det = determinant(m.gyro_matrix);
    return det > .7 && det < 1.4;
}

inline navigation_intrinsics_t example() {
    navigation_intrinsics_t m{};
    m.version = 1; m.timebase_scale_at_calibration = 1.008;
    m.calibration_temperature_c = 30;
    std::memcpy(m.source_device_id, "012345abcdef", 13);
    const double a[] = {1.01,.004,-.003,0,.99,.005,0,0,1.005};
    const double g[] = {1.012,.004,-.003,-.002,.987,.005,.006,-.004,1.018};
    std::memcpy(m.accel_matrix, a, sizeof(a)); std::memcpy(m.gyro_matrix, g, sizeof(g));
    m.accel_bias_mps2[0] = .08; m.accel_bias_mps2[1] = -.04; m.accel_bias_mps2[2] = .06;
    return m;
}

inline bool selftest() {
    navigation_intrinsics_t m = example();
    if (!valid(m)) return false;
    const double raw[] = {.18,-.24,9.86}; double corrected[3];
    accel(m, raw, corrected);
    const double expected[] = {.0708,-.149,9.849};
    for (unsigned int i = 0; i < 3; ++i) if (std::fabs(corrected[i]-expected[i]) > 1e-12) return false;
    const double w[] = {.3,-.4,.7}, b[] = {.002,-.001,.0007};
    double transformed[3], bias[3], direct[3];
    multiply(m.gyro_matrix, w, transformed); multiply(m.gyro_matrix, b, bias);
    const double centered[] = {w[0]-b[0], w[1]-b[1], w[2]-b[2]};
    multiply(m.gyro_matrix, centered, direct);
    for (unsigned int i = 0; i < 3; ++i)
        if (std::fabs(transformed[i]-bias[i]-direct[i]) > 1e-14) return false;
    // Export transforms logged raw float gyro with the record's frozen matrix.
    const float stored[] = {.3f,-.4f,.7f};
    multiply(m.gyro_matrix, stored, direct);
    const double scalar[] = {m.gyro_matrix[0]*stored[0]+m.gyro_matrix[1]*stored[1]+m.gyro_matrix[2]*stored[2],
        m.gyro_matrix[3]*stored[0]+m.gyro_matrix[4]*stored[1]+m.gyro_matrix[5]*stored[2],
        m.gyro_matrix[6]*stored[0]+m.gyro_matrix[7]*stored[1]+m.gyro_matrix[8]*stored[2]};
    for (unsigned int i = 0; i < 3; ++i) if (direct[i] != scalar[i]) return false;
    navigation_intrinsics_t bad = m; bad.gyro_matrix[0] = NAN;
    if (valid(bad)) return false;
    bad = m; bad.accel_matrix[3] = .001; if (valid(bad)) return false;
    bad = m; bad.gyro_matrix[8] = 0; if (valid(bad)) return false;
    bad = m; bad.accel_bias_mps2[0] = .6; if (valid(bad)) return false;
    bad = m; bad.timebase_scale_at_calibration = 0; if (valid(bad)) return false;
    bad = m; bad.source_device_id[12] = 'f'; if (valid(bad)) return false;
    return true;
}
}
