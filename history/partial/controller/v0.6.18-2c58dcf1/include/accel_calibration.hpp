#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

/* Six static orientations fit a diagonal ellipsoid. This uses gravity's norm,
 * so a face need not be exactly level. Cross-axis misalignment is not estimated. */
struct AccelCalibration {
    static constexpr double g = 9.80665;
    uint32_t magic = 0x41434331;
    uint32_t version = 1;
    double bias[3] = {};
    double scale[3] = {1, 1, 1};
    double poses[6][3] = {};
    double temperature = 0;

    bool valid() const {
        if (magic != 0x41434331 || version != 1 || !std::isfinite(temperature)) return false;
        for (unsigned int i = 0; i < 3; ++i)
            if (!std::isfinite(bias[i]) || std::fabs(bias[i]) > .5 ||
                !std::isfinite(scale[i]) || scale[i] < .95 || scale[i] > 1.05) return false;
        return true;
    }
    void apply(const double raw[3], double corrected[3]) const {
        for (unsigned int i = 0; i < 3; ++i) corrected[i] = (raw[i] - bias[i])*scale[i];
    }
    bool solve() {
        double matrix[6][7] = {};
        for (unsigned int face = 0; face < 6; ++face) {
            for (unsigned int axis = 0; axis < 3; ++axis) {
                const double value = poses[face][axis]/g;
                matrix[face][axis] = value*value;
                matrix[face][axis + 3] = value;
            }
            matrix[face][6] = 1;
        }
        for (unsigned int col = 0; col < 6; ++col) {
            unsigned int pivot = col;
            for (unsigned int row = col + 1; row < 6; ++row)
                if (std::fabs(matrix[row][col]) > std::fabs(matrix[pivot][col])) pivot = row;
            if (std::fabs(matrix[pivot][col]) < .1) return false;
            for (unsigned int j = 0; j < 7; ++j) std::swap(matrix[col][j], matrix[pivot][j]);
            const double divisor = matrix[col][col];
            for (unsigned int j = col; j < 7; ++j) matrix[col][j] /= divisor;
            for (unsigned int row = 0; row < 6; ++row) if (row != col) {
                const double multiple = matrix[row][col];
                for (unsigned int j = col; j < 7; ++j) matrix[row][j] -= multiple*matrix[col][j];
            }
        }
        double constant = 1;
        for (unsigned int i = 0; i < 3; ++i) {
            if (!(matrix[i][6] > 0)) return false;
            bias[i] = -g*matrix[i + 3][6]/(2*matrix[i][6]);
            constant += matrix[i][6]*bias[i]*bias[i]/(g*g);
        }
        for (unsigned int i = 0; i < 3; ++i) scale[i] = std::sqrt(matrix[i][6]/constant);
        return valid();
    }
};

class SixFaceCapture {
public:
    AccelCalibration result;
    uint8_t mask = 0;
    int face = -1;
    unsigned int count = 0;

    void resetWindow() { count = 0; std::memset(mean, 0, sizeof(mean)); std::memset(m2, 0, sizeof(m2)); }

    bool add(const double accel[3], const double gyro[3], double temperature) {
        unsigned int axis = 0;
        for (unsigned int i = 1; i < 3; ++i) if (std::fabs(accel[i]) > std::fabs(accel[axis])) axis = i;
        const int candidate = 2*axis + (accel[axis] < 0 ? 1 : 0);
        double norm2 = 0, rate2 = 0;
        for (unsigned int i = 0; i < 3; ++i) { norm2 += accel[i]*accel[i]; rate2 += gyro[i]*gyro[i]; }
        if (candidate != face) { resetWindow(); face = candidate; }
        if ((mask & (1 << face)) || std::fabs(accel[axis]) < 8.3 || norm2 < 8.8*8.8 ||
            norm2 > 10.8*10.8 || rate2 > .02*.02) { resetWindow(); return false; }
        ++count;
        for (unsigned int i = 0; i < 3; ++i) {
            const double delta = accel[i] - mean[i];
            mean[i] += delta/count;
            m2[i] += delta*(accel[i] - mean[i]);
        }
        if (count < 1600) return false;
        bool quiet = true;
        for (unsigned int i = 0; i < 3; ++i) quiet &= m2[i]/(count - 1) < .025*.025;
        if (quiet) {
            std::memcpy(result.poses[face], mean, sizeof(mean));
            result.temperature = temperature;
            mask |= 1 << face;
        }
        resetWindow();
        return quiet;
    }
private:
    double mean[3] = {}, m2[3] = {};
};

inline bool accel_calibration_selftest() {
    AccelCalibration model;
    const double bias[] = {.08, -.04, .06}, scale[] = {1.01, .99, 1.005};
    for (unsigned int face = 0; face < 6; ++face) {
        /* Deliberately tilted poses verify this is a norm fit, not a level-face assumption. */
        double truth[3] = {};
        const unsigned int axis = face/2;
        truth[axis] = (face%2 ? -1 : 1)*AccelCalibration::g*std::cos(.12);
        truth[(axis + 1)%3] = AccelCalibration::g*std::sin(.12);
        for (unsigned int i = 0; i < 3; ++i) model.poses[face][i] = truth[i]/scale[i] + bias[i];
    }
    if (!model.solve()) return false;
    for (unsigned int i = 0; i < 3; ++i)
        if (std::fabs(model.bias[i] - bias[i]) > 1e-9 || std::fabs(model.scale[i] - scale[i]) > 1e-9) return false;
    for (unsigned int face = 1; face < 6; ++face)
        std::memcpy(model.poses[face], model.poses[0], sizeof(model.poses[0]));
    return !model.solve();
}
