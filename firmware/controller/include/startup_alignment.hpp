#pragma once
#include <cmath>
#include "strapdown.hpp"

struct StartupStatistics {
    unsigned int count = 0;
    double mean_a[3] = {}, mean_g[3] = {}, m2_a[3] = {}, m2_g[3] = {};
    double temperature = 0;

    void add(const double a[3], const double g[3], double temp) {
        ++count;
        for (unsigned int i = 0; i < 3; ++i) {
            const double da = a[i] - mean_a[i], dg = g[i] - mean_g[i];
            mean_a[i] += da/count;
            mean_g[i] += dg/count;
            m2_a[i] += da*(a[i] - mean_a[i]);
            m2_g[i] += dg*(g[i] - mean_g[i]);
        }
        temperature += (temp - temperature)/count;
    }

    void merge(const StartupStatistics &other) {
        if (!other.count) return;
        if (!count) { *this = other; return; }
        const unsigned int total = count + other.count;
        const double weight = double(other.count)/total;
        const double cross_weight = double(count)*other.count/total;
        for (unsigned int i = 0; i < 3; ++i) {
            const double da = other.mean_a[i] - mean_a[i];
            const double dg = other.mean_g[i] - mean_g[i];
            m2_a[i] += other.m2_a[i] + da*da*cross_weight;
            m2_g[i] += other.m2_g[i] + dg*dg*cross_weight;
            mean_a[i] += da*weight;
            mean_g[i] += dg*weight;
        }
        temperature += (other.temperature - temperature)*weight;
        count = total;
    }

    bool stable() const {
        if (count < 2) return false;
        for (unsigned int i = 0; i < 3; ++i) {
            if (!std::isfinite(mean_a[i]) || !std::isfinite(mean_g[i]) ||
                m2_a[i]/(count - 1) >= .06*.06 ||
                m2_g[i]/(count - 1) >= .004*.004) return false;
        }
        return true;
    }
};

/* Only collect after an explicit request to hold the board fixed, and stop at
 * record start. One-second blocks retain a recent 30--31 s window in ~3.5 KiB,
 * rather than keeping thousands of raw samples or shortening the calibration. */
template<unsigned int SamplesPerBlock, unsigned int Blocks>
class StartupWindow {
public:
    void clear() { next = filled = 0; partial = {}; }
    void setSamplesPerBlock(unsigned int samples) { clear(); samples_per_block = samples ? samples : SamplesPerBlock; }
    bool add(const double a[3], const double g[3], double temp) {
        partial.add(a, g, temp);
        if (partial.count < samples_per_block) return false;
        completed[next] = partial;
        next = (next + 1)%Blocks;
        if (filled < Blocks) ++filled;
        partial = {};
        return true;
    }
    bool full() const { return filled == Blocks; }
    unsigned int count() const { return filled*samples_per_block + partial.count; }
    StartupStatistics summary() const {
        StartupStatistics result;
        for (unsigned int i = 0; i < filled; ++i)
            result.merge(completed[(filled == Blocks ? next + i : i)%Blocks]);
        result.merge(partial);
        return result;
    }
private:
    StartupStatistics completed[Blocks], partial;
    unsigned int next = 0, filled = 0;
    unsigned int samples_per_block = SamplesPerBlock;
};

/* Align the SAME static accelerometer mean used for the gravity magnitude.
 * The subsequent moving samples do not change this alignment. Keep the
 * existing relative heading; it is not an absolute north reference. */
inline bool startup_gravity_alignment(const double mean[3], const double heading_reference[4],
                                      double orientation[4], double &gravity) {
    gravity = std::sqrt(mean[0]*mean[0] + mean[1]*mean[1] + mean[2]*mean[2]);
    if (!std::isfinite(gravity) || gravity < 9 || gravity > 10.5) return false;
    double tilt[4] = {gravity + mean[2], mean[1], -mean[0], 0};
    double norm2 = 0;
    for (double value : tilt) norm2 += value*value;
    if (norm2 < 1e-20) { tilt[0] = 0; tilt[1] = 1; tilt[2] = tilt[3] = 0; }
    else { const double scale = 1/std::sqrt(norm2); for (double &value : tilt) value *= scale; }
    const auto yaw = [](const double q[4]) {
        return std::atan2(2*(q[0]*q[3] + q[1]*q[2]), 1 - 2*(q[2]*q[2] + q[3]*q[3]));
    };
    const double half_delta = .5*(yaw(heading_reference) - yaw(tilt));
    const double heading[4] = {std::cos(half_delta), 0, 0, std::sin(half_delta)};
    Strapdown::multiply(heading, tilt, orientation);
    return true;
}

inline bool startup_alignment_selftest() {
    StartupWindow<4, 3> window;
    StartupStatistics direct;
    const double g[] = {.002, -.001, .0005};
    for (unsigned int i = 0; i < 19; ++i) {
        const double a[] = {.001*i, -.002*i, 9.8 + .0005*i};
        window.add(a, g, 30 + .01*i);
        if (i >= 4) direct.add(a, g, 30 + .01*i);
    }
    const StartupStatistics sum = window.summary();
    if (!window.full() || sum.count != 15 || sum.count != direct.count) return false;
    for (unsigned int i = 0; i < 3; ++i) {
        if (std::fabs(sum.mean_a[i] - direct.mean_a[i]) > 1e-12 ||
            std::fabs(sum.m2_a[i] - direct.m2_a[i]) > 1e-12 ||
            std::fabs(sum.mean_g[i] - direct.mean_g[i]) > 1e-12) return false;
    }
    if (std::fabs(sum.temperature - direct.temperature) > 1e-12 || !sum.stable()) return false;
    window.clear();
    if (window.full() || window.summary().count || window.count()) return false;
    window.setSamplesPerBlock(5);
    for (unsigned int i = 0; i < 14; ++i) window.add(direct.mean_a, g, 30);
    if (window.full() || window.count() != 14) return false;
    window.add(direct.mean_a, g, 30);
    if (!window.full() || window.count() != 15 || window.summary().count != 15) return false;
    const double reference[] = {.8660254037844386, 0, 0, .5};
    const double poses[][3] = {{.15, -.24, 9.81}, {0, 0, -9.81}, {9.81, 0, 0}, {0, -9.81, 0}};
    for (const auto &pose : poses) {
        double q[4], gravity, aligned[3];
        if (!startup_gravity_alignment(pose, reference, q, gravity)) return false;
        Strapdown::rotate(q, pose, aligned);
        if (std::fabs(aligned[0]) > 1e-10 || std::fabs(aligned[1]) > 1e-10 ||
            std::fabs(aligned[2] - gravity) > 1e-10) return false;
    }
    return true;
}
