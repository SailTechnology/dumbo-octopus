#pragma once
#include "vqf.hpp"

/* Keep gyro propagation at the full sensor rate. Average specific force in the
 * gyro-inertial frame before the slower inclination/bias correction. */
class NavigationAttitude {
public:
    static constexpr unsigned int correction_divisor = 2;
    static constexpr unsigned int sample_rate = 800;
    VQF filter;

    explicit NavigationAttitude(double time_scale = 1) : filter(parameters(), time_scale/sample_rate,
                                  time_scale*correction_divisor/sample_rate) {}

    /* Only called outside a recording. Reinitialize rate-dependent filter
     * histories, preserving the current relative attitude and bias estimate.
     * A fresh explicit static window follows before any mission starts. */
    void setTimeScale(double time_scale) {
        vqf_real_t q[4], bias[3];
        filter.getQuat6D(q);
        const vqf_real_t sigma = filter.getBiasEstimate(bias);
        filter = VQF(parameters(), time_scale/sample_rate, time_scale*correction_divisor/sample_rate);
        VQFState state = filter.getState();
        for (unsigned int i = 0; i < 4; ++i) state.gyrQuat[i] = q[i];
        filter.setState(state);
        filter.setBiasEstimate(bias, sigma);
        clearPending();
    }

    void update(const vqf_real_t gyro[3], const vqf_real_t accel[3]) {
        filter.updateGyr(gyro);
        vqf_real_t q[4], inertial[3];
        filter.getQuat3D(q);
        VQF::quatRotate(q, accel, inertial);
        for (unsigned int i = 0; i < 3; ++i) sum[i] += inertial[i];
        if (++count == correction_divisor) {
            for (vqf_real_t &value : sum) value /= correction_divisor;
            vqf_real_t conjugate[] = {q[0], -q[1], -q[2], -q[3]}, averaged[3];
            VQF::quatRotate(conjugate, sum, averaged);
            filter.updateAcc(averaged);
            clearPending();
        }
    }

    void clearPending() { count = 0; for (vqf_real_t &value : sum) value = 0; }

private:
    static VQFParams parameters() {
        VQFParams params;
        /* No magnetometer is connected. Its unused detector otherwise runs a
         * software-double gyro filter even while automatic rest updates are off. */
        params.magDistRejectionEnabled = false;
        return params;
    }
    vqf_real_t sum[3] = {};
    unsigned int count = 0;
};
