#pragma once
#include <cmath>
#include <cstring>

/* Local, Z-up frame. Initial yaw is arbitrary. Position is uncorrected inertial
 * dead reckoning, with no zero-velocity updates or acceleration deadband. */
class Strapdown {
public:
    double q[4] = {1, 0, 0, 0};
    double velocity[3] = {};
    double position[3] = {};
    double acceleration[3] = {};
    double bias[3] = {};
    double gravity = 9.80665;

    void reset(const double orientation[4], const double gyro_bias[3], double g,
               const double accel[3], const double gyro[3])
    {
        std::memcpy(q, orientation, sizeof(q));
        std::memcpy(bias, gyro_bias, sizeof(bias));
        for (unsigned int i = 0; i < 3; ++i) previous_corrected_gyro[i] = gyro[i] - bias[i];
        std::memset(position, 0, sizeof(position));
        std::memset(velocity, 0, sizeof(velocity));
        std::memset(acceleration, 0, sizeof(acceleration));
        gravity = g;
        rotate(q, accel, previous_nav_accel);
        previous_nav_accel[2] -= gravity;
    }

    void update(const double accel[3], const double gyro[3], double dt)
    {
        updateWithBias(accel, gyro, bias, dt);
    }

    void updateWithBias(const double accel[3], const double gyro[3], const double gyro_bias[3], double dt)
    {
        double rotation[3], before[3], after[3];
        double angle2 = 0;
        for (unsigned int i = 0; i < 3; ++i) {
            // Keep the bias applied at the previous endpoint. A new estimate
            // must not retroactively change that endpoint's angular rate.
            before[i] = previous_corrected_gyro[i];
            after[i] = gyro[i] - gyro_bias[i];
            bias[i] = gyro_bias[i];
        }
        /* Magnus/coning term for angular rate linear between sample endpoints. */
        for (unsigned int i = 0; i < 3; ++i) {
            const unsigned int j = (i + 1) % 3, k = (i + 2) % 3;
            rotation[i] = .5 * (before[i] + after[i]) * dt
                        + (before[j]*after[k] - before[k]*after[j]) * (dt*dt/12);
            angle2 += rotation[i] * rotation[i];
        }
        double step[4], factor;
        if (angle2 < .01) {
            /* Through angle^6: errors below 1e-15 for |angle| < 0.1 rad.
             * Avoid software double trigonometry at every IMU sample. */
            step[0] = 1 + angle2*(-.125 + angle2*(1.0/384 - angle2/46080));
            factor = .5 + angle2*(-1.0/48 + angle2*(1.0/3840 - angle2/645120));
        } else {
            const double angle = std::sqrt(angle2);
            step[0] = std::cos(angle*.5);
            factor = std::sin(angle*.5)/angle;
        }
        for (unsigned int i = 0; i < 3; ++i) step[i + 1] = factor * rotation[i];
        double next[4];
        multiply(q, step, next);
        double norm = std::sqrt(next[0]*next[0] + next[1]*next[1] + next[2]*next[2] + next[3]*next[3]);
        const double inverse_norm = 1.0/norm;
        for (double &value : next) value *= inverse_norm;
        updateOriented(accel, next, dt);
        std::memcpy(previous_corrected_gyro, after, sizeof(previous_corrected_gyro));
    }

    void updateOriented(const double accel[3], const double orientation[4], double dt)
    {
        /* Transform each endpoint before averaging. Averaging in body axes first
         * attenuates gravity during rotation and produces artificial acceleration. */
        rotate(orientation, accel, acceleration);
        acceleration[2] -= gravity;
        for (unsigned int i = 0; i < 3; ++i) {
            /* Exact velocity/position for acceleration linear over this interval. */
            position[i] += velocity[i] * dt + (previous_nav_accel[i]/3 + acceleration[i]/6)*dt*dt;
            velocity[i] += .5*(previous_nav_accel[i] + acceleration[i])*dt;
            previous_nav_accel[i] = acceleration[i];
        }
        std::memcpy(q, orientation, sizeof(q));
    }

public:
    static void multiply(const double a[4], const double b[4], double out[4])
    {
        out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
        out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
        out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
        out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    }
    static void rotate(const double q[4], const double v[3], double out[3])
    {
        const double t[] = {2*(q[2]*v[2]-q[3]*v[1]), 2*(q[3]*v[0]-q[1]*v[2]), 2*(q[1]*v[1]-q[2]*v[0])};
        out[0] = v[0] + q[0]*t[0] + q[2]*t[2] - q[3]*t[1];
        out[1] = v[1] + q[0]*t[1] + q[3]*t[0] - q[1]*t[2];
        out[2] = v[2] + q[0]*t[2] + q[1]*t[1] - q[2]*t[0];
    }
private:
    double previous_nav_accel[3] = {};
    double previous_corrected_gyro[3] = {};
};
