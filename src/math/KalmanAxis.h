#pragma once
// One axis of an inertial navigation filter: a Kalman filter of the place, the velocity and the accelerometer's offset
// along one world axis. Between fixes the measured acceleration carries it on (predict); each fix of the place and of
// the velocity pulls it as far as that fix is trusted against the estimate (correct) - the gain is the ratio of the two
// uncertainties, so a fix good to a centimetre (RTK) sets the place and one good to metres only nudges it. The offset is
// what the fixes say the accelerometer adds that is not motion (its bias, a tilt the attitude misses). A drone's three
// axes are three of these (sim/RobotDrone.cpp).
#include "math/Real.h"

namespace ke {

struct KalmanAxis {
    Real x[3] = {0, 0, 0}; // place m, velocity m/s, the accelerometer's offset m/s^2
    Real P[3][3] = {};     // their covariance
    bool started = false;

    // From a first fix: the place and velocity as measured, the offset unknown within offsetSigma.
    void start(Real place, Real velocity, Real placeSigma, Real velocitySigma, Real offsetSigma) {
        x[0] = place, x[1] = velocity, x[2] = 0;
        for (auto& row : P) row[0] = row[1] = row[2] = 0;
        P[0][0] = placeSigma * placeSigma, P[1][1] = velocitySigma * velocitySigma, P[2][2] = offsetSigma * offsetSigma;
        started = true;
    }

    // dt seconds under the measured acceleration a. accelNoise: the acceleration's white noise as the model sees it,
    // m/s^2 per sqrt(Hz) (the sensor's and what the attitude gets wrong); offsetWalk: the offset's random walk, m/s^2 per sqrt(s).
    void predict(Real a, Real dt, Real accelNoise, Real offsetWalk) {
        const Real u = a - x[2];
        x[0] += x[1] * dt + u * dt * dt / 2, x[1] += u * dt;
        const Real F[3][3] = {{1, dt, -dt * dt / 2}, {0, 1, -dt}, {0, 0, 1}};
        Real FP[3][3], next[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) next[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
        const Real q = accelNoise * accelNoise;
        next[0][0] += q * dt * dt * dt / 3, next[0][1] += q * dt * dt / 2, next[1][0] += q * dt * dt / 2, next[1][1] += q * dt;
        next[2][2] += offsetWalk * offsetWalk * dt;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) P[i][j] = (next[i][j] + next[j][i]) / 2;
    }

    // A fix of the place (row 0) or the velocity (row 1), good to sigma: the estimate moves by the gain times the surprise.
    void correct(int row, Real measured, Real sigma) {
        const Real s = P[row][row] + sigma * sigma, surprise = measured - x[row];
        Real k[3];
        for (int i = 0; i < 3; ++i) k[i] = P[i][row] / s;
        for (int i = 0; i < 3; ++i) x[i] += k[i] * surprise;
        Real r[3] = {P[row][0], P[row][1], P[row][2]};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) P[i][j] -= k[i] * r[j];
    }
};

} // namespace ke
