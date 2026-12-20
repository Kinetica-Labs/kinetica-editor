#pragma once
// One axis of an inertial navigation filter: a Kalman filter of the place, the velocity, the accelerometer's offset along
// one world axis, a barometer's offset (up) and the GNSS place's error. Between fixes the measured acceleration carries it on (predict); each
// fix of the place, of the velocity or of the barometer's height pulls it as far as that fix is trusted against the
// estimate (correct) - the gain is the ratio of the two uncertainties, so a fix good to a centimetre (RTK) sets the place
// and one good to metres only nudges it. The accelerometer's offset is what the fixes say it adds that is not motion (its
// bias, a tilt the attitude misses); the barometer's is its unit's error, metres of height it reads too high - steady, so
// the barometer gives the height's changes and the GNSS, slowly, where that height is. The GNSS place's error is a state
// too, as its datasheet makes it - a wander settled at its sigma, forgetting over its correlation time: a fix that jumps
// where the velocity (its own, white) and the acceleration say nothing moved is that error, not motion. A drone's three
// axes are three of these (sim/RobotDrone.cpp).
#include "math/ElementaryFunctions.h"
#include "math/Real.h"

namespace ke {

struct KalmanAxis {
    static constexpr int N = 5;
    enum Row { Place, Velocity, Offset, BaroOffset, GnssError };
    Real x[N] = {0, 0, 0, 0, 0}; // place m, velocity m/s, the accelerometer's offset m/s^2, a barometer's and the GNSS's errors m
    Real P[N][N] = {};        // their covariance
    bool started = false, baro = false;

    // From a first fix: the place and velocity as measured - the place off by the GNSS's error, unknown within its sigma
    // (the two together are the fix) - the accelerometer's offset unknown within offsetSigma.
    void start(Real place, Real velocity, Real placeSigma, Real velocitySigma, Real offsetSigma) {
        for (Real& v : x) v = 0;
        for (auto& row : P)
            for (Real& p : row) p = 0;
        x[Place] = place, x[Velocity] = velocity;
        P[Place][Place] = P[GnssError][GnssError] = placeSigma * placeSigma, P[Place][GnssError] = P[GnssError][Place] = -placeSigma * placeSigma;
        P[Place][Place] += kFixSigma * kFixSigma;
        P[Velocity][Velocity] = velocitySigma * velocitySigma, P[Offset][Offset] = offsetSigma * offsetSigma;
        started = true, baro = false;
    }

    // dt seconds under the measured acceleration a. accelNoise: the acceleration's white noise as the model sees it,
    // m/s^2 per sqrt(Hz) (the sensor's and what the attitude gets wrong); offsetWalk: the offset's random walk, m/s^2 per
    // sqrt(s); the GNSS error's sigma (m) and correlation time (s), as its datasheet gives them.
    void predict(Real a, Real dt, Real accelNoise, Real offsetWalk, Real gnssSigma, Real gnssCorrelation) {
        const Real u = a - x[Offset], forget = Real(ke::exp(-double(dt / gnssCorrelation)));
        x[Place] += x[Velocity] * dt + u * dt * dt / 2, x[Velocity] += u * dt, x[GnssError] *= forget;
        Real F[N][N] = {{1, dt, -dt * dt / 2, 0, 0}, {0, 1, -dt, 0, 0}, {0, 0, 1, 0, 0}, {0, 0, 0, 1, 0}, {0, 0, 0, 0, forget}}, FP[N][N], next[N][N];
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j) {
                FP[i][j] = 0;
                for (int k = 0; k < N; ++k) FP[i][j] += F[i][k] * P[k][j];
            }
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j) {
                next[i][j] = 0;
                for (int k = 0; k < N; ++k) next[i][j] += FP[i][k] * F[j][k];
            }
        const Real q = accelNoise * accelNoise;
        next[Place][Place] += q * dt * dt * dt / 3, next[Place][Velocity] += q * dt * dt / 2, next[Velocity][Place] += q * dt * dt / 2;
        next[Velocity][Velocity] += q * dt, next[Offset][Offset] += offsetWalk * offsetWalk * dt;
        next[GnssError][GnssError] += gnssSigma * gnssSigma * (1 - forget * forget);
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j) P[i][j] = (next[i][j] + next[j][i]) / 2;
    }

    // A GNSS fix: its place - the place plus the GNSS's error - and its velocity, white, good to velocitySigma.
    void correctPosition(Real place) {
        const Real atPlace[N] = {1, 0, 0, 0, 1};
        correct(atPlace, place, kFixSigma);
    }

    void correctFix(Real place, Real velocity, Real velocitySigma) {
        const Real atVelocity[N] = {0, 1, 0, 0, 0};
        correctPosition(place);
        correct(atVelocity, velocity, velocitySigma);
    }

    // A barometer's height, good to sigma between samples, its unit's offset within offsetSigma: the first sets that offset.
    void correctBaro(Real height, Real sigma, Real offsetSigma) {
        if (!baro) {
            x[BaroOffset] = height - x[Place];
            for (int i = 0; i < N; ++i) P[i][BaroOffset] = P[BaroOffset][i] = 0;
            P[BaroOffset][BaroOffset] = offsetSigma * offsetSigma, baro = true;
            return;
        }
        const Real h[N] = {1, 0, 0, 1, 0}; // it reads the place plus its offset
        correct(h, height, sigma);
    }

private:
    static constexpr Real kFixSigma = 0.003_r; // m: a fix's own white noise beside its error's wander (kept off 0: float's round-off)

    // The measurement h.x good to sigma: the estimate moves by the gain times the surprise.
    void correct(const Real (&h)[N], Real measured, Real sigma) {
        Real Ph[N], s = sigma * sigma, predicted = 0;
        for (int i = 0; i < N; ++i) {
            Ph[i] = 0;
            for (int j = 0; j < N; ++j) Ph[i] += P[i][j] * h[j];
            s += h[i] * Ph[i], predicted += h[i] * x[i];
        }
        const Real surprise = measured - predicted;
        for (int i = 0; i < N; ++i) x[i] += Ph[i] / s * surprise;
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j) P[i][j] -= Ph[i] * Ph[j] / s;
    }
};

} // namespace ke
