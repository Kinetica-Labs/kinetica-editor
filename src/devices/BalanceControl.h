// Sprint two-wheel controller and axle state observer. All clocks come from the simulation.
#pragma once

#include <array>
#include <cstdint>

namespace ke {

enum class PitchFilter { Complementary, Kalman, Ekf };

struct AxleEstimate {
    double pitch, pitchRate, wheel, wheelRate, speedMps;
};

struct AxleObserver {
    double elapsed = 0, restY = 0, restZ = 0, bias = 0;
    double pitch = 0, rate = 0, wheel = 0, speed = 0;
    double pp = 0, pb = 0, bb = 0;
    std::int64_t zero = 0;

    // Body acceleration (m/s^2), gyro X (rad/s), sum of quadrature counts and dt (seconds).
    AxleEstimate step(PitchFilter filter, const std::array<double, 3>& accel, double gyroX,
                      std::int64_t ticks, double dt);

private:
    void correct(double dt, double innovation, double jacobian, double variance);
};

struct BalanceControl {
    double target = 0, travel = 0, steer = 0;

    // Full-stick scales in m/s and rad/s. Both resulting wheel rates are in rad/s.
    std::array<double, 2> step(double linear, double angular, double throttle, double turn,
                              double pitch, double pitchRate, double wheel, double wheelRate, double dt);
};

} // namespace ke
