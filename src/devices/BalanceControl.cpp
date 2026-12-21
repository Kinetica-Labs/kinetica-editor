// Calibrated two-state pitch/bias filter and discrete LQR for the Sprint balancing robot.
#include "math/ElementaryFunctions.h"
#include "devices/BalanceControl.h"

#include <algorithm>
#include <cmath>

namespace ke {
namespace {
constexpr double radius = .30, track = .50, imuHeight = .36 + .19, gravity = 9.81;
constexpr double radiansPerTick = 6.28318530717958647693 / (4 * 1024);

double square(double x) { return x*x; }
} // namespace

void AxleObserver::correct(double dt, double innovation, double jacobian, double variance) {
    // Covariance prediction with F = [[1, -dt], [0, 1]], measurement H = [jacobian, 0].
    const double p = pp - 2*dt*pb + dt*dt*bb + 1e-6*dt;
    const double cross = pb - dt*bb;
    const double scale = jacobian / (jacobian*jacobian*p + variance);
    const double kp = p*scale, kb = cross*scale;
    pitch += kp*innovation;
    bias += kb*innovation;
    pp = p * (1 - kp*jacobian);
    pb = cross * (1 - kp*jacobian);
    bb = bb + 1e-10*dt - kb*jacobian*cross;
}

AxleEstimate AxleObserver::step(PitchFilter filter, const std::array<double, 3>& accel,
                                double gyroX, std::int64_t ticks, double dt) {
    const auto& [ax, ay, az] = accel;
    if (!(dt > 0 && dt <= .1) || !std::isfinite(gyroX) || !std::isfinite(ax) ||
        !std::isfinite(ay) || !std::isfinite(az)) {
        *this = {};
        return {};
    }
    if (elapsed < 1.25) {
        pp = 3e-6;
        bb = 1e-8;
        elapsed += dt;
        restY += ay*dt;
        restZ += az*dt;
        bias += gyroX*dt;
        if (elapsed >= 1.25) {
            restY /= elapsed;
            restZ /= elapsed;
            bias /= elapsed;
            zero = ticks;
        }
        return {};
    }

    // Take the integer difference first, including for large counters near INT64_MAX.
    const double delta = ticks >= zero ? double(std::uint64_t(ticks) - std::uint64_t(zero))
                                       : -double(std::uint64_t(zero) - std::uint64_t(ticks));
    const double nextWheel = delta * .5 * radiansPerTick;
    const double nextRate = gyroX - bias;
    const double alpha = dt / (.0272 + dt);
    const double pitchAcc = (nextRate - rate)*alpha / dt;
    const double wheelAcc = ((nextWheel - wheel)/dt - speed)*alpha / dt;
    rate += pitchAcc*dt;
    speed += wheelAcc*dt;
    wheel = nextWheel;
    pitch += nextRate*dt;
    const double norm2 = ax*ax + ay*ay + az*az;
    const bool valid = square(.8*gravity) < norm2 && norm2 < square(1.2*gravity);
    if (filter == PitchFilter::Ekf) {
        // Account for rolling and for the tangential acceleration of the roof-mounted IMU.
        const double a = -radius*(wheelAcc + pitchAcc);
        const double s = ke::sin(pitch), c = ke::cos(pitch);
        const double residual = ay - restY - (gravity*s + a*c - imuHeight*pitchAcc);
        correct(dt, residual, gravity*c - a*s, valid ? .06 + square(.28*residual) : 1e6);
    } else {
        const double error = ke::sin(ke::atan2(ay, az) - ke::atan2(restY, restZ) - pitch);
        if (filter == PitchFilter::Kalman) {
            correct(dt, error, 1., valid ? .001 : 1e6);
        } else if (valid) {
            bias -= .01*error*dt;
            pitch += .23*error*dt;
        }
    }
    return {pitch, rate, wheel, speed, -radius*(speed + rate)};
}

std::array<double, 2> BalanceControl::step(double linear, double angular, double throttle, double turn,
                                           double pitch, double pitchRate, double wheel, double wheelRate, double dt) {
    if (!(dt > 0 && dt <= .1) || !(std::abs(pitch) <= .85) || !std::isfinite(pitchRate) ||
        !std::isfinite(wheel) || !std::isfinite(wheelRate) || !std::isfinite(throttle) ||
        !std::isfinite(turn) || !(linear > 0 && linear <= 1.5) || !(angular > 0 && angular <= 4.)) {
        *this = {};
        target = std::isfinite(wheel) ? wheel : 0.;
        return {};
    }
    constexpr double driveSpeed = 3.2, turnSpeed = 1.85, maxSpeed = 6.;
    throttle = linear * std::clamp(throttle, -1., 1.) / (driveSpeed*radius);
    turn = angular * std::clamp(turn, -1., 1.) * track / (2*turnSpeed*radius);
    travel += std::clamp(-driveSpeed*throttle - travel, -3.4*dt, 3.4*dt);
    steer += std::clamp(-turnSpeed*turn - steer, -5.5*dt, 5.5*dt);
    target = std::clamp(target + travel*dt, wheel - 3., wheel + 3.);
    // Gains for a 60 Hz loop, axle offset 0.36 m. Reserve common-mode speed before yaw.
    const double speed = std::clamp(travel + 25.0713031*pitch + 5.2816038*pitchRate
        + 2.0134046*(wheel - target) + 2.8363594*(wheelRate - travel), -maxSpeed, maxSpeed);
    const double margin = maxSpeed - std::abs(speed);
    const double differential = std::clamp(steer, -margin, margin);
    return {speed + differential, speed - differential};
}

} // namespace ke
