#pragma once
// An IMU's orientation from its own samples, as a motion processor on the chip or a flight controller's estimator makes it:
// the first seconds still are the zero - the gyroscope's mean is its offset, the accelerometer's mean direction is up (a
// level start is level; the accelerometer's offsets cancel at that attitude, away from it they and its sensitivity errors
// tilt the estimate as much as they tilt the measured weight) -, then the gyroscope is integrated and the measured weight pulls the
// estimated up back (Mahony's complementary filter: a proportional pull and an integral that follows the gyroscope's
// offset). Without a magnetometer the heading only integrates: it drifts with what is left of the offset. Read by
// sim/LiveSensors (an IMU's «orientation» and «rate»); the IMU itself is devices/Imu.h.
#include "math/Quaternion.h"

namespace ke {

class AttitudeFilter {
public:
    static constexpr double kStillSeconds = 1.25; // the zero: how long it averages, still, at the start
    static constexpr double kPull = 1.2;          // rad/s per unit of tilt error: about a second to settle
    static constexpr double kOffsetPull = 0.05;   // 1/s^2: how fast the integral follows the gyroscope's offset

    // One sample: specific force (m/s^2) and rate (rad/s) in the sensor's axes, dt since the last one.
    void update(const Vector3& accel, const Vector3& gyro, double dt);
    bool ready() const { return stillFor_ >= kStillSeconds; }
    // The sensor's axes in the level frame of its start: z up (against the weight), x its start heading on the ground.
    const Quaternion& orientation() const { return q_; }
    // The last sample's angular rate with the gyroscope's estimated offset taken off (the still start's mean, then the
    // integral), rad/s in the sensor's axes: what a rate loop holds - the raw gyroscope holds its offset as a turn.
    const Vector3& rate() const { return rate_; }

private:
    double stillFor_ = 0;
    Vector3 accelSum_{0.0_r}, gyroSum_{0.0_r};
    int samples_ = 0;
    Vector3 offset_{0.0_r}, integral_{0.0_r};
    Quaternion q_;
    Vector3 rate_{0.0_r};
};

} // namespace ke
