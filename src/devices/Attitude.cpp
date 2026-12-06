// AttitudeFilter (Attitude.h): the still start as the zero, then Mahony's complementary filter.
#include "devices/Attitude.h"

namespace ke {

void AttitudeFilter::update(const Vector3& accel, const Vector3& gyro, double dt) {
    if (dt <= 0) return;
    if (!ready()) {
        accelSum_ = accelSum_ + accel, gyroSum_ = gyroSum_ + gyro, ++samples_;
        stillFor_ += dt;
        if (ready()) {
            offset_ = gyroSum_ * (1.0_r / Real(samples_));
            q_ = Quaternion::fromTwoVectors(accelSum_, Vector3(0, 0, 1)); // the start's up is z
        }
        return;
    }
    Vector3 rate = gyro - offset_;
    rate_ = rate + integral_;
    const Real g = length(accel);
    if (g > 0.8_r * 9.81_r && g < 1.2_r * 9.81_r) { // a hard push is not the weight: then only the gyroscope
        const Vector3 up = q_.conjugate().rotate(Vector3(0, 0, 1)); // where up should be, in the sensor's axes
        const Vector3 error = cross(accel * (1.0_r / g), up);
        integral_ = integral_ + error * Real(kOffsetPull * dt);
        rate = rate + error * Real(kPull) + integral_;
    }
    const Real speed = length(rate);
    if (speed > 1e-12_r) q_ = (q_ * Quaternion::fromAxisAngle(rate, speed * Real(dt))).normalized();
}

} // namespace ke
