// Estimate body rotation from a mounted IMU and split a flat-floor lidar scan.
#pragma once

#include "math/Quaternion.h"
#include <cstdint>
#include <deque>
#include <vector>

namespace ke {

// Start stationary and level, with Y up and an arbitrary zero heading.
// Only the sensor mounting rotation is known. No rigid-body state is read.
class BodyAttitude {
public:
    void update(int64_t ns, const Vector3& accel, const Vector3& gyro, const Quaternion& mount);
    bool at(int64_t ns, Quaternion& q) const;
    Vector3 linearAcceleration(Vector3 bodySpecificForce) const {
        return q_.rotate(bodySpecificForce - accelZero_) - Vector3(0,9.81_r,0);
    }
    bool ready() const { return !history_.empty(); }
    const Quaternion& orientation() const { return q_; }

private:
    struct Frame { int64_t ns; Quaternion q; };
    std::deque<Frame> history_;
    int64_t first_ = -1, last_ = -1;
    int count_ = 0;
    Vector3 accelZero_{0}, bias_{0};
    Quaternion q_;
};

struct GroundScan {
    std::vector<Real> obstacles, ground;
    int obstacleHits = 0, groundHits = 0;
    int64_t sampleNs = -1;
};

// Supply the nominal height of the IMU above a horizontal floor.
// Set ringMaxRange only for a full 360-degree XY ring with known range.
// For such a ring, ambiguous returns remain obstacles unless a floor line fits.
// Both arrays keep the input ordering and use -1 for absent returns.
GroundScan splitGround(int64_t ns, const std::vector<Real>& ranges, const std::vector<Vector3>& directions,
                       const Quaternion& body, const Quaternion& lidarMount, const Vector3& lidarFromPivot,
                       Real pivotHeight, Real tolerance, Real ringMaxRange = 0);

} // namespace ke
