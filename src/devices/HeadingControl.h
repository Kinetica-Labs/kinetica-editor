// Y-up differential steering. One memory per robot, driven only by the supplied IMU and simulation dt.
#pragma once

#include <array>

namespace ke {

enum class HeadingMode { Direct, Rate, Course };

// Double throughout, including float physics builds, to match the controller's time and angle precision.
struct HeadingControl {
    double previous = 0, target = 0, request = 0, rate = 0, error = 0;
    bool ready = false;

    // Positive yaw is +X towards +Z. Scale converts a full turn request to rad/s.
    double step(HeadingMode mode, double scale, double throttle, double turn,
                const std::array<double, 4>& wxyz, double pitch, double dt);
};

} // namespace ke
