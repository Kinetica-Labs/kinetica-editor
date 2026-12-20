// Resolve stable channel names, including the physical properties already described by EntityChannels.
#include "scene/GraphSignal.h"
#include "scene/EntityChannels.h"

#include <algorithm>

namespace ke {

const std::vector<std::string>& gamepadSignals() {
    // These indices are part of the saved graph.
    static const std::vector<std::string> keys{
        "left_x", "left_y", "right_x", "right_y", "left_trigger", "right_trigger",
        "a", "b", "x", "y", "left_bumper", "right_bumper", "start", "back", "connected"};
    return keys;
}

GraphSignal graphSignal(const std::string& name) {
    if (name == "velocity") return {"Velocity3", "m/s"};
    if (name == "bodyOrientation") return {"BodyQuaternion", {}};
    if (name == "camera") return {"StereoCamera", {}};
    if (name == "scan" || name == "obstacles" || name == "ground") return {"LidarScan", "m"};
    if (name == "targetOrientation") return {"Quaternion", {}};
    if (const auto* c = entityChannel(name)) return {c->type, c->unit};
    if (name == "gyro") return {"AngularVelocity3", "rad/s"};
    if (name == "accel") return {"Acceleration3", "m/s²"};
    if (name == "angularSpeed") return {"Scalar", "rad/s"};
    if (name == "angle" || name == "angleB") return {"Scalar", "rad"};
    if (name == "abz") return {"Quadrature", {}};
    if (name == "count") return {"Scalar", "ticks"};
    const auto& keys = gamepadSignals();
    if (name == "value" || std::find(keys.begin(), keys.end(), name) != keys.end()) return {"Scalar", {}};
    return {};
}

} // namespace ke
