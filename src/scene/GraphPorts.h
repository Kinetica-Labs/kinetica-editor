// Ordered built-in port names are part of the graph file format and the command API.
#pragma once

#include "scene/GraphSignal.h"
#include <map>

namespace ke {
struct GraphPorts {
    std::vector<std::string> inputs, outputs;
};

// Code, generic notes, signal generators and property extensions have dynamic signatures.
inline const GraphPorts* graphPorts(const std::string& kind) {
    static const std::map<std::string,GraphPorts> ports{
        {"imu", {{}, {"orientation","accel","gyro","bodyOrientation"}}},
        {"gnss", {{}, {"position"}}},
        {"lidar", {{}, {"scan"}}},
        {"stereo", {{}, {"camera"}}},
        {"sensorFusion", {{"position","accel","bodyOrientation"}, {"position","velocity"}}},
        {"group", {}},
        {"groundFilter", {{"scan","bodyOrientation"}, {"obstacles","ground"}}},
        {"tiltX", {{"orientation"}, {"angle"}}},
        {"meanAngle", {{"angle","angleB"}, {"angle"}}},
        {"feedback", {{"angle","angleB"}, {"angularSpeed"}}},
        {"headingError", {{"orientation","targetOrientation"}, {"angle"}}},
        {"angularGain", {{"angle"}, {"angularSpeed"}}},
        {"joint", {{"angularSpeed"}, {}}},
        {"gamepad", {{}, gamepadSignals()}},
        {"encoder", {{}, {"count","angle","abz"}}},
        {"counter", {{"abz"}, {"count"}}},
        {"cube", {{"orientation","position"}, {"position"}}},
        {"body", {{}, {"position","orientation"}}},
    };
    auto it = ports.find(kind);
    return it == ports.end() ? nullptr : &it->second;
}
} // namespace ke
