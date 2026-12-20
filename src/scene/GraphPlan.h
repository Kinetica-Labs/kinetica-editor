// Validated signal program. Layout and permission to execute code belong to the host.
#pragma once

#include "core/Value.h"
#include <array>
#include <map>
#include <set>

namespace ke {
struct SceneGraph;
struct SensorObject;
struct JointObject;

bool velocityHinge(const JointObject& joint);
bool rotaryEncoder(const SensorObject& sensor);

struct GraphWave {
    std::string signal = "value", wave = "sine", axis = "y";
    double frequency = 1, amplitude = 1, bias = 0, phase = 0, delay = 0;
    double at(double seconds) const;
};
struct GraphGain {
    double gain = 2, limit = 1.5;
    double derivative = 0, gainB = 0, derivativeB = 0, smoothing = .3;
};

struct GraphNode {
    int id = 0, object = 0;
    std::string type, algorithm, file;
    std::vector<std::string> inputs, outputs, channels, returns;
    std::set<std::string> hidden, missing;
    Value roles;
    GraphWave generator;
    GraphGain angularGain;
    double pivotHeight = .30, tolerance = .03;
    bool givesPosition() const { return type == "body" || type == "cube"; }
    bool available(bool out, int i) const;
    bool shows(bool out, int i) const;
    std::string channel(bool out, int i) const;
    std::string role(bool out, int i) const;
};
struct GraphWire {
    int from, out, to, in;
    std::array<double, 3> offset{};
};
struct GraphPlan {
    std::map<int, GraphNode> nodes;
    std::vector<GraphWire> wires;  // actual sources, with passive scopes bypassed
    std::vector<GraphWire> routes; // property writes, in dependency order
    std::vector<int> order;
    // No side effects. The editor supplies already checked bindings via missing slots.
    // Built-in nodes may omit inputs and outputs defined by graphPorts().
    static GraphPlan compile(const Value& document, const SceneGraph* scene = nullptr);
};
} // namespace ke
