// Decode the canonical nodes/wires document once, before sampling or commanding a device.
#include "scene/GraphPlan.h"
#include "math/ElementaryFunctions.h"
#include "scene/Assembly.h"
#include "scene/EntityChannels.h"
#include "scene/GraphOrder.h"
#include "scene/GraphPorts.h"
#include "scene/PhysicsSettings.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ke {

bool velocityHinge(const JointObject& j) {
    const auto& d = j.dof[DofRx].drive;
    return jointKind(j) == JointType::Hinge && d.enabled && d.constant == 0 &&
           d.stiffness == 0 && d.damping == 0 && d.effort == 0;
}

bool rotaryEncoder(const SensorObject& s) {
    return s.kind == SensorKind::Encoder && s.dof >= DofRx;
}

double GraphWave::at(double seconds) const {
    if (seconds < delay) return 0;
    if (wave == "constant") return amplitude;
    const double turn = (seconds - delay) * frequency + phase / 360.;
    const double t = turn - std::floor(turn);
    const double y = wave == "square" ? (t < .5 ? 1. : -1.) :
                     wave == "saw" ? 2*t - 1 : wave == "triangle" ? 1 - 4*std::abs(t - .5) :
                     ke::sin(6.283185307179586 * t);
    return bias + amplitude * y;
}

bool GraphNode::available(bool out, int i) const { return !missing.count((out ? "out" : "in") + std::to_string(i)); }
bool GraphNode::shows(bool out, int i) const { return !hidden.count((out ? "out" : "in") + std::to_string(i)); }
std::string GraphNode::channel(bool out, int i) const {
    if (type == "code" && !out) return channels.at(i);
    if (type == "code" && !returns.empty()) return returns.at(i);
    return (out ? outputs : inputs).at(i);
}
std::string GraphNode::role(bool out, int i) const {
    return roles[(out ? "out." : "in.") + (out ? outputs : inputs).at(i)].text();
}

namespace {
void require(bool valid, const std::string& reason) {
    if (!valid) throw std::invalid_argument("graph: " + reason);
}

int indexOf(const Value& v, int low = 0) {
    const double x = v.number(-1);
    require(x >= low && x <= 2147483647 && x == std::floor(x), "invalid index or id");
    return int(x);
}

std::vector<std::string> names(const Value& list) {
    require(list.type() == Value::Type::List, "expected list of port names");
    std::vector<std::string> out;
    for (const auto& v : list.items()) {
        require(v.type() == Value::Type::Text, "expected port name");
        out.push_back(v.text());
    }
    return out;
}

double parameter(const Value& v, const char* key, double initial, double lo = -1e6, double hi = 1e6) {
    if (!v.contains(key)) return initial;
    const double x = v[key].number();
    require(v[key].type() == Value::Type::Number && x >= lo && x <= hi, key);
    return x;
}

bool computes(const std::string& type) {
    static const std::set<std::string> types{"sensorFusion","groundFilter","counter","code","headingError",
                                              "angularGain","tiltX","meanAngle","feedback","scope"};
    return types.count(type);
}

void checkPorts(const GraphNode& n) {
    if (n.type == "node") return;
    const std::string error = "node " + std::to_string(n.id) + ": invalid " + n.type + " ports";
    for (auto list : {&n.inputs,&n.outputs}) {
        std::set<std::string> seen;
        for (const auto& key : *list) require(!key.empty() && seen.insert(key).second,error);
    }
    if (n.type == "code") {
        for (const auto& channel : n.channels) require(!graphSignal(channel).type.empty(),error);
        require((n.outputs.size() == 1) == n.returns.empty(),error);
        for (const auto& channel : n.returns.empty() ? n.outputs : n.returns)
            require(channel == "angle" || channel == "angularSpeed" || channel == "value" || channel == "position",error);
        return;
    }
    if (n.type == "generator") {
        static const std::set<std::string> signals{"value","orientation","position","accel","gyro","angularSpeed"};
        require(n.inputs.empty() && n.outputs.size() == 1 && n.outputs.front() == n.generator.signal &&
                signals.count(n.generator.signal),error);
        return;
    }
    if (n.type == "scope") {
        require(n.inputs.size() == 1 && (n.outputs.empty() || (n.outputs.size() == 1 && n.outputs.front() == "signal")),error);
        return;
    }
    const auto* ports = graphPorts(n.type);
    require(ports != nullptr,"unknown node type " + n.type);
    for (bool out : {false,true}) {
        const auto& fields = out ? n.outputs : n.inputs;
        const auto& expected = out ? ports->outputs : ports->inputs;
        // Earlier documents predate the body orientation and quadrature outputs.
        const bool legacy = out && (n.type == "imu" || n.type == "encoder") && fields.size()+1 == expected.size();
        require(legacy || fields.size() >= expected.size(),error);
        for (size_t i = 0; i < fields.size(); ++i) {
            if (i < expected.size()) require(fields[i] == expected[i],error);
            else {
                const auto* c = entityChannel(fields[i]);
                require(n.givesPosition() && c && (out || (n.type == "cube" && c->write)),error);
            }
        }
    }
}

void checkBinding(const GraphNode& n, const SceneGraph& scene) {
    if (!n.object) return;
    const std::string error = "node " + std::to_string(n.id) + ", incompatible object " + std::to_string(n.object);
    if (n.givesPosition()) {
        const auto* e = findEntity(scene,n.object);
        require(e != nullptr, error);
    } else if (n.type == "joint") {
        const auto* j = findJoint(scene,n.object);
        require(j && velocityHinge(*j), error);
    } else {
        auto it = std::find_if(scene.sensors.begin(),scene.sensors.end(),[&](const auto& s){ return s.id == uint32_t(n.object); });
        require(it != scene.sensors.end() && ((n.type == "encoder" && rotaryEncoder(*it)) ||
                (n.type == "imu" && it->kind == SensorKind::Imu) || (n.type == "gnss" && it->kind == SensorKind::Gnss) ||
                (n.type == "stereo" && it->kind == SensorKind::Stereo) || (n.type == "lidar" && it->kind == SensorKind::Lidar)), error);
    }
}

GraphNode decode(const Value& v, const SceneGraph* scene) {
    GraphNode n;
    n.id = indexOf(v["id"],1);
    n.type = v["type"].text("node");
    n.object = v.contains("object") ? indexOf(v["object"]) : 0;
    // A short assembly may omit fixed signatures. Explicit lists still go through
    // checkPorts so a misspelled or incompatible port can never be silently replaced.
    const auto* defaults = graphPorts(n.type);
    n.inputs = defaults && !v.has("inputs") ? defaults->inputs : names(v["inputs"]);
    n.outputs = defaults && !v.has("outputs") ? defaults->outputs : names(v["outputs"]);
    if (v.has("hidden")) for (const auto& key : names(v["hidden"])) n.hidden.insert(key);
    if (!scene && v.has("missing")) for (const auto& key : names(v["missing"])) n.missing.insert(key);
    if (n.type == "code") {
        n.file = v["file"].text();
        n.channels = names(v["channels"]);
        if (v.has("returns")) n.returns = names(v["returns"]);
        n.roles = v["roles"];
        require(n.channels.size() == n.inputs.size() && n.inputs.size() <= 16 && n.outputs.size() <= 16 &&
                n.outputs.size() == (n.returns.empty() ? 1 : n.returns.size()), "invalid Code signature");
    } else if (n.type == "generator") {
        const auto& g = v["generator"];
        n.generator = {g["signal"].text("value"),g["wave"].text("sine"),g["axis"].text("y"),
            parameter(g,"frequency_hz",1,0),parameter(g,"amplitude",1),parameter(g,"bias",0),
            parameter(g,"phase_deg",0),parameter(g,"delay_s",0,0)};
        const auto& a = n.generator;
        require(a.axis == "x" || a.axis == "y" || a.axis == "z", "generator axis");
        require(a.wave == "constant" || a.wave == "sine" || a.wave == "saw" || a.wave == "triangle" || a.wave == "square", "generator wave");
        require(a.signal != "angularSpeed" || std::abs(a.amplitude) + (a.wave == "constant" ? 0 : std::abs(a.bias)) <= WorldLimits::speed,
                "generator angular speed");
    } else if (n.type == "angularGain" || n.type == "feedback") {
        n.angularGain = {parameter(v,"gain",2), parameter(v,"limit",1.5,0,WorldLimits::speed),
            parameter(v,"derivative",0),parameter(v,"gain_b",0),parameter(v,"derivative_b",0),parameter(v,"smoothing",.3,.0001,1)};
    } else if (n.type == "groundFilter") {
        n.pivotHeight = parameter(v,"pivot_height_m",.30,0);
        n.tolerance = parameter(v,"tolerance_m",.03,0);
    } else if (n.type == "sensorFusion") {
        n.algorithm = v["algorithm"].text("kalman");
        require(n.algorithm == "kalman" || n.algorithm == "complementary", "fusion algorithm");
    }
    require((n.type != "meanAngle" && n.type != "feedback") || n.inputs.size() == 2, "expected two inputs");
    if (scene) {
        checkPorts(n);
        checkBinding(n,*scene);
    }
    return n;
}

int port(const Value& key, const GraphNode& node, bool output) {
    const auto& ports = output ? node.outputs : node.inputs;
    const int i = key.type() == Value::Type::Text ? int(std::find(ports.begin(),ports.end(),key.text()) - ports.begin()) : indexOf(key);
    if (size_t(i) >= ports.size()) {
        std::string choices;
        for (const auto& name : ports) {
            if (!choices.empty()) choices += ", ";
            choices += name;
        }
        const auto word = key.type() == Value::Type::Text ? key.text() : std::to_string(i);
        throw std::invalid_argument("graph: node #" + std::to_string(node.id) + (output ? " out " : " in ") +
                                    word + " outside signature [" + choices + "]");
    }
    return i;
}
} // namespace

GraphPlan GraphPlan::compile(const Value& doc, const SceneGraph* scene) {
    require(doc["nodes"].type() == Value::Type::List && doc["wires"].type() == Value::Type::List, "expected nodes and wires");
    GraphPlan plan;
    std::vector<int> vertices;
    std::vector<GraphDependency> edges;
    for (const auto& v : doc["nodes"].items()) {
        if (scene) require(!v.contains("values") && !v.contains("ports") && !v.contains("enabled") &&
                           !v.contains("error") && !v.contains("sample_ns"),"use graph_compile document, not a live node");
        auto n = decode(v,scene);
        if (computes(n.type)) vertices.push_back(n.id);
        require(plan.nodes.emplace(n.id,std::move(n)).second, "duplicate node id");
    }
    using Slot = std::pair<int,int>;
    std::map<Slot,Slot> sources;
    for (const auto& link : doc["wires"].items()) {
        if (scene) require(!link.contains("state") && !link.contains("value") && !link.contains("sample_ns") &&
                           !link.contains("error"),"use graph_compile document, not a sampled wire");
        const int a = indexOf(link["from"],1), b = indexOf(link["to"],1);
        require(plan.nodes.count(a) && plan.nodes.count(b), "unknown endpoint");
        const int out = port(link["out"],plan.nodes.at(a),true);
        const int in = port(link["in"],plan.nodes.at(b),false);
        if (scene) require(plan.nodes.at(a).shows(true,out) && plan.nodes.at(b).shows(false,in),
                           "disabled port cannot be connected");
        require(sources.emplace(Slot{b,in},Slot{a,out}).second, "two writers for an input");
        GraphWire w{a,out,b,in};
        if (link.contains("offset")) {
            const auto& xyz = link["offset"].items();
            require(xyz.size() == 3, "offset");
            for (int k = 0; k < 3; ++k) {
                require(xyz[k].type() == Value::Type::Number && std::abs(xyz[k].number()) <= 1e6,"offset");
                w.offset[k] = xyz[k].number();
            }
        }
        plan.wires.push_back(w);
        edges.push_back({a,b});
    }
    std::vector<int> cycle;
    plan.order = graphOrder(vertices,edges,&cycle);
    if (!cycle.empty()) {
        std::string path;
        for (int id : cycle) path += (path.empty() ? "#" : " -> #") + std::to_string(id);
        throw std::invalid_argument("graph: combinational cycle " + path);
    }
    // Topological order also makes each tap constant-time to bypass, even in a long chain.
    for (int id : plan.order) if (plan.nodes.at(id).type == "scope") {
        auto& src = sources[{id,0}];
        if (src.first && plan.nodes.at(src.first).type == "scope") src = sources.at({src.first,0});
    }
    std::map<std::pair<int,std::string>,int> writers;
    std::set<std::pair<int,std::string>> controlled;
    std::map<int,int> fusionImu;
    std::vector<GraphWire> routes;
    for (auto& w : plan.wires) {
        if (plan.nodes.at(w.from).type == "scope") {
            const auto real = sources.at({w.from,0});
            w.from = real.first;
            w.out = real.second;
        }
        if (!w.from) continue;
        const auto& a = plan.nodes.at(w.from);
        const auto& b = plan.nodes.at(w.to);
        const auto key = b.inputs[w.in];
        if (scene && b.type != "node") {
            const auto sent = graphSignal(a.channel(true,w.out));
            require(a.type != "node" && !sent.type.empty(),"source has no signal");
            if (b.type == "scope") {
                require(sent.type != "Texture" && sent.type != "StereoCamera","unsupported scope input");
                continue;
            }
            if (b.type == "sensorFusion") {
                require(a.object && a.type == (w.in == 0 ? "gnss" : "imu"),"fusion requires bound GNSS and IMU");
                if (w.in) require(fusionImu.emplace(b.id,a.id).first->second == a.id,"fusion needs one IMU");
            }
            if (b.type == "groundFilter" && !w.in) require(a.type == "lidar","expected raw lidar scan");
            require(sent.matches(graphSignal(b.channel(false,w.in)), a.role(true,w.out), b.role(false,w.in)),
                    "incompatible ports " + a.outputs[w.out] + " -> " + key);
            if ((b.type == "joint" || b.type == "cube") && b.object) {
                require(controlled.emplace(b.object,key).second, "multiple drivers for a property");
                if (b.type == "cube") {
                    const auto* c = entityChannel(key);
                    require(c && channelWritable(*scene,*findEntity(*scene,b.object),*c), "read-only property " + key);
                }
            }
        }
        if (b.type == "cube") {
            writers[{w.to,key}] = int(routes.size());
            routes.push_back(w);
        }
    }
    vertices.clear();
    edges.clear();
    for (int i = 0; i < int(routes.size()); ++i) {
        const auto& w = routes[i];
        vertices.push_back(i);
        auto pred = writers.find({w.from,plan.nodes.at(w.from).outputs[w.out]});
        if (pred != writers.end()) edges.push_back({pred->second,i});
    }
    for (int i : graphOrder(vertices,edges,&cycle)) plan.routes.push_back(routes[i]);
    if (!cycle.empty()) {
        std::string path;
        for (int i : cycle) {
            const auto& w = routes[i];
            path += (path.empty() ? "#" : " -> #") + std::to_string(w.to) + "." + plan.nodes.at(w.to).inputs[w.in];
        }
        throw std::invalid_argument("graph: property cycle " + path);
    }
    return plan;
}
} // namespace ke
