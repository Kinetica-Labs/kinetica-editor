// Structural edits only. No action, device, simulation clock or scene object is needed.
#include "NodeGraph.h"
#include "UiLanguage.h"
#include "scene/Assembly.h"
#include "scene/SceneActions.h"
#include "scene/PhysicsSettings.h"
#include "scene/EntityChannels.h"
#include "scene/GraphPorts.h"
#include "scene/GraphOrder.h"

#include <QHash>
#include <QJsonArray>
#include <algorithm>
#include <cmath>

namespace graphui {

static bool validRayMode(const QString& mode) {
    return mode == "live" || mode == "raw";
}

const QStringList& gamepadChannels() {
    static const auto keys = [] {
        QStringList out;
        for (const auto& key : ke::gamepadSignals()) out.append(QString::fromStdString(key));
        return out;
    }();
    return keys;
}

SignalType signalType(const QString& name) {
    const auto signal = ke::graphSignal(name.toStdString());
    return {QString::fromStdString(signal.type), QString::fromStdString(signal.unit)};
}

QString AngularGain::configure(const QJsonObject& changes) {
    auto next = *this;
    const auto valid = [&](const char* key, double& v, double min = -1e6, double max = 1e6) {
        if (!changes.contains(key)) return true;
        const auto value = changes.value(key);
        v = value.toDouble();
        return value.isDouble() && std::isfinite(v) && v >= min && v <= max;
    };
    if (!valid("gain", next.gain)) return "gain";
    if (!valid("limit", next.limit, 0, ke::WorldLimits::speed)) return "limit";
    if (!valid("derivative", next.derivative)) return "derivative";
    if (!valid("gain_b", next.gainB)) return "gain_b";
    if (!valid("derivative_b", next.derivativeB)) return "derivative_b";
    if (!valid("smoothing", next.smoothing, .0001, 1)) return "smoothing";
    *this = next;
    return {};
}

int Node::matchPort(bool output, const QString& key) const {
    if (type == "node") return -1;
    if (type == "scope") return 0;
    const auto& list = output ? outputs : inputs;
    const int exact = list.indexOf(key);
    if (exact >= 0 && type != "code") return exact;
    const auto expected = ke::graphSignal(key.toStdString());
    int match = -1;
    for (int i = 0; i < list.size(); ++i) {
        if (!available(output, i) || !expected.matches(ke::graphSignal(channel(output,i).toStdString()))) continue;
        if (match >= 0) return -1;
        match = i;
    }
    return match;
}

QJsonObject Generator::json() const {
    return {{"signal",signal},{"wave",wave},{"axis",axis},{"frequency_hz",frequency},
            {"amplitude",amplitude},{"bias",bias},{"phase_deg",phase},{"delay_s",delay}};
}

QString Generator::configure(const QJsonObject& changes) {
    auto data = json();
    for (const auto& key : data.keys()) if (changes.contains(key)) data[key] = changes.value(key);
    const auto kind = data["signal"].toString(), shape = data["wave"].toString(), direction = data["axis"].toString();
    if (!QStringList{"value","orientation","position","accel","gyro","angularSpeed"}.contains(kind)) return "signal";
    if (!QStringList{"sine","triangle","square","saw","constant"}.contains(shape)) return "wave";
    if (!QStringList{"x","y","z"}.contains(direction)) return "axis";
    for (const auto key : {"frequency_hz","amplitude","bias","phase_deg","delay_s"}) {
        const double v = data[key].toDouble();
        if (!data[key].isDouble() || !std::isfinite(v) || std::abs(v) > 1e6) return key;
    }
    if (data["frequency_hz"].toDouble() < 0) return "frequency_hz";
    if (data["delay_s"].toDouble() < 0) return "delay_s";
    if (kind == "angularSpeed" && std::abs(data["amplitude"].toDouble()) +
        (shape == "constant" ? 0 : std::abs(data["bias"].toDouble())) > ke::WorldLimits::speed) return "angularSpeed";
    *this = {kind, shape, direction, data["frequency_hz"].toDouble(), data["amplitude"].toDouble(),
             data["bias"].toDouble(), data["phase_deg"].toDouble(), data["delay_s"].toDouble()};
    return {};
}

double Generator::at(double seconds) const {
    return ke::GraphWave{signal.toStdString(),wave.toStdString(),axis.toStdString(),frequency,amplitude,bias,phase,delay}.at(seconds);
}

QString Node::configureGround(const QJsonObject& a) {
    const auto height = a.value("pivot_height_m").toDouble(pivotHeight);
    const auto band = a.value("tolerance_m").toDouble(tolerance);
    if ((a.contains("pivot_height_m") && !a["pivot_height_m"].isDouble()) ||
        !std::isfinite(height) || height < 0 || height > 1e6) return "pivot_height_m";
    if ((a.contains("tolerance_m") && !a["tolerance_m"].isDouble()) ||
        !std::isfinite(band) || band < 0 || band > 1e6) return "tolerance_m";
    pivotHeight = height;
    tolerance = band;
    return {};
}

bool Node::acceptsSensor(const ke::SensorObject& s) const {
    return (type == "encoder" && rotaryEncoder(s)) ||
           (type == "imu" && s.kind == ke::SensorKind::Imu) ||
           (type == "gnss" && s.kind == ke::SensorKind::Gnss) ||
           (type == "lidar" && s.kind == ke::SensorKind::Lidar) ||
           (type == "stereo" && s.kind == ke::SensorKind::Stereo);
}

bool Node::setType(const QString& kind) {
    if (kind == type && givesPosition()) return true;
    if (kind == "code") {
        if (type == "code") return true;
        inputs = {"left","right"};
        outputs = {"angle"};
        code = {};
        code.channels = {"angle","angle"};
    } else if (const auto* ports = ke::graphPorts(kind.toStdString())) {
        inputs.clear();
        outputs.clear();
        for (const auto& name : ports->inputs) inputs << QString::fromStdString(name);
        for (const auto& name : ports->outputs) outputs << QString::fromStdString(name);
    } else if (kind == "generator") {
        inputs.clear();
        outputs = {generator.signal};
    } else if (kind == "scope") {
        inputs = {uiText("Kinetica", "Сигнал")};
        outputs = {"signal"};
    } else if (kind != "node") return false;
    if (type != kind) { hidden.clear(); missing.clear(); }
    if (type != kind && kind == "imu") hidden = {"out3"};
    if (type != kind && kind == "encoder") hidden = {"out0","out1"};
    if (type != kind && kind == "gamepad") {
        for (int i = 4; i < outputs.size(); ++i) hidden.append(portKey(true, i));
        hidden.sort();
    }
    type = kind;
    return true;
}

// Preserve all allocated indices (including temporarily absent components). New fields are opt-in.
bool Document::refresh(const ke::SceneGraph& scene) {
    bool changed = false;
    for (auto& n : nodes) {
        if (n.type == "joint" || (n.isSensor() && n.type != "imu")) {
            const bool out = n.type != "joint";
            const auto* j = out ? nullptr : ke::findJoint(scene, n.object);
            const bool available = n.object && (out ? std::any_of(scene.sensors.begin(), scene.sensors.end(),
                [&](const auto& s) { return s.id == uint32_t(n.object) && n.acceptsSensor(s); }) : j && velocityHinge(*j));
            QStringList missing;
            if (!available) for (int i = 0; i < (out ? n.outputs : n.inputs).size(); ++i)
                missing.append(Node::portKey(out, i));
            if (n.missing != missing) { n.missing = missing; changed = true; }
            continue;
        }
        if (!n.givesPosition()) continue;
        const auto* object = n.object ? ke::findEntity(scene, n.object) : nullptr;
        ke::Entity resolved;
        if (object && object->instanceOf) resolved = ke::resolveInstance(scene, *object);
        const auto* shape = object && object->instanceOf ? &resolved : object;
        QStringList missing;
        for (bool out : {false, true}) {
            if (!out && n.type == "body") continue;
            auto& list = out ? n.outputs : n.inputs;
            for (const auto& c : ke::entityChannels()) {
                const QString key = c.name;
                const auto i = list.indexOf(key);
                if (shape && c.present(*shape) && (out || ke::channelWritable(scene, *object, c))) {
                    if (i < 0) {
                        n.hidden.append(Node::portKey(out, list.size()));
                        list.append(key);
                        changed = true;
                    }
                } else if (i >= 0 && (n.object || c.read || (out && n.type == "cube" && i > 0))) {
                    const auto slot = Node::portKey(out, i);
                    missing.append(slot);
                    if (!n.hidden.contains(slot) && !connected(n.id, out, i)) {
                        n.hidden.append(slot);
                        changed = true;
                    }
                }
            }
        }
        if (n.missing != missing) {
            n.missing = missing;
            changed = true;
        }
        n.hidden.sort();
    }
    return changed;
}

Wire Document::origin(Wire wire) const {
    for (int hops = 0; hops <= nodes.size(); ++hops) {
        const auto n = nodes.constFind(wire.from);
        if (n == nodes.cend()) break;
        if (n->type != "scope") return wire;
        const auto input = std::find_if(wires.cbegin(), wires.cend(), [&](const Wire& w) { return w.to == wire.from; });
        if (input == wires.cend()) break;
        wire.from = input->from;
        wire.out = input->out;
    }
    wire.from = 0;
    return wire;
}

QString Document::outputChannel(int id, int out) const {
    const auto w = origin({id,out,0,0});
    return w.from ? nodes.constFind(w.from)->channel(true,w.out) : QString{};
}

QList<int> Document::computeOrder(QStringList* cycle) const {
    std::vector<int> vertices;
    std::vector<ke::GraphDependency> edges;
    for (const auto& n : nodes) if (n.depends()) vertices.push_back(n.id);
    edges.reserve(wires.size());
    for (const auto& w : wires) edges.push_back({w.from,w.to});
    std::vector<int> loop;
    const auto order = ke::graphOrder(vertices,edges,cycle ? &loop : nullptr);
    if (cycle) {
        cycle->clear();
        for (int id : loop) cycle->append("#" + QString::number(id));
    }
    return QList<int>(order.begin(),order.end());
}

QList<Wire> Document::routes(QStringList* cycle) const {
    using Slot = QPair<int, QString>;
    QMap<Slot, int> writers;
    QList<Wire> edges;
    for (const auto& w : wires) {
        const auto& target = *nodes.constFind(w.to);
        if (target.type != "cube") continue;
        const auto route = origin(w);
        if (!route.from) continue;
        writers.insert({w.to, target.inputs[w.in]}, edges.size());
        edges.append(route);
    }
    std::vector<int> vertices;
    std::vector<ke::GraphDependency> dependencies;
    for (int i = 0; i < edges.size(); ++i) {
        const auto& w = edges[i];
        const auto parent = writers.value({w.from, nodes.constFind(w.from)->outputs[w.out]}, -1);
        vertices.push_back(i);
        if (parent >= 0) dependencies.push_back({parent,i});
    }
    QList<Wire> sorted;
    std::vector<int> loop;
    for (int index : ke::graphOrder(vertices,dependencies,cycle ? &loop : nullptr)) sorted.append(edges[index]);
    if (cycle) {
        cycle->clear();
        for (int index : loop) {
            const auto& w = edges.at(index);
            cycle->append("#" + QString::number(w.to) + "." + nodes.constFind(w.to)->inputs.at(w.in));
        }
    }
    return sorted;
}

bool Document::connected(int id, bool output, int index) const {
    return std::any_of(wires.cbegin(), wires.cend(), [&](const Wire& w) {
        return output ? w.from == id && w.out == index : w.to == id && w.in == index;
    });
}

Focus Document::focus(const ke::SceneGraph& scene, int id) const {
    Focus result;
    // Index bindings once. A mount exists only when both ends have cards on the canvas.
    QHash<uint32_t, QList<int>> bound;
    for (const auto& n : nodes) if (n.object) bound[n.object].append(n.id);
    auto link = [&](uint32_t parent, uint32_t child) {
        const auto parents = bound.constFind(parent), children = bound.constFind(child);
        if (parents == bound.cend() || children == bound.cend()) return;
        for (int a : *parents) for (int b : *children) {
            result.mounts.append(Mount{a,b});
            if (a == id) result.related.append(b);
            if (b == id) result.related.append(a);
        }
    };
    for (const auto& j : scene.joints) link(j.a, j.id);
    for (const auto& s : scene.sensors) link(s.parent, s.id);
    std::sort(result.related.begin(), result.related.end());

    const Node selected = nodes.value(id);
    if (!selected.object) return result;
    const auto object = uint32_t(selected.object);
    uint32_t host = object;
    if (selected.isSensor()) {
        const auto it = std::find_if(scene.sensors.begin(), scene.sensors.end(),
                                     [object](const auto& s) { return s.id == object; });
        if (it == scene.sensors.end()) return result;
        host = it->parent;
    }
    if (const auto* j = ke::findJoint(scene, host)) {
        result.joint = j->id;
        result.body = j->a;
    } else if (ke::findEntity(scene, host)) result.body = host;

    return result;
}

bool Document::canMount(const ke::SceneGraph& scene, int child, int parent) const {
    const Node source = nodes.value(child), target = nodes.value(parent);
    if (!source.object || !target.object || child == parent) return false;
    const auto device = uint32_t(source.object), host = uint32_t(target.object);
    const auto it = std::find_if(scene.sensors.begin(), scene.sensors.end(),
                                 [device](const auto& s) { return s.id == device; });
    if (it == scene.sensors.end() || it->locked ||
        ke::canHang(scene, {device}, host) != ke::Hang::Yes) return false;
    if (source.type == "encoder" && target.type == "joint" && rotaryEncoder(*it)) {
        const auto* joint = ke::findJoint(scene, host);
        return joint && ke::jointKind(*joint) == ke::JointType::Hinge && it->dof == ke::mainFreedom(*joint);
    }
    if (source.type != "encoder" && source.acceptsSensor(*it) && target.givesPosition()) {
        const auto* body = ke::findEntity(scene, host);
        return body && !ke::entityIsGeometryOnly(*body);
    }
    return false;
}

QMap<int, Node> Document::connectedView() const {
    QSet<Endpoint> inputs, outputs;
    for (const auto& w : wires) {
        inputs.insert({w.to, w.in});
        outputs.insert({w.from, w.out});
    }
    auto view = nodes;
    for (auto& n : view) for (bool out : {false, true}) {
        const auto count = (out ? n.outputs : n.inputs).size();
        for (int i = 0; i < count; ++i)
            if (n.shows(out, i) && !(out ? outputs : inputs).contains({n.id,i}))
                n.hidden.append(Node::portKey(out,i));
    }
    return view;
}

// Compute once at the start of a drag. Follow property dependencies in the direction
// that would close a cycle, so a highlighted drop cannot be rejected by routes().
QSet<Endpoint> Document::candidates(int id, bool output, int index) const {
    const auto start = nodes.constFind(id);
    if (start == nodes.cend() || index < 0 || index >= (output ? start->outputs : start->inputs).size() ||
        !start->available(output, index) || !start->shows(output, index)) return {};
    using Field = QPair<int, QString>;
    QSet<Endpoint> occupied, matches;
    QMultiMap<Field, Field> deps;
    for (const auto& w : wires) {
        occupied.insert({w.to,w.in});
        const auto& target = *nodes.constFind(w.to);
        if (target.type != "cube" && !target.depends()) continue;
        const auto& source = *nodes.constFind(w.from);
        const Field src{w.from, source.depends() ? QString() : source.outputs[w.out]};
        const Field dst{w.to, target.depends() ? QString() : target.inputs[w.in]};
        deps.insert(output ? dst : src, output ? src : dst);
    }
    if (!output && occupied.contains({id,index})) return {};
    QList<Field> pending{{id,start->depends() ? QString() : (output ? start->outputs : start->inputs)[index]}};
    QSet<Field> blocked;
    while (!pending.isEmpty()) {
        const Field current = pending.takeLast();
        if (blocked.contains(current)) continue;
        blocked.insert(current);
        pending.append(deps.values(current));
    }
    for (const auto& n : nodes) {
        if (n.id == id) continue;
        const auto& labels = output ? n.inputs : n.outputs;
        for (int i = 0; i < labels.size(); ++i) {
            if (!n.shows(!output,i) || !n.available(!output,i) || blocked.contains({n.id,n.depends() ? QString() : labels[i]})) continue;
            const Wire w = output ? Wire{id,index,n.id,i} : Wire{n.id,i,id,index};
            if (!occupied.contains({w.to,w.in}) && accepts(w)) matches.insert({n.id,i});
        }
    }
    return matches;
}

bool Document::accepts(const Wire& wire) const {
    const auto& source = *nodes.constFind(wire.from);
    const auto& target = *nodes.constFind(wire.to);
    if (wire.out < 0 || wire.out >= source.outputs.size() || wire.in < 0 || wire.in >= target.inputs.size()) return false;
    if (target.type == "sensorFusion") {
        // A transparent scope must not turn an arbitrary position into a GNSS fix.
        const auto src = origin(wire).from;
        if (src) {
            const auto& sensor = *nodes.constFind(src);
            if (!sensor.object || sensor.type != (wire.in == 0 ? "gnss" : "imu")) return false;
            if (wire.in != 0) {
                for (const auto& other : wires) {
                    if (other.to != wire.to || other.in == 0 || other.in == wire.in) continue;
                    const auto imu = origin(other).from;
                    if (imu && imu != src) return false;
                }
            }
        }
    }
    if (target.type == "node") return true;
    if (source.type == "node") return false;
    const auto src = origin(wire);
    const auto producer = nodes.constFind(src.from);
    const auto sent = src.from ? ke::graphSignal(producer->channel(true,src.out).toStdString()) : ke::GraphSignal{};
    if (source.type == "scope" && sent.type.empty())
        return target.type == "scope" || ((target.writesObject() || target.computes()) &&
               !QStringList{"Texture","Quadrature","StereoCamera"}.contains(signalType(target.channel(false,wire.in)).type));
    if (sent.type == "StereoCamera" && target.type != "code") return false;
    if (target.type == "scope") return !sent.type.empty() && sent.type != "Texture";
    if (sent.type == "LidarScan" && target.type != "code") return target.type == "groundFilter" && wire.in == 0 && outputChannel(wire.from,wire.out) == "scan";
    if (sent.type == "Quadrature") return target.type == "counter";
    return src.from && (target.writesObject() || target.computes()) &&
           sent.matches(ke::graphSignal(target.channel(false,wire.in).toStdString()),
                        producer->portRole(true,src.out).toStdString(), target.portRole(false,wire.in).toStdString());
}

QJsonObject Document::json() const {
    QJsonArray cards, links;
    for (const Node& n : nodes) {
        QJsonObject properties;
        for (auto it = n.properties.begin(); it != n.properties.end(); ++it) properties.insert(it.key(), it.value());
        QJsonObject card{{"id", n.id}, {"name", n.name}, {"x", n.pos.x()}, {"y", n.pos.y()},
                                 {"inputs", QJsonArray::fromStringList(n.inputs)}, {"outputs", QJsonArray::fromStringList(n.outputs)},
                                 {"properties", properties}, {"type", n.type}, {"object", n.object},
                                 {"hidden", QJsonArray::fromStringList(n.hidden)}};
        if (n.type == "code") {
            card.insert("file", n.code.file);
            if (n.code.paths) card.insert("paths",true);
            card.insert("channels", QJsonArray::fromStringList(n.code.channels));
            if (!n.code.roles.isEmpty()) card.insert("roles",n.code.roles);
            if (!n.code.returns.isEmpty()) card.insert("returns",QJsonArray::fromStringList(n.code.returns));
        }
        if (n.pinned) card.insert("pinned",true);
        if (n.type == "sensorFusion") card.insert("algorithm",n.algorithm);
        if (n.type == "lidar") card.insert("ray_mode",n.rayMode);
        if (n.type == "stereo") card.insert("depth_preview",n.depthPreview);
        if (n.type == "group") {
            QJsonArray members;
            for (int member : n.members) members.append(member);
            card.insert("members",members);
            card.insert("collapsed",n.collapsed);
        }
        if (n.type == "groundFilter") {
            card.insert("pivot_height_m", n.pivotHeight);
            card.insert("tolerance_m", n.tolerance);
        }
        if (n.type == "generator") card.insert("generator", n.generator.json());
        if (n.type == "angularGain" || n.type == "feedback") {
            card.insert("gain", n.angularGain.gain);
            card.insert("limit", n.angularGain.limit);
            if (n.type == "feedback") {
                card.insert("derivative", n.angularGain.derivative);
                card.insert("gain_b", n.angularGain.gainB);
                card.insert("derivative_b", n.angularGain.derivativeB);
                card.insert("smoothing", n.angularGain.smoothing);
            }
        }
        cards.append(card);
    }
    for (const auto& w : wires) {
        QJsonObject wire{{"from", w.from}, {"out", w.out}, {"to", w.to}, {"in", w.in}};
        if (w.in == 1 && nodes.value(w.to).type == "cube")
            wire.insert("offset", QJsonArray{w.offset[0], w.offset[1], w.offset[2]});
        links.append(wire);
    }
    return {{"nodes", cards}, {"wires", links}};
}

QList<QJsonObject> Document::commands() const {
    // add allocates consecutive IDs in an empty document, even after deletions in the original.
    QList<QJsonObject> result;
    QMap<int,int> ids;
    const auto data = json();
    for (const auto& card : data["nodes"].toArray()) {
        auto settings = card.toObject();
        const auto& n = *nodes.constFind(settings["id"].toInt());
        const int id = int(ids.size()) + 1;
        ids.insert(n.id,id);
        if (n.type == "group") {
            QJsonArray members;
            for (int member : n.members) members.append(ids.value(member));
            result.append({{"action","group"},{"ids",members},{"name",n.name},{"x",n.pos.x()},{"y",n.pos.y()},{"on",n.collapsed}});
            continue;
        }
        result.append({{"action","add"},{"name",n.name},{"x",n.pos.x()},{"y",n.pos.y()}});
        if (n.type != "node") {
            for (const auto* key : {"name","inputs","outputs","object","x","y","properties","hidden","channels","returns","roles","pinned","paths"})
                settings.remove(key);
            if (n.type == "generator") {
                settings = n.generator.json();
                settings.insert("type","generator");
            }
            settings.insert("action","type");
            settings.insert("id",id);
            result.append(settings);
        } else {
            for (bool out : {false,true}) {
                const auto op = out ? "output" : "input";
                result.append({{"action",op},{"id",id},{"index",0},{"remove",true}});
                for (const auto& name : out ? n.outputs : n.inputs)
                    result.append({{"action",op},{"id",id},{"name",name}});
            }
        }
        if (n.object) result.append({{"action","bind"},{"id",id},{"object",n.object}});
        if (n.pinned) result.append({{"action","pin"},{"id",id},{"on",true}});
        if (n.configurablePorts()) for (bool out : {false,true}) {
            const auto& ports = out ? n.outputs : n.inputs;
            for (int i = 0; i < ports.size(); ++i) {
                if (!n.available(out,i)) continue;
                result.append({{"action","port"},{"id",id},{"side",out ? "out" : "in"},
                               {"name",ports[i]},{"visible",n.shows(out,i)}});
            }
        }
        for (auto it = n.properties.begin(); it != n.properties.end(); ++it)
            result.append({{"action","property"},{"id",id},{"name",it.key()},{"value",it.value()}});
    }
    for (const auto& entry : data["wires"].toArray()) {
        auto wire = entry.toObject();
        const auto& src = *nodes.constFind(wire["from"].toInt());
        const auto& dst = *nodes.constFind(wire["to"].toInt());
        wire.insert("action","connect");
        wire.insert("from",ids.value(src.id));
        wire.insert("to",ids.value(dst.id));
        if (src.hasFields() || src.type == "gamepad") {
            wire.insert("name",src.outputs[wire["out"].toInt()]);
            wire.remove("out");
        }
        result.append(wire);
    }
    return result;
}

bool Document::load(const QJsonObject& data, int* readingNode) {
    Document draft;
    QSet<int> grouped;
    if (!data["nodes"].isArray() || !data["wires"].isArray()) return false;
    for (const auto& item : data["nodes"].toArray()) {
        const auto a = item.toObject();
        Node n{a["id"].toInt(), a["name"].toString(), {a["x"].toInt(), a["y"].toInt()}, {}, {}, {}};
        if (readingNode) *readingNode = n.id;
        if (n.id < 1 || n.id > 1000000000 || draft.nodes.contains(n.id) || n.name.isEmpty()) return false;
        for (const auto& label : a["inputs"].toArray()) n.inputs.append(label.toString());
        for (const auto& label : a["outputs"].toArray()) n.outputs.append(label.toString());
        const auto inputs = n.inputs, outputs = n.outputs;
        if (!n.generator.configure(a["generator"].toObject()).isEmpty() || !n.setType(a["type"].toString("node"))) return false;
        if (n.type == "stereo" && a.contains("depth_preview")) {
            if (!a["depth_preview"].isBool()) return false;
            n.depthPreview = a["depth_preview"].toBool();
        }
        if (n.type == "lidar" && a.contains("ray_mode")) {
            n.rayMode = a["ray_mode"].toString();
            if (!validRayMode(n.rayMode)) return false;
        }
        if (n.type == "sensorFusion") {
            n.algorithm = a["algorithm"].toString();
            if (n.algorithm != "kalman" && n.algorithm != "complementary") return false;
        }
        if (n.type == "group") {
            if (!a["collapsed"].isBool() || a["members"].toArray().isEmpty()) return false;
            n.collapsed = a["collapsed"].toBool();
            for (auto value : a["members"].toArray()) {
                const int child = value.toInt();
                if (!draft.nodes.contains(child) || child >= n.id || grouped.contains(child)) return false;
                grouped.insert(child);
                n.members.append(child);
            }
        }
        if (n.type == "groundFilter" && !n.configureGround(a).isEmpty()) return false;
        if (n.type == "imu" && outputs.contains("bodyOrientation")) n.hidden.clear();
        if ((n.type == "angularGain" || n.type == "feedback") && !n.angularGain.configure(a).isEmpty()) return false;
        if (n.type == "code") {
            n.code.file = a["file"].toString();
            n.code.roles = a["roles"].toObject();
            n.code.paths = a["paths"].toBool();
            if (!codeFileName(n.code.file) || outputs.isEmpty() || outputs.size() > 16 || inputs.size() > 16) return false;
            for (const auto& v : a["returns"].toArray()) n.code.returns << v.toString();
            if (outputs.size() == 1 ? !n.code.returns.isEmpty() : n.code.returns.size() != outputs.size()) return false;
            QSet<QString> names;
            for (int i = 0; i < outputs.size(); ++i) {
                if (outputs[i].isEmpty() || names.contains(outputs[i]) ||
                    !QStringList{"angle","angularSpeed","value","position"}.contains(n.code.returns.value(i,outputs[i]))) return false;
                names.insert(outputs[i]);
            }
            n.inputs = inputs;
            n.outputs = outputs;
            n.code.channels.clear();
            for (const auto& channel : a["channels"].toArray()) {
                if (signalType(channel.toString()).type.isEmpty()) return false;
                n.code.channels.append(channel.toString());
            }
            if (n.code.channels.size() != inputs.size()) return false;
        }
        if (n.givesPosition()) {
            if (n.type == "body" && !inputs.isEmpty()) return false;
            for (bool out : {false, true}) {
                const auto& stored = out ? outputs : inputs;
                auto& list = out ? n.outputs : n.inputs;
                if (stored.mid(0, list.size()) != list) return false;
                for (const auto& key : stored.mid(list.size())) {
                    const auto* c = ke::entityChannel(key.toStdString());
                    if (!c || list.contains(key) || (!out && !c->write)) return false;
                    list.append(key);
                }
            }
        }
        if (n.type == "encoder") {
            n.hidden.clear();
            if (!outputs.contains("abz")) n.hidden.append("out2");
        }
        if (n.type == "gamepad" && a.contains("hidden")) n.hidden.clear();
        const auto hidden = a["hidden"].toArray();
        for (bool output : {false, true}) {
            const int count = output ? n.outputs.size() : n.inputs.size();
            for (int i = 0; i < count; ++i) {
                const auto key = Node::portKey(output, i);
                if (n.configurablePorts() && hidden.contains(key)) n.hidden.append(key);
            }
        }
        n.hidden.sort();
        if (a.contains("pinned") && !a["pinned"].isBool()) return false;
        n.pinned = n.spatial() && a["pinned"].toBool();
        n.object = a["object"].toInt();
        if (n.object < 0 || (n.object && !n.takesObject())) return false;
        if (n.object && n.writesObject())
            for (const auto& other : draft.nodes)
                if (other.object == n.object && other.type == n.type) return false;
        const auto props = a["properties"].toObject();
        for (auto it = props.begin(); it != props.end(); ++it) n.properties.insert(it.key(), it.value().toString());
        draft.nodes.insert(n.id, n);
    }
    if (readingNode) *readingNode = 0;
    int ignored = 0;
    for (const auto& item : data["wires"].toArray()) {
        auto w = item.toObject();
        // Earlier drafts could retain a muted wire. Never reactivate a disabled port on load.
        if (!draft.nodes.value(w["from"].toInt()).shows(true, w["out"].toInt()) ||
            !draft.nodes.value(w["to"].toInt()).shows(false, w["in"].toInt())) continue;
        w.insert("action", "connect");
        if (!draft.apply(w, ignored).isEmpty()) return false;
    }
    *this = std::move(draft);
    return true;
}

// Reordering arguments preserves their wires by name. Never silently retarget a connected port.
QString Document::updateCode(int id, const QJsonObject& signature) {
    if (!nodes.contains(id) || nodes.value(id).type != "code") return "id";
    if (signature.contains("error")) return signature["error"].toString();
    Document draft = *this;
    auto& n = draft.nodes[id];
    const auto previous = n.inputs;
    n.inputs.clear();
    n.code.channels.clear();
    for (const auto& key : signature["names"].toArray()) n.inputs << key.toString();
    for (const auto& channel : signature["channels"].toArray()) n.code.channels << channel.toString();
    const auto priorOutputs = n.outputs;
    n.outputs.clear();
    n.code.returns.clear();
    for (const auto& key : signature["outputs"].toArray()) n.outputs << key.toString();
    for (const auto& type : signature["returns"].toArray()) n.code.returns << type.toString();
    if (n.outputs.isEmpty()) n.outputs = {signature["output"].toString()};
    else if (n.code.returns.size() != n.outputs.size()) return "compute";
    n.code.line = signature["line"].toInt(1);
    n.code.roles = signature["roles"].toObject();
    n.code.layers = signature["layers"].toArray();
    n.code.paths = signature["paths"].toBool();
    if (!n.spatial()) n.pinned = false;
    n.code.weightTest = signature["weight_test"].toBool() && !n.code.layers.isEmpty();
    if (!n.code.weightTest) n.code.weightMode = "trained";
    if (n.inputs.size() != n.code.channels.size() || n.outputs.first().isEmpty()) return "compute";
    for (auto& w : draft.wires) {
        if (w.to == id) w.in = n.inputs.indexOf(previous.value(w.in));
        if (w.from == id && (priorOutputs.size() > 1 || n.outputs.size() > 1))
            w.out = n.outputs.indexOf(priorOutputs.value(w.out));
        if (!draft.accepts(w))
            return uiText("Kinetica","Сначала отсоедините несовместимые провода правой кнопкой.");
    }
    *this = std::move(draft);
    return {};
}

// Parents are always created after their children. Walk once in reverse to include nested groups.
QSet<int> Document::descendants(QSet<int> roots) const {
    auto it = nodes.cend();
    while (it != nodes.cbegin()) {
        --it;
        if (roots.contains(it.key())) for (int child : it->members) roots.insert(child);
    }
    return roots;
}

QString Document::apply(const QJsonObject& a, int& selection) {
    const auto op = a["action"].toString();
    const int id = a["id"].toInt();
    const QString name = a["name"].toString().trimmed();
    if (op == "clear") {
        nodes.clear();
        wires.clear();
        selection = 0;
        return {};
    }
    if (op == "group") {
        // The group is a visual container. Signal wires keep their real endpoints.
        QSet<int> used;
        for (const auto& node : std::as_const(nodes)) for (int member : node.members) used.insert(member);
        Node group;
        group.type = "group";
        group.id = nodes.isEmpty() ? 1 : nodes.lastKey() + 1;
        group.name = name.isEmpty() ? QString(uiText("Kinetica","Группа %1")).arg(group.id) : name;
        group.collapsed = a["on"].toBool(true);
        if (group.id > 1000000000 || (a.contains("on") && !a["on"].isBool())) return "group";
        QPoint top(1000000,1000000);
        for (auto value : a["ids"].toArray()) {
            const int child = value.toInt();
            if (!nodes.contains(child) || used.contains(child)) return "ids";
            used.insert(child);
            group.members.append(child);
            const auto pos = nodes.value(child).pos;
            top = QPoint(std::min(top.x(),pos.x()),std::min(top.y(),pos.y()));
        }
        if (group.members.isEmpty()) return "ids";
        group.pos = {a["x"].toInt(top.x()),a["y"].toInt(top.y()-50)};
        if (group.pos.x() < -1000000 || group.pos.x() > 1000000 || group.pos.y() < -1000000 || group.pos.y() > 1000000) return "x, y";
        nodes.insert(group.id,group);
        selection = group.id;
        return {};
    }
    if (op == "add" || op == "move") {
        const int x = a["x"].toInt(1000001), y = a["y"].toInt(1000001);
        if (x < -1000000 || x > 1000000 || y < -1000000 || y > 1000000) return "x, y";
        if (op == "add") {
            const int next = nodes.isEmpty() ? 1 : nodes.lastKey() + 1;
            if (next > 1000000000) return "id";
            const QString title = name.isEmpty() ? QString(uiText("Kinetica", "Узел %1")).arg(next) : name;
            nodes.insert(next, Node{next, title, {x, y}, {uiText("Kinetica", "Вход")}, {uiText("Kinetica", "Выход")}, {}});
            selection = next;
        } else {
            if (!nodes.contains(id)) return "id";
            QSet<int> moving{id};
            for (auto value : a["ids"].toArray()) {
                if (!nodes.contains(value.toInt())) return "ids";
                moving.insert(value.toInt());
            }
            if (moving.size() > 1 || !nodes.value(id).members.isEmpty()) moving = descendants(moving);
            const auto delta = QPoint(x,y) - nodes.value(id).pos;
            for (int child : moving) {
                const auto p = nodes.value(child).pos + delta;
                if (p.x() < -1000000 || p.x() > 1000000 || p.y() < -1000000 || p.y() > 1000000) return "x, y";
            }
            for (int child : moving) nodes[child].pos += delta;
            selection = id;
        }
        return {};
    }
    if (op == "insert_scope") {
        const int from = a["from"].toInt(), out = a["out"].toInt(0);
        const int to = a["to"].toInt(), in = a["in"].toInt(0);
        const auto it = std::find_if(wires.cbegin(),wires.cend(),[&](const Wire& w) {
            return w.from == from && w.out == out && w.to == to && w.in == in;
        });
        if (it == wires.cend()) return "wire";
        const auto index = it - wires.cbegin();
        const auto channel = outputChannel(from,out);
        const auto type = signalType(channel).type;
        if (nodes.value(from).type == "node" || type.isEmpty() || type == "Texture" || type == "StereoCamera")
            return uiText("Kinetica", "Осциллографу нужен числовой сигнал.");
        const auto src = origin(*it);
        const auto label = nodes.value(src.from).outputs.value(src.out);
        const auto error = apply({{"action","add"},{"x",a["x"]},{"y",a["y"]},
                                  {"name",name.isEmpty() ? label : name}}, selection);
        if (!error.isEmpty()) return error;
        nodes[selection].setType("scope");
        // Keep the original destination and offset. Save upstream first for API replay.
        wires[index].from = selection;
        wires[index].out = 0;
        wires.insert(index, Wire{from,out,selection,0});
        return {};
    }
    if (op == "connect" || op == "disconnect" || op == "offset") {
        Wire link{a["from"].toInt(), a["out"].toInt(0), a["to"].toInt(), a["in"].toInt(0)};
        if (!name.isEmpty()) {
            if (a.contains("out")) return "name, out";
            link.out = nodes.value(link.from).outputs.indexOf(name);
            if (!a.contains("in") && nodes.value(link.to).writesObject()) {
                link.in = nodes.value(link.to).matchPort(false, name);
                if (link.in < 0) return uiText("Kinetica", "Нет однозначной пары. Укажите совместимый порт.");
            }
        }
        if (link.from == link.to || !nodes.contains(link.from) || !nodes.contains(link.to) ||
            link.out < 0 || link.out >= nodes.value(link.from).outputs.size() ||
            link.in < 0 || link.in >= nodes.value(link.to).inputs.size()) return "from/out, to/in";
        if (op != "disconnect" && (!nodes.value(link.from).available(true, link.out) ||
            !nodes.value(link.to).available(false, link.in))) return uiText("Kinetica", "Свойство недоступно у объекта.");
        if (op != "disconnect" && !accepts(link))
            return QString(uiText("Kinetica", "Несовместимые порты: %1 → %2.")).arg(
                nodes.value(link.from).outputs[link.out], nodes.value(link.to).inputs[link.in]);
        const bool position = link.in == 1 && nodes.value(link.to).type == "cube";
        if (op == "offset" || a.contains("offset")) {
            const auto v = a["offset"].toArray();
            if (!position || v.size() != 3) return "offset";
            for (int i = 0; i < 3; ++i) {
                const double value = v[i].toDouble();
                if (!v[i].isDouble() || !std::isfinite(value) || std::abs(value) > 1e6) return "offset";
                link.offset[i] = value;
            }
        }
        for (auto it = wires.begin(); it != wires.end(); ++it) {
            if (it->to != link.to || it->in != link.in) continue;
            if (it->from != link.from || it->out != link.out)
                return uiText("Kinetica", "Вход занят. Добавьте ещё один вход или отсоедините провод правой кнопкой.");
            if (op == "disconnect") {
                wires.erase(it);
                for (bool out : {false, true}) {
                    auto& endpoint = nodes[out ? link.from : link.to];
                    const int index = out ? link.out : link.in;
                    if (!endpoint.available(out, index) && !connected(endpoint.id, out, index))
                        endpoint.hidden.append(Node::portKey(out, index));
                    endpoint.hidden.sort();
                }
            } else if (op == "offset") it->offset = link.offset;
            return {};
        }
        if (op != "connect") return "wire";
        wires.append(link);
        const auto& destination = *nodes.constFind(link.to);
        const bool probe = destination.type == "scope";
        if (probe && std::any_of(wires.cbegin(), wires.cend(), [this](const Wire& w) {
                return nodes.constFind(w.from)->type == "scope" && !accepts(w);
            })) {
            wires.removeLast();
            return uiText("Kinetica", "Несовместимые порты");
        }
        const bool checkRoutes = destination.type == "cube" || probe;
        QStringList cycle;
        if (checkRoutes) routes(&cycle);
        if (cycle.isEmpty() && destination.depends()) computeOrder(&cycle);
        if (!cycle.isEmpty()) {
            wires.removeLast();
            return QString(uiText("Kinetica", "Замкнутая цепь %1. Выберите независимый источник.")).arg(cycle.join(" → "));
        }
        if (!nodes.value(link.from).shows(true, link.out)) nodes[link.from].hidden.removeAll(Node::portKey(true, link.out));
        if (!nodes.value(link.to).shows(false, link.in)) nodes[link.to].hidden.removeAll(Node::portKey(false, link.in));
        return {};
    }
    if (!nodes.contains(id)) return "id";
    auto& n = nodes[id];
    const bool remove = a["remove"].toBool();
    if (op == "depth_preview") {
        if (n.type != "stereo" || !a["on"].isBool()) return "depth_preview";
        n.depthPreview = a["on"].toBool();
        return {};
    }
    if (op == "lidar") {
        if (n.type != "lidar") return "type";
        const auto mode = a["ray_mode"].toString();
        if (!validRayMode(mode)) return "ray_mode";
        n.rayMode = mode;
        return {};
    }
    if (op == "pin") {
        if (!n.spatial() || !a["on"].isBool()) return "pin";
        n.pinned = a["on"].toBool();
        return {};
    }
    if (op == "fold") {
        if (n.type != "group" || !a["on"].isBool()) return "group";
        n.collapsed = a["on"].toBool();
        selection = id;
        return {};
    }
    if (op == "ungroup" || (op == "delete" && n.type == "group")) {
        if (n.type != "group") return "group";
        const auto members = n.members;
        nodes.remove(id);
        for (auto& parent : nodes) if (parent.members.removeOne(id)) parent.members.append(members);
        selection = 0;
        return {};
    }
    if (n.type == "group" && op != "rename") return "group";
    if (op == "delete") {
        // A scope observes one wire. Keep the immediate upstream port (possibly
        // another scope) and each consumer's input and position offset.
        if (n.type == "scope") {
            const auto input = std::find_if(wires.cbegin(), wires.cend(),
                                            [id](const Wire& w) { return w.to == id; });
            if (input != wires.cend()) {
                const Wire source = *input;
                for (auto& w : wires) if (w.from == id) {
                    w.from = source.from;
                    w.out = source.out;
                }
            }
        }
        QSet<int> removed{id};
        for (auto& parent : nodes) {
            if (parent.members.removeIf([&](int child){ return removed.contains(child); }) && parent.members.isEmpty())
                removed.insert(parent.id);
        }
        for (int child : removed) nodes.remove(child);
        wires.removeIf([&](const Wire& w) { return w.from == id || w.to == id; });
        if (selection == id) selection = 0;
    } else if (op == "port") {
        if (!n.configurablePorts()) return "type";
        const QString side = a["side"].toString();
        const bool output = side == "out";
        const int i = name.isEmpty() ? a["index"].toInt(-1) : (output ? n.outputs : n.inputs).indexOf(name);
        if (side == "all") {
            n.hidden.removeIf([&](const QString& key) { return !n.missing.contains(key); });
        } else if ((!output && side != "in") || i < 0 || i >= (output ? n.outputs.size() : n.inputs.size()) ||
                 !a["visible"].isBool()) return "side, index, visible";
        else if (a["visible"].toBool() && !n.available(output, i)) return uiText("Kinetica", "Свойство недоступно у объекта.");
        else if (a["visible"].toBool()) n.hidden.removeAll(Node::portKey(output, i));
        else if (n.shows(output, i)) {
            // One document edit: undo restores the port, its wires and their offsets together.
            wires.removeIf([&](const Wire& w) {
                return output ? w.from == id && w.out == i : w.to == id && w.in == i;
            });
            n.hidden.append(Node::portKey(output, i));
            n.hidden.sort();
        }
        selection = id;
    } else if (op == "bind") {
        const int target = a["object"].toInt(-1);
        if (target < 0 || !n.takesObject()) return "object";
        if (target && n.writesObject())
            for (const auto& other : std::as_const(nodes))
                if (other.id != id && other.type == n.type && other.object == target)
                    return uiText("Kinetica", "Этим объектом уже управляет другой узел.");
        n.object = target;
        selection = id;
    } else if (op == "type" || op == "generator" || op == "angularGain" || op == "feedback" || op == "sensorFusion" || op == "groundFilter") {
        const Node old = n;
        const auto kind = op == "type" ? a["type"].toString() : op;
        if (op != "type" && n.type != op) return "type";
        if (kind == "group") return "group";
        if (kind == "stereo") {
            if (a.contains("depth_preview") && !a["depth_preview"].isBool()) return "depth_preview";
            n.depthPreview = a["depth_preview"].toBool(old.type == kind && old.depthPreview);
        }
        if (kind == "lidar") {
            const auto mode = a.contains("ray_mode") ? a["ray_mode"].toString() :
                              old.type == "lidar" ? old.rayMode : QStringLiteral("live");
            if (!validRayMode(mode)) return "ray_mode";
            n.rayMode = mode;
        }
        if (kind == "sensorFusion") {
            const auto method = a.contains("algorithm") ? a["algorithm"].toString() : n.algorithm;
            if (method != "kalman" && method != "complementary") return "algorithm";
            n.algorithm = method;
        }
        if (kind == "groundFilter") {
            const auto error = n.configureGround(a);
            if (!error.isEmpty()) return error;
        }
        if (kind == "angularGain" || kind == "feedback") {
            const auto error = n.angularGain.configure(a);
            if (!error.isEmpty()) return error;
        }
        if (kind == "generator") {
            const auto error = n.generator.configure(a);
            if (!error.isEmpty()) return error;
        }
        if (!n.setType(kind)) return "type";
        if (!n.spatial()) n.pinned = false;
        if (kind == "code" && old.type != "code") {
            n.code.file = a["file"].toString(QString("node_%1.py").arg(id));
            if (!codeFileName(n.code.file)) { n = old; return "file"; }
        }
        if (n.type != old.type) n.object = 0;
        if (n.depends() && computeOrder().isEmpty()) { n = old; return "cycle"; }
        for (const Wire& w : wires) {
            if (!accepts(w) || ((old.givesPosition() || old.type == "gamepad" || kind == "gamepad") &&
                                w.from == id && old.outputs.value(w.out) != n.outputs.value(w.out))) {
                n = old;
                return uiText("Kinetica", "Сначала отсоедините несовместимые провода правой кнопкой.");
            }
        }
        selection = id;
    } else if (op == "rename") {
        if (name.isEmpty()) return "name";
        n.name = name;
    } else if (op == "input" || op == "output") {
        if (n.type != "node") return uiText("Kinetica", "Порты задаёт тип узла.");
        const bool output = op == "output";
        QStringList& labels = output ? n.outputs : n.inputs;
        const int i = a["index"].toInt(int(labels.size()));
        if (i < 0 || i > labels.size() || (remove && i == labels.size())) return "index";
        if (remove) {
            labels.removeAt(i);
            for (auto it = wires.begin(); it != wires.end();) {
                if ((output ? it->from : it->to) != id) { ++it; continue; }
                auto& at = output ? it->out : it->in;
                if (at == i) it = wires.erase(it);
                else { if (at > i) --at; ++it; }
            }
        } else {
            if (name.isEmpty() || (labels.contains(name) && labels.indexOf(name) != i))
                return uiText("Kinetica", "Укажите уникальное имя порта.");
            if (i == labels.size()) labels.append(name);
            else labels[i] = name;
        }
    } else if (op == "property") {
        if (name.isEmpty()) return "name";
        const QString old = a["previous"].toString();
        if (!old.isEmpty() && old != name) {
            if (!n.properties.contains(old) || n.properties.contains(name)) return uiText("Kinetica", "Имя свойства уже занято.");
            n.properties.remove(old);
        }
        if (remove) n.properties.remove(name);
        else n.properties[name] = a["value"].toString();
    } else return "action";
    return {};
}

} // namespace graphui
