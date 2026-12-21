// Sample graph sources and route their typed signals on the simulation thread.
#include "NodeGraphPreview.h"
#include "UiLanguage.h"
#include "Gamepad.h"
#include "CoreJson.h"
#include "scene/Assembly.h"
#include "scene/SensorSpec.h"
#include "scene/PhysicsSettings.h"
#include "sim/RobotWorld.h"
#include "sim/Frame.h"

#include <QJsonArray>
#include <algorithm>
#include <cmath>

namespace graphui {

static ke::GraphPlan planFor(const Document& doc) {
    auto data = doc.json();
    auto nodes = data["nodes"].toArray();
    int i = 0;
    for (const auto& n : doc.nodes) {
        if (!n.missing.isEmpty()) {
            auto card = nodes.at(i).toObject();
            card.insert("missing", QJsonArray::fromStringList(n.missing));
            nodes[i] = card;
        }
        ++i;
    }
    data.insert("nodes",nodes);
    return ke::GraphPlan::compile(coreValue(data));
}

Preview::Preview() {
    setEvaluator([this](int id, const ke::Value& args, int64_t ns) { return evaluate(id,args,ns); });
}

void Preview::sync(const Document& doc, bool keepMeasurements) {
    const auto plan = planFor(doc);
    const auto oldScripts = scripts_;
    auto oldHosts = std::move(hosts_);
    auto oldErrors = std::move(codeErrors_);
    hosts_.clear();
    GraphRuntime::sync(plan,keepMeasurements);
    // Retain the interpreter only for the same program, authority, signature and resolved inputs.
    paths_.clear();
    networks_.clear();
    for (const auto& n : doc.nodes) if (n.type == "code") {
        const auto id = n.id;
        Host& next = hosts_[id];
        next.spec = n.code;
        for (const auto& input : scripts_.at(id).inputs)
            next.inputObjects.push_back(input.first ? plan.nodes.at(input.first).object : 0);
        auto old = oldHosts.find(id);
        if (!keepMeasurements || old == oldHosts.end() || !oldScripts.count(id)) continue;
        const auto& spec = old->second.spec;
        const auto& script = oldScripts.at(id);
        if (spec.path == n.code.path && spec.source == n.code.source && spec.enabled == n.code.enabled &&
            spec.error == n.code.error && spec.weightMode == n.code.weightMode && spec.file == n.code.file &&
            spec.channels == n.code.channels && spec.returns == n.code.returns && spec.roles == n.code.roles &&
            next.inputObjects == old->second.inputObjects &&
            script.outputs == scripts_.at(id).outputs && script.inputs == scripts_.at(id).inputs) {
            next.worker = std::move(old->second.worker);
            if (oldErrors.count(id)) codeErrors_[id] = oldErrors.at(id);
        }
    }
}

void Preview::syncAlgorithms(const Document& doc) {
    for (const auto& n : doc.nodes) if (n.type == "sensorFusion") selectFusion(n.id,n.algorithm == "kalman");
}

void Preview::syncTraces(const Document& doc) {
    GraphRuntime::syncTraces(planFor(doc));
}

bool Preview::reloadCode(int id, const CodeSpec& spec) {
    if (!hosts_.count(id)) return false;
    hosts_.at(id).spec = spec;
    hosts_.at(id).worker.reset();
    clearResult(id);
    networks_.remove(id);
    paths_.remove(id);
    return true;
}

ke::Value Preview::evaluate(int id, const ke::Value& args, int64_t ns) {
    auto& script = hosts_.at(id);
    const auto previous = paths_.take(id);
    if (!script.spec.enabled || !script.spec.error.isEmpty()) return {};
    if (!script.worker) script.worker = std::make_shared<CodeWorker>(script.spec);
    auto reply = script.worker->evaluate(coreJson(args).toArray(),ns);
    if (script.spec.paths) {
        if (reply["paths"].isObject()) {
            auto plan = reply["paths"].toObject();
            plan.insert("sample_ns", qint64(ns));
            paths_.insert(id, plan);
        } else if (reply["paths"].isUndefined() && !previous.isEmpty()) {
            const qint64 age = ns - previous["sample_ns"].toInteger();
            if (age >= 0 && age < 300000000) paths_.insert(id, previous);
        }
    }
    if (reply["network"].isNull()) networks_.remove(id);
    else if (reply["network"].isObject()) {
        auto frame = reply["network"].toObject();
        frame.insert("sample_ns", qint64(ns));
        networks_.insert(id,frame);
    }
    // Keep large network frames on the display side of the boundary.
    reply.remove("network");
    reply.remove("paths");
    return coreValue(reply);
}

// The GUI reads one device. The simulation thread receives only the sampled values.
void Preview::setGamepad(const Gamepad* pad) {
    padName_ = pad ? QString::fromStdString(pad->name()) : QString{};
    for (const auto& key : gamepadChannels()) {
        const double value = !pad ? 0.0 : key == "connected" ? 1.0 : pad->value(key.toStdString());
        controls_[key.toStdString()] = ke::Real(std::clamp(value, -1.0, 1.0));
    }
}

void Preview::copySamples(Preview& other, const QSet<int>& visible) {
    // Transfer only changed, visible histories while holding the playback lock.
    if (other.trailTimeNs_ < trailTimeNs_) trails_.clear();
    trailTimeNs_ = other.trailTimeNs_;
    for (auto it = trails_.begin(); it != trails_.end();)
        if (!visible.contains(it->first) || !other.trails_.count(it->first)) it = trails_.erase(it);
        else ++it;
    for (int id : visible) {
        const auto src = other.trails_.find(id);
        if (src == other.trails_.end()) continue;
        auto& dest = trails_[id];
        if (dest.empty() || dest.back().ns != src->second.back().ns) dest = src->second;
    }
    codeErrors_ = other.codeErrors_;
    networks_ = other.networks_;
    paths_ = other.paths_;
    for (const auto& [id,script] : other.scripts_) if (!other.results_.count(id)) {
        networks_.remove(id);
        paths_.remove(id);
    }
    results_ = other.results_;
    padName_ = other.padName_;
    controls_ = other.controls_;
    pins_ = other.pins_;
    samples_ = other.samples_;
    rotations_ = other.rotations_;
    scans_ = other.scans_;
    scanPoses_ = other.scanPoses_;
    positions_ = other.positions_;
    fields_ = other.fields_;
    for (auto& [id, trace] : traces_) {
        auto otherTrace = other.traces_.find(id);
        if (otherTrace == other.traces_.end()) continue;
        auto& pending = otherTrace->second.pending;
        trace.pending.swap(pending);
        pending.clear();
    }
}

QJsonValue Preview::sampled(int id, const QString& key) const {
    const auto sample = GraphRuntime::sampled(id,key.toStdString());
    return sample.isNull() ? QJsonValue(QJsonValue::Undefined) : coreJson(sample);
}

// Inspect the producer before any receiver offset. A numeric zero is a sample.
QJsonObject Preview::wireSample(const Document& doc, const Wire& wire) const {
    const auto& src = *doc.nodes.constFind(wire.from);
    const auto& dst = *doc.nodes.constFind(wire.to);
    const bool enabled = src.available(true,wire.out) && dst.available(false,wire.in);
    QJsonObject sample{{"enabled",enabled},{"from_port",src.outputs[wire.out]},{"to_port",dst.inputs[wire.in]}};
    const auto origin = doc.origin(wire);
    const auto producer = doc.nodes.constFind(origin.from);
    if (!enabled) sample.insert("state","unavailable");
    else if (producer == doc.nodes.cend()) sample.insert("state","waiting");
    else if (producer->type == "node") sample.insert("state","untyped");
    else {
        const auto type = signalType(producer->channel(true,origin.out));
        const auto role = producer->portRole(true,origin.out);
        if (!role.isEmpty()) sample.insert("role",role);
        sample.insert("type",type.type);
        sample.insert("unit",type.unit);
        const auto error = codeErrors_.count(producer->id) ? codeError(producer->id) : producer->code.error;
        if (producer->type == "code" && !error.isEmpty()) {
            sample.insert("state","error");
            sample.insert("error",error);
        } else if (producer->type == "code" && !producer->code.enabled) {
            sample.insert("state","disabled");
        } else {
            const auto data = sampled(wire.from,src.outputs[wire.out]);
            if (data.isUndefined() || data.isNull()) sample.insert("state","waiting");
            else {
                sample.insert("state","sampled");
                sample.insert("value",data);
                if (const auto* rays = scan(origin.from)) sample.insert("sample_ns",qint64(rays->sampleNs));
                else if (const auto* s = reading(origin.from); s && !producer->givesPosition())
                    sample.insert("sample_ns",qint64(s->sampleNs));
            }
        }
    }
    return sample;
}

QJsonObject Preview::snapshot(const Document& doc) const {
    auto result = doc.json();
    auto links = result["wires"].toArray();
    for (int i = 0; i < links.size(); ++i) {
        const auto& w = doc.wires[i];
        auto link = links.at(i).toObject();
        const auto sample = wireSample(doc,w);
        for (auto it = sample.begin(); it != sample.end(); ++it) link.insert(it.key(),it.value());
        links[i] = link;
    }
    result.insert("wires", links);
    QJsonArray nodes;
    for (const auto& entry : result["nodes"].toArray()) {
        auto node = entry.toObject();
        QJsonObject values;
        const auto& n = *doc.nodes.constFind(node["id"].toInt());
        QJsonArray ports;
        if (n.type != "node") for (bool out : {false, true}) {
            const auto& list = out ? n.outputs : n.inputs;
            for (int i = 0; i < list.size(); ++i) {
                const auto& key = list[i];
                const auto type = signalType(n.type == "scope" ? doc.outputChannel(n.id,0) : n.channel(out,i));
                ports.append(QJsonObject{{"name",key},{"side",out ? "out" : "in"},{"index",i},
                    {"type",n.type == "scope" && type.type.isEmpty() ? "Numeric" : type.type},{"unit",type.unit},
                    {"available",n.available(out,i)},{"visible",n.shows(out,i)}});
                const auto role = n.portRole(out,i);
                if (!role.isEmpty()) {
                    auto port = ports.last().toObject();
                    port.insert("role",role);
                    ports[ports.size()-1] = port;
                }
                if (out && n.available(out,i)) values.insert(key, sampled(n.id,key));
            }
        }
        node.insert("ports", ports);
        if (const auto* frame = scan(n.id)) node.insert("sample_ns",qint64(frame->sampleNs));
        if (n.type == "gamepad") node.insert("device", padName_);
        if (n.type == "code") {
            node.insert("path",n.code.path);
            node.insert("enabled",n.code.enabled);
            if (paths_.contains(n.id)) node.insert("paths", paths_.value(n.id));
            if (!n.code.layers.isEmpty()) {
                node.insert("layers",n.code.layers);
                if (n.code.weightTest) node.insert("weight_mode",n.code.weightMode);
                if (networks_.contains(n.id)) node.insert("network",networks_.value(n.id));
            }
            const auto error = codeErrors_.count(n.id) ? codeError(n.id) : n.code.error;
            if (!error.isEmpty()) node.insert("error",error);
        }
        if (const auto* s = reading(n.id)) {
            if (n.type == "cube" && s->oriented) values.insert("orientation", QJsonArray{s->orientation.w,s->orientation.x,s->orientation.y,s->orientation.z});
            node.insert("sample_ns", qint64(s->sampleNs));
        }
        if (!values.isEmpty()) node.insert("values", values);
        nodes.append(node);
    }
    result.insert("nodes", nodes);
    return result;
}

} // namespace graphui
