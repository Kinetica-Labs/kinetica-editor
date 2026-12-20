// Sample graph sources and route their typed signals on the simulation thread.
#include "sim/GraphRuntime.h"
#include "math/ElementaryFunctions.h"
#include "scene/GraphSignal.h"
#include "scene/Assembly.h"
#include "scene/SensorSpec.h"
#include "scene/PhysicsSettings.h"
#include "sim/RobotWorld.h"
#include "sim/Frame.h"

#include <algorithm>
#include <cmath>

namespace ke {

DemoImu::DemoImu() {
    // Complete the stationary calibration before showing the first sample.
    for (int i = 0; i <= int(AttitudeFilter::kStillSeconds * 1000); ++i) sample({0, 0, 0});
}

void DemoImu::sample(const Vector3& rate) {
    // Body-frame rate, gravity along world -Z. No translation in this example.
    pose = (pose * Quaternion::fromRotationVector(rate * Real(.001))).normalized();
    sensor.run(++ticks * 1000000, pose.conjugate().rotate({0, 0, Real(9.80665)}), rate);
    filter.update(sensor.accel(), sensor.gyro(), .001);
}

void GraphRuntime::sync(const GraphPlan& doc, bool keepMeasurements) {
    // Editing a preview preserves its clock and must release any previously driven outputs.
    // A new run starts from a fresh runtime.
    // A wiring edit during Pause cannot produce a new sensor reading. Keep only
    // samples whose node and scene device still match, and only within one run.
    for (auto it = samples_.begin(); it != samples_.end();) {
        const int id = it->first;
        const auto n = doc.nodes.find(id);
        if (keepMeasurements && n != doc.nodes.cend() && n->second.object &&
            ((n->second.type == "encoder" && n->second.available(true,0) && encoders_.count(id) && encoders_.at(id) == n->second.object) ||
             (n->second.type == "imu" && get(sensors_,id) == n->second.object))) ++it;
        else it = samples_.erase(it);
    }
    // A disabled input releases the material override. Movement holds the last commanded pose.
    for (const auto& route : std::as_const(routes_))
        if (route.destination->write)
            restore_[{get(targets_,route.wire.to), route.destination->name}] = route.destination;
    auto previous = std::move(feedback_);
    feedback_.clear();
    tilts_.clear();
    means_.clear();
    computeOrder_ = doc.order;
    scripts_.clear();
    results_.clear();
    codeErrors_.clear();
    headings_.clear();
    gains_.clear();
    generators_.clear();
    gamepads_.clear();
    feeds_.clear();
    for (auto it = attitudes_.begin(); it != attitudes_.end();) {
        if (!keepMeasurements || get(sensors_,it->first) != (!doc.nodes.count(it->first) ? 0 : doc.nodes.at(it->first).object))
            it = attitudes_.erase(it);
        else ++it;
    }
    rotations_.clear();
    scans_.clear();
    scanPoses_.clear();
    filters_.clear();
    auto oldFusions = std::move(fusions_);
    fusions_.clear();
    const auto oldReceivers = std::move(receivers_);
    const auto oldSensors = std::move(sensors_);
    receivers_.clear();
    lidars_.clear();
    stereoCameras_.clear();
    sensors_.clear();
    encoders_.clear();
    auto oldCounters = std::move(counters_);
    counters_.clear();
    pins_.clear();
    for (const auto& [joint, wire] : drives_) release_.insert(joint);
    drives_.clear();
    if (!keepMeasurements) trails_.clear();
    else for (auto it = trails_.begin(); it != trails_.end();) {
        const int id = it->first;
        const auto n = doc.nodes.find(id);
        if (n != doc.nodes.cend() &&
            ((n->second.type == "body" && get(readers_,id) == n->second.object && n->second.object) ||
             (n->second.type == "cube" && get(targets_,id) == n->second.object && n->second.object))) ++it;
        else it = trails_.erase(it);
    }
    targets_.clear();
    readers_.clear();
    routes_.clear();
    fields_.clear();
    positions_.clear();
    syncTraces(doc);
    for (auto it = sources_.begin(); it != sources_.end();) {
        const auto n = doc.nodes.find(it->first);
        if (!keepMeasurements || n == doc.nodes.end() || n->second.type != "imu" || n->second.object) it = sources_.erase(it);
        else ++it;
    }
    for (const auto& [nodeId,n] : doc.nodes) {
        if (n.type == "code") {
            auto& script = scripts_[n.id];
            script.returns = n.returns;
            script.outputs = n.outputs;
            script.inputs.resize(n.inputs.size());
        }
        if (n.type == "tiltX") tilts_.emplace(n.id,0);
        if (n.type == "meanAngle") means_.try_emplace(n.id);
        if (n.type == "feedback") feedback_[n.id].settings = n.angularGain;
        if (n.type == "headingError") headings_.try_emplace(n.id);
        if (n.type == "angularGain") gains_.emplace(n.id, GainInput{{}, n.angularGain});
        if (n.type == "gamepad") gamepads_.insert(n.id);
        if (n.type == "generator") generators_.emplace(n.id, n.generator);
        if (n.type == "encoder" && n.object && n.available(true, 0)) encoders_.emplace(n.id, n.object);
        if (n.type == "gnss" && n.object) receivers_[n.id] = n.object;
        if (n.type == "lidar" && n.object) lidars_[n.id] = n.object;
        if (n.type == "stereo" && n.object && n.available(true,0)) stereoCameras_[n.id] = n.object;
        if (n.type == "sensorFusion") fusions_.try_emplace(n.id);
        if (n.type == "groundFilter") {
            auto& filter = filters_[n.id];
            filter.pivotHeight = Real(n.pivotHeight);
            filter.tolerance = Real(n.tolerance);
        }
        if (n.type == "imu") {
            if (n.object) sensors_[n.id] = n.object;
            else sources_.try_emplace(n.id);
        }
        if (n.type == "cube" && n.object) targets_[n.id] = n.object;
        if (n.type == "body" && n.object) readers_[n.id] = n.object;
        if (n.givesPosition() && n.object) {
            for (int i = 0; i < int(n.outputs.size()); ++i) {
                if (!n.shows(true, i) || !n.available(true, i)) continue;
                const auto& key = n.outputs[i];
                if (const auto* c = entityChannel(key); c && c->read)
                    fields_[n.id].emplace(key, Field{c, {}});
            }
        }
    }

    for (const auto& w : doc.wires) {
        if (!w.from) continue;
        const auto& target = doc.nodes.at(w.to);
        const auto& src = doc.nodes.at(w.from);
        if (src.available(true, w.out)) {
            if (target.type == "sensorFusion") {
                auto& f = fusions_.at(w.to);
                (w.in == 0 ? f.fix : w.in == 1 ? f.accel : f.attitude) = w.from;
            }
            if (target.type == "groundFilter") {
                auto& filter = filters_.at(w.to);
                (w.in == 0 ? filter.lidar : filter.imu) = w.from;
            }
            if (target.type == "counter" && encoders_.count(w.from)) {
                auto& c = counters_[w.to];
                c.source = w.from;
                c.object = encoders_.at(w.from);
                const auto prev = oldCounters.find(w.to);
                if (keepMeasurements && prev != oldCounters.end() && prev->second.object == c.object &&
                    prev->second.source == c.source) c = prev->second;
            }
            if (target.type == "code") scripts_.at(w.to).inputs[w.in] = {w.from,src.outputs[w.out]};
            if (target.type == "tiltX") tilts_.at(w.to) = w.from;
            if (target.type == "meanAngle") means_.at(w.to)[w.in] = {w.from,src.outputs[w.out]};
            if (target.type == "feedback") feedback_.at(w.to).sources[w.in] = {w.from,src.outputs[w.out]};
            if (target.type == "headingError") {
                auto& input = headings_.at(w.to);
                (w.in == 0 ? input.measured : input.target) = w.from;
            }
            if (target.type == "angularGain") gains_.at(w.to).source = {w.from,src.outputs[w.out]};
        }
        if (target.type == "joint" && target.object && src.available(true, w.out) && target.available(false, w.in)) {
            drives_.emplace(target.object, Drive{w.to,{w.from,src.outputs[w.out]}});
            release_.erase(target.object);
        }
    }
    for (auto& [id,f] : fusions_) {
        const auto old = oldFusions.find(id);
        if (keepMeasurements && old != oldFusions.end() && f.fix == old->second.fix &&
            get(oldReceivers,f.fix) == get(receivers_,f.fix) && get(oldSensors,f.accel) == get(sensors_,f.accel) &&
            get(oldSensors,f.attitude) == get(sensors_,f.attitude) &&
            f.accel == old->second.accel && f.attitude == old->second.attitude) f.filter = old->second.filter;
        selectFusion(id,doc.nodes.at(id).algorithm == "kalman");
    }
    for (const auto& w : doc.routes) {
        const auto& target = doc.nodes.at(w.to);
        const auto& source = doc.nodes.at(w.from);
        if (!source.available(true, w.out) || !target.available(false, w.in)) continue;
        const auto& key = target.inputs[w.in];
        if (key == "orientation" && !target.object) feeds_[w.to] = get(feeds_,w.from,w.from);
        if (target.object) {
            restore_.erase({target.object, key});
            if (const auto* c = entityChannel(key))
                routes_.push_back({w, source.outputs[w.out], c});
        }
    }
    // Tuning gains on pause keeps the reference captured at the start of this run.
    if (keepMeasurements) for (auto& [id, state] : feedback_) {
        const auto it = previous.find(id);
        if (it == previous.end() || it->second.sources != state.sources) continue;
        const auto settings = state.settings;
        state = it->second;
        state.settings = settings;
    }
    advanceDevices(0);
    generate(lastMs_ * 1000000);
    if (!keepMeasurements) compute(lastMs_ * 1000000, false);
}

void GraphRuntime::advance(int milliseconds) {
    advanceDevices(milliseconds);
    lastMs_ += milliseconds;
    generate(lastMs_ * 1000000);
    compute(lastMs_ * 1000000);
    record(lastMs_ * 1000000);
}

void GraphRuntime::generate(int64_t ns) {
    for (const auto& [id, g] : generators_) {
        auto& s = samples_[id];
        s.sampleNs = ns;
        s.value = Real(g.at(ns * 1e-9));
        const Vector3 axis(g.axis == "x" ? 1 : 0, g.axis == "y" ? 1 : 0, g.axis == "z" ? 1 : 0);
        if (g.signal == "position") positions_.insert_or_assign(id, axis * s.value);
        else if (g.signal == "orientation") {
            s.orientation = Quaternion::fromAxisAngle(axis, s.value * kPi / 180).normalized();
            s.oriented = true;
        } else if (g.signal == "accel") s.a = axis * s.value;
        else if (g.signal == "gyro") s.b = axis * s.value;
    }
}

void GraphRuntime::advanceDevices(int milliseconds) {
    for (auto& [id, source] : sources_) {
        for (int i = 0; i < milliseconds; ++i) {
            const double t = source.ticks * .001 + id * .37;
            source.sample({Real(.72 * ke::sin(t * 1.4)), Real(.55 * ke::cos(t * .96)), Real(.8)});
        }
        auto& sample = samples_[id];
        sample.a = source.sensor.accel();
        sample.b = source.sensor.gyro();
        sample.sampleNs = source.sensor.sampleNs();
        sample.oriented = source.filter.ready();
        sample.orientation = source.filter.orientation();
    }
}

double GraphRuntime::Feedback::update(int64_t ns, double a, double b) {
    const std::array<double,2> inputs{a,b};
    if (lastNs < 0 || ns < lastNs) {
        zero = previous = inputs;
        rate = {};
    } else if (ns > lastNs) {
        const double dt = (ns - lastNs) * 1e-9;
        for (int i = 0; i < 2; ++i)
            rate[i] += settings.smoothing * ((inputs[i] - previous[i]) / dt - rate[i]);
    }
    lastNs = ns;
    previous = inputs;
    const double u = settings.gain * (a - zero[0]) + settings.derivative * rate[0] +
                     settings.gainB * (b - zero[1]) + settings.derivativeB * rate[1];
    return std::clamp(u, -settings.limit, settings.limit);
}

void GraphRuntime::clearResult(int id) {
    samples_.erase(id);
    results_.erase(id);
    codeErrors_.erase(id);
}

void GraphRuntime::runCode(int id, const Script& script, int64_t ns) {
    samples_.erase(id);
    results_.erase(id);
    if (!evaluate_ || codeErrors_.count(id)) return;
    Value inputs = Value::list();
    for (const auto& [source, channel] : script.inputs) {
        if (!source) return;
        auto arg = sampled(source,channel);
        if (arg.isNull()) return;
        inputs.push(std::move(arg));
    }
    const auto reply = evaluate_(id,inputs,ns);
    if (reply.isNull()) return;
    if (reply.has("error")) {
        codeErrors_[id] = reply["error"].text("Code worker failed");
        return;
    }
    const auto& values = reply["values"].items();
    const bool single = script.returns.empty();
    if (!single && values.size() != script.outputs.size()) {
        codeErrors_[id] = "Invalid number of outputs";
        return;
    }
    std::map<std::string,ChannelValue> outputs;
    for (size_t i = 0; i < script.outputs.size(); ++i) {
        const auto& key = script.outputs[i];
        const auto& kind = single ? key : script.returns[i];
        const auto& item = single ? reply["value"] : values[i];
        if (kind == "position") {
            const auto& xyz = item.items();
            if (item.type() != Value::Type::List || xyz.size() != 3 ||
                !std::all_of(xyz.begin(), xyz.end(), [](const Value& axis) {
                    return axis.type() == Value::Type::Number && std::abs(axis.number()) <= WorldLimits::reach;
                })) {
                codeErrors_[id] = "Invalid position " + key;
                return;
            }
            outputs.emplace(key, Vector3(Real(xyz[0].number()), Real(xyz[1].number()), Real(xyz[2].number())));
            continue;
        }
        const auto v = Real(item.number());
        if (item.type() != Value::Type::Number || !std::isfinite(v) ||
            (kind == "angularSpeed" && std::abs(v) > WorldLimits::speed)) {
            codeErrors_[id] = "Invalid output " + key;
            return;
        }
        outputs.emplace(key,v);
    }
    auto& sample = samples_[id];
    sample.sampleNs = ns;
    const auto& first = outputs.at(script.outputs.front());
    if (const auto* v = std::get_if<Real>(&first)) sample.value = *v;
    else if (const auto* p = std::get_if<Vector3>(&first)) sample.a = *p;
    results_[id] = std::move(outputs);
}

void GraphRuntime::compute(int64_t ns, bool running) {
    for (int id : computeOrder_) {
        if (running && scripts_.count(id)) runCode(id, scripts_.at(id), ns);
        if (tilts_.count(id)) {
            const auto source = tilts_.at(id);
            const auto v = value(source, "orientation");
            const auto* q = std::get_if<Quaternion>(&v);
            if (!q) { samples_.erase(id); continue; }
            const auto up = q->conjugate().rotate({0,0,1});
            if (up.y*up.y + up.z*up.z < 1e-8) { samples_.erase(id); continue; }
            auto& sample = samples_[id];
            sample.sampleNs = ns;
            sample.value = ke::atan2(up.y, up.z);
        } else if (headings_.count(id)) {
            const auto& inputs = headings_.at(id);
            const auto measured = value(inputs.measured, "orientation");
            const auto target = value(inputs.target, "orientation");
            const auto* q = std::get_if<Quaternion>(&measured);
            const auto* goal = std::get_if<Quaternion>(&target);
            if (!q || !goal) { samples_.erase(id); continue; }
            const auto a = q->rotate({1,0,0}), b = goal->rotate({1,0,0});
            if (a.x*a.x + a.y*a.y < 1e-8 || b.x*b.x + b.y*b.y < 1e-8) {
                samples_.erase(id);
                continue;
            }
            auto& sample = samples_[id];
            sample.sampleNs = ns;
            sample.value = ke::atan2(a.x*b.y - a.y*b.x, a.x*b.x + a.y*b.y);
        } else if (means_.count(id)) {
            const auto& pair = means_.at(id);
            const auto a = readSource(pair[0]), b = readSource(pair[1]);
            const auto* x = std::get_if<Real>(&a);
            const auto* y = std::get_if<Real>(&b);
            if (!x || !y) { samples_.erase(id); continue; }
            auto& sample = samples_[id];
            sample.sampleNs = ns;
            sample.value = (*x + *y) * Real(.5);
        } else if (feedback_.count(id)) {
            auto& state = feedback_.at(id);
            const auto a = readSource(state.sources[0]), b = readSource(state.sources[1]);
            const auto* x = std::get_if<Real>(&a);
            const auto* y = std::get_if<Real>(&b);
            auto& sample = samples_[id];
            sample.sampleNs = ns;
            sample.value = x && y ? Real(state.update(ns,*x,*y)) : 0;
            if (!x || !y) state.lastNs = -1;
        } else if (gains_.count(id)) {
            const auto& input = gains_.at(id);
            const auto angle = readSource(input.source);
            const auto* v = std::get_if<Real>(&angle);
            const auto& g = input.settings;
            // Send a real stop command if the sensor is calibrating or its wire disappears.
            auto& sample = samples_[id];
            sample.sampleNs = ns;
            sample.value = v ? Real(std::clamp(g.gain * *v, -g.limit, g.limit)) : 0;
        }
    }
}

// Decode every edge, including reversals within a single rendered frame.
// The graph sees neither the probe coordinate nor the SDK compatibility count.
void GraphRuntime::readCounters(const RobotWorld& world) {
    for (auto& [id,c] : counters_) {
        const auto* s = world.sensor(uint32_t(c.object));
        const auto* frame = s ? s->encoderFrame() : nullptr;
        const auto* source = reading(c.source);
        if (!frame || !source) { samples_.erase(id); c.lastNs = -1; continue; }
        if (c.lastNs < 0 || source->sampleNs < c.lastNs) c.decoder.start(frame->a,frame->b);
        if (c.lastNs != source->sampleNs) {
            for (const auto& edge : frame->edges) c.decoder.accept(edge);
            c.lastNs = source->sampleNs;
        }
        auto& sample = samples_[id];
        sample.sampleNs = c.lastNs;
        sample.count = c.decoder.count();
    }
}

const GroundScan* GraphRuntime::scan(int id) const {
    const auto it = scans_.find(id);
    return it == scans_.end() ? nullptr : it->second.get();
}

const std::vector<Real>* GraphRuntime::ranges(int id, const std::string& key) const {
    const auto* frame = scan(id);
    if (!frame) return nullptr;
    return key == "ground" ? &frame->ground : &frame->obstacles;
}

// Apply only to this published drawing. The sensor and the API keep the original scan.
void GraphRuntime::displayScans(const RobotWorld& world, Frame& frame) const {
    if (filters_.empty()) return;
    for (auto& v : frame.sensors) {
        if (v.kind != int(SensorKind::Lidar)) continue;
        const auto* device = world.sensor(v.id);
        if (!device) continue;
        for (const auto& [id, f] : filters_) {
            const auto* result = scan(id);
            if (uint32_t(get(lidars_,f.lidar)) == v.id && result &&
                result->sampleNs == device->reading().sampleNs && result->obstacles.size() == v.ranges.size()) {
                v.ranges = result->obstacles;
                break;
            }
        }
    }
}

void GraphRuntime::readScans(const RobotWorld& world) {
    for (auto it = lidars_.cbegin(); it != lidars_.cend(); ++it) {
        const int id = it->first;
        const auto* sensor = world.sensor(it->second);
        if (!sensor || sensor->spec().kind != SensorKind::Lidar || !sensor->reading().problem.empty() ||
            sensor->reading().sampleNs < 0) { scans_.erase(id); continue; }
        const auto& data = sensor->reading();
        if (scan(id) && scan(id)->sampleNs == data.sampleNs) continue;
        auto frame = std::make_shared<GroundScan>();
        auto& pose = scanPoses_[id];
        if (!sensor->scanPose(pose.origin,pose.rotation)) scanPoses_.erase(id);
        else {
            const auto spec = lidarSpec(sensor->spec());
            if (!pose.rays || pose.raysH != spec.raysH || pose.fovHDeg != spec.fovHDeg ||
                pose.rays->size() != data.ranges.size()) {
                pose.rays = std::make_shared<const std::vector<Vector3>>(Lidar::directions(spec));
                pose.raysH = spec.raysH;
                pose.fovHDeg = spec.fovHDeg;
            }
        }
        frame->sampleNs = data.sampleNs;
        frame->obstacles = data.ranges;
        frame->obstacleHits = int(std::count_if(data.ranges.begin(),data.ranges.end(),[](auto r) { return r > 0; }));
        scans_[id] = std::move(frame);
    }
    for (auto& [id, f] : filters_) {
        const auto* raw = scan(f.lidar);
        const auto* lidar = world.sensor(get(lidars_,f.lidar));
        const auto* imu = world.sensor(get(sensors_,f.imu));
        const auto estimate = attitudes_.find(f.imu);
        if (!lidar || !imu || !raw || !imu->spec().parent || imu->spec().parent != lidar->spec().parent ||
            estimate == attitudes_.end() || !rotations_.count(f.imu)) {
            scans_.erase(id);
            continue;
        }
        if (scan(id) && scan(id)->sampleNs == raw->sampleNs) continue;
        Quaternion q;
        // A scan can be newer than the most recent gyro sample. Retry next frame.
        if (!estimate->second.at(raw->sampleNs, q)) { scans_.erase(id); continue; }
        const auto& spec = lidar->spec();
        const auto pattern = lidarSpec(spec);
        if (f.rays.empty()) f.rays = Lidar::directions(pattern);
        const bool ring = pattern.raysV == 1 && pattern.fovHDeg >= 360 && pattern.raysH >= 36;
        if (auto pose = scanPose(f.lidar)) scanPoses_[id] = *pose;
        else scanPoses_.erase(id);
        auto result = splitGround(raw->sampleNs,raw->obstacles,f.rays,q,objectRotation(spec),
                                      spec.position - imu->spec().position,f.pivotHeight,f.tolerance,
                                      ring ? Real(pattern.maxM) : 0);
        if (result.sampleNs < 0) scans_.erase(id);
        else scans_[id] = std::make_shared<const GroundScan>(std::move(result));
    }
}

void GraphRuntime::selectFusion(int id, bool kalman) {
    auto it = fusions_.find(id);
    if (it != fusions_.end()) it->second.filter.select(kalman ? PositionFusion::Method::Kalman :
                                                                 PositionFusion::Method::Complementary);
}

void GraphRuntime::readFusion(const RobotWorld& world) {
    for (auto& [id,f] : fusions_) {
        const auto* receiver = world.sensor(get(receivers_,f.fix));
        const auto* imu = world.sensor(get(sensors_,f.accel));
        const auto a = attitudes_.find(f.attitude);
        const auto* fix = reading(f.fix);
        const auto* input = reading(f.accel);
        if (!receiver || !imu || !fix || !input || f.accel != f.attitude ||
            !imu->spec().parent || receiver->spec().parent != imu->spec().parent ||
            a == attitudes_.end() || !a->second.ready()) {
            f.filter.time = -1;
            samples_.erase(id);
            positions_.erase(id);
            continue;
        }
        const auto& mount = receiver->spec();
        const auto spec = gnssSpec(mount);
        const Real h = mount.noise ? Real(spec.hAccM/1.1774) : 0;
        const Real v = mount.noise ? Real(spec.vAccM/0.6745) : 0;
        const auto& estimate = a->second;
        Quaternion q;
        if (!estimate.at(fix->sampleNs,q)) q = estimate.orientation();
        const auto point = fix->a - q.rotate(mount.position - imu->spec().position);
        const auto accel = estimate.linearAcceleration(objectRotation(imu->spec()).rotate(input->a));
        auto& filter = f.filter;
        filter.update(world.clockNs(),accel,fix->sampleNs,point,{h,v,h},Real(spec.corrS));
        if (filter.time < 0) continue;
        auto& sample = samples_[id];
        sample.sampleNs = filter.time;
        sample.a = filter.position;
        sample.b = filter.velocity;
        positions_.insert_or_assign(id,filter.position);
    }
}

void GraphRuntime::step(RobotWorld& world, PhysicsWorld& physics) {
    generate(world.clockNs());
    const int64_t ms = world.clockNs() / 1000000;
    advanceDevices(int(std::clamp<int64_t>(ms - lastMs_, 0, 1000)));
    lastMs_ = ms;
    for (const auto& [node, object] : encoders_) {
        const auto* s = world.sensor(uint32_t(object));
        pins_.erase(node);
        if (s && rotaryEncoder(s->spec()) && s->reading().problem.empty() && s->reading().sampleNs >= 0) {
            if (const auto* frame = s->encoderFrame()) {
                Pins pin{frame->a,frame->b,frame->z,int(frame->edges.size())};
                // Use the net decoded displacement over one simulation frame, independent of GUI refresh.
                const auto* last = reading(node);
                const auto& now = s->reading();
                if (last && now.sampleNs > last->sampleNs)
                    pin.direction = (now.count > last->count) - (now.count < last->count);
                for (const auto& edge : frame->edges) {
                    if (edge.pin == 'A') pin.a = edge.level;
                    if (edge.pin == 'B') pin.b = edge.level;
                    if (edge.pin == 'Z') pin.z = edge.level;
                }
                pins_[node] = pin;
            }
            samples_[node] = s->reading();
        } else samples_.erase(node);
    }
    readCounters(world);
    for (auto it = sensors_.cbegin(); it != sensors_.cend(); ++it) {
        const auto* s = world.sensor(uint32_t(it->second));
        if (s && s->spec().kind == SensorKind::Imu && s->reading().problem.empty() && s->reading().sampleNs >= 0) {
            const auto& v = s->reading();
            samples_[it->first] = v;
            auto& estimator = attitudes_[it->first];
            estimator.update(v.sampleNs, v.a, v.b, objectRotation(s->spec()));
            if (estimator.ready()) rotations_[it->first] = estimator.orientation();
            else rotations_.erase(it->first);
        } else {
            samples_.erase(it->first);
            rotations_.erase(it->first);
            attitudes_.erase(it->first);
        }
    }
    // Publish only a measured fix, never a default origin before acquisition.
    for (auto it = receivers_.cbegin(); it != receivers_.cend(); ++it) {
        const auto* sensor = world.sensor(uint32_t(it->second));
        if (sensor && sensor->spec().kind == SensorKind::Gnss && sensor->reading().problem.empty() &&
            sensor->reading().count > 0) {
            samples_[it->first] = sensor->reading();
            positions_.insert_or_assign(it->first, sensor->reading().a);
        } else {
            samples_.erase(it->first);
            positions_.erase(it->first);
        }
    }
    readFusion(world);
    readScans(world);
    for (auto it = restore_.cbegin(); it != restore_.cend(); ++it) {
        const auto object = uint32_t(it->first.first);
        const auto& channel = *it->second;
        if (const auto* original = findEntity(world.graph(), object); original && channel.present(*original))
            world.setVisualChannel(object, channel, channel.read(*original));
    }
    restore_.clear();
    // Snapshot readers first. Each routed write publishes the actual result to downstream wires.
    readPositions(world.live());
    for (const auto& route : std::as_const(routes_)) {
        const auto& w = route.wire;
        const auto object = uint32_t(get(targets_,w.to));
        const auto v = value(w.from, route.source);
        if (std::holds_alternative<std::monostate>(v)) continue;
        if (route.destination->write) {
            if (!world.setVisualChannel(object, *route.destination, v)) continue;
        } else if (const auto* p = std::get_if<Vector3>(&v)) {
            const auto at = *p + Vector3(Real(w.offset[0]), Real(w.offset[1]), Real(w.offset[2]));
            world.setVisualPose(object, &at, nullptr);
        } else if (const auto* q = std::get_if<Quaternion>(&v)) {
            world.setVisualPose(object, nullptr, q);
        }
        readPosition(world.live(), w.to, object);
    }
    for (auto& [id, sample] : samples_)
        if (targets_.count(id) || readers_.count(id)) sample.sampleNs = world.clockNs();
    compute(world.clockNs());
    // The sample belongs to the completed frame. Command the drive for the next one.
    std::string error;
    for (const auto joint : release_) {
        if (const auto* j = findJoint(world.graph(), joint); j && velocityHinge(*j))
            world.command(physics, joint, "velocity", j->dof[DofRx].drive.targetVelocity, error);
    }
    release_.clear();
    for (const auto& [joint, w] : drives_) {
        const auto* j = findJoint(world.graph(), joint);
        const auto signal = readSource(w.source);
        const auto* speed = std::get_if<Real>(&signal);
        if (j && velocityHinge(*j) && world.command(physics, joint, "velocity", speed ? *speed : 0, error)) {
            auto& s = samples_[w.to];
            s.sampleNs = world.clockNs();
            s.value = speed ? *speed : 0;
        } else samples_.erase(w.to);
    }
    record(world.clockNs());
}

void GraphRuntime::readPosition(const SceneGraph& scene, int id, uint32_t object) {
    const auto* e = findEntity(scene, object);
    if (auto it = fields_.find(id); it != fields_.end()) {
        Entity instance;
        if (e && e->instanceOf) instance = resolveInstance(scene, *e);
        const auto* shape = e && e->instanceOf ? &instance : e;
        for (auto& [_, field] : it->second)
            field.value = shape && field.channel->present(*shape) ? field.channel->read(*shape) : ChannelValue{};
    }
    if (!e) { positions_.erase(id); samples_.erase(id); return; }
    Quaternion rotation;
    Vector3 p(0);
    worldPose(scene, *e, p, rotation);
    positions_.insert_or_assign(id, p);
    auto& s = samples_[id];
    s.oriented = true;
    s.orientation = rotation;
}

void GraphRuntime::readPositions(const SceneGraph& scene) {
    for (auto it = targets_.cbegin(); it != targets_.cend(); ++it) readPosition(scene, it->first, uint32_t(it->second));
    for (auto it = readers_.cbegin(); it != readers_.cend(); ++it) readPosition(scene, it->first, uint32_t(it->second));
}

const Vector3* GraphRuntime::position(int id) const {
    const auto it = positions_.find(id);
    return it == positions_.end() ? nullptr : &it->second;
}

ChannelValue GraphRuntime::value(int id, const std::string& key) const {
    if (const auto trace = traces_.find(id); trace != traces_.end())
        return value(trace->second.source,trace->second.channel);
    if (const auto result = results_.find(id); result != results_.end()) {
        const auto v = result->second.find(key);
        if (v != result->second.end()) return v->second;
        return {};
    }
    const auto& pad = gamepadSignals();
    if (gamepads_.count(id) && std::find(pad.begin(),pad.end(),key) != pad.end()) return get(controls_,key);
    if (key == "bodyOrientation") {
        if (auto it = rotations_.find(id); it != rotations_.end()) return it->second;
        return {};
    }
    if (key == "position") {
        if (const auto* p = position(id)) return *p;
        return {};
    }
    if (const auto it = fields_.find(id); it != fields_.end()) {
        const auto field = it->second.find(key);
        if (field != it->second.end()) return field->second.value;
    }
    if (const auto* sample = reading(id)) {
        if (key == "orientation" && sample->oriented) return sample->orientation;
        if (key == "velocity") return sample->b;
        if (key == "accel") return sample->a;
        if (key == "gyro") return sample->b;
        if (key == "value" || key == "angularSpeed" || key == "angle") return sample->value;
        if (key == "count") return Real(sample->count);
    }
    return {};
}

// Inserting or removing a passive tap must not reset the controller, counters or IMU.
void GraphRuntime::syncTraces(const GraphPlan& doc) {
    traces_.clear();
    for (const auto& w : doc.wires) {
        if (doc.nodes.at(w.to).type != "scope") continue;
        if (!w.from) continue;
        const auto& src = doc.nodes.at(w.from);
        traces_.emplace(w.to, Trace{w.from, src.object, src.outputs[w.out], src.channel(true,w.out), -1, {}});
    }
}

void GraphRuntime::record(int64_t ns) {
    // Sample on the simulation clock, including when the panel and every layer are hidden.
    if (ns < trailTimeNs_) trails_.clear();
    trailTimeNs_ = ns;
    for (const auto& [id,p] : positions_) {
        auto& trail = trails_[id];
        if (trail.empty() || (ns > trail.back().ns && length(p-trail.back().position) >= .01f)) {
            trail.push_back({p,ns});
            if (trail.size() > 2048) trail.pop_front();
        }
    }
    for (auto& [_, trace] : traces_) {
        Trace::Point point;
        point.ns = ns;
        const auto v = value(trace.source, trace.channel);
        if (const auto* rays = ranges(trace.source,trace.channel)) {
            point.ns = scan(trace.source)->sampleNs;
            if (trace.lastScan == point.ns) continue;
            trace.lastScan = point.ns;
            double nearest = -1;
            for (auto r : *rays) if (r > 0 && (nearest < 0 || r < nearest)) nearest = r;
            point.values[0] = nearest;
        } else if (trace.kind == "abz") {
            // Plot the pin levels at the frame boundary. The counter still receives every edge.
            const auto pins = pins_.find(trace.source);
            if (pins == pins_.end()) continue;
            const auto& p = pins->second;
            point.values = {double(p.a), double(p.b), double(p.z), 0.};
        } else if (const auto* scalar = std::get_if<Real>(&v)) point.values[0] = *scalar;
        else if (const auto* p = std::get_if<Vector3>(&v)) point.values = {p->x, p->y, p->z, 0};
        else if (const auto* q = std::get_if<Quaternion>(&v)) point.values = {q->w, q->x, q->y, q->z};
        else continue;
        if (trace.pending.size() >= 600) trace.pending.pop_front();
        trace.pending.push_back(point);
    }
}

const SensorReading* GraphRuntime::reading(int id) const {
    const auto it = samples_.find(get(feeds_,id,id));
    if (it == samples_.end() || (feeds_.count(id) && !it->second.oriented)) return nullptr;
    return &it->second;
}


Value GraphRuntime::sampled(int id, const std::string& key) const {
    if (key == "camera" && stereoCameras_.count(id))
        { Value v; v.set("sensor",stereoCameras_.at(id)); return v; }
    if (const auto trace = traces_.find(id); trace != traces_.end())
        return sampled(trace->second.source,trace->second.channel);
    if (const auto* rays = ranges(id,key)) {
        auto data = Value::list();
        for (auto r : *rays) data.push(r);
        auto packet = Value::map();
        packet.set("sample_ns",scan(id)->sampleNs);
        packet.set("ranges",std::move(data));
        const auto filter = filters_.find(id);
        if (const auto* pose = scanPose(filter == filters_.end() ? id : filter->second.lidar)) {
            packet.set("rays_h",pose->raysH);
            packet.set("fov_h_deg",pose->fovHDeg);
        }
        return packet;
    }
    if (key == "count" && !scripts_.count(id)) {
        if (const auto* s = reading(id)) return int64_t(s->count);
        return {};
    }
    if (key == "abz" && !scripts_.count(id)) {
        const auto item = pins_.find(id);
        if (item == pins_.end()) return {};
        const auto& p = item->second;
        Value pins;
        pins.set("a",p.a);
        pins.set("b",p.b);
        pins.set("z",p.z);
        pins.set("edges",p.transitions);
        return pins;
    }
    const auto v = value(id,key);
    if (auto* number = std::get_if<Real>(&v)) return *number;
    if (auto* p = std::get_if<Vector3>(&v)) {
        Value a;
        for (Real n : {p->x,p->y,p->z}) a.push(n);
        return a;
    }
    if (auto* q = std::get_if<Quaternion>(&v)) {
        Value a;
        for (Real n : {q->w,q->x,q->y,q->z}) a.push(n);
        return a;
    }
    if (auto* t = std::get_if<SurfaceTexture>(&v)) {
        static const char* kinds[] = {"none","checker","image","speckle","stone"};
        Value texture;
        texture.set("kind",kinds[int(t->kind)]);
        texture.set("file",t->file);
        texture.set("height_file",t->heightFile);
        texture.set("normal_file",t->normalFile);
        texture.set("repeats",t->repeats);
        texture.set("uv",t->uv);
        texture.set("bump_height",t->bumpHeight);
        return texture;
    }
    return {};
}
} // namespace ke
