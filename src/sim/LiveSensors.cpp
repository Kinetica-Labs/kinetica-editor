// The sensors of the running world (LiveSensors.h): the probes of the physics, the devices of the datasheets, and the
// recipes of the kinds.
#include "sim/LiveSensors.h"

#include "devices/Attitude.h"
#include "devices/Barometer.h"
#include "devices/CurrentSensor.h"
#include "devices/Gnss.h"
#include "devices/Encoder.h"
#include "devices/ForceTorque.h"
#include "devices/Imu.h"
#include "devices/Lidar.h"
#include "devices/Sonar.h"
#include "math/ElementaryFunctions.h"
#include "scene/SensorSpec.h"
#include "sim/RobotWorld.h"

#include <cmath>

namespace ke {

void LiveSensor::step(const PhysicsWorld& physics, const RobotWorld& robot, Real h, int64_t untilNs) {
    std::string problem;
    if (!probe_->sense(physics, robot, h, untilNs, truth_, problem)) {
        reading_.problem = problem;
        return;
    }
    reading_.problem.clear();
    device_->run(untilNs, truth_, reading_);
}

namespace {

// ---------------------------------------------------------------------------
// The probes: what a sensor touches in the world
// ---------------------------------------------------------------------------

// Where a sensor rides: a body of the engine and its pose in the body's frame, or fixed in the world (body -1).
struct Mount {
    int body = -1;
    Vector3 position{0.0_r};
    Quaternion rotation;
    void pose(const PhysicsWorld& physics, Vector3& p, Quaternion& q) const {
        p = position, q = rotation;
        if (body < 0) return;
        const BodyState s = physics.state(body);
        p = s.position + s.rotation.rotate(position), q = (s.rotation * rotation).normalized();
    }
};

// A coordinate along a freedom, a turn unwrapped across +-pi: a shaft counts on past a full turn.
struct Unwrap {
    Real last = 0;
    double turns = 0;
    bool had = false;
    Real operator()(Real x, int dof) {
        if (dof < DofRx) return x;
        if (had) turns += std::round((double(last) - double(x)) / (2 * kPi));
        last = x, had = true;
        return Real(double(x) + turns * 2 * kPi);
    }
};

// An accelerometer and a gyroscope at a point: the specific force - the point's acceleration less gravity, so at rest
// it reads 1 g up - and the angular rate, in the sensor's axes. The acceleration is the change of the point's velocity
// v + w x (p - c) over the substep: at rest from the start, the first is taken as none. And the Earth's magnetic field in
// the sensor's axes, one field over the whole world - about Kyiv's (WMM: 50 µT, dipping 66 degrees): 20 µT toward
// magnetic north, +x, and 46 µT down; the declination is left out. Steel bodies do not bend it.
class InertialProbe : public SensorProbe {
public:
    InertialProbe(const Mount& m, const Vector3& gravity) : mount_(m), gravity_(gravity) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real h, int64_t, SensorValues& truth, std::string&) override {
        Vector3 p;
        Quaternion q;
        mount_.pose(physics, p, q);
        Vector3 v(0.0_r), w(0.0_r);
        if (mount_.body >= 0) {
            const BodyState s = physics.state(mount_.body);
            w = s.angularVelocity, v = s.velocity + cross(w, p - s.centre);
        }
        const Vector3 a = had_ && h > 0 ? (v - last_) / h : Vector3(0.0_r);
        last_ = v, had_ = true;
        truth.a = q.conjugate().rotate(a - gravity_);
        truth.b = q.conjugate().rotate(w);
        truth.c = q.conjugate().rotate(Vector3(20e-6_r, -46e-6_r, 0.0_r)), truth.magnetic = true;
        return true;
    }

private:
    Mount mount_;
    Vector3 gravity_, last_{0.0_r};
    bool had_ = false;
};

// A barometer's air: the standard atmosphere's pressure at the height of its place (devices/Barometer.h), the world's
// y = 0 at sea level. Wind, a rotor's downwash and the air of a moving body's own wake are not modelled.
class AirProbe : public SensorProbe {
public:
    explicit AirProbe(const Mount& m) : mount_(m) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real, int64_t, SensorValues& truth, std::string&) override {
        Vector3 p;
        Quaternion q;
        mount_.pose(physics, p, q);
        truth.value = Real(standardPressure(double(p.y)));
        return true;
    }

private:
    Mount mount_;
};

// A GNSS antenna's place and its velocity in the world: what the satellites' fix is of (devices/Gnss.h).
class PlaceProbe : public SensorProbe {
public:
    explicit PlaceProbe(const Mount& m) : mount_(m) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real, int64_t, SensorValues& truth, std::string&) override {
        Quaternion q;
        mount_.pose(physics, truth.a, q);
        truth.b = Vector3(0.0_r);
        if (mount_.body >= 0) {
            const BodyState s = physics.state(mount_.body);
            truth.b = s.velocity + cross(s.angularVelocity, truth.a - s.centre);
        }
        truth.count = 1; // the truth always has its fix
        return true;
    }

private:
    Mount mount_;
};

// A sonar's echo: sound reflects specularly off a surface smooth at its wavelength (8.6 mm at 40 kHz), so a surface sends an
// echo back only where its normal lies inside the beam, and the echo comes from the foot of the perpendicular. For a
// hit at distance t along a ray d with the normal n the range is the distance to the hit's tangent plane, t (-d . n),
// when the angle between the beam's axis and -n is at most the beam's half angle - exact for a plane, the local plane
// for a curved surface; the nearest such over 17 rays filling the cone (the axis, and 8 each at the half angle and
// half of it), its carrier left out. A wall turned more than the half angle from the beam returns nothing: the
// sonar's mirror blind spot. Diffuse scattering off rough surfaces, diffraction at edges and multiple echoes are not
// modelled. No echo in range: -1.
class EchoProbe : public SensorProbe {
public:
    EchoProbe(const Mount& m, const SonarSpec& spec) : mount_(m), spec_(spec) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real, int64_t, SensorValues& truth, std::string&) override {
        Vector3 origin;
        Quaternion turn;
        mount_.pose(physics, origin, turn);
        const double half = spec_.beamDeg / 2 * kPi / 180, cosBeam = ke::cos(half);
        const Vector3 axis = turn.rotate(Vector3(1, 0, 0));
        double best = -1;
        for (int ray = 0; ray < 17; ++ray) {
            const double a = ray == 0 ? 0 : (ray <= 8 ? 0.5 : 1.0) * half, b = double((ray - 1) % 8) * kPi / 4;
            const Vector3 d = turn.rotate(Vector3(Real(ke::cos(a)), Real(ke::sin(a) * ke::cos(b)), Real(ke::sin(a) * ke::sin(b))));
            BodyHit hit;
            if (!physics.castRay(origin, origin + d * Real(spec_.maxM / cosBeam), hit, mount_.body) || -double(dot(axis, hit.normal)) < cosBeam) continue;
            const double range = double(hit.distance) * -double(dot(d, hit.normal));
            if (range >= spec_.minM && range <= spec_.maxM && (best < 0 || range < best)) best = range;
        }
        truth.value = Real(best);
        return true;
    }

private:
    Mount mount_;
    SonarSpec spec_;
};

// An optical flow sensor's view: the surface along its axis (x) from the carrier, its carrier left out, and how fast it
// slides across the view - the angular rate of the line of sight, x × (-v) / d - w across, with v the sensor point's
// velocity against the surface's own (the surface's body moving along: a belt, a deck) and w its turn, both in the
// sensor's axes. truth.a: the slide (y, z), truth.value: the distance (-1: no surface).
class FlowProbe : public SensorProbe {
public:
    FlowProbe(const Mount& m, const OpticalFlowSpec& spec) : mount_(m), maxM_(spec.maxM) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real, int64_t, SensorValues& truth, std::string&) override {
        Vector3 p;
        Quaternion q;
        mount_.pose(physics, p, q);
        const Vector3 axis = q.rotate(Vector3(1, 0, 0));
        BodyHit hit;
        if (!physics.castRay(p, p + axis * Real(maxM_), hit, mount_.body)) return truth.value = -1, truth.a = Vector3(0.0_r), true;
        Vector3 v(0.0_r), w(0.0_r);
        if (mount_.body >= 0) {
            const BodyState s = physics.state(mount_.body);
            w = s.angularVelocity, v = s.velocity + cross(w, p - s.centre);
        }
        if (hit.body >= 0) {
            const BodyState s = physics.state(hit.body);
            v = v - (s.velocity + cross(s.angularVelocity, hit.point - s.centre));
        }
        const Vector3 slide = cross(axis, v * Real(-1)) * (1.0_r / hit.distance) - (w - axis * dot(axis, w));
        truth.a = q.conjugate().rotate(slide), truth.value = hit.distance;
        return true;
    }

private:
    Mount mount_;
    double maxM_;
};

// A lidar's scan: every ray of its pattern cast at once when a scan is due (every 1 / rate_hz from time 0), the
// distance along it to the first surface at any angle, its carrier left out (-1: nothing within its range); between
// scans the truth holds the last one. Its count is the scans taken - the device reads a new one by it.
class ScanProbe : public SensorProbe {
public:
    ScanProbe(const Mount& m, const LidarSpec& spec) : mount_(m), maxM_(spec.maxM), rays_(Lidar::directions(spec)), periodNs_(Lidar(spec).periodNs()) {}
    bool scanPose(Vector3& position, Quaternion& rotation) const override {
        if (!nextNs_) return false;
        position = origin_;
        rotation = turn_;
        return true;
    }
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real, int64_t untilNs, SensorValues& truth, std::string&) override {
        if (untilNs < nextNs_) return true;
        nextNs_ += periodNs_ * ((untilNs - nextNs_) / periodNs_ + 1);
        mount_.pose(physics, origin_, turn_);
        truth.ranges.resize(rays_.size());
        for (size_t k = 0; k < rays_.size(); ++k) {
            BodyHit hit;
            truth.ranges[k] = physics.castRay(origin_, origin_ + turn_.rotate(rays_[k]) * Real(maxM_), hit, mount_.body) ? hit.distance : -1.0_r;
        }
        ++truth.count;
        return true;
    }

private:
    Mount mount_;
    double maxM_;
    std::vector<Vector3> rays_;
    Vector3 origin_{0};
    Quaternion turn_;
    int64_t periodNs_, nextNs_ = 0;
};

// A joint's quantity: its coordinate along a freedom (unwrapped), the load it passes to its link, or what its drive put out.
class JointProbe : public SensorProbe {
public:
    enum class What { Coordinate, Wrench, Effort, Current };
    JointProbe(uint32_t joint, int dof, What what) : joint_(joint), dof_(dof), what_(what) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld& robot, Real, int64_t, SensorValues& truth, std::string& problem) override {
        if (what_ == What::Wrench) return robot.jointWrench(physics, joint_, truth.a, truth.b) || (problem = "joint reaction unavailable", false);
        if (what_ == What::Effort) return truth.value = robot.jointEffort(physics, joint_), true;
        if (what_ == What::Current) return robot.motorCurrent(joint_, truth.value) || (problem = "its joint has no DC motor: no winding, no current", false);
        Real x[6];
        if (!robot.jointCoordinates(physics, joint_, x)) return problem = "its joint is not built", false;
        truth.value = unwrap_(x[dof_], dof_);
        return true;
    }

private:
    uint32_t joint_;
    int dof_;
    What what_;
    Unwrap unwrap_;
};

// A frame against another with no joint between (a frame sensor with a reference frame): the sensor's frame on
// its body against `against` (a body, or the world) fixed where the two were when it began to read - a measuring
// wheel, a turntable, a tilt.
class FrameProbe : public SensorProbe {
public:
    FrameProbe(const Mount& m, const Mount& against, int dof) : mount_(m), against_(against), dof_(dof) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real, int64_t, SensorValues& truth, std::string& problem) override {
        if (against_.body >= 0 && !physics.alive(against_.body)) return problem = "what it is measured against is gone", false;
        Vector3 p, o;
        Quaternion q, r;
        mount_.pose(physics, p, q);
        against_.pose(physics, o, r);
        if (!started_) { // where the two are now: the zero, fixed to `against`
            zero_ = {r.conjugate().rotate(p - o), (r.conjugate() * q).normalized()};
            started_ = true;
        }
        Real x[6];
        frameCoordinates(p, q, o + r.rotate(zero_.first), (r * zero_.second).normalized(), x);
        truth.value = unwrap_(x[dof_], dof_);
        return true;
    }

private:
    Mount mount_, against_;
    int dof_;
    Unwrap unwrap_;
    std::pair<Vector3, Quaternion> zero_;
    bool started_ = false;
};

// A touch pad on a face: the normal force of the contacts through it - the points whose outward normal lies within 45
// degrees of the pad's x - and how many. Use a force sample or an interval mean, depending on the engine.
class TouchProbe : public SensorProbe {
public:
    explicit TouchProbe(const Mount& m) : mount_(m) {}
    bool sense(const PhysicsWorld& physics, const RobotWorld&, Real h, int64_t, SensorValues& truth, std::string& problem) override {
        if (mount_.body < 0) return problem = "a touch pad needs a body to lie on", false;
        Vector3 p;
        Quaternion q;
        mount_.pose(physics, p, q);
        const Vector3 x = q.rotate(Vector3(1, 0, 0));
        truth.value = 0, truth.count = 0;
        bool known = true;
        for (const ContactPoint& c : physics.contactsOf(mount_.body)) { // its body's alone: a pile of a thousand touches elsewhere costs nothing
            const Vector3 out = c.a == mount_.body ? c.normal : -c.normal;
            if (dot(out, x) < ke::cos(kPi / 4)) continue;
            ++truth.count;
            if (const auto force = c.normalForce(h)) truth.value += *force;
            else known = false;
        }
        if (!known) return problem = "contact force unavailable for this step", false;
        return true;
    }

private:
    Mount mount_;
};

// ---------------------------------------------------------------------------
// The devices: what the datasheet makes of the truth
// ---------------------------------------------------------------------------

class ImuDevice : public SensorDevice {
public:
    ImuDevice(const ImuSpec& spec, uint32_t seed, bool noise) : imu_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        imu_.run(untilNs, truth.a, truth.b, truth.c);
        if (imu_.sampleNs() > lastNs_) { // a new sample: the estimate takes it, its time since the last
            if (lastNs_ >= 0) attitude_.update(imu_.accel(), imu_.gyro(), double(imu_.sampleNs() - lastNs_) * 1e-9);
            lastNs_ = imu_.sampleNs();
        }
        out.a = imu_.accel(), out.b = imu_.gyro(), out.c = imu_.mag(), out.magnetic = imu_.magnetic(), out.sampleNs = imu_.sampleNs(), out.saturated = imu_.saturated();
        out.oriented = attitude_.ready(), out.orientation = attitude_.orientation(), out.rate = attitude_.rate();
    }

private:
    Imu imu_;
    AttitudeFilter attitude_;
    int64_t lastNs_ = -1;
};

class BarometerDevice : public SensorDevice {
public:
    BarometerDevice(const BarometerSpec& spec, uint32_t seed, bool noise) : baro_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        baro_.run(untilNs, double(truth.value));
        out.value = Real(baro_.pressure()), out.sampleNs = baro_.sampleNs(), out.saturated = baro_.saturated();
    }

private:
    Barometer baro_;
};

class CurrentDevice : public SensorDevice {
public:
    CurrentDevice(const CurrentSpec& spec, uint32_t seed, bool noise) : sensor_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        sensor_.run(untilNs, double(truth.value));
        out.value = Real(sensor_.current()), out.sampleNs = sensor_.sampleNs(), out.saturated = sensor_.saturated();
    }

private:
    CurrentSensor sensor_;
};

// Before its time to first fix it reads nothing, and says so.
class GnssDevice : public SensorDevice {
public:
    GnssDevice(const GnssSpec& spec, uint32_t seed, bool noise) : gnss_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        gnss_.run(untilNs, truth.a, truth.b);
        out.a = gnss_.position(), out.b = gnss_.velocity(), out.count = gnss_.samples(), out.sampleNs = gnss_.sampleNs();
        if (!gnss_.fixed()) out.problem = "no fix yet: its first comes " + std::to_string(int(gnss_.spec().ttffS + 0.5)) + " s after the start";
    }

private:
    Gnss gnss_;
};

class WrenchDevice : public SensorDevice {
public:
    WrenchDevice(const ForceTorqueSpec& spec, uint32_t seed, bool noise) : ft_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        ft_.run(untilNs, truth.a, truth.b);
        out.a = ft_.force(), out.b = ft_.torque(), out.sampleNs = ft_.sampleNs(), out.saturated = ft_.saturated();
    }

private:
    ForceTorque ft_;
};

// A measurement every cycle from time 0: the trigger, then the echo's pulse; the host's distance from its width.
class SonarDevice : public SensorDevice {
public:
    SonarDevice(const SonarSpec& spec, uint32_t seed, bool noise) : sonar_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        const int64_t cycle = std::max<int64_t>(sonar_.cycleNs(), 1);
        for (; next_ <= untilNs; next_ += cycle) {
            edges_.clear();
            out.value = Real(sonar_.measure(next_, double(truth.value), 20, edges_));
            out.sampleNs = edges_.back().timeNs; // the echo's fall: when the host has the distance
        }
    }

private:
    Sonar sonar_;
    int64_t next_ = 0;
    std::vector<PinEdge> edges_;
};

// A frame every 1 / rate_hz from time 0: the flow with its jitter, its quality in count.
class FlowDevice : public SensorDevice {
public:
    FlowDevice(const OpticalFlowSpec& spec, uint32_t seed, bool noise) : flow_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        for (; next_ <= untilNs; next_ += std::max<int64_t>(flow_.periodNs(), 1)) {
            int quality = 0;
            out.a = flow_.read(truth.a, double(truth.value), quality);
            out.count = quality, out.sampleNs = next_;
        }
    }

private:
    OpticalFlow flow_;
    int64_t next_ = 0;
};

// A scan as the robot reads it: each ray's distance with its noise, rounded, out of range -1; taken when the probe's is.
class LidarDevice : public SensorDevice {
public:
    LidarDevice(const LidarSpec& spec, uint32_t seed, bool noise) : lidar_(spec, seed, noise) {}
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        if (truth.count == out.count) return;
        out.ranges.resize(truth.ranges.size());
        for (size_t k = 0; k < truth.ranges.size(); ++k) out.ranges[k] = Real(lidar_.read(double(truth.ranges[k])));
        out.count = truth.count, out.sampleNs = untilNs;
    }

private:
    Lidar lidar_;
};

// The quadrature encoder: its edges as the coordinate moves over the substep, the count a decoder keeps, and the
// coordinate it means - with a known zero only.
class EncoderDevice : public SensorDevice {
public:
    EncoderDevice(const SensorObject& s) : encoder_(s.dof >= DofRx ? std::max(s.lines, 1) : 0, s.dof >= DofRx ? 0 : 4.0 * std::max(s.lines, 1)),
                                           referenced_(s.hasEncoderReference), zero_(s.encoderReference) {}
    void beginFrame() override {
        pins_.edges.clear();
        pins_.a = encoder_.a();
        pins_.b = encoder_.b();
        pins_.z = encoder_.z();
    }
    const EncoderFrame* encoderFrame() const override { return &pins_; }
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        if (!started_) {
            encoder_.start(double(truth.value));
            beginFrame();
            receiver_.start(pins_.a,pins_.b);
            started_ = true;
        } else {
            const auto first = pins_.edges.size();
            encoder_.advance(last_,double(truth.value),lastNs_,untilNs,pins_.edges);
            // Existing sensor clients still get a decoded reading at each substep.
            for (size_t i = first; i < pins_.edges.size(); ++i) receiver_.accept(pins_.edges[i]);
        }
        last_ = double(truth.value), lastNs_ = untilNs;
        out.count = receiver_.count();
        out.value = Real(double(out.count) / encoder_.stepsPerUnit() + (referenced_ ? double(zero_) : 0));
        out.referenced = referenced_;
        out.sampleNs = untilNs;
    }

private:
    Encoder encoder_;
    EncoderFrame pins_;
    QuadratureCounter receiver_;
    bool referenced_;
    Real zero_;
    bool started_ = false;
    double last_ = 0;
    int64_t lastNs_ = 0;
};

// No datasheet yet: the truth as it is, every substep (a touch pad, a drive's effort).
class IdealDevice : public SensorDevice {
public:
    void run(int64_t untilNs, const SensorValues& truth, SensorReading& out) override {
        static_cast<SensorValues&>(out) = truth;
        out.sampleNs = untilNs;
    }
};

// The mount of a sensor on an entity: its body and its pose on the entity's frame (the body's); on nothing, its pose in
// the world.
Mount mountOf(const SensorObject& s, const SceneGraph& g, const RobotWorld& robot) {
    Mount m;
    m.body = s.parent ? robot.bodyOf(s.parent) : -1;
    if (s.parent && m.body >= 0) return m.position = s.position, m.rotation = objectRotation(s), m;
    worldPose(g, s, m.position, m.rotation);
    return m;
}

} // namespace

std::unique_ptr<LiveSensor> makeSensor(const SensorObject& s, const SceneGraph& g, const RobotWorld& robot, std::string& why) {
    const uint32_t seed = s.seed ? s.seed : s.id;
    const bool onJoint = robot.jointSpec(s.parent) != nullptr;
    std::unique_ptr<SensorProbe> probe;
    std::unique_ptr<SensorDevice> device;
    switch (s.kind) {
    case SensorKind::Imu:
        probe = std::make_unique<InertialProbe>(mountOf(s, g, robot), g.world.gravity);
        device = std::make_unique<ImuDevice>(imuSpec(s), seed, s.noise);
        break;
    case SensorKind::Sonar:
        probe = std::make_unique<EchoProbe>(mountOf(s, g, robot), sonarSpec(s));
        device = std::make_unique<SonarDevice>(sonarSpec(s), seed, s.noise);
        break;
    case SensorKind::OpticalFlow:
        probe = std::make_unique<FlowProbe>(mountOf(s, g, robot), opticalFlowSpec(s));
        device = std::make_unique<FlowDevice>(opticalFlowSpec(s), seed, s.noise);
        break;
    case SensorKind::Barometer:
        probe = std::make_unique<AirProbe>(mountOf(s, g, robot));
        device = std::make_unique<BarometerDevice>(barometerSpec(s), seed, s.noise);
        break;
    case SensorKind::Gnss:
        probe = std::make_unique<PlaceProbe>(mountOf(s, g, robot));
        device = std::make_unique<GnssDevice>(gnssSpec(s), seed, s.noise);
        break;
    case SensorKind::Touch:
        probe = std::make_unique<TouchProbe>(mountOf(s, g, robot));
        device = std::make_unique<IdealDevice>();
        break;
    case SensorKind::Wrench:
    case SensorKind::Effort:
        if (!onJoint) return why = "«" + s.name + "»: not on a joint", nullptr;
        probe = std::make_unique<JointProbe>(s.parent, s.dof, s.kind == SensorKind::Wrench ? JointProbe::What::Wrench : JointProbe::What::Effort);
        if (s.kind == SensorKind::Wrench) device = std::make_unique<WrenchDevice>(wrenchSpec(s), seed, s.noise);
        else device = std::make_unique<IdealDevice>();
        break;
    case SensorKind::Current:
        if (!onJoint) return why = "«" + s.name + "»: not on a joint", nullptr;
        probe = std::make_unique<JointProbe>(s.parent, s.dof, JointProbe::What::Current);
        device = std::make_unique<CurrentDevice>(currentSpec(s), seed, s.noise);
        break;
    case SensorKind::Encoder:
        if (onJoint) probe = std::make_unique<JointProbe>(s.parent, s.dof, JointProbe::What::Coordinate);
        else if (s.parent && robot.bodyOf(s.parent) >= 0) {
            Mount against;
            if (s.against) against.body = robot.bodyOf(s.against);
            if (s.against && against.body < 0) return why = "«" + s.name + "»: what it is measured against has no body", nullptr;
            probe = std::make_unique<FrameProbe>(mountOf(s, g, robot), against, s.dof);
        } else {
            return why = "«" + s.name + "»: an encoder needs a joint or a body", nullptr;
        }
        device = std::make_unique<EncoderDevice>(s);
        break;
    case SensorKind::Lidar:
        probe = std::make_unique<ScanProbe>(mountOf(s, g, robot), lidarSpec(s));
        device = std::make_unique<LidarDevice>(lidarSpec(s), seed, s.noise);
        break;
    case SensorKind::Stereo:
    case SensorKind::Camera:
        return why.clear(), nullptr; // its frame is taken on request (sensor_capture), not every substep
    }
    return std::make_unique<LiveSensor>(s, std::move(probe), std::move(device));
}

} // namespace ke
