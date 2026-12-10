// A multirotor flown as a camera drone's flight controller flies it (RobotWorld.h): its controller's four values on the
// frame - `throttle` (times its speed: m/s of climb), `yaw` (times its speed: rad/s of turn, the stick to the right turns
// right), `pitch` and `roll` (times their speeds: m/s forward and to the right) - are a command of velocity, not of tilt.
// Sticks let go, it brakes and holds its place, height and heading by its GNSS and IMU - where it is told to stay, wind or
// not. (RobotCar.cpp drives a car the same way.)
// The drone is the frame's parts as they were made: its rotors - directional forces on the frame pushing up - lift; a
// torque force on a blade is that rotor's drag, the hinge the blade turns on spins it. Each rotor gives up to twice its
// share of the weight (thrust to weight 2, as a camera drone); its drag is kDrag of its thrust, the sense alternating
// round the frame as the blades turn. It reads its IMU (attitude, rate, acceleration), GNSS (place, velocity) and - if it
// carries one - barometer, never the truth: where it is and how fast is a Kalman filter an axis (math/KalmanAxis.h) - the
// acceleration carries it on, each fix pulls it as far as the receiver's datasheet trusts it, the fix's own wander a state
// of its own (its sigma, its correlation time), the barometer's height its changes up. With one plain GNSS and no barometer
// the height is known only as the fixes average out: it drifts there with that average. Until the IMU knows its zero it
// carries its weight and stays level.
#include "sim/RobotWorld.h"

#include "core/Probe.h"
#include "math/ElementaryFunctions.h"
#include "scene/Assembly.h"
#include "scene/SensorSpec.h"

#include <algorithm>

namespace ke {

namespace {

constexpr Real kG = 9.81_r;
constexpr Real kDrag = 0.05_r;                       // m: a rotor's drag torque per newton of its thrust
constexpr Real kSpin = 400;                          // rad/s of a blade at full thrust (its look; the thrust is the force's)
constexpr Real kTilt = 0.45_r;                       // rad: the most it leans to speed up or brake
constexpr Real kPlace = 1.2_r, kSpeed = 2.5_r;       // 1/s: the place and velocity loops
constexpr Real kHeight = 1.5_r, kClimb = 3.0_r;
constexpr Real kReset = 0.3_r;                      // the velocity loops' integral: its rate, 1/s
constexpr Real kWindup = 0.5_r, kWindupUp = 3.0_r;  // its bound, m/s^2: across (a wind), up (a wrong weight)
constexpr Real kPull = 1.0_r;                       // rad/s per unit of tilt error: the accelerometer's pull
constexpr Real kTiltRate = 10, kYawRate = 5;         // rad/s: the attitude loop's natural frequencies, damping 0.9
constexpr Real kSettled = 0.25_r;                    // m/s: slower than this, let-go sticks hold the place
constexpr Real kAccelNoise = 0.2_r;                  // m/s^2 per sqrt(Hz): the navigation's trust in its acceleration
constexpr Real kOffsetWalk = 0.02_r, kOffsetStart = 1.0_r; // m/s^2: its accelerometer offset's walk per sqrt(s), its first doubt
constexpr double kPaPerMetre = 12.0;                 // the air's pressure falls so near the ground: a barometer's pascals as metres

Real wrap(Real a) { return ke::atan2(ke::sin(a), ke::cos(a)); }
Real headingOf(const Quaternion& q) { const Vector3 f = q.rotate({1, 0, 0}); return ke::atan2(-f.z, f.x); } // about +y
Vector3 forwardAt(Real h) { return {ke::cos(h), 0, -ke::sin(h)}; }
Vector3 rightAt(Real h) { return {ke::sin(h), 0, ke::cos(h)}; }

// The rotation vector of a unit quaternion (axis times angle, the short way round).
Vector3 rotationVector(const Quaternion& q) {
    const Vector3 v(q.x, q.y, q.z);
    const Real s = length(v);
    if (s < 1e-9_r) return v * 2.0_r;
    return v * (2.0_r * ke::atan2(s, std::abs(q.w)) / s * (q.w < 0 ? -1.0_r : 1.0_r));
}

} // namespace

void RobotWorld::driveDrones(PhysicsWorld& physics, Real dt) {
    for (const ControllerObject& c : graph_.controllers) {
        const ControllerAction* named[4] = {};
        const char* words[4] = {"throttle", "yaw", "pitch", "roll"};
        for (const ControllerAction& a : c.actions)
            for (int i = 0; i < 4; ++i)
                if (a.drive == ControlDrive::Value && a.target && a.name == words[i]) named[i] = &a;
        if (!named[0] || !named[1] || !named[2] || !named[3]) continue;
        const uint32_t frame = named[0]->target;
        if (named[1]->target != frame || named[2]->target != frame || named[3]->target != frame) continue;
        Real v[4];
        for (int i = 0; i < 4; ++i) v[i] = std::clamp(controlValue(c.id, words[i]).x, -1.0_r, 1.0_r) * named[i]->speed;
        driveDrone(physics, frame, v[0], -v[1], v[2], v[3], dt); // the stick to the right: a turn about -y
    }
}

void RobotWorld::driveDrone(PhysicsWorld& physics, uint32_t frameId, Real climb, Real turn, Real forward, Real right, Real dt) {
    const Entity* frame = findEntity(graph_, frameId);
    if (!frame) return;
    Vector3 centre;
    Quaternion made;
    worldPose(graph_, *frame, centre, made); // the drone as it was made: forward its x, up its y, right its z
    const uint32_t mechanism = mechanismBase(graph_, frameId);
    auto local = [&](const SceneObject& o, Quaternion* turned = nullptr) {
        Vector3 p;
        Quaternion q;
        worldPose(graph_, o, p, q);
        if (turned) *turned = made.conjugate() * q;
        return made.conjugate().rotate(p - centre);
    };
    struct Rotor { uint32_t thrust = 0, drag = 0, shaft = 0; Vector3 at; Real sense = 1; };
    std::vector<Rotor> rotors;
    for (const Force& f : graph_.forces) {
        Quaternion q;
        if (f.shape != ForceShape::Directional || f.parent != frameId) continue;
        const Vector3 at = local(f, &q);
        if (q.rotate({0, 1, 0}).y > 0.9_r) rotors.push_back({f.id, 0, 0, at});
    }
    if (rotors.size() < 3) return; // no multirotor: nothing of it lifts
    for (Rotor& r : rotors) r.sense = ke::atan2(r.at.z, r.at.x); // round the frame, to alternate the blades' sense
    std::sort(rotors.begin(), rotors.end(), [](const Rotor& a, const Rotor& b) { return a.sense < b.sense; });
    for (size_t i = 0; i < rotors.size(); ++i) rotors[i].sense = i % 2 ? -1.0_r : 1.0_r;
    for (const Force& f : graph_.forces) { // a blade's drag: the torque force nearest each rotor, on a part of this drone
        if (f.shape != ForceShape::Torque || !f.parent || mechanismBase(graph_, f.parent) != mechanism) continue;
        const Vector3 at = local(f);
        Rotor* best = nullptr;
        for (Rotor& r : rotors)
            if (!best || length2(r.at - at) < length2(best->at - at)) best = &r;
        best->drag = f.id;
        for (const JointObject& j : graph_.joints)
            if ((j.a == f.parent && j.b == frameId) || (j.b == f.parent && j.a == frameId)) best->shaft = j.id;
    }
    const LiveSensor *imu = nullptr, *gnss = nullptr, *baro = nullptr;
    const SensorObject *imuObject = nullptr, *gnssObject = nullptr, *baroObject = nullptr;
    for (const SensorObject& s : graph_.sensors) {
        if (!s.parent || mechanismBase(graph_, s.parent) != mechanism) continue;
        if (s.kind == SensorKind::Imu) imu = sensor(s.id), imuObject = &s;
        if (s.kind == SensorKind::Gnss) gnss = sensor(s.id), gnssObject = &s;
        if (s.kind == SensorKind::Barometer) baro = sensor(s.id), baroObject = &s; // a height's changes, if it carries one
    }
    if (!imu || !gnss) return; // it would fly blind: the controller reads its sensors or nothing
    Real mass = 0, armX = 0, armZ = 0;
    for (const Entity& e : graph_.entities) {
        const int body = bodyOf(e.id);
        if (body >= 0 && mechanismBase(graph_, e.id) == mechanism) mass += physics.state(body).mass;
    }
    for (const Rotor& r : rotors) armX += r.at.x * r.at.x, armZ += r.at.z * r.at.z;
    const Real n = Real(rotors.size()), weight = mass * kG, most = 2 * weight / n;
    const Real inertia = mass * (armX + armZ) / (2 * n); // about a level axis: the rotors' ring, roughly
    std::vector<Real> thrust(rotors.size(), weight / n);

    DroneState& s = drones_[frameId];
    const SensorReading &att = imu->reading(), &fix = gnss->reading();
    if (att.oriented && !s.levelled) { // its zero found, still and as it was made: the level frame's place in the world
        Vector3 p;
        Quaternion q;
        worldPose(graph_, *imuObject, p, q);
        s.world = q * att.orientation.conjugate(), s.attitude = q, s.levelled = true;
    } else if (s.levelled) { // flying, the accelerometer feels the thrust, not the weight: up is where the push asked goes
        const Real g = length(att.a);
        const Vector3 felt = s.attitude.conjugate().rotate(normalize(s.accel + Vector3(0, kG, 0)));
        const Vector3 pull = g > 0.3_r * kG && !att.saturated ? cross(att.a * (1.0_r / g), felt) * kPull : Vector3(0.0_r);
        s.attitude = (s.attitude * Quaternion::fromRotationVector((att.rate + pull) * dt)).normalized();
    }
    if (s.levelled && fix.sampleNs > 0 && fix.problem.empty()) {
        Quaternion mount;
        const Vector3 lever = local(*gnssObject);
        local(*imuObject, &mount);                                    // the IMU's axes in the frame's
        const Quaternion body = s.attitude * mount.conjugate();
        const Vector3 rate = s.attitude.rotate(att.rate); // world, rad/s
        // Where it is and how fast: a Kalman filter an axis - the IMU's acceleration carries it on, each GNSS fix pulls it
        // back as far as the receiver's datasheet trusts the fix (a centimetre RTK sets it, a metre one only nudges).
        const GnssSpec spec = gnssSpec(*gnssObject);
        const Vector3 placeSigma(Real(spec.hAccM / 1.1774), Real(spec.vAccM / 0.6745), Real(spec.hAccM / 1.1774));
        const Real velocitySigma = Real(spec.velAccMs / 0.6745);
        const Vector3 moved = att.saturated ? s.accel : s.attitude.rotate(att.a) - Vector3(0, kG, 0); // world, m/s^2
        const bool fresh = fix.sampleNs != s.fixNs;
        const Vector3 at = fix.a - body.rotate(lever);
        for (int i = 0; i < 3; ++i) {
            KalmanAxis& axis = s.nav[i];
            if (!axis.started) {
                if (fresh) axis.start(at[i], fix.b[i], placeSigma[i], velocitySigma, kOffsetStart);
                continue;
            }
            axis.predict(moved[i], dt, kAccelNoise, kOffsetWalk, placeSigma[i], Real(spec.corrS));
            if (fresh) axis.correctFix(at[i], fix.b[i], velocitySigma);
        }
        s.fixNs = fix.sampleNs;
        if (baro && s.nav[1].started && baro->reading().sampleNs != s.baroNs && baro->reading().problem.empty() && !baro->reading().saturated) {
            // Its pressure as a height of the standard atmosphere (Barometer.h's, turned round), less its lever: the frame's.
            const BarometerSpec spec = barometerSpec(*baroObject);
            const double ratio = double(baro->reading().value) / 101325;
            const Real height = Real((1 - ke::exp(ke::log(ratio) / 5.25588)) / 2.25577e-5) - body.rotate(local(*baroObject)).y;
            s.nav[1].correctBaro(height, Real(spec.noisePa / kPaPerMetre), Real(spec.offsetPa / 3 / kPaPerMetre));
            s.baroNs = baro->reading().sampleNs;
        }
        s.place = Vector3(s.nav[0].x[0], s.nav[1].x[0], s.nav[2].x[0]), s.velocity = Vector3(s.nav[0].x[1], s.nav[1].x[1], s.nav[2].x[1]);
        const Real heading = headingOf(body);
        if (!s.flying) s.hold = s.place, s.heading = heading, s.flying = true;

        // Where to: the sticks' velocity, or - let go and settled - back to the held place.
        s.heading = wrap(s.heading + turn * dt);
        if (std::abs(wrap(s.heading - heading)) > 0.5_r) s.heading = wrap(heading + (wrap(s.heading - heading) > 0 ? 0.5_r : -0.5_r));
        const Vector3 asked = forwardAt(s.heading) * forward + rightAt(s.heading) * right;
        Vector3 aim = asked;
        const Vector3 level(s.velocity.x, 0, s.velocity.z);
        if (forward != 0 || right != 0) s.settledLevel = false;
        else if (!s.settledLevel && length(level) < kSettled) s.settledLevel = true, s.hold.x = s.place.x, s.hold.z = s.place.z;
        if (s.settledLevel) aim = Vector3(s.hold.x - s.place.x, 0, s.hold.z - s.place.z) * kPlace;
        if (climb != 0) s.settledHeight = false;
        else if (!s.settledHeight && std::abs(s.velocity.y) < kSettled) s.settledHeight = true, s.hold.y = s.place.y;
        aim.y = s.settledHeight ? (s.hold.y - s.place.y) * kHeight : climb;
        const Real top = std::max(std::abs(forward) + std::abs(right), 1.0_r) * 3;
        aim.x = std::clamp(aim.x, -top, top), aim.z = std::clamp(aim.z, -top, top), aim.y = std::clamp(aim.y, -3.0_r, 3.0_r);
        if (Probe::layerOn(DrawLayer::Setpoints)) { // where it will hold: the held place, or - flying - where it would stop let go
            const Real brake = kG * ke::sin(kTilt) / ke::cos(kTilt) * 0.5_r;
            const Vector3 stop = s.place + Vector3(level.x * length(level), 0, level.z * length(level)) * (0.5_r / brake);
            const Vector3 at(s.settledLevel ? s.hold.x : stop.x, s.settledHeight ? s.hold.y : s.place.y + s.velocity.y * std::abs(s.velocity.y) / 6, s.settledLevel ? s.hold.z : stop.z);
            const Vector3 colour(0.3_r, 1, 0.8_r);
            for (int i = 0; i < 24; ++i) { // three rings: a ball
                const Real a = Real(i) * kPi / 12, b = Real(i + 1) * kPi / 12, r = 0.2_r;
                Probe::line(DrawLayer::Setpoints, at + Vector3(ke::cos(a), 0, ke::sin(a)) * r, at + Vector3(ke::cos(b), 0, ke::sin(b)) * r, colour);
                Probe::line(DrawLayer::Setpoints, at + Vector3(ke::cos(a), ke::sin(a), 0) * r, at + Vector3(ke::cos(b), ke::sin(b), 0) * r, colour);
                Probe::line(DrawLayer::Setpoints, at + Vector3(0, ke::cos(a), ke::sin(a)) * r, at + Vector3(0, ke::cos(b), ke::sin(b)) * r, colour);
            }
            Probe::point(DrawLayer::Setpoints, at, colour, 0.03_r);
            Probe::line(DrawLayer::Setpoints, s.place, at, colour * 0.6_r);
        }

        // The acceleration that gets there, its integral carrying what the model misses (a wrong weight, a wind).
        const Vector3 miss = aim - s.velocity;
        s.integral = s.integral + Vector3(miss.x * kSpeed, miss.y * kClimb, miss.z * kSpeed) * (kReset * dt);
        s.integral = Vector3(std::clamp(s.integral.x, -kWindup, kWindup), std::clamp(s.integral.y, -kWindupUp, kWindupUp), std::clamp(s.integral.z, -kWindup, kWindup));
        Vector3 accel = Vector3(miss.x * kSpeed, miss.y * kClimb, miss.z * kSpeed) + s.integral;
        accel.y = std::clamp(accel.y, -0.5_r * kG, 0.8_r * kG);
        const Real side = length(Vector3(accel.x, 0, accel.z)), most2 = (kG + accel.y) * ke::sin(kTilt) / ke::cos(kTilt);
        if (side > most2) accel.x *= most2 / side, accel.z *= most2 / side;
        s.accel = accel;

        // The attitude that points the thrust so, facing the heading; the torque that turns the frame to it.
        const Vector3 push = (accel + Vector3(0, kG, 0)) * mass, up = normalize(push);
        const Vector3 ahead = normalize(forwardAt(s.heading) - up * dot(forwardAt(s.heading), up));
        const Quaternion want = Quaternion::fromMatrix3x3(Matrix3x3::fromColumns(ahead, up, cross(ahead, up)));
        const Vector3 error = rotationVector(body.conjugate() * want);
        const Vector3 spin = body.conjugate().rotate(rate);
        auto loop = [](Real e, Real w, Real f) { return f * f * e - 2 * 0.9_r * f * w; };
        const Vector3 torque(inertia * loop(error.x, spin.x, kTiltRate), 2 * inertia * loop(error.y, spin.y, kYawRate), inertia * loop(error.z, spin.z, kTiltRate));
        const Real collective = std::clamp(dot(push, body.rotate({0, 1, 0})) / n, 0.05_r * most, 0.95_r * most);

        // Shared out between the rotors: the tilt first, the yaw with what is left, the thrust kept.
        std::vector<Real> tilt(rotors.size()), yaw(rotors.size());
        Real scale = 1, room = 1e9_r;
        for (size_t i = 0; i < rotors.size(); ++i) {
            tilt[i] = -rotors[i].at.z * torque.x / armZ + rotors[i].at.x * torque.z / armX;
            scale = std::max({scale, tilt[i] / (most - collective), -tilt[i] / collective});
        }
        for (size_t i = 0; i < rotors.size(); ++i) {
            thrust[i] = collective + tilt[i] / scale;
            yaw[i] = rotors[i].sense * torque.y / (kDrag * n);
            room = std::min(room, std::abs(yaw[i]) > 1e-9_r ? (yaw[i] > 0 ? most - thrust[i] : thrust[i]) / std::abs(yaw[i]) : 1e9_r);
        }
        for (size_t i = 0; i < rotors.size(); ++i) thrust[i] += yaw[i] * std::clamp(room, 0.0_r, 1.0_r);
    }
    std::string ignored;
    for (size_t i = 0; i < rotors.size(); ++i) {
        const Rotor& r = rotors[i];
        command(physics, r.thrust, "strength", thrust[i], ignored);
        if (r.drag) command(physics, r.drag, "strength", r.sense * kDrag * thrust[i], ignored);
        if (r.shaft) holdJoint(physics, r.shaft, true, -r.sense * kSpin * std::sqrt(std::max(thrust[i], 0.0_r) / most));
    }
}

} // namespace ke
