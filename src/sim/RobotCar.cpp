// A car of joints driven as an RC car's receiver and stabiliser drive it (RobotWorld.h): its controller's two values on
// the chassis - `throttle` (times its speed: m/s) and `steer` (times its speed: rad/s of turn, the stick to the right
// turns right) - are a command of speed and turn rate, whoever sends them (a person's keys or pad, a script, a policy).
// The car is the chassis' mechanism as it was made: its knuckles - hinges about x a servo holds (stiffness > 0) - steer,
// its driven wheels - a DC motor on a driver, or a velocity motor - roll. The turn rate is held by the car's own IMU (its
// gyroscope less the offset its still start found, turned into the level frame: the turn about up) - the kinematic
// angle corrected by a PI loop on it, split by Ackermann between the knuckles; each driven wheel at its own track's speed
// round the turn (an electronic differential). Until the IMU knows its zero the car stands, knuckles straight. Reads the
// IMU, never the truth. Deterministic: the same commands in the same steps give the same bits.
#include "sim/RobotWorld.h"

#include "math/ElementaryFunctions.h"
#include "scene/Assembly.h"

#include <algorithm>

namespace ke {

namespace {

constexpr Real kGain = 0.8_r, kReset = 1.5_r; // the gyroscope loop: its proportional part, and its integral's rate, 1/s
constexpr Real kWindup = 1.0_r;               // the integral's bound, rad/s
constexpr Real kMostAngle = 0.55_r;           // rad: a knuckle's turn at most

// The left and right front wheels' angles (positive: to the left) for a turn rate (rad/s, positive to the left) at a
// speed (m/s, negative: backwards) on a wheelbase and a track, m: each square to its line to the turn's centre. Backwards
// the same turn takes the wheels the other way (yaw rate = speed tan(angle) / base).
void ackermann(Real turn, Real speed, Real base, Real track, Real& left, Real& right) {
    left = right = 0;
    const Real v = std::abs(speed) >= 0.3_r ? speed : (speed < 0 ? -0.3_r : 0.3_r); // standing: as if rolling slowly forward
    const Real centre = ke::atan2(base * turn / v, 1.0_r);
    if (std::abs(centre) < 1e-6_r) return;
    const Real radius = base * ke::cos(centre) / ke::sin(centre); // signed: positive, the centre on the left
    const Real s = radius > 0 ? 1.0_r : -1.0_r;                      // atan2 keeps the side even inside the track
    left = std::clamp(s * ke::atan2(base, s * (radius - track / 2)), -kMostAngle, kMostAngle);
    right = std::clamp(s * ke::atan2(base, s * (radius + track / 2)), -kMostAngle, kMostAngle);
}

} // namespace

void RobotWorld::driveCars(PhysicsWorld& physics, Real dt) {
    for (const ControllerObject& c : graph_.controllers) {
        const ControllerAction *throttle = nullptr, *steer = nullptr;
        for (const ControllerAction& a : c.actions) {
            if (a.drive != ControlDrive::Value || !a.target) continue;
            if (a.name == "throttle") throttle = &a;
            if (a.name == "steer") steer = &a;
        }
        if (!throttle || !steer || throttle->target != steer->target) continue;
        const Real speed = controlValue(c.id, "throttle").x * throttle->speed;
        const Real asked = -controlValue(c.id, "steer").x * steer->speed * (speed >= 0 ? 1.0_r : -1.0_r); // the wheels' side, as on an RC car
        driveCar(physics, throttle->target, speed, asked, dt);
    }
}

void RobotWorld::driveCar(PhysicsWorld& physics, uint32_t chassisId, Real speed, Real turn, Real dt) {
    const Entity* chassis = findEntity(graph_, chassisId);
    if (!chassis) return;
    Vector3 centre;
    Quaternion made;
    worldPose(graph_, *chassis, centre, made); // the car as it was made: forward its x, left its -z
    auto local = [&](const Entity& e) {
        Vector3 p;
        Quaternion q;
        worldPose(graph_, e, p, q);
        return made.conjugate().rotate(p - centre);
    };
    const uint32_t mechanism = mechanismBase(graph_, chassisId);
    struct Wheel { uint32_t joint, driver; Real sign, radius, side, constant, volts; };
    std::vector<std::pair<uint32_t, bool>> knuckles; // joint, on the left
    std::vector<Wheel> wheels;
    Real knuckleX = 0, wheelX = 0, leftZ = 0, rightZ = 0;
    for (const JointObject& j : graph_.joints) { // as authored: a drive the car sets changes no part's kind
        const Entity* link = findEntity(graph_, j.a);
        const JointFreedom& f = j.dof[DofRx];
        if (!link || f.motion == JointMotion::Locked || mechanismBase(graph_, j.a) != mechanism) continue;
        const Vector3 at = local(*link);
        const JointDrive& d = f.drive;
        const auto driver = std::find_if(graph_.drivers.begin(), graph_.drivers.end(), [&](const DriverObject& x) { return x.joint == j.id && x.dof == DofRx; });
        if (d.constant > 0 && driver != graph_.drivers.end()) {
            wheels.push_back({j.id, driver->id, d.voltage < 0 ? -1.0_r : 1.0_r, link->size.x / 2, at.z, d.constant, std::abs(d.voltage) > 0 ? std::abs(d.voltage) : 1.0_r});
            wheelX += at.x;
        } else if (d.enabled && d.stiffness > 0 && d.constant == 0) {
            knuckles.push_back({j.id, at.z < 0});
            knuckleX += at.x, leftZ = std::min(leftZ, at.z), rightZ = std::max(rightZ, at.z);
        } else if (d.enabled && d.targetVelocity != 0 && d.constant == 0) {
            wheels.push_back({j.id, 0, d.targetVelocity < 0 ? -1.0_r : 1.0_r, link->size.x / 2, at.z, 0, 1});
            wheelX += at.x;
        }
    }
    const LiveSensor* imu = nullptr;
    for (const SensorObject& s : graph_.sensors)
        if (s.kind == SensorKind::Imu && s.parent && mechanismBase(graph_, s.parent) == mechanism) imu = sensor(s.id);
    if (knuckles.empty() || wheels.empty() || !imu) return; // no car: nothing of it to steer, roll or hold the turn by
    const Real base = std::max(0.05_r, knuckleX / Real(knuckles.size()) - wheelX / Real(wheels.size()));
    const Real track = rightZ - leftZ;

    const SensorReading& reading = imu->reading();
    Real& integral = carIntegral_[chassisId];
    Real left = 0, right = 0;
    if (!reading.oriented) { // its still start: it stands, knuckles straight, wheels held, while the IMU hears its zero
        speed = turn = integral = 0;
    } else if (std::abs(speed) <= 0.05_r) { // told to stand: no turn the correction could mend, and no wound-up integral
        integral = 0;
        ackermann(turn, speed, base, track, left, right);
    } else {
        const Real error = turn - reading.orientation.rotate(reading.rate).z; // the turn about up, left positive
        integral = std::clamp(integral + kReset * error * dt, -kWindup, kWindup);
        ackermann(turn + kGain * error + integral, speed, base, track, left, right);
    }
    for (const auto& [id, isLeft] : knuckles)
        for (LiveJoint& live : joints_) {
            if (live.spec.id != id) continue;
            JointObject j = live.spec;
            JointFreedom& f = j.dof[DofRx];
            f.drive.target = f.motion == JointMotion::Limited ? std::clamp(isLeft ? left : right, f.lower, f.upper) : (isLeft ? left : right);
            drove(id, ByController);
            handed_.insert(id);
            setDrive(physics, live, j);
            for (JointObject& l : live_.joints)
                if (l.id == id) l = j;
        }
    for (const Wheel& w : wheels) {
        const Real spin = (speed + turn * w.side) / w.radius; // rad/s: each wheel at its own track's speed round the turn
        if (w.driver) { // an RC car's speed controller: the duty that spins it so with no load, d = w K / V
            for (SceneGraph* g : {&graph_, &live_})
                for (DriverObject& d : g->drivers)
                    if (d.id == w.driver) d.duty = std::clamp(w.sign * spin * w.constant / w.volts, -1.0_r, 1.0_r);
            continue;
        }
        for (LiveJoint& live : joints_) {
            if (live.spec.id != w.joint) continue;
            JointObject j = live.spec;
            j.dof[DofRx].drive.targetVelocity = w.sign * spin;
            drove(w.joint, ByController);
            handed_.insert(w.joint);
            setDrive(physics, live, j);
            for (JointObject& l : live_.joints)
                if (l.id == w.joint) l = j;
        }
    }
}

} // namespace ke
