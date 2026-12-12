// The sensors in a running world (src/sim/LiveSensors) against exact answers, and what the plots read of them and of a
// body (src/sim/Channels): a lidar's beams on turned walls, an optical flow's slide, an IMU at rest and falling, a touch
// pad's weight, a sonar's wall, an encoder past a turn, a wrench and an effort on a holding servo; each sensor's reading
// beside its truth in the plots; a body's yaw, pitch and roll. The rest of the running world - SimTests.cpp.
#include "TestBodies.h"
#include "TestRunner.h"

#include "scene/Assembly.h"
#include "sim/Channels.h"
#include "sim/Simulation.h"
#include "sim/WorldOps.h"

#include <cmath>
#include <cstdio>
#include <map>

using namespace ke;

// A servo holding an arm against gravity: the wrench sensor on its hinge reads the arm's weight, the effort sensor the
// servo's torque m g d cos x. With its datasheet's noise an IMU reads other than the truth - the robot's input is never
// the physics' number.
// A lidar in a running world. A fixed box with a wall turned 45 degrees ahead of its +x face: the sonar on that face
// hears nothing (its mirror blind spot), the lidar's one beam reads the wall at 0.829 m (the face plane 0.05 m before
// the wall's middle at 1 m, along the beam 0.9 - 0.05 / cos 45). A ring of 4 rays over a full turn on the same face:
// back to a wall 1.05 m away, right (+z, its z the world's up) to one 0.95 m away, ahead the turned wall, left nothing.
// 10 scans a second: 10 or 11 scans in a second of the world, the last one taken in its last tenth.
void testSimLidar() {
    SceneGraph g;
    g.world.physics.sleeping = false;
    g.entities.push_back(solid(1, "Ящик", Vector3(0.2_r), {0, 0.1_r, 0}, true));
    g.entities.push_back(solid(2, "Косая стена", {0.1_r, 1, 2}, {1, 0.5_r, 0}, true));
    g.entities.back().rotationDeg = {0, 45, 0};
    g.entities.push_back(solid(3, "Стена сзади", {0.1_r, 1, 2}, {-1, 0.5_r, 0}, true));
    g.entities.push_back(solid(4, "Стена справа", {2, 1, 0.1_r}, {0, 0.5_r, 1}, true));
    const auto put = [&g](SensorKind kind, int rays) {
        const uint32_t id = attachSensor(g, 1, snapToFace(g, 1, BoxFace::PlusX, Vector3(0.0_r)), kind);
        SensorObject& s = g.sensors.back();
        s.noise = false;
        if (kind == SensorKind::Lidar) s.spec = {{"rays_h", Real(rays)}, {"fov_h_deg", rays > 1 ? 360.0_r : 0.0_r}, {"rays_v", 1}, {"fov_v_deg", 0}, {"rate_hz", 10}};
        return id;
    };
    const uint32_t sonar = put(SensorKind::Sonar, 0), beam = put(SensorKind::Lidar, 1), ring = put(SensorKind::Lidar, 4);
    Simulation s;
    s.load(g);
    for (int k = 0; k < 60; ++k) s.stepFrame();
    const RobotWorld& w = *s.robot();
    const SensorReading& b = w.sensor(beam)->reading();
    const std::vector<Real>& r = w.sensor(ring)->reading().ranges;
    const Real slanted = 0.9_r - 0.05_r / Real(std::sqrt(0.5));
    std::printf("  lidar: sonar before a 45° wall %.3f (none: -1); one beam %.4f m (%.4f); a ring of 4: %.3f %.3f %.3f %.3f m (1.05 0.95 %.3f -1); "
                "%lld scans in 1 s, the last at %.3f s\n", double(w.sensor(sonar)->truth().value), b.ranges.empty() ? -9.0 : double(b.ranges[0]), double(slanted),
                r.size() > 3 ? double(r[0]) : -9.0, r.size() > 3 ? double(r[1]) : -9.0, r.size() > 3 ? double(r[2]) : -9.0, r.size() > 3 ? double(r[3]) : -9.0,
                double(slanted), static_cast<long long>(b.count), double(b.sampleNs) * 1e-9);
    CHECK(w.sensor(sonar)->truth().value < 0, "the sonar hears a wall turned 45 degrees from its beam");
    CHECK(b.ranges.size() == 1 && std::fabs(b.ranges[0] - slanted) < 2e-3_r, "the lidar's beam reads the turned wall at %f m, not %f", b.ranges.empty() ? -1.0 : double(b.ranges[0]), double(slanted));
    CHECK(r.size() == 4 && std::fabs(r[0] - 1.05_r) < 2e-3_r && std::fabs(r[1] - 0.95_r) < 2e-3_r && std::fabs(r[2] - slanted) < 2e-3_r && r[3] == -1,
          "the ring of 4 does not read back, right, ahead and nothing");
    CHECK(b.count >= 10 && b.count <= 11 && b.sampleNs > 900000000, "%lld scans in a second at 10 a second", static_cast<long long>(b.count));

    // Many cars in one world, each only with the track: tagged car, their colliders ignoring car - the lidar of the one
    // behind sees the wall 3 m ahead through the car before it.
    SceneGraph h;
    h.world.physics.sleeping = false;
    for (uint32_t id : {1u, 2u}) {
        h.entities.push_back(solid(id, id == 1 ? "Машинка 1" : "Машинка 2", {0.4_r, 0.2_r, 0.3_r}, {id == 1 ? 0.0_r : 1.0_r, 0.1_r, 0}, false));
        h.entities.back().tags = {"car"}, h.entities.back().collider.ignores = {"car"};
    }
    h.entities.push_back(solid(3, "Стена", {0.1_r, 1, 2}, {3.2_r, 0.5_r, 0}, true));
    const uint32_t eye = attachSensor(h, 1, snapToFace(h, 1, BoxFace::PlusX, Vector3(0.0_r)), SensorKind::Lidar);
    h.sensors.back().noise = false;
    h.sensors.back().spec = {{"rays_h", 1}, {"fov_h_deg", 0}, {"rays_v", 1}, {"fov_v_deg", 0}, {"rate_hz", 30}};
    Simulation cars;
    cars.load(h);
    for (int k = 0; k < 6; ++k) cars.stepFrame();
    const std::vector<Real>& seen = cars.robot()->sensor(eye)->reading().ranges;
    std::printf("  two cars that ignore each other: the lidar of the one behind reads %.3f m (the wall at 2.95, the other car at 0.8)\n",
                seen.empty() ? -9.0 : double(seen[0]));
    CHECK(seen.size() == 1 && std::fabs(seen[0] - 2.95_r) < 2e-3_r, "a lidar sees a car its body does not touch");
}

// An optical flow sensor under a box gliding level at 1 m/s, 0.5 m over the floor, no gravity: the floor slides across its
// view at v / h = 2 rad/s, about the axis across the motion; a box turning 1 rad/s about a level axis slides it at its turn
// plus its lens swinging 0.1 m under the centre, 1 + 0.1 / 0.5 = 1.2 rad/s; 5 cm over the floor (under its 8 cm) it has nothing to follow.
void testOpticalFlow() {
    SceneGraph g;
    g.world.gravity = Vector3(0.0_r), g.world.physics.sleeping = false;
    g.entities.push_back(solid(1, "Пол", {40, 0.1_r, 40}, {0, -0.05_r, 0}, true));
    g.entities.push_back(solid(2, "Ящик", Vector3(0.2_r), {0, 0.6_r, 0}, false));      // its bottom at 0.5 m
    g.entities.push_back(solid(3, "Волчок", Vector3(0.2_r), {5, 0.6_r, 0}, false));
    g.entities.push_back(solid(4, "Низко", Vector3(0.2_r), {-5, 0.15_r, 0}, false));   // its bottom at 0.05 m
    for (Entity& e : g.entities)
        if (e.id == 2) e.rigid.velocity = Vector3(1, 0, 0);
        else if (e.id == 3) e.rigid.angularVelocity = Vector3(0, 0, 1);
    const auto put = [&g](uint32_t on) { return attachSensor(g, on, snapToFace(g, on, BoxFace::MinusY, Vector3(0.0_r)), SensorKind::OpticalFlow); };
    const uint32_t glide = put(2), spin = put(3), low = put(4);
    Simulation s;
    s.load(g);
    for (int k = 0; k < 6; ++k) s.stepFrame();
    const RobotWorld& w = *s.robot();
    const SensorReading a = w.sensor(glide)->reading(), b = w.sensor(spin)->reading(), c = w.sensor(low)->reading();
    std::printf("  flow over the floor: gliding 1 m/s at 0.5 m (%.4f, %.4f) rad/s quality %lld; turning 1 rad/s (%.4f, %.4f); 5 cm up quality %lld\n",
                double(a.a.y), double(a.a.z), static_cast<long long>(a.count), double(b.a.y), double(b.a.z), static_cast<long long>(c.count));
    CHECK(std::fabs(std::hypot(double(a.a.y), double(a.a.z)) - 2.0) < 0.01 && a.count == 255 && a.sampleNs > 0,
          "a box gliding 1 m/s 0.5 m over the floor reads a flow of %f rad/s, not v / h = 2", std::hypot(double(a.a.y), double(a.a.z)));
    CHECK(std::fabs(std::hypot(double(b.a.y), double(b.a.z)) - 1.2) < 0.05, "a box turning 1 rad/s in place reads %f rad/s, not its turn and its lens' swing 1.2",
          std::hypot(double(b.a.y), double(b.a.z)));
    CHECK(c.count == 0 && length(c.a) == 0, "5 cm over the floor, under its 8 cm, it still reads a flow");
    const Value readings = sensorReadings(s);
    Value answer; // what a controller gets: the flow a pair, its quality
    for (const Value& row : readings.items())
        if (uint32_t(row["id"].number(0)) == glide) answer = row;
    CHECK(answer["flow"].size() == 2 && std::fabs(answer["flow"].items()[0].number(0) - double(a.a.y)) < 1e-6 && answer["quality"].number(0) == 255,
          "the answer's flow is not the pair it reads");
}

void testSimSensors() {
    SceneGraph g;
    g.world.physics.sleeping = false;
    g.entities.push_back(solid(1, "Ящик", Vector3(0.2_r), {0, 0.1_r, 0}, false));
    g.entities.push_back(solid(2, "Стена", {0.1_r, 1, 2}, {1, 0.5_r, 0}, true));
    g.entities.push_back(solid(3, "Камень", Vector3(0.2_r), {-1, 2.5_r, 0}, false));
    const auto put = [&g](uint32_t on, BoxFace face, SensorKind kind, bool noise) {
        const uint32_t id = attachSensor(g, on, snapToFace(g, on, face, Vector3(0.0_r)), kind);
        g.sensors.back().noise = noise;
        return id;
    };
    const uint32_t imu = put(1, BoxFace::PlusY, SensorKind::Imu, false), noisy = put(1, BoxFace::PlusY, SensorKind::Imu, true);
    const uint32_t touch = put(1, BoxFace::MinusY, SensorKind::Touch, false), sonar = put(1, BoxFace::PlusX, SensorKind::Sonar, false);
    const uint32_t falling = put(3, BoxFace::PlusY, SensorKind::Imu, false);
    Simulation s;
    s.load(g);
    for (int k = 0; k < 20; ++k) s.stepFrame();
    const SensorReading fall = s.robot()->sensor(falling)->reading();
    for (int k = 0; k < 100; ++k) s.stepFrame();
    const RobotWorld& w = *s.robot();
    const SensorReading rest = w.sensor(imu)->reading(), pad = w.sensor(touch)->reading(), echo = w.sensor(sonar)->reading();
    const Real weight = s.physics()->state(w.bodyOf(1)).mass * 9.81_r, range = w.sensor(sonar)->truth().value;
    const Vector3 off = w.sensor(noisy)->reading().a - w.sensor(noisy)->truth().a;
    std::printf("  resting box: IMU accel (%.4f %.4f %.4f) m/s^2, gyro |%.5f| rad/s; touch pad %.2f N on %lld points (m g %.2f N); sonar %.4f m "
                "(truth %.4f, 0.85); falling IMU |a| %.4f m/s^2; with noise the IMU reads %.3f m/s^2 off the truth\n", double(rest.a.x), double(rest.a.y),
                double(rest.a.z), double(length(rest.b)), double(pad.value), static_cast<long long>(pad.count), double(weight), double(echo.value),
                double(range), double(length(fall.a)), double(length(off)));
    CHECK(std::fabs(rest.a.z - 9.81_r) < 0.05_r && std::fabs(rest.a.x) < 0.05_r && std::fabs(rest.a.y) < 0.05_r && length(rest.b) < 0.01_r,
          "an IMU at rest does not read 1 g up");
    CHECK(length(fall.a) < 0.05_r && fall.sampleNs > 0, "an IMU falling free reads %f m/s^2, not none", double(length(fall.a)));
    CHECK(std::fabs(pad.value / weight - 1) < 0.02_r && pad.count > 0, "the pad under the box reads %f N, not its weight %f", double(pad.value), double(weight));
    CHECK(std::fabs(range - 0.85_r) < 1e-3_r && std::fabs(echo.value - range) < 1e-6_r, "the sonar reads %f m, the wall is 0.85 m away", double(echo.value));
    CHECK(length(off) > 0.01_r, "an IMU with its datasheet's noise reads the truth itself");
    // The plots (measureAll of the scene): each sensor's reading beside its truth, by the sensor's name - the noisy IMU's
    // accel z off its truth by what it reads off, the touch pad's force the weight on it.
    ChannelRequests everything;
    everything.scene = true;
    std::map<std::string, double> ch;
    for (const Measurement& m : measureAll(s, everything)) ch[m.info.id] = m.value;
    const std::string noisyName = w.sensor(noisy)->spec().name, padName = w.sensor(touch)->spec().name;
    const double read = ch[noisyName + "/accel z"], truth = ch[noisyName + "/accel z truth"];
    std::printf("  the plots: «%s/accel z» %.4f beside its truth %.4f m/s^2; «%s/force» %.2f N\n", noisyName.c_str(), read, truth, padName.c_str(), ch[padName + "/force"]);
    CHECK(ch.count(noisyName + "/accel z") && std::fabs(read - double(w.sensor(noisy)->reading().a.z)) < 1e-6 && std::fabs(truth - double(w.sensor(noisy)->truth().a.z)) < 1e-6,
          "the plots' IMU channels are not its reading and its truth");
    CHECK(std::fabs(ch[padName + "/force"] - double(pad.value)) < 1e-6, "the plots' touch force is not the pad's reading");

    JointDrive spin;
    spin.enabled = true, spin.targetVelocity = 2, spin.maxForce = 100;
    SceneGraph motor = armOnPost(spin);
    motor.world.gravity = Vector3(0.0_r);
    const uint32_t encoder = attachEncoder(motor, 3, 500);
    Simulation m;
    m.load(motor);
    for (int k = 0; k < 240; ++k) m.stepFrame();
    const LiveSensor& e = *m.robot()->sensor(encoder);
    const double step = 2 * kPi / 2000;
    std::printf("  encoder 500 lines on a hinge spun 4 s at 2 rad/s: count %lld, reads %.4f rad, the hinge turned %.4f rad (unwrapped); "
                "referenced: %s\n", static_cast<long long>(e.reading().count), double(e.reading().value), double(e.truth().value), e.reading().referenced ? "yes" : "no");
    CHECK(e.truth().value > 2 * kPi && std::fabs(double(e.reading().value - e.truth().value)) <= step, "the encoder past a turn: %f vs %f",
          double(e.reading().value), double(e.truth().value));

    JointDrive servo;
    servo.enabled = true, servo.stiffness = 60, servo.damping = 4, servo.target = 0.5_r, servo.maxForce = 100;
    SceneGraph held = armOnPost(servo);
    const uint32_t wrench = attachJointSensor(held, 3, SensorKind::Wrench), effort = attachJointSensor(held, 3, SensorKind::Effort);
    held.sensors[0].noise = false;
    Simulation h;
    h.load(held);
    for (int k = 0; k < 360; ++k) h.stepFrame();
    const Real armWeight = h.physics()->state(h.robot()->bodyOf(2)).mass * 9.81_r, x = armAngle(h);
    const SensorReading load = h.robot()->sensor(wrench)->reading(), drive = h.robot()->sensor(effort)->reading();
    std::printf("  servo holding the arm at %.4f rad: wrench |F| %.4f N (m g %.4f), effort %.5f N m (m g d cos x %.5f)\n", double(x),
                double(length(load.a)), double(armWeight), double(drive.value), double(armWeight * 0.2_r * std::cos(x)));
    CHECK(std::fabs(length(load.a) / armWeight - 1) < 0.02_r, "the wrench reads %f N, not the arm's weight %f", double(length(load.a)), double(armWeight));
    CHECK(std::fabs(drive.value / (armWeight * 0.2_r * std::cos(x)) - 1) < 0.02_r, "the effort reads %f N m", double(drive.value));
}

// A current sensor (devices/CurrentSensor.h) reads the winding's current that made the DC motor's torque - not the joint's
// torque: spun up from rest on its own 6 V, the current falls from U / R as the back EMF grows; with no noise the reading
// is that current within one ADC count (0.026 A, ACS712 on a 10-bit ADC), and it is K I of the drive's torque. On a servo
// there is no winding: it reads nothing and says why.
void testSimCurrentSensor() {
    JointDrive dc;
    dc.enabled = true, dc.voltage = 6, dc.resistance = 2, dc.constant = 0.8_r;
    SceneGraph g = armOnPost(dc);
    g.world.gravity = Vector3(0.0_r);
    g.entities[1].size = {0.4_r, 0.04_r, 0.4_r}; // a plate: its time constant I R / K^2 about 0.5 s (testSimDcMotorSpinsUp)
    const uint32_t current = attachJointSensor(g, 3, SensorKind::Current);
    g.sensors.back().noise = false;
    Simulation s;
    s.load(g);
    for (int k = 0; k < 10; ++k) s.stepFrame(); // a sixth of a second: still spinning up, the current well above zero
    const SensorReading read = s.robot()->sensor(current)->reading();
    const SensorValues truth = s.robot()->sensor(current)->truth();
    const Real effort = s.robot()->jointEffort(*s.physics(), 3), step = 0.026_r;
    std::printf("  current sensor on a DC motor spinning up: reads %.4f A, the winding %.4f A (U / R = %.1f A at rest); K I %.4f N m = the drive's %.4f N m\n",
                double(read.value), double(truth.value), double(dc.voltage / dc.resistance), double(dc.constant * truth.value), double(effort));
    CHECK(truth.value > 0.05_r && truth.value < dc.voltage / dc.resistance, "the winding's current %f is not between 0 and U / R", double(truth.value));
    CHECK(std::fabs(read.value - truth.value) <= step / 2 + 1e-4_r, "with no noise the reading %f is not the current %f within half a count", double(read.value), double(truth.value));
    CHECK(std::fabs(dc.constant * truth.value - effort) < 1e-3_r, "K I %f is not the drive's torque %f", double(dc.constant * truth.value), double(effort));

    JointDrive servo;
    servo.enabled = true, servo.stiffness = 60, servo.damping = 4;
    SceneGraph held = armOnPost(servo);
    const uint32_t none = attachJointSensor(held, 3, SensorKind::Current);
    Simulation h;
    h.load(held);
    for (int k = 0; k < 5; ++k) h.stepFrame();
    const SensorReading nothing = h.robot()->sensor(none)->reading();
    std::printf("  on a servo: «%s»\n", nothing.problem.c_str());
    CHECK(nothing.problem.find("no DC motor") != std::string::npos, "a current sensor on a servo does not say it has no winding");
}

// A turned body's plots: its yaw, pitch and roll channels turn it back to the pose the engine holds (Quaternion::fromEuler),
// and a spin about the world's y reads on «angular velocity y» alone.
void testSimTurnChannels() {
    SceneGraph g;
    g.world.gravity = Vector3(0.0_r);
    Entity e = solid(1, "Рама", Vector3(0.3_r), {0, 1, 0}, false); // a cube: its inertia the same about any axis, a spin keeps its axis
    e.rotationDeg = {25, -60, 15};
    g.entities.push_back(e);
    Simulation s;
    s.load(g);
    s.physics()->setVelocity(s.robot()->bodyOf(1), Vector3(0.0_r), {0, 2, 0});
    s.stepFrame();
    std::map<std::string, double> ch;
    for (const Measurement& m : measureObject(s, {1, "Рама"})) ch[m.info.id] = m.value;
    const Quaternion held = s.physics()->state(s.robot()->bodyOf(1)).rotation;
    const Real off = (Quaternion::fromEuler(Real(ch["Рама/yaw"]), Real(ch["Рама/pitch"]), Real(ch["Рама/roll"])) * held.conjugate()).normalized().angle();
    std::printf("  a turned frame: yaw %.4f, pitch %.4f, roll %.4f rad - %.2g rad from the engine's pose; ω %.4f %.4f %.4f rad/s\n", ch["Рама/yaw"], ch["Рама/pitch"],
                ch["Рама/roll"], double(off), ch["Рама/angular velocity x"], ch["Рама/angular velocity y"], ch["Рама/angular velocity z"]);
    CHECK(off < 1e-5_r, "yaw, pitch and roll make a turn %g rad off the body's", double(off));
    CHECK(std::fabs(ch["Рама/angular velocity y"] - 2) < 1e-3 && std::fabs(ch["Рама/angular velocity x"]) < 1e-3 && std::fabs(ch["Рама/angular velocity z"]) < 1e-3,
          "a spin of 2 rad/s about y reads %f %f %f", ch["Рама/angular velocity x"], ch["Рама/angular velocity y"], ch["Рама/angular velocity z"]);
}
