// Drives and power of the running world (src/sim) against exact answers: a DC motor spins up to U / K with the time
// constant I R / K^2; through a gearbox N it is a motor of constant K N; a servo of parts - motor, encoder and the driver
// board's PID (RobotPower.cpp) - holds its target by the encoder's counts, without dither once its deadband and filtered
// derivative are on; a battery feeds a motor through its driver, its charge and energy booked to the coulomb and joule.
// The rest of the running world - bodies, servos, frames, plots - is SimTests.cpp.
#include "TestBodies.h"
#include "TestRunner.h"

#include "scene/Assembly.h"
#include "sim/Simulation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace ke;

void testSimDcMotorSpinsUp() {
    JointDrive d;
    d.enabled = true, d.voltage = 6, d.resistance = 2, d.constant = 0.8_r;
    SceneGraph g = armOnPost(d);
    g.world.gravity = Vector3(0.0_r);
    g.entities[1].size = {0.4_r, 0.04_r, 0.4_r};
    Simulation s;
    s.load(g);
    const int arm = s.robot()->bodyOf(2);
    const Real I = s.physics()->state(arm).mass * (0.4_r * 0.4_r + 0.04_r * 0.04_r) / 12 + s.physics()->state(arm).mass * 0.04_r;
    const Real tau = I * d.resistance / (d.constant * d.constant), noLoad = d.voltage / d.constant;
    const int frames = int(std::lround(tau / s.frameDt));
    for (int k = 0; k < frames; ++k) s.stepFrame();
    const Real atTau = s.physics()->state(arm).angularVelocity.z;
    for (int k = 0; k < 6 * frames; ++k) s.stepFrame();
    const Real settled = s.physics()->state(arm).angularVelocity.z;
    std::printf("  DC motor U = 6 V, R = 2 Ohm, K = 0.8: after tau = I R / K^2 = %.3f s %.3f rad/s ((1 - 1/e) U / K = %.3f); settled "
                "%.3f rad/s (U / K = %.1f)\n", double(tau), double(atTau), double((1 - std::exp(-1.0_r)) * noLoad), double(settled), double(noLoad));
    CHECK(std::fabs(settled / noLoad - 1) < 0.01_r, "the motor settles at %f, not U / K = %f", double(settled), double(noLoad));
    CHECK(std::fabs(atTau / ((1 - std::exp(-1.0_r)) * noLoad) - 1) < 0.03_r, "at tau the motor is at %f, not (1 - 1/e) U / K", double(atTau));
}

// The same motor through a gearbox of N = 5 (JointDrive::ratio): to the arm it is a motor of constant K N - it settles at
// U / (K N), five times slower, with the time constant I R / (K N)^2, 25 times shorter. The scene file says `ratio 5`, and
// a motor with no gearbox writes no `ratio` (old files stay byte for byte).
void testSimDcMotorGearbox() {
    JointDrive d;
    d.enabled = true, d.voltage = 6, d.resistance = 2, d.constant = 0.8_r, d.ratio = 5;
    SceneGraph g = armOnPost(d);
    g.world.gravity = Vector3(0.0_r);
    g.entities[1].size = {0.4_r, 0.04_r, 0.4_r};
    const std::string text = g.save();
    CHECK(text.find(" ratio 5\n") != std::string::npos, "the dcmotor line keeps its gearbox");
    SceneGraph back;
    std::string error;
    CHECK(back.load(text, error) && back.joints[0].dof[DofRx].drive.ratio == 5, "the gearbox comes back from the file: %s", error.c_str());
    JointDrive direct = d;
    direct.ratio = 1;
    CHECK(armOnPost(direct).save().find(" ratio ") == std::string::npos, "a motor with no gearbox writes no ratio");
    Simulation s;
    s.load(g);
    const int arm = s.robot()->bodyOf(2);
    const Real I = s.physics()->state(arm).mass * (0.4_r * 0.4_r + 0.04_r * 0.04_r) / 12 + s.physics()->state(arm).mass * 0.04_r;
    const Real kn = d.constant * d.ratio, tau = I * d.resistance / (kn * kn), noLoad = d.voltage / kn;
    for (int k = 0; k < std::max(1, int(std::lround(10 * tau / s.frameDt))); ++k) s.stepFrame();
    const Real settled = s.physics()->state(arm).angularVelocity.z;
    std::printf("  DC motor with a gearbox N = 5: settled %.4f rad/s (U / (K N) = %.4f)\n", double(settled), double(noLoad));
    CHECK(std::fabs(settled / noLoad - 1) < 0.02_r, "the geared motor settles at %f, not U / (K N) = %f", double(settled), double(noLoad));
}

// A servo of parts (constitution, article 19): a DC motor, an encoder of 500 lines (2000 counts a turn) and the driver
// board's PID from the encoder's reading to the duty (DriverObject::loopSensor) - it holds the disc at 0.8 rad by what the
// encoder counts, never by the joint's truth: the truth settles within two counts of the target, the encoder within one.
// A target commanded to the driver (robot_command's «target») moves it on. The file keeps the loop.
void testSimServoOfParts() {
    JointDrive dc;
    dc.enabled = true, dc.voltage = 12, dc.resistance = 2, dc.constant = 0.5_r;
    SceneGraph g = armOnPost(dc);
    g.world.gravity = Vector3(0.0_r);
    g.entities[1].size = {0.4_r, 0.04_r, 0.4_r};
    SensorObject enc;
    enc.id = 10, enc.name = "Энкодер", enc.kind = SensorKind::Encoder, enc.parent = 3, enc.dof = DofRx, enc.lines = 500;
    g.sensors.push_back(enc);
    DriverObject d;
    d.id = 11, d.name = "Драйвер", d.joint = 3, d.dof = DofRx;
    d.loopSensor = 10, d.kp = 2, d.kd = 0.5_r, d.loopTarget = 0.8_r;
    g.drivers.push_back(d);
    const std::string text = g.save();
    CHECK(text.find("  loop sensor 10 kp 2 ki 0 kd 0.5 target 0.8 rate_hz 1000\n") != std::string::npos, "the driver's file keeps its loop");
    Simulation s;
    s.load(g);
    for (int k = 0; k < 240; ++k) s.stepFrame();
    const Real step = 2 * kPi / 2000;
    const Real truth = s.robot()->sensor(10)->truth().value, read = s.robot()->sensor(10)->reading().value;
    std::printf("  servo of parts at 0.8 rad: the encoder reads %.5f, the joint is at %.5f (one count %.5f rad)\n", double(read), double(truth), double(step));
    CHECK(std::fabs(read - 0.8_r) <= step + 1e-6_r, "the encoder %f is not within a count of the target", double(read));
    CHECK(std::fabs(truth - 0.8_r) <= 2 * step, "the joint %f is not within two counts of the target", double(truth));
    std::string error;
    CHECK(s.robot()->command(*s.physics(), 11, "target", -0.4_r, error), "the driver takes a target: %s", error.c_str());
    for (int k = 0; k < 240; ++k) s.stepFrame();
    const Real moved = s.robot()->sensor(10)->truth().value;
    std::printf("  commanded -0.4 rad: the joint at %.5f\n", double(moved));
    CHECK(std::fabs(moved + 0.4_r) <= 2 * step, "the joint %f did not follow the commanded target", double(moved));
}

// The servo of parts' dither: holding still, a PID on an encoder jumps between two counts and its derivative of a count's
// step kicks the duty to and fro (the plots showed a band). A board's way out - an error within one count is none
// (deadband), the derivative low-passed (d_hz) - takes the duty's swing down more than five times, the joint still within
// two counts of the target.
void testSimServoDither() {
    const auto hold = [](Real deadband, Real dHz, Real& swing, Real& off) {
        JointDrive dc;
        dc.enabled = true, dc.voltage = 12, dc.resistance = 2.4_r, dc.constant = 0.02_r, dc.ratio = 30;
        SceneGraph g = armOnPost(dc);
        g.world.gravity = Vector3(0.0_r);
        g.entities[1].size = {0.4_r, 0.04_r, 0.12_r};
        SensorObject enc;
        enc.id = 10, enc.name = "Энкодер", enc.kind = SensorKind::Encoder, enc.parent = 3, enc.dof = DofRx, enc.lines = 500;
        g.sensors.push_back(enc);
        DriverObject d;
        d.id = 11, d.name = "Драйвер", d.joint = 3, d.dof = DofRx;
        d.loopSensor = 10, d.kp = 2, d.kd = 0.05_r, d.loopTarget = 0.8_r, d.deadband = deadband, d.derivativeHz = dHz;
        g.drivers.push_back(d);
        Simulation s;
        s.load(g);
        for (int k = 0; k < 120; ++k) s.stepFrame();
        Real lo = 2, hi = -2;
        for (int k = 0; k < 60; ++k) {
            s.stepFrame();
            const Real duty = s.robot()->live().drivers[0].duty;
            lo = std::min(lo, duty), hi = std::max(hi, duty);
        }
        swing = hi - lo, off = std::fabs(s.robot()->sensor(10)->truth().value - 0.8_r);
    };
    const Real count = 2 * kPi / 2000;
    Real bare, bareOff, calm, calmOff;
    hold(0, 0, bare, bareOff);
    hold(count, 50, calm, calmOff);
    std::printf("  holding 0.8 rad, the duty's swing over a second: bare PID %.3f (off %.5f rad), with a one-count deadband and a 50 Hz "
                "derivative filter %.3f (off %.5f rad); a count %.5f rad\n", double(bare), double(bareOff), double(calm), double(calmOff), double(count));
    CHECK(calm * 5 < bare, "the deadband and the filter did not calm the dither: %f against %f", double(calm), double(bare));
    CHECK(calmOff <= 2 * count, "calmed, the joint is %f rad off the target", double(calmOff));
}

// A DC motor through a driver from a battery (RobotPower.cpp). The bridge draws d I from the pack while the motor's
// torque K I spins the arm, so the charge the pack gave is d times the motor's charge: Q = d J w / K exactly, J w the
// arm's angular momentum - Coulomb counting against the engine. Spun up free, the current dies away and the arm runs
// at d E / K, E the pack's voltage with no load. A spent pack opens the bus: the motor gets one substep's kick and no
// more. With no battery the driver runs on an ideal bus at the motor's line voltage: d U / K.
void testSimBatteryDrivesMotor() {
    JointDrive m;
    m.enabled = true, m.voltage = 6, m.resistance = 2, m.constant = 0.8_r;
    auto scene = [&](Real soc, bool battery) {
        SceneGraph g = armOnPost(m);
        g.world.gravity = Vector3(0.0_r);
        g.entities[1].size = {0.4_r, 0.04_r, 0.4_r};
        BatteryObject b;
        b.id = 10, b.name = "Пак", b.series = 2, b.capacityAh = 0.001_r, b.soc = soc; // 3.6 C: the spin-up drains a third
        if (battery) g.batteries.push_back(b);
        DriverObject d;
        d.id = 11, d.name = "Мост", d.joint = 3, d.dof = DofRx, d.battery = battery ? 10 : 0, d.duty = 0.5_r;
        g.drivers.push_back(d);
        return g;
    };
    Simulation s;
    s.load(scene(1, true));
    const int arm = s.robot()->bodyOf(2);
    const Real mass = s.physics()->state(arm).mass, J = mass * (0.4_r * 0.4_r + 0.04_r * 0.04_r) / 12 + mass * 0.04_r;
    for (int k = 0; k < 600; ++k) s.stepFrame();
    RobotWorld::PowerReading pack, bridge;
    const bool read = s.robot()->powerReading(10, pack) && s.robot()->powerReading(11, bridge);
    const double w = s.physics()->state(arm).angularVelocity.z, Q = 0.001 * 3600;
    const double drawn = (1.0 - double(pack.soc)) * Q, momentum = 0.5 * double(J) * w / double(m.constant);
    std::printf("  2S pack, duty 0.5, K = 0.8: charge drawn %.4f C, d J w / K = %.4f C; settled %.3f rad/s at %.3f V (d V / K = %.3f), "
                "%.4f A left\n", drawn, momentum, w, double(pack.voltage), 0.5 * double(pack.voltage) / double(m.constant), double(bridge.current));
    CHECK(read && !pack.spent, "the pack and its driver read in the running world");
    CHECK(std::fabs(drawn / momentum - 1) < 0.02, "the pack gave %f C, not d J w / K = %f C", drawn, momentum);
    CHECK(std::fabs(w / (0.5 * double(pack.voltage) / double(m.constant)) - 1) < 0.01, "the arm runs at %f, not d V / K", w);
    const double spin = 0.5 * double(J) * w * w; // the shaft's work went into the arm's spin, free of friction
    std::printf("  books: pack delivered %.4f J = motor heat %.4f J + shaft work %.4f J; spin energy %.4f J\n", pack.energy, bridge.heat, bridge.work, spin);
    // The same to a step's order: the motor's current holds through a step at the bus voltage of its start, while the
    // pack's books integrate within it (its OCV with the charge, its V1 decaying) - 2e-5 of it here.
    CHECK(std::fabs(pack.energy - bridge.heat - bridge.work) < 1e-4 * pack.energy, "what the pack delivered is the motor's heat and work");
    CHECK(std::fabs(bridge.work / spin - 1) < 0.02, "the shaft's work %f J is the arm's spin %f J", bridge.work, spin);

    SceneGraph limited = scene(1, true); // an ESC's current limit: the bridge cuts its duty, the bus gives only what the motor takes
    limited.drivers[0].currentLimit = 0.5_r;
    Simulation held;
    held.load(limited);
    for (int k = 0; k < 120; ++k) held.stepFrame();
    RobotWorld::PowerReading heldPack, heldBridge;
    held.robot()->powerReading(10, heldPack), held.robot()->powerReading(11, heldBridge);
    std::printf("  at a 0.5 A limit: pack delivered %.4f J = heat %.4f J + work %.4f J, the motor at %.3f A\n", heldPack.energy, heldBridge.heat,
                heldBridge.work, double(heldBridge.current));
    CHECK(std::fabs(double(heldBridge.current)) <= 0.5 + 1e-6 && std::fabs(heldPack.energy - heldBridge.heat - heldBridge.work) < 1e-4 * heldPack.energy,
          "held at its limit, the motor still takes all the pack delivers: %f J against %f J", heldPack.energy, heldBridge.heat + heldBridge.work);

    Simulation dead;
    dead.load(scene(0, true));
    for (int k = 0; k < 120; ++k) dead.stepFrame();
    RobotWorld::PowerReading spent;
    dead.robot()->powerReading(10, spent);
    const double still = dead.physics()->state(dead.robot()->bodyOf(2)).angularVelocity.z;
    CHECK(spent.spent && std::fabs(still) < 0.05, "a spent pack opens the bus: %f rad/s, spent %d", still, int(spent.spent));

    Simulation ideal;
    ideal.load(scene(1, false));
    for (int k = 0; k < 600; ++k) ideal.stepFrame();
    const double free = ideal.physics()->state(ideal.robot()->bodyOf(2)).angularVelocity.z, expected = 0.5 * double(m.voltage / m.constant);
    CHECK(std::fabs(free / expected - 1) < 0.01, "with no battery the driver gives d U / K = %f, not %f", expected, free);
    DriverObject full = ideal.robot()->graph().drivers[0];
    full.duty = 1; // slid while the world runs
    ideal.robot()->setDuties({full});
    for (int k = 0; k < 600; ++k) ideal.stepFrame();
    const double faster = ideal.physics()->state(ideal.robot()->bodyOf(2)).angularVelocity.z;
    CHECK(std::fabs(faster / double(m.voltage / m.constant) - 1) < 0.01, "a duty of 1 set while running gives U / K, not %f", faster);
    m.voltage = -6; // its line's sign is not the supply's: the duty alone turns it, as on a pack (a car's two motors agree)
    Simulation negative;
    negative.load(scene(1, false));
    for (int k = 0; k < 600; ++k) negative.stepFrame();
    const double same = negative.physics()->state(negative.robot()->bodyOf(2)).angularVelocity.z;
    CHECK(std::fabs(same / expected - 1) < 0.01, "a line of -6 V on an ideal bus turns as one of 6 V: %f, not %f", same, expected);
}
