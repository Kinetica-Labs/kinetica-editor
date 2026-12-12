// The robot's power (RobotWorld.h, "The scene's power"): batteries and motor drivers of the scene wired to the
// joints' DC motors. A driver is an averaged H-bridge: duty d puts d V on its motor, V the bus voltage, and draws d I
// from the bus, I the motor's current. With a pack's open-circuit voltage less its polarisation, E = OCV - V1, and its
// series resistance R0, the bus and all its motors at once (motor i: constant K, winding plus switches R, speed w):
//
//   V = E - R0 sum d I,   I = (d V - K w) / R   ->   V = (E + R0 sum d K w / R) / (1 + R0 sum d^2 / R)
//
// exact for any number of motors on one pack. A current limit holds a motor's current at the limit - the bridge cutting
// its duty as an ESC does, the winding getting I R + K w and the bus giving just that power - and V is solved again. At duty 0 the bridge coasts (the winding open, no current) or brakes (the winding
// shorted, I = -K w / R), drawing nothing from the bus either way. The pack is then stepped at the bus current
// (Battery::step), its books kept, and each motor's: the heat I^2 R and the shaft's work K I w - their sum is what the
// pack delivered to it, d V I. The motors' torque is K I, put on the links by RobotWorld::drive.
#include "sim/RobotWorld.h"

#include <algorithm>
#include <cmath>

namespace ke {

void RobotWorld::buildPower() {
    packs_.clear();
    drivers_.clear();
    for (const BatteryObject& b : graph_.batteries) {
        BatterySpec spec = BatterySpec::liIon18650();
        spec.series = b.series, spec.parallel = b.parallel, spec.capacityAh = b.capacityAh;
        spec.r0 = b.r0, spec.r1 = b.r1, spec.c1 = b.c1, spec.cutoff = b.cutoff, spec.initialSoc = b.soc;
        packs_.push_back({b.id, Battery(spec)});
    }
    for (size_t i = 0; i < graph_.drivers.size(); ++i) {
        const DriverObject& d = graph_.drivers[i];
        const auto joint = std::find_if(joints_.begin(), joints_.end(), [&](const LiveJoint& j) { return j.spec.id == d.joint; });
        if (joint == joints_.end()) {
            notes_.push_back("«" + d.name + "»: нет сочленения с мотором, драйвер не подключён");
            continue;
        }
        if (joint->dof != d.dof || joint->spec.dof[d.dof].drive.constant <= 0) {
            notes_.push_back("«" + d.name + "»: у «" + joint->spec.name + "» на этой оси нет мотора постоянного тока");
            continue;
        }
        const auto pack = std::find_if(packs_.begin(), packs_.end(), [&](const LivePack& p) { return p.id == d.battery; });
        joint->driver = int(drivers_.size());
        drivers_.push_back({i, size_t(joint - joints_.begin()), pack == packs_.end() ? -1 : int(pack - packs_.begin())});
    }
}

// A driver board's position loop: from its sensor's last reading - what the robot sees, its counts and its delay, never the
// joint's truth - a PID to the duty, sample and hold at its rate. The integral is held where its own share would pass the
// duty's +-1 (no wind-up); the derivative is of the error, the first run has none, low-passed at d_hz; an error within the
// deadband counts as none (a board's way out of the dither between two encoder counts).
void RobotWorld::regulate() {
    for (LiveDriver& d : drivers_) {
        const DriverObject& spec = graph_.drivers[d.spec];
        const LiveSensor* s = spec.loopSensor ? sensor(spec.loopSensor) : nullptr;
        if (!s || clockNs_ < d.nextLoopNs || s->reading().sampleNs < 0 || !s->reading().problem.empty()) continue;
        const double rate = std::max(double(spec.loopRateHz), 1.0), dt = 1 / rate;
        d.nextLoopNs = clockNs_ + std::llround(1e9 / rate);
        double error = double(spec.loopTarget) - double(s->reading().value);
        if (std::fabs(error) <= double(spec.deadband)) error = 0; // within the deadband: still, no dither between two counts
        const double raw = d.looped ? (error - d.lastError) / dt : 0.0;
        const double a = spec.derivativeHz > 0 ? dt / (dt + 1 / (2 * 3.14159265358979 * double(spec.derivativeHz))) : 1.0; // first-order low-pass
        d.derivative += a * (raw - d.derivative);
        const double derivative = d.derivative;
        d.lastError = error, d.looped = true;
        if (spec.ki != 0) d.integral = std::clamp(d.integral + error * dt, -1 / std::fabs(double(spec.ki)), 1 / std::fabs(double(spec.ki)));
        const Real duty = Real(std::clamp(double(spec.kp) * error + double(spec.ki) * d.integral + double(spec.kd) * derivative, -1.0, 1.0));
        for (SceneGraph* g : {&graph_, &live_})
            for (DriverObject& x : g->drivers)
                if (x.id == spec.id) x.duty = duty;
    }
}

void RobotWorld::power(const PhysicsWorld& physics, Real h) {
    regulate();
    struct Motor {
        LiveDriver* live;
        double duty, K, R, w, limit;
        bool brake, fixed;
    };
    std::vector<Motor> motors;
    for (int p = -1; p < int(packs_.size()); ++p) {
        motors.clear();
        for (LiveDriver& d : drivers_) {
            if (d.pack != p) continue;
            const LiveJoint& j = joints_[d.joint];
            const JointDrive& m = j.spec.dof[j.dof].drive;
            const DriverObject& spec = graph_.drivers[d.spec];
            if (m.constant <= 0 || !physics.jointAlive(j.joint)) {
                d.voltage = d.current = d.emf = 0;
                continue;
            }
            const bool open = p >= 0 && packs_[size_t(p)].battery.spent(); // the pack's protection opened the bus
            motors.push_back({&d, open ? 0.0 : std::clamp(double(spec.duty), -1.0, 1.0), double(m.jointConstant()), // K N with the freedom's speed
                              std::max(double(m.resistance) + double(spec.switches), 1e-6), double(axisOf(physics, j).speed),
                              double(spec.currentLimit), spec.brake, false});
        }
        auto held = [](const Motor& m, double i) { return m.limit > 0 ? std::clamp(i, -m.limit, m.limit) : i; };
        auto books = [&] { // the winding's equation I R = u - K w, times I: the power in is heat plus the shaft's work
            for (Motor& m : motors) {
                const double I = double(m.live->current);
                m.live->heat += I * I * m.R * double(h), m.live->work += m.K * I * m.w * double(h);
            }
        };
        if (p < 0) { // an ideal bus: each motor at its own line's voltage
            for (Motor& m : motors) {
                const double V = std::fabs(double(joints_[m.live->joint].spec.dof[joints_[m.live->joint].dof].drive.voltage)); // a supply's: the duty's sign turns it, as on a pack
                const double free = m.duty != 0 ? (m.duty * V - m.K * m.w) / m.R : m.brake ? -m.K * m.w / m.R : 0.0, I = held(m, free);
                m.live->current = Real(I);
                m.live->emf = Real((m.duty != 0 || m.brake) && I == free ? m.K * m.K / m.R : 0.0);
                m.live->voltage = Real(m.duty == 0 && !m.brake ? m.K * m.w : I == free && m.duty != 0 ? m.duty * V : I * m.R + m.K * m.w);
            }
            books();
            continue;
        }
        LivePack& pack = packs_[size_t(p)];
        const double E = double(pack.battery.openCircuitVoltage()) - double(pack.battery.polarisation());
        const double R0 = double(pack.battery.seriesResistance());
        // A motor held at its limit draws its own power P = I (I R + K w) - the bridge cuts its duty to I R + K w over V,
        // as an ESC's current limit does - so V = a - b / V: the higher root of V^2 - a V + b = 0 (a collapsed bus: a / 2).
        auto busVoltage = [&] {
            double num = E, den = 1, held = 0;
            for (const Motor& m : motors) {
                if (m.duty == 0) continue;
                if (m.fixed) held += R0 * double(m.live->current) * (double(m.live->current) * m.R + m.K * m.w);
                else num += R0 * m.duty * m.K * m.w / m.R, den += R0 * m.duty * m.duty / m.R;
            }
            const double a = num / den, b = held / den;
            return 0.5 * (a + std::sqrt(std::max(a * a - 4 * b, 0.0)));
        };
        double V = busVoltage();
        bool clamped = false;
        for (Motor& m : motors) {
            if (m.duty == 0) continue;
            const double I = (m.duty * V - m.K * m.w) / m.R;
            m.live->current = Real(held(m, I));
            if (held(m, I) != I) m.fixed = clamped = true;
        }
        if (clamped) {
            V = busVoltage();
            for (Motor& m : motors)
                if (m.duty != 0 && !m.fixed) m.live->current = Real((m.duty * V - m.K * m.w) / m.R);
        }
        double bus = 0;
        for (Motor& m : motors) {
            if (m.duty != 0) {
                const double I = double(m.live->current), u = m.fixed ? I * m.R + m.K * m.w : m.duty * V; // on the winding
                bus += u * I / V;
                m.live->voltage = Real(u);
                m.live->emf = Real(m.fixed ? 0.0 : m.K * m.K / m.R);
            } else {
                const double braked = -m.K * m.w / m.R;
                m.live->current = Real(m.brake ? held(m, braked) : 0.0);
                m.live->voltage = Real(m.brake ? 0.0 : m.K * m.w);
                m.live->emf = Real(m.brake && held(m, braked) == braked ? m.K * m.K / m.R : 0.0);
            }
        }
        books();
        pack.voltage = Real(V);
        pack.current = Real(bus);
        pack.battery.step(Real(bus), h);
    }
}

bool RobotWorld::powerReading(uint32_t id, PowerReading& out) const {
    for (const LivePack& p : packs_)
        if (p.id == id) {
            out = {p.voltage, p.current, p.battery.soc(), p.battery.spent(), p.battery.deliveredEnergy(), p.battery.heatR0() + p.battery.heatR1(), 0};
            return true;
        }
    for (const LiveDriver& d : drivers_)
        if (graph_.drivers[d.spec].id == id) {
            out = {d.voltage, d.current, 0, d.pack >= 0 && packs_[size_t(d.pack)].battery.spent(), d.heat + d.work, d.heat, d.work};
            return true;
        }
    return false;
}

void RobotWorld::setDuties(const std::vector<DriverObject>& drivers) {
    for (const DriverObject& given : drivers)
        for (SceneGraph* g : {&graph_, &live_})
            for (DriverObject& d : g->drivers)
                if (d.id == given.id) d.duty = std::clamp(given.duty, -1.0_r, 1.0_r);
}

} // namespace ke
