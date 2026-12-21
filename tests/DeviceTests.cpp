// The devices of mechatronics (src/devices) on their own, against exact answers. A quadrature
// encoder: the count is floor(theta 4N / 2 pi) exactly at any speed; turning forward A leads B,
// turning back B leads A; every edge is within a nanosecond of the moment its line is crossed; the
// index comes once a turn. An IMU from its datasheet: its rate, full scale, counts and filter, its
// noise against the statistics it is drawn from. A sonar: its jitter. The same devices mounted
// on a robot in a running world are tested with the world (src/sim).
#include "TestRunner.h"

#include "devices/Attitude.h"
#include "devices/HeadingControl.h"
#include "devices/BalanceControl.h"
#include "devices/StereoPilot.h"
#include "api/kinetica.h"
#include "devices/GroundFilter.h"
#include "devices/Barometer.h"
#include "devices/Gnss.h"
#include "devices/Encoder.h"
#include "devices/ForceTorque.h"
#include "devices/Imu.h"
#include "devices/Lidar.h"
#include "devices/Sonar.h"

#include <cstring>
#include <cmath>
#include <cstdio>
#include <limits>

namespace {

const double kPiD = 3.14159265358979323846;

long counts(Real v, double step) { return std::lround(double(v) / step); }

} // namespace

void testEncoderQuadrature() {
    const int N = 100;
    const double omega = 10, h = 1.0 / 600, pi = kPiD;
    Encoder e(N);
    e.start(0);
    std::vector<PinEdge> edges;
    for (int k = 0; k < 600; ++k)
        e.advance(omega * k * h, omega * (k + 1) * h, int64_t(std::llround(k * h * 1e9)), int64_t(std::llround((k + 1) * h * 1e9)), edges);
    const int64_t expected = int64_t(std::floor(omega * 1.0 * 4 * N / (2 * pi)));
    int ab = 0, z = 0;
    double worstGap = 0; // each edge against the exact moment the shaft crosses its line, k / (4N / 2 pi) / omega
    for (const PinEdge& x : edges) {
        if (x.pin == 'Z') {
            z += x.level;
            continue;
        }
        ++ab;
        worstGap = std::max(worstGap, std::fabs(double(x.timeNs) - double(ab) * 2 * pi / (4 * N * omega) * 1e9));
    }
    Encoder back(N);
    back.start(0);
    std::vector<PinEdge> reverse;
    back.advance(0, -0.05, 0, 1000000, reverse);
    std::printf("  encoder %d lines at %.0f rad/s for 1 s: count %lld (floor(theta 4N / 2 pi) = %lld), %d A/B edges, %d index pulses; "
                "every edge within %.2f ns of the moment it crosses its line; forward first edge %c, backward first edge %c, backward count %lld\n", N, omega,
                (long long)e.count(), (long long)expected, ab, z, worstGap, edges.front().pin, reverse.front().pin, (long long)back.count());
    QuadratureCounter counter;
    counter.start(false,false);
    for (const auto& edge : edges) counter.accept(edge);
    CHECK(counter.count() == expected && counter.a() == e.a() && counter.b() == e.b(), "x4 decodes all forward edges");
    counter.start(false,false);
    for (const auto& edge : reverse) counter.accept(edge);
    CHECK(counter.count() == back.count(), "B first decrements the counter");
    counter.start(true,true);
    for (const auto& edge : std::vector<PinEdge>{{0,'Z',true},{1,'A',false},{2,'A',false},{3,'B',false},{4,'Z',false}})
        counter.accept(edge);
    CHECK(counter.count() == 2, "nonzero initial levels, duplicate levels and index pulses");
    counter.accept({5,'B',true});
    counter.accept({6,'A',true});
    CHECK(counter.count() == 0, "reversing the last two transitions returns to zero");
    CHECK(e.count() == expected && ab == expected, "the count %lld or the edges %d are not floor(theta 4N / 2 pi) = %lld", (long long)e.count(), ab,
          (long long)expected);
    CHECK(worstGap <= 1.0, "an edge is %g ns off the moment its line is crossed (whole nanoseconds: at most 1)", worstGap);
    CHECK(edges.front().pin == 'A' && reverse.front().pin == 'B', "the quadrature order does not give the direction");
    CHECK(z == 1 && back.count() == int64_t(std::floor(-0.05 * 4 * N / (2 * pi))), "the index (%d) or the backward count is wrong", z);
}

// An IMU of the power-on MPU-6050's numbers (1 kHz, 260 Hz, +-2 g, +-250 deg/s, 16 bits) and of others: 10 samples
// in 10 ms at 1 kHz, 80 at 8 kHz; 1 g reads 32768 / 2 = 16384 counts at +-2 g and 8192 at +-4 g, 100 deg/s reads
// 100 * 32768 / 250 = 13107; 3 g at +-2 g holds at 32767 and says so; with a 5 Hz filter a step of the rate is
// 1 - e^{-2 pi 5 t} of itself at t = 32 ms - the one first-order stage sampled at 1 kHz; 12 bits: the step is the
// range over 2048.
void testImuSpec() {
    const double g = 9.80665, deg = kPiD / 180;
    const Vector3 oneG(0, Real(g), 0), spin(0, 0, Real(100 * deg));
    Imu imu, fast(ImuSpec{8000}), wide(ImuSpec{1000, 260, 4}), slow(ImuSpec{1000, 5}), coarse(ImuSpec{1000, 260, 2, 250, 12});
    for (Imu* u : {&imu, &fast, &wide, &coarse}) u->run(10000000, oneG, spin);
    const long ay = counts(imu.accel()[1], imu.accelStep()), gz = counts(imu.gyro()[2], imu.gyroStep());
    const long ay4 = counts(wide.accel()[1], wide.accelStep()), ay12 = counts(coarse.accel()[1], coarse.accelStep());
    const bool clean = !imu.saturated();
    imu.run(20000000, Vector3(0, Real(3 * g), 0), spin);
    const long held = counts(imu.accel()[1], imu.accelStep());
    slow.run(1000000000, oneG, Vector3(0.0_r)); // a second at rest: the 5 Hz filter settles
    slow.run(1032000000, oneG, spin);
    const double stepped = double(slow.gyro()[2]) / deg, expected = 100 * (1 - std::exp(-2 * kPiD * 5 * 0.032));
    std::printf("  IMU: %lld samples in 10 ms at 1 kHz, %lld at 8 kHz; 1 g = %ld counts (+-4 g: %ld, 12 bits: %ld), 100 deg/s = %ld; 3 g at +-2 g "
                "holds at %ld, saturated: %s; 5 Hz filter at 32 ms after a step: %.3f deg/s (1 - e^{-2 pi 5 t}: %.3f)\n", imu.samples() - 10,
                fast.samples(), ay, ay4, ay12, gz, held, imu.saturated() ? "yes" : "no", stepped, expected);
    CHECK(imu.samples() == 20 && fast.samples() == 80, "the rate: %lld, %lld samples", imu.samples(), fast.samples());
    CHECK(ay == 16384 && ay4 == 8192 && ay12 == 1024 && gz == 13107 && clean, "the counts %ld %ld %ld %ld are not the full scale's", ay, ay4, ay12, gz);
    CHECK(held == 32767 && imu.saturated(), "3 g at +-2 g holds at %ld", held);
    CHECK(std::fabs(stepped - expected) <= slow.gyroStep() / deg, "the 5 Hz filter's step %f is not %f", stepped, expected);
}

void testSprintControl() {
    AxleObserver observer;
    const auto zero = std::numeric_limits<std::int64_t>::max() - 2;
    for (int i = 0; i < 25; ++i) {
        const auto rest = observer.step(PitchFilter::Ekf, {0.,0.,9.81}, .02, zero, .05);
        CHECK(rest.pitch == 0 && rest.speedMps == 0, "stand still for calibration");
    }
    const auto one = observer.step(PitchFilter::Ekf, {0.,0.,9.81}, .02, zero+2, .01);
    CHECK(std::abs(one.wheel - 6.283185307179586/4096) < 1e-14 && one.speedMps < 0, "one tick per wheel");
    observer.step(PitchFilter::Ekf, {}, 0, 0, .101);
    CHECK(observer.elapsed == 0 && observer.bias == 0 && observer.zero == 0, "reset after missing sample");

    BalanceControl lqr;
    const auto turn = lqr.step(1.28, 3.3, 0, 1, 0, 0, 0, 0, .02);
    CHECK(turn[0] < 0 && turn[0] == -turn[1], "spin in place");
    const auto full = lqr.step(1.28, 3.3, 1, 1, .85, 0, 0, 0, .02);
    CHECK(full[0] == 6 && full[1] == 6, "balance takes priority at saturation");
    const auto fall = lqr.step(1.28, 3.3, 1, 1, .851, 0, 2, 0, .01);
    CHECK(fall[0] == 0 && fall[1] == 0 && lqr.target == 2 && lqr.steer == 0, "fall rebases travel");
}

void testSprintPilot() {
    std::vector<int16_t> disparity(KE_SPRINT_PIXELS);
    std::vector<float> image(KE_SPRINT_FEATURES), weights(KE_SPRINT_PARAMETERS), out(KE_SPRINT_ACTIVATIONS);
    disparity[0] = 16;
    disparity[1] = 8;
    disparity[2] = 46*16;
    CHECK(!ke_sprint_pool(disparity.data(), disparity.size()-1, 100., .01, image.data(), image.size()),
          "refuse short frame");
    CHECK(ke_sprint_pool(disparity.data(), disparity.size(), 100., .01, image.data(), image.size()),
          "C stereo pool");
    CHECK(std::abs(image[0] - 1./(64*3.5)) < 1e-9 && image[ke::sprint::features/2] == 1.f/64, "Q4 support");
    const auto infer = [&](size_t count) {
        return ke_sprint_infer(image.data(), image.size(), weights.data(), weights.size(), out.data(), count);
    };
    CHECK(!infer(out.size()-1) && infer(out.size()) && out.back() == 0, "check buffer length and zero model");
    weights[weights.size()-2] = 3.f;
    weights.back() = -3.f;
    CHECK(infer(out.size()) && out[out.size()-2] == .9375f && out.back() == -1.f, "stick clipping and order");
    weights.back() = std::numeric_limits<float>::quiet_NaN();
    CHECK(!infer(out.size()), "reject invalid model");
}

void testHeadingControl() {
    HeadingControl s;
    const auto sample = [&](double yaw, double turn, double pitch, double dt) {
        return s.step(HeadingMode::Course, 1.08, .5, turn, {std::cos(yaw/2), 0., -std::sin(yaw/2), 0.}, pitch, dt);
    };
    const double start = 3.141592653589793 - .02;
    sample(start, .6, 0, .05);
    sample(start + .05*.6*1.08, 0, 0, .05);
    CHECK(s.target < 0 && std::abs(s.error) < 1e-12 && s.rate > 0, "previous request across pi");
    for (int i = 0; i < 360; ++i) sample(0, 1, 0, 1./60);
    CHECK(s.error == .18, "bounded at stall");
    CHECK(sample(0, 1, .851, .01) == 0 && !s.ready && s.rate == 0, "reset on fall");
    CHECK(sample(.4, 0, .85, .1) == 0 && s.ready, "reacquire heading at limits");
    CHECK(sample(0, 1, 0, std::numeric_limits<double>::quiet_NaN()) == 0 && !s.ready, "invalid clock");
    HeadingControl other;
    sample(.6, .5, 0, .05);
    CHECK(other.step(HeadingMode::Direct, 1, 1, -3, {}, 0, .05) == -1 && !other.ready, "open loop");
    CHECK(other.step(HeadingMode::Rate, 1, 1, .5, {}, 0, .05) == 0 && !other.ready && s.ready, "independent IMU loss");
}

// The IMU's imperfections against the statistics they are drawn from. At rest, 9 s of samples at 1 kHz with the filter
// at 260 Hz: the standard deviation is density sqrt(f / 2) sqrt(a / (2 - a)) - white noise through y += a (x - y) keeps
// the share a / (2 - a) of its variance (std:: here as the independent reference); the mean is the unit's own offset
// (the accelerometer's with its sensitivity times g); one seed gives the same bits twice, another seed another unit;
// the offsets lie within the datasheet's tolerance.
// An IMU's orientation from its own samples (devices/Attitude.h): still for 2 s - the first 1.25 s its zero -, tilted 20
// degrees about its x at 40 deg/s, held 3 s. A sensor without errors: the filter itself reads 20 degrees within 0.3. An
// MPU-6050 with its noise and its drawn offsets and sensitivities: within what its datasheet allows - the sensitivity
// error (3 %, two axes) and the accelerometer's offset (50 mg), which cancel at the start's attitude only, about 3
// degrees at 20 -, and its heading has not run off: the gyroscope's offset (up to 20 deg/s) is taken out at the start.
void testImuAttitude() {
    const double g = 9.80665, deg = kPiD / 180, tilt = 20 * deg, speed = 40 * deg;
    double rawLeft = 0, rateLeft = 0, idealRawLeft = 0, idealRateLeft = 0; // at rest at the end: the gyroscope, and less its offset
    const auto run = [&](bool errors, double& read, double& heading, double& qx, bool& early) {
        Imu imu(ImuSpec(), 7, errors);
        AttitudeFilter attitude;
        int64_t last = -1;
        early = false;
        for (int64_t t = 1000000; t <= 5500000000LL; t += 1000000) {
            const double s = double(t) * 1e-9, turning = s > 2 && s <= 2 + tilt / speed ? speed : 0;
            const double angle = std::min(std::max(s - 2, 0.0) * speed, tilt);
            imu.run(t, Vector3(0, Real(g * std::sin(angle)), Real(g * std::cos(angle))), Vector3(Real(turning), 0, 0));
            if (imu.sampleNs() > last) {
                if (last >= 0) attitude.update(imu.accel(), imu.gyro(), double(imu.sampleNs() - last) * 1e-9);
                last = imu.sampleNs();
            }
            early = early || (s < 1.2 && attitude.ready());
        }
        const Quaternion q = attitude.orientation();
        const Vector3 z = q.rotate(Vector3(0, 0, 1)), x = q.rotate(Vector3(1, 0, 0));
        read = std::acos(std::min(1.0, double(z.z))) / deg, heading = std::atan2(double(x.y), double(x.x)) / deg, qx = double(q.x);
        (errors ? rawLeft : idealRawLeft) = double(length(imu.gyro())), (errors ? rateLeft : idealRateLeft) = double(length(attitude.rate()));
        return attitude.ready();
    };
    double ideal = 0, idealHeading = 0, idealX = 0, real = 0, realHeading = 0, realX = 0;
    bool idealEarly = true, realEarly = true;
    const bool idealReady = run(false, ideal, idealHeading, idealX, idealEarly), realReady = run(true, real, realHeading, realX, realEarly);
    std::printf("  tilted 20 deg about x, the estimate: without errors %.2f deg (heading %.2f); an MPU-6050 with its noise, offsets and "
                "sensitivities %.2f deg (heading %.2f); ready before its 1.25 s still: %s\n", ideal, idealHeading, real, realHeading,
                idealEarly || realEarly ? "yes" : "no");
    CHECK(idealReady && !idealEarly && std::fabs(ideal - 20) < 0.3 && idealX > 0 && std::fabs(idealHeading) < 0.3,
          "the filter reads %f deg (heading %f), not the 20 deg tilt about x", ideal, idealHeading);
    CHECK(realReady && !realEarly && std::fabs(real - 20) < 3 && realX > 0 && std::fabs(realHeading) < 2,
          "an MPU-6050 reads %f deg (heading %f): outside its datasheet's errors", real, realHeading);
    std::printf("  at rest after the turn, an MPU-6050's gyroscope %.4f rad/s, less its estimated offset %.4f rad/s\n", rawLeft, rateLeft);
    CHECK(rawLeft > 0.05 && rateLeft < 0.2 * rawLeft && idealRateLeft < 0.01,
          "its rate less the offset %f rad/s (ideal %f) at rest, the gyroscope %f", rateLeft, idealRateLeft, rawLeft);
}

// The signal chain to the bit: an MPU-6050 with its errors and a force-torque sensor, 3 s of a moving truth, every sample's
// bits hashed (FNV-1a). The number is what the chain gave when it was one class (Channel3, 2026-12-08): splitting it into
// stages must not move a bit - a scene's sensors read the same as before.
constexpr uint64_t kSignalChainBits = 0x1ef511c3032a9457ULL; // of the float build (ke::Real float); the double build's bits are its own
void testSignalChainBits() {
    uint64_t hash = 1469598103934665603ULL;
    const auto mix = [&hash](const Vector3& v) {
        for (int k = 0; k < 3; ++k) {
            const Real x = v[k];
            unsigned char bytes[sizeof(Real)];
            std::memcpy(bytes, &x, sizeof(Real));
            for (unsigned char b : bytes) hash = (hash ^ b) * 1099511628211ULL;
        }
    };
    Imu imu(ImuSpec(), 11, true);
    ForceTorque ft(ForceTorqueSpec(), 12, true);
    for (int64_t t = 1000000; t <= 3000000000LL; t += 1000000) {
        const Real s = Real(double(t) * 1e-9);
        imu.run(t, Vector3(ke::sin(3 * s), 9.8_r + ke::cos(s), 25 * ke::sin(s)), Vector3(ke::sin(7 * s), 6 * ke::cos(2 * s), 0.1_r * s));
        ft.run(t, Vector3(40 * ke::sin(s), 70 * ke::cos(3 * s), 2), Vector3(ke::sin(5 * s), 0.5_r, 12 * ke::sin(s)));
        mix(imu.accel()), mix(imu.gyro()), mix(ft.force()), mix(ft.torque());
    }
    std::printf("  the chain's bits over 3 s: an MPU-6050 and a force-torque sensor with their errors, hash %016llx\n", (unsigned long long)hash);
    CHECK(sizeof(Real) != 4 || hash == kSignalChainBits, "the signal chain's bits moved: %016llx", (unsigned long long)hash);
}

// The two stages a datasheet's numbers switch on, each against its law. Latency 5 ms at 1 kHz: sample k reads what the
// chain without it read at k - 5, to the bit (the first sample held until then). Drift 0.02 per sqrt(s), 300 units for
// 100 s at 100 Hz with no noise: the offset's spread sigma sqrt(T) - 0.1 at 25 s, 0.2 at 100 s, within 10 %.
void testSignalChainStages() {
    ChannelSpec plain;
    plain.noiseSigma = 0.3;
    ChannelSpec late = plain;
    late.latency = 0.005;
    Channel3 now(plain), later(late);
    Random a(5), b(5);
    std::vector<double> read, readLate;
    for (int k = 0; k < 200; ++k) {
        const Vector3 truth(ke::sin(Real(k) * 0.1_r), Real(k), 0);
        read.push_back(double(now.sample(truth, &a)[0])), readLate.push_back(double(later.sample(truth, &b)[0]));
    }
    bool delayed = true;
    for (int k = 0; k < 200; ++k) delayed = delayed && readLate[size_t(k)] == read[size_t(std::max(0, k - 5))];
    ChannelSpec drifting;
    drifting.rateHz = 100, drifting.driftDensity = 0.02;
    double s25 = 0, s100 = 0;
    const int units = 300;
    for (int u = 0; u < units; ++u) {
        Channel3 ch(drifting);
        Random r(uint32_t(100 + u));
        for (int k = 1; k <= 10000; ++k) {
            const double x = double(ch.sample(Vector3(0.0_r), &r)[0]);
            if (k == 2500) s25 += x * x;
            if (k == 10000) s100 += x * x;
        }
    }
    s25 = std::sqrt(s25 / units), s100 = std::sqrt(s100 / units);
    std::printf("  latency 5 ms at 1 kHz: sample k is the plain chain's k - 5 to the bit: %s; drift 0.02/sqrt(s): spread %.4f at 25 s "
                "(0.1), %.4f at 100 s (0.2)\n", delayed ? "yes" : "no", s25, s100);
    CHECK(delayed, "a latency of 5 samples does not read the plain chain 5 samples late");
    CHECK(std::fabs(s25 / 0.1 - 1) < 0.1 && std::fabs(s100 / 0.2 - 1) < 0.1, "the drift's spread %f at 25 s, %f at 100 s: not 0.02 sqrt(T)", s25, s100);
}

// Cross-axis sensitivity as a datasheet gives it (MPU-6050: ±2 %, 3 sigma): 4000 units, a true 1 along x read with no
// noise - y and z read each unit's share of x, their spread 2 % / 3 within 4 %, the x axis itself 1 to the bit.
void testImuCrossAxis() {
    ChannelSpec spec;
    spec.crossSigma = 0.02 / 3;
    double sq = 0;
    bool xExact = true;
    const int units = 4000;
    for (int u = 0; u < units; ++u) {
        Channel3 ch(spec);
        Random r(uint32_t(1000 + u));
        ch.drawCross(r);
        const Vector3 v = ch.sample(Vector3(1, 0, 0), nullptr);
        sq += double(v.y) * double(v.y) + double(v.z) * double(v.z);
        xExact = xExact && v.x == 1.0_r;
    }
    const double sd = std::sqrt(sq / (2 * units));
    std::printf("  cross-axis ±2 %% (3 sigma), 4000 units: the other axes' share of x spreads %.5f (%.5f); x reads 1 exactly: %s\n", sd, 0.02 / 3,
                xExact ? "yes" : "no");
    CHECK(std::fabs(sd / (0.02 / 3) - 1) < 0.04 && xExact, "the cross-axis share spreads %f, not 2 %% / 3", sd);
}

// A 9-axis chip's magnetometer, ICM-20948's AK09916 (±4900 µT, 16 bits - 0.15 µT a count -, 100 Hz) beside its
// 1 kHz gyroscope, for 1 s of a field from 20 µT north, 46 µT down: 100 samples of its own against 1000 inertial ones,
// the last the field at 1 s within half a count; without mag_rate_hz none is taken; with no noise the inertial
// readings are the 6-axis chip's.
void testImuMagnetometer() {
    ImuSpec spec;
    spec.magRateHz = 100, spec.magRangeUt = 4900, spec.magBits = 16;
    Imu nine(spec), six;
    const auto same = [](const Vector3& a, const Vector3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
    Vector3 field, last(0.0_r); // none read yet: zero
    int magSamples = 0;
    bool inertialSame = true;
    for (int64_t t = 1000000; t <= 1000000000LL; t += 1000000) {
        field = Vector3(20e-6_r + Real(double(t) * 1e-12), -46e-6_r, 0.0_r); // north rising 1000 µT a second: each sample new
        nine.run(t, Vector3(0, 9.8_r, 0), Vector3(0.0_r), field), six.run(t, Vector3(0, 9.8_r, 0), Vector3(0.0_r), field);
        if (!same(nine.mag(), last)) ++magSamples, last = nine.mag();
        inertialSame = inertialSame && same(nine.accel(), six.accel()) && same(nine.gyro(), six.gyro());
    }
    const double step = 4900e-6 / 32768;
    double worst = 0;
    for (int k = 0; k < 3; ++k) worst = std::max(worst, std::fabs(double(nine.mag()[k] - field[k])));
    std::printf("  a 9-axis IMU: magnetometer step %.3f µT, the field at 1 s read within %.3f µT, %d samples of it in 1 s at 100 Hz, inertial %lld; "
                "a 6-axis one: magnetic %s, mag %g; the inertial readings of both the same: %s\n", step * 1e6, worst * 1e6, magSamples, nine.samples(),
                six.magnetic() ? "yes" : "no", double(length(six.mag())), inertialSame ? "yes" : "no");
    CHECK(nine.magnetic() && worst <= step / 2 + 1e-12 && magSamples == 100 && nine.samples() == 1000 && !six.magnetic() && length(six.mag()) == 0.0_r &&
              inertialSame,
          "the magnetometer reads %g T off, %d samples, the 6-axis one magnetic %d", worst, magSamples, int(six.magnetic()));
}

// A barometer against the standard atmosphere and its datasheet. ISA: 101325 Pa at sea level, 89875 Pa at 1000 m (the
// tables' 898.75 hPa), about -12 Pa a metre near the ground. An MS5611's numbers (1.2 Pa RMS, ±150 Pa absolute): 5000
// samples at 100 Hz of a still 10 m - their spread 1.2 Pa within 4 %, their mean the unit's own offset; 400 units' offsets
// spread 50 Pa within 8 %; ideal, it reads the atmosphere to its float, 8 mPa.
void testBarometer() {
    const double sea = standardPressure(0), km = standardPressure(1000), metre = standardPressure(1) - sea;
    BarometerSpec ms5611;
    ms5611.rateHz = 100, ms5611.noisePa = 1.2, ms5611.offsetPa = 150, ms5611.minPa = 1000, ms5611.maxPa = 120000;
    const double truth = standardPressure(10);
    Barometer unit(ms5611, 4, true), ideal(ms5611);
    double sum = 0, sq = 0;
    int n = 0;
    for (int64_t t = 10000000; t <= 50000000000LL; t += 10000000) {
        unit.run(t, truth), ideal.run(t, truth);
        sum += unit.pressure(), sq += unit.pressure() * unit.pressure(), ++n;
    }
    const double mean = sum / n, sd = std::sqrt(std::max(sq / n - mean * mean, 0.0));
    double offsets = 0;
    for (int u = 0; u < 400; ++u) {
        BarometerSpec quiet = ms5611;
        quiet.noisePa = 0;
        Barometer b(quiet, uint32_t(50 + u), true);
        b.run(10000000, truth);
        offsets += (b.pressure() - truth) * (b.pressure() - truth);
    }
    offsets = std::sqrt(offsets / 400);
    std::printf("  the standard atmosphere: %.1f Pa at sea level, %.1f at 1000 m (89874.6), %.2f Pa the first metre; an MS5611 at 10 m: "
                "spread %.3f Pa (1.2), mean %.2f off the truth; 400 units' offsets spread %.1f Pa (50); ideal %.4f Pa off\n", sea, km, metre, sd,
                mean - truth, offsets, std::fabs(ideal.pressure() - truth));
    CHECK(std::fabs(sea - 101325) < 0.01 && std::fabs(km - 89874.6) < 1 && std::fabs(metre + 12.01) < 0.05, "the atmosphere: %f, %f, %f", sea, km, metre);
    CHECK(std::fabs(sd / 1.2 - 1) < 0.04 && std::fabs(offsets / 50 - 1) < 0.08 && std::fabs(ideal.pressure() - truth) < 0.01 && unit.samples() == 5000,
          "an MS5611 spreads %f Pa, its units %f Pa, ideal %f off", sd, offsets, ideal.pressure() - truth);
}

void testGnss() {
    // The patch's degrees against the series of the WGS84 degree at 50.4501 N: 111237.7 m of latitude, 71024.1 of longitude.
    double lat0, lon0, alt0, latN, lonN, altN, latE, lonE, altE;
    geodetic(Vector3(0.0_r), lat0, lon0, alt0);
    geodetic(Vector3(1000, 0, 0), latN, lonN, altN);
    geodetic(Vector3(0, 30, 1000), latE, lonE, altE);
    const double perLat = 1000 / (latN - lat0), perLon = 1000 / (lonE - lon0);
    // A NEO-M8N: no fix for its 26 s, then fixes at 10 Hz; an ideal one is the truth.
    GnssSpec m8n; // CEP 2.5 m, vertical 5 m, 0.05 m/s, 60 s
    Gnss ideal(m8n);
    const Vector3 place(120, 15, -40), velocity(3, 0.5, -2);
    ideal.run(25900000000LL, place, velocity);
    const bool none = !ideal.fixed();
    ideal.run(36000000000LL, place, velocity);
    // 4000 units after their first fix: the share of horizontal errors inside the CEP (50%), of vertical inside 5 m (50%),
    // the velocity's within 0.05 m/s (50%), and the error's correlation T = 60 s on (e^-1 = 0.368).
    int inside = 0, insideV = 0, insideVel = 0;
    double xy = 0, xx = 0, yy = 0;
    const int units = 4000;
    for (int u = 0; u < units; ++u) {
        Gnss g(m8n, uint32_t(100 + u * 7919), true);
        g.run(26000000000LL, place, velocity);
        const Vector3 e = g.position() - place, dv = g.velocity() - velocity;
        inside += std::sqrt(double(e.x * e.x + e.z * e.z)) < 2.5, insideV += std::fabs(double(e.y)) < 5, insideVel += std::fabs(double(dv.x)) < 0.05;
        g.run(86000000000LL, place, velocity);
        const double later = double((g.position() - place).x);
        xy += double(e.x) * later, xx += double(e.x * e.x), yy += later * later;
    }
    const double cep = double(inside) / units, vert = double(insideV) / units, vel = double(insideVel) / units, corr = xy / std::sqrt(xx * yy);
    std::printf("  the patch: %.1f m a degree of latitude (111237.7), %.1f of longitude (71024.1), height %.1f m; a NEO-M8N: fix at 26 s: %s, "
                "%lld fixes in 26...36 s (101), ideal off %.6f m; 4000 units: %.3f inside the 2.5 m CEP (0.5), %.3f inside 5 m vertically (0.5), "
                "%.3f of velocities within 0.05 m/s (0.5); the error after 60 s correlates %.3f (0.368)\n", perLat, perLon, altE,
                none ? "none before" : "EARLY", ideal.samples(), double(length(ideal.position() - place)), cep, vert, vel, corr);
    CHECK(std::fabs(perLat - 111237.7) < 2 && std::fabs(perLon - 71024.1) < 2 && altE == 30, "the patch: %f, %f m a degree", perLat, perLon);
    CHECK(none && ideal.samples() == 101 && length(ideal.position() - place) < 1e-5_r && length(ideal.velocity() - velocity) < 1e-5_r,
          "the ideal receiver: %lld fixes", ideal.samples());
    CHECK(std::fabs(cep - 0.5) < 0.04 && std::fabs(vert - 0.5) < 0.04 && std::fabs(vel - 0.5) < 0.04 && std::fabs(corr - 0.368) < 0.06,
          "a NEO-M8N: %f, %f, %f inside; correlation %f", cep, vert, vel, corr);
}

void testImuNoise() {
    const double g = 9.80665, deg = kPiD / 180;
    const ImuSpec spec;
    Imu imu(spec, 7, true), twin(spec, 7, true), other(spec, 8, true);
    double gs = 0, gss = 0, as = 0, ass = 0;
    int n = 0;
    bool same = true;
    for (int64_t t = 1000000; t <= 10000000000LL; t += 1000000) {
        imu.run(t, Vector3(0, Real(g), 0), Vector3(0.0_r));
        twin.run(t, Vector3(0, Real(g), 0), Vector3(0.0_r));
        const double x = double(counts(imu.gyro()[0], imu.gyroStep())), y = double(counts(imu.accel()[1], imu.accelStep()));
        same = same && imu.gyro()[0] == twin.gyro()[0];
        if (t < 1000000000LL) continue; // the first second: the filter from zero to the offset
        gs += x, gss += x * x, as += y, ass += y * y, ++n;
    }
    const double gMean = gs / n, gSd = std::sqrt(gss / n - gMean * gMean), aMean = as / n, aSd = std::sqrt(ass / n - aMean * aMean);
    const double a = 1 - std::exp(-2 * kPiD * 260 / 1000), share = std::sqrt(a / (2 - a));
    const double gExpected = 0.005 * deg * std::sqrt(500.0) * share / imu.gyroStep(), aExpected = 400e-6 * g * std::sqrt(500.0) * share / imu.accelStep();
    const Channel3 &gyro = imu.gyroChannel(), &accel = imu.accelChannel();
    const double gOffset = gyro.offset[0] / imu.gyroStep(), aOffset = (accel.scale[1] * g + accel.offset[1]) / imu.accelStep();
    bool within = true;
    for (int k = 0; k < 3; ++k) within = within && std::fabs(gyro.offset[k]) <= 20 * deg && std::fabs(accel.offset[k]) <= 0.050 * g;
    std::printf("  IMU noise, 9 s at rest: gyroscope x sd %.2f counts (density sqrt(f/2) sqrt(a/(2-a)) = %.2f), mean %.1f (its offset %.1f); "
                "accelerometer y sd %.2f counts (%.2f), mean %.1f (its scale g + offset %.1f); seed 7 twice the same bits: %s; seed 8 offset %.3f deg/s "
                "vs %.3f; offsets within the datasheet's tolerance: %s\n", gSd, gExpected, gMean, gOffset, aSd, aExpected, aMean, aOffset,
                same ? "yes" : "no", other.gyroChannel().offset[0] / deg, gyro.offset[0] / deg, within ? "yes" : "no");
    CHECK(std::fabs(gSd / gExpected - 1) < 0.03 && std::fabs(aSd / aExpected - 1) < 0.03, "the noise %f, %f is not the datasheet's %f, %f", gSd, aSd, gExpected, aExpected);
    CHECK(std::fabs(gMean - gOffset) < 1.0 && std::fabs(aMean - aOffset) < 5.0, "the means %f %f are not the offsets %f %f", gMean, aMean, gOffset, aOffset);
    CHECK(same && other.gyroChannel().offset[0] != gyro.offset[0], "a seed does not give its own unit, the same each time");
    CHECK(within, "an offset lies outside the datasheet's tolerance");
}

// A lidar's pattern and what a ray reads: a ring of 4 over a full turn looks back, right, ahead and left (no ray
// twice); a 2 x 2 grid over 90 degrees has its rays on the field's corners; one ray looks along x. A ray reads -1 out
// of range and with no surface; without noise the distance to the millimetre; with noise 3 sigma of the accuracy,
// rounded to whole millimetres, the same for one seed.
// A lidar's noise grows with the range as its datasheet says: 3 sigma = accuracy_mm + accuracy_pct of the range. A TFmini-S
// (0.75 %, sigma 0.25 % of the range by its table): 20 000 reads at 2 and at 8 m, the spread 5 and 20 mm within 3 %; with
// 15 mm added, the spread at 8 m sqrt-free: (15 + 60) / 3 = 25 mm.
void testLidarNoiseOfRange() {
    const auto spread = [](double mm, double pct, double range) {
        LidarSpec s;
        s.accuracyMm = mm, s.accuracyPct = pct, s.maxM = 12;
        Lidar lidar(s, 3, true);
        double sum = 0, sq = 0;
        for (int k = 0; k < 20000; ++k) {
            const double e = lidar.read(range) - range;
            sum += e, sq += e * e;
        }
        return std::sqrt(sq / 20000 - (sum / 20000) * (sum / 20000)) * 1000;
    };
    const double at2 = spread(0, 0.75, 2), at8 = spread(0, 0.75, 8), both = spread(15, 0.75, 8);
    std::printf("  a lidar's sigma of the range: 0.75 %% (3 sigma) - %.2f mm at 2 m (5), %.2f mm at 8 m (20); plus 15 mm - %.2f mm at 8 m (25)\n", at2, at8, both);
    CHECK(std::fabs(at2 / 5 - 1) < 0.03 && std::fabs(at8 / 20 - 1) < 0.03 && std::fabs(both / 25 - 1) < 0.03,
          "the spread %f, %f, %f mm: not (mm + pct of the range) / 3", at2, at8, both);
}

void testLidarPattern() {
    LidarSpec ring;
    ring.raysH = 4, ring.fovHDeg = 360;
    const std::vector<Vector3> r = Lidar::directions(ring);
    const Vector3 want[] = {{-1, 0, 0}, {0, -1, 0}, {1, 0, 0}, {0, 1, 0}};
    bool ringOk = r.size() == 4;
    for (size_t k = 0; ringOk && k < 4; ++k) ringOk = length(r[k] - want[k]) < 1e-6_r;
    LidarSpec grid;
    grid.raysH = grid.raysV = 2, grid.fovHDeg = grid.fovVDeg = 90;
    const std::vector<Vector3> c = Lidar::directions(grid);
    const Real s = 0.5_r, h = Real(std::sqrt(0.5));
    const bool gridOk = c.size() == 4 && length(c[0] - Vector3(s, -s, -h)) < 1e-6_r && length(c[3] - Vector3(s, s, h)) < 1e-6_r;
    const bool beamOk = Lidar::directions(LidarSpec()).size() == 1 && length(Lidar::directions(LidarSpec())[0] - Vector3(1, 0, 0)) < 1e-6_r;
    LidarSpec spec;
    spec.minM = 0.1, spec.maxM = 5, spec.accuracyMm = 30;
    Lidar exact(spec, 3, false), noisy(spec, 3, true), twin(spec, 3, true);
    const bool limits = exact.read(-1) == -1 && exact.read(0.05) == -1 && exact.read(5.5) == -1 && exact.read(1.23456) == 1.235;
    double sum = 0, sum2 = 0;
    bool same = true, millimetres = true;
    for (int k = 0; k < 4000; ++k) {
        const double x = noisy.read(2), y = twin.read(2);
        same = same && x == y;
        millimetres = millimetres && std::fabs(x * 1000 - std::round(x * 1000)) < 1e-6;
        sum += x, sum2 += x * x;
    }
    const double mean = sum / 4000, sd = std::sqrt(sum2 / 4000 - mean * mean);
    std::printf("  lidar: ring of 4 %s, 2 x 2 grid on its corners %s, one beam along x %s; 4000 reads at 2 m: mean %.4f m, sd %.2f mm (10, "
                "rounding adds 0.3); limits %s\n", ringOk ? "yes" : "no", gridOk ? "yes" : "no", beamOk ? "yes" : "no", mean, sd * 1e3, limits ? "yes" : "no");
    CHECK(ringOk && gridOk && beamOk, "a lidar's rays are not where its pattern puts them");
    CHECK(limits && same && millimetres, "a ray's range limits, its millimetres or its seed");
    CHECK(std::fabs(mean - 2) < 1e-3 && std::fabs(sd * 1e3 - 10) < 0.6, "the lidar's noise: mean %f, sd %f mm", mean, sd * 1e3);
}

// The sonar's jitter against the normal it is drawn from: 4000 measurements of an echo at 1 m read 1 m on average,
// with a standard deviation of the datasheet's 3 mm accuracy as 3 sigma, 1 mm; without noise every one reads 1 m to
// the nanosecond of the pulse; one seed gives the same pulses twice.
void testSonarNoise() {
    Sonar noisy(SonarSpec(), 5, true), twin(SonarSpec(), 5, true), exact(SonarSpec(), 5, false);
    std::vector<PinEdge> a, b, e;
    double sum = 0, sum2 = 0, worst = 0;
    bool same = true;
    for (int k = 0; k < 4000; ++k) {
        const int64_t t = int64_t(k) * noisy.cycleNs();
        const double x = noisy.measure(t, 1.0, 20, a), y = twin.measure(t, 1.0, 20, b);
        same = same && x == y;
        sum += x, sum2 += x * x;
        worst = std::max(worst, std::fabs(exact.measure(t, 1.0, 20, e) - 1.0));
    }
    const double mean = sum / 4000, sd = std::sqrt(sum2 / 4000 - mean * mean);
    std::printf("  sonar jitter: 4000 echoes at 1 m read %.5f m on average, sd %.4f mm (1 mm); without noise off by at most %.2g m; seed 5 twice "
                "the same: %s\n", mean, sd * 1e3, worst, same ? "yes" : "no");
    CHECK(std::fabs(mean - 1) < 1e-4 && std::fabs(sd / 1e-3 - 1) < 0.05, "the jitter: mean %f, sd %f", mean, sd);
    CHECK(worst < 2e-7 && same, "the exact sonar is off by %g, or a seed is not its own", worst);
}

// A known mount turns the sensor Z axis up. The estimator sees only local readings.
void testGroundScan() {
    using namespace ke;
    BodyAttitude attitude;
    Quaternion q;
    const auto mount = Quaternion::fromAxisAngle({1,0,0}, -kPi/2);
    for (int i = 0; i <= 125; ++i)
        attitude.update(i*10000000LL,{0,0,Real(9.81)},{0,0,0},mount);
    CHECK(attitude.at(1250000000,q) && q.angle() < 1e-5, "upright calibrated body");
    attitude.update(1270000000,{0,0,0},{0,-1,0},mount);
    CHECK(attitude.at(1260000000,q) && std::abs(q.rotate({1,0,0}).y-.01) < .0001, "mounted gyro and scan-time SLERP");
    CHECK(!attitude.at(1240000000,q) && !attitude.at(1280000000,q), "no extrapolation");
    const std::vector<Vector3> directions{{1,0,0},{1,0,0},{1,0,0},{-1,0,0},{1,0,0}};
    auto turn = Quaternion::fromAxisAngle({0,0,1},-kPi/6);
    auto scan = splitGround(17,{2,1,-1,2,Real(1.9)},directions,turn,{},Vector3(0),1,Real(.03));
    CHECK(scan.sampleNs == 17 && scan.groundHits == 1 && scan.obstacleHits == 3 &&
          scan.ground[0] == 2 && scan.obstacles[0] < 0 && scan.obstacles[1] == 1 &&
          scan.ground[2] < 0 && scan.obstacles[2] < 0 && scan.obstacles[3] == 2 &&
          scan.obstacles[4] > 0, "preserve misses, upward rays and a 5 cm obstacle");
    CHECK(splitGround(17,{2},directions,turn,{},Vector3(0),1,Real(.03)).sampleNs < 0, "reject mismatched pattern");
    // A 2D scan at ten degrees with a four-degree IMU error. Test both
    // halves of the ring, including an arc crossing the azimuth seam.
    LidarSpec pattern;
    pattern.raysH = 360;
    pattern.fovHDeg = 360;
    const auto ring = Lidar::directions(pattern);
    for (int sign : {-1,1}) {
        const auto estimate = Quaternion::fromAxisAngle({0,0,1}, Real(sign*kPi/30));
        std::vector<Real> ranges(360,-1);
        int floor = 0, raised = 0;
        for (size_t i = 0; i < ring.size(); ++i) {
            const double down = -sign*ring[i].x*std::sin(kPiD/18);
            if (down < 1./12) continue;
            const bool obstacle = std::abs(ring[i].y) < .09;
            if (obstacle) ++raised;
            else ++floor;
            ranges[i] = Real((obstacle ? .94 : 1.) / down);
        }
        const auto result = splitGround(19,ranges,ring,estimate,mount,Vector3(0),1,Real(.03),12);
        bool exact = result.groundHits == floor && result.obstacleHits == raised;
        for (size_t i = 0; i < ring.size(); ++i) {
            const bool obstacle = std::abs(ring[i].y) < .09;
            exact &= result.obstacles[i] == (obstacle ? ranges[i] : -1) &&
                     result.ground[i] == (obstacle ? -1 : ranges[i]);
        }
        CHECK(exact && raised > 0 && floor > 90, "a biased IMU retains the 6 cm step and separates the floor");
    }
    // A short vertical panel at the apparent floor distance cannot, by
    // itself, establish a horizontal floor across the rest of the ring.
    std::vector<Real> panel(360,-1);
    for (size_t i = 0; i < ring.size(); ++i)
        if (ring[i].x > .98) panel[i] = Real(8) / ring[i].x;
    turn = Quaternion::fromAxisAngle({0,0,1},Real(-std::asin(.125)));
    const auto wall = splitGround(20,panel,ring,turn,mount,Vector3(0),1,Real(.03),12);
    CHECK(wall.obstacles == panel && wall.groundHits == 0, "an isolated wall cannot establish the floor");
    for (size_t i = 0; i < ring.size(); ++i)
        if (ring[i].x > .8) panel[i] = Real(9.6) / ring[i].x;
    CHECK(splitGround(21,panel,ring,{},mount,Vector3(0),1,Real(.03),12).groundHits == 0,
          "a level ring does not remove a wide wall");
    attitude.update(0,{0,0,0},{0,0,0},mount);
    CHECK(!attitude.ready(), "reset on rewind");
}
