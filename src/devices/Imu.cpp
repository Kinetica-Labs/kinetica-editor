// The IMU (Imu.h): its datasheet as two channels of the signal chain on one clock.
#include "devices/Imu.h"

#include <algorithm>
#include <cmath>

namespace ke {

namespace {

const double kG = 9.80665, kDeg = 3.14159265358979323846 / 180;

ChannelSpec channel(const ImuSpec& s, double range, double density, double offset) {
    ChannelSpec c;
    c.rateHz = s.rateHz;
    c.scaleSigma = s.scaleErrorPct / 300;
    c.crossSigma = s.crossAxisPct / 300;
    c.offsetSigma = offset / 3;
    c.noiseDensity = density;
    c.bandwidthHz = s.bandwidthHz;
    c.range = range;
    c.step = range / std::ldexp(1.0, std::clamp(s.bits, 2, 32) - 1);
    c.latency = s.latencyMs * 1e-3;
    return c;
}

// The magnetometer's channel in tesla: its word over its range, when it states one.
ChannelSpec fieldChannel(const ImuSpec& s) {
    ChannelSpec c;
    c.rateHz = std::max(s.magRateHz, 1e-3);
    c.offsetSigma = s.magOffsetUt * 1e-6 / 3;
    c.noiseSigma = s.magNoiseUt * 1e-6;
    c.range = s.magRangeUt * 1e-6;
    if (c.range > 0) c.step = c.range / std::ldexp(1.0, std::clamp(s.magBits, 2, 32) - 1);
    return c;
}

} // namespace

// The unit's draws: the gyroscope's offsets, the accelerometer's, then their sensitivities, then their cross-axis shares,
// then the magnetometer's offsets.
Imu::Imu(const ImuSpec& spec, uint32_t seed, bool noise)
    : spec_(spec), random_(seed), noise_(noise), clock_(spec.rateHz),
      accelCh_(channel(spec, spec.accelRangeG * kG, spec.accelNoiseUg * 1e-6 * kG, spec.accelOffsetMg * 1e-3 * kG)),
      gyroCh_(channel(spec, spec.gyroRangeDps * kDeg, spec.gyroNoiseDps * kDeg, spec.gyroOffsetDps * kDeg)),
      magClock_(std::max(spec.magRateHz, 1e-3)), magCh_(fieldChannel(spec)) {
    if (!noise) return;
    gyroCh_.drawOffset(random_);
    accelCh_.drawOffset(random_);
    gyroCh_.drawScale(random_);
    accelCh_.drawScale(random_);
    gyroCh_.drawCross(random_);
    accelCh_.drawCross(random_);
    if (magnetic()) magCh_.drawOffset(random_);
}

// The inertial samples up to `untilNs`, then the magnetometer's: one order of draws on any machine.
void Imu::run(int64_t untilNs, const Vector3& force, const Vector3& rate, const Vector3& field) {
    Random* noise = noise_ ? &random_ : nullptr;
    clock_.run(untilNs, [&](int64_t t) {
        gyro_ = gyroCh_.sample(rate, noise);
        accel_ = accelCh_.sample(force, noise);
        sampleNs_ = t;
        ++samples_;
    });
    if (magnetic()) magClock_.run(untilNs, [&](int64_t) { mag_ = magCh_.sample(field, noise); });
    else magClock_.skip(untilNs);
}

} // namespace ke
