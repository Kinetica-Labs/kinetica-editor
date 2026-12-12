// The current sensor (CurrentSensor.h): the winding's current through the datasheet's chain.
#include "devices/CurrentSensor.h"

#include <algorithm>

namespace ke {

namespace {

ChannelSpec channel(const CurrentSpec& s) {
    ChannelSpec c;
    c.rateHz = s.rateHz;
    c.noiseSigma = s.noiseA / 3;
    c.offsetSigma = s.offsetA / 3;
    c.step = s.stepA;
    return c;
}

} // namespace

CurrentSensor::CurrentSensor(const CurrentSpec& spec, uint32_t seed, bool noise)
    : spec_(spec), random_(seed), noise_(noise), clock_(spec.rateHz), channel_(channel(spec)) {
    if (noise) channel_.drawOffset(random_);
}

void CurrentSensor::run(int64_t untilNs, double currentA) {
    Random* noise = noise_ ? &random_ : nullptr;
    clock_.run(untilNs, [&](int64_t t) {
        const double i = double(channel_.sample(Real(currentA), noise));
        saturated_ = std::fabs(i) > spec_.rangeA;
        current_ = std::clamp(i, -spec_.rangeA, spec_.rangeA);
        sampleNs_ = t;
        ++samples_;
    });
}

} // namespace ke
