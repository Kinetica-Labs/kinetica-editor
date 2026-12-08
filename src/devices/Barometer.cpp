// The barometer (Barometer.h): the standard atmosphere's pressure and the datasheet's chain on it.
#include "devices/Barometer.h"

#include "math/ElementaryFunctions.h"

#include <algorithm>

namespace ke {

namespace {

ChannelSpec channel(const BarometerSpec& s) {
    ChannelSpec c;
    c.rateHz = s.rateHz;
    c.noiseSigma = s.noisePa;
    c.offsetSigma = s.offsetPa / 3;
    return c;
}

} // namespace

double standardPressure(double heightM) { return 101325 * ke::exp(5.25588 * ke::log(std::max(1 - 2.25577e-5 * heightM, 1e-6))); }

Barometer::Barometer(const BarometerSpec& spec, uint32_t seed, bool noise)
    : spec_(spec), random_(seed), noise_(noise), clock_(spec.rateHz), channel_(channel(spec)) {
    if (noise) channel_.drawOffset(random_);
}

// In pascals: a float of the chain would round 101325 Pa to 8 mPa, a tenth of the quietest unit's noise - the chain's
// one value is taken about 1 atmosphere and put back.
void Barometer::run(int64_t untilNs, double pressurePa) {
    Random* noise = noise_ ? &random_ : nullptr;
    clock_.run(untilNs, [&](int64_t t) {
        const double p = 101325 + double(channel_.sample(Real(pressurePa - 101325), noise));
        saturated_ = p < spec_.minPa || p > spec_.maxPa;
        pressure_ = std::clamp(p, spec_.minPa, spec_.maxPa);
        sampleNs_ = t;
        ++samples_;
    });
}

} // namespace ke
