// The GNSS receiver (Gnss.h): its fix's slow wander, its velocity's noise, the patch's latitude and longitude.
#include "devices/Gnss.h"

#include "math/ElementaryFunctions.h"

#include <cmath>

namespace ke {

namespace {

// A Gauss-Markov process of sigma 1 on each axis: density sqrt(2 / T) settles at density sqrt(T / 2) = 1.
ChannelSpec wanderChannel(const GnssSpec& s) {
    ChannelSpec c;
    c.rateHz = s.rateHz;
    c.driftTime = s.corrS;
    c.driftDensity = s.corrS > 0 ? std::sqrt(2 / s.corrS) : 0;
    return c;
}

ChannelSpec speedChannel(const GnssSpec& s) {
    ChannelSpec c;
    c.rateHz = s.rateHz;
    c.noiseSigma = s.velAccMs / 0.6745;
    return c;
}

} // namespace

void geodetic(const Vector3& place, double& latDeg, double& lonDeg, double& altM) {
    const double lat0 = 50.4501, lon0 = 30.5234, a = 6378137.0, e2 = 6.69437999014e-3, deg = 180 / double(kPi);
    const double s = ke::sin(lat0 / deg), w = 1 - e2 * s * s;
    const double meridian = a * (1 - e2) / (w * std::sqrt(w)), normal = a / std::sqrt(w); // the radii of curvature, m
    latDeg = lat0 + double(place.x) / meridian * deg;
    lonDeg = lon0 + double(place.z) / (normal * ke::cos(lat0 / deg)) * deg;
    altM = double(place.y);
}

Gnss::Gnss(const GnssSpec& spec, uint32_t seed, bool noise)
    : spec_(spec), random_(seed), noise_(noise), clock_(spec.rateHz), wander_(wanderChannel(spec)), speed_(speedChannel(spec)) {}

void Gnss::run(int64_t untilNs, const Vector3& place, const Vector3& velocity) {
    Random* noise = noise_ ? &random_ : nullptr;
    const Vector3 sigma(Real(spec_.hAccM / 1.1774), Real(spec_.vAccM / 0.6745), Real(spec_.hAccM / 1.1774));
    clock_.run(untilNs, [&](int64_t t) {
        const Vector3 error = wander_.sample(Vector3(0.0_r), noise), v = speed_.sample(velocity, noise); // drawn before the fix too
        if (double(t) < spec_.ttffS * 1e9) return;
        position_ = place + Vector3(error.x * sigma.x, error.y * sigma.y, error.z * sigma.z);
        velocity_ = v;
        sampleNs_ = t;
        ++samples_;
    });
}

} // namespace ke
