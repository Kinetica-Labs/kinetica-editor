#pragma once
// A GNSS receiver, as a drone, a rover or a rocket carries one (a u-blox NEO-M8N, ZED-F9P): where it is and how fast it
// goes, by the satellites. The probe of the running world (sim/LiveSensors.cpp) gives its place and velocity in the
// world; this is the datasheet's part (GnssSpec, a row of data/sensors/gnss.csv): fixes at its rate, none before its
// time to first fix, the position's error a slow wander - a first-order Gauss-Markov process of each axis, settled at
// the sigma of the datasheet's accuracy (CEP 50% horizontal: sigma = CEP / 1.1774 an axis; 50% vertical: / 0.6745) and
// forgetting over its correlation time - and the velocity's white noise (its 50% as / 0.6745 an axis). The world is a
// flat patch about Kyiv: x to the north, z to the east, y up, its y = 0 at sea level (as the barometer's); geodetic()
// gives the latitude and longitude of a place on the WGS84 ellipsoid's radii there. Multipath, a sky hidden by a wall,
// the ionosphere's day, the satellites' geometry and RTK's corrections are not modelled - an RTK row is its accuracy.
#include "devices/Signal.h"

namespace ke {

struct GnssSpec {
    double rateHz = 10;
    double hAccM = 2.5;     // horizontal, CEP 50%
    double vAccM = 5;       // vertical, 50%
    double velAccMs = 0.05; // of each axis, 50%
    double corrS = 60;      // the position error's correlation time
    double ttffS = 26;      // time to first fix from the start
};

// Degrees and metres of a world place: the flat patch's origin at 50.4501 N, 30.5234 E, sea level.
void geodetic(const Vector3& place, double& latDeg, double& lonDeg, double& altM);

class Gnss {
public:
    explicit Gnss(const GnssSpec& spec = GnssSpec(), uint32_t seed = 1, bool noise = false);

    // Its clock on to `untilNs` with this true place (m) and velocity (m/s) in the world holding since it last ran.
    void run(int64_t untilNs, const Vector3& place, const Vector3& velocity);
    void skip(int64_t untilNs) { clock_.skip(untilNs); }

    bool fixed() const { return sampleNs_ >= 0; }  // a fix yet (after its time to first fix)
    const Vector3& position() const { return position_; } // m, the world's frame, the last fix
    const Vector3& velocity() const { return velocity_; } // m/s
    int64_t sampleNs() const { return sampleNs_; }        // when (-1: none yet)
    long long samples() const { return samples_; }
    const GnssSpec& spec() const { return spec_; }

private:
    GnssSpec spec_;
    Random random_;
    bool noise_;
    SampleClock clock_;
    Channel3 wander_, speed_; // the position's error in sigmas, the velocity's in m/s
    Vector3 position_{0.0_r}, velocity_{0.0_r};
    int64_t sampleNs_ = -1;
    long long samples_ = 0;
};

} // namespace ke
