#pragma once
// The signal chain of a datasheet, the part every measuring device shares: a sensor is composed of a probe of the
// physics (what true quantity it takes from the world, src/sim), this chain (what its unit does to that quantity) and
// an interface (how a host reads it: a number, counts, pulses, edges). A device of src/devices is a recipe of these -
// an IMU two channels of three axes, a force-torque sensor two - and its datasheet the numbers of the stages.
//
// A channel of three axes takes the true value at each sample of its clock through the stages, each on when its number
// is: the axes' shares of each other (cross-axis sensitivity - the axes not quite square, ±% of the datasheet as 3
// sigma), the unit's sensitivity and offset (drawn once from the seed, the datasheet's tolerance as 3 sigma), white noise
// (a density per sqrt(Hz) - sigma = density sqrt(f / 2), the band up to Nyquist - or a sigma per sample), a first-order
// low-pass of the bandwidth (y += a (x - y), a = 1 - e^{-2 pi B / f}), the full scale +-range (the reading held there,
// `saturated` says so), the counts of a step (rounded, the word one count short of +range). Two more on when their
// number is: the offset's drift - a random walk before the noise, or with a correlation time a first-order Gauss-Markov
// process begun already settled - and the latency - whole samples after the filter.
// Each draws only when on: a chain without them gives the bits it always gave. A random dropout is not a stage: of 41
// datasheets read (2026-12-08) none gives its chance - a loss comes of a condition (a weak return, a magnet too far).
#include "core/Random.h"
#include "math/Vector3.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace ke {

// When a device samples: at every whole period from time 0 its clock passes.
class SampleClock {
public:
    explicit SampleClock(double rateHz);
    template <class Sample> void run(int64_t untilNs, Sample sample) {
        for (int64_t t = (lastNs_ / periodNs_ + 1) * periodNs_; t <= untilNs; t += periodNs_) sample(t);
        lastNs_ = untilNs;
    }
    void skip(int64_t untilNs) { lastNs_ = untilNs; } // on without sampling: it saw nothing meanwhile
    double rateHz() const { return 1e9 / double(periodNs_); }

private:
    int64_t periodNs_, lastNs_ = 0;
};

struct ChannelSpec {
    double rateHz = 1000;       // the clock's: the noise's band, the filter's step
    double scaleSigma = 0;      // of the unit's sensitivity, a fraction
    double crossSigma = 0;      // of an axis's share of each other axis (cross-axis sensitivity), a fraction
    double offsetSigma = 0;     // of the unit's offset
    double noiseDensity = 0;    // per sqrt(Hz); or
    double noiseSigma = 0;      // per sample
    double bandwidthHz = 0;     // 0: no filter
    double range = 0;           // +-, 0: none
    double step = 0;            // a count, 0: not counted
    double driftDensity = 0;    // the offset's random walk per sqrt(s): after T its sigma is density sqrt(T)
    double driftTime = 0;       // s, its correlation time: 0 a pure walk; else it forgets (Gauss-Markov), its sigma
                                // settling at density sqrt(time / 2) - a GNSS fix's slow wander, a gyroscope's bias
    double latency = 0;         // s, whole samples of the clock: a reading leaves that late
};

// A stage of the chain: one sample of n values through it, in place, the axes in order; its numbers and its memory
// are its own. A chain is a list of stages in the datasheet's order - a device a recipe of them, not a class.
class Stage {
public:
    virtual ~Stage() = default;
    virtual void apply(double* x, int n, Random* noise) = 0; // `noise` null: none drawn
    virtual bool saturated() const { return false; }        // the last sample was held at its full scale
};

class Channel3 {
public:
    explicit Channel3(const ChannelSpec& spec);
    void drawOffset(Random& r); // the unit's own, once
    void drawScale(Random& r);
    void drawCross(Random& r);  // none drawn without crossSigma
    // One sample of the true value: the axes' shares of each other, the unit's sensitivity and offset, then the stages.
    Vector3 sample(const Vector3& truth, Random* noise);
    Real sample(Real truth, Random* noise); // a channel of one value: its x alone, one draw a stage
    bool saturated() const;
    const ChannelSpec& spec() const { return spec_; }

    Vector3 offset{0.0_r}, scale{1.0_r};
    Vector3 cross[3] = {Vector3(0.0_r), Vector3(0.0_r), Vector3(0.0_r)}; // axis k reads cross[k][j] of axis j (j != k)

private:
    ChannelSpec spec_;
    std::vector<std::unique_ptr<Stage>> stages_; // those of the spec's numbers that are on, in order
};

} // namespace ke
