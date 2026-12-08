// The stages of a datasheet's signal chain (Signal.h).
#include "devices/Signal.h"

#include "math/ElementaryFunctions.h"

#include <algorithm>
#include <cmath>

namespace ke {

SampleClock::SampleClock(double rateHz) : periodNs_(std::max<int64_t>(1, std::llround(1e9 / std::max(rateHz, 1e-3)))) {}

namespace {

// The offset's drift: each axis walks by sigma per sample (density sqrt(1 / f)), drawn in order before the noise.
// With a correlation time T it forgets as it walks: w = a w + sigma_step n, a = e^{-dt / T}, sigma_step = s sqrt(1 - a^2),
// its settled sigma s = density sqrt(T / 2) - the first sample drawn already settled, at s.
class Drift : public Stage {
public:
    Drift(double sigma, double keep, double settled) : sigma_(sigma), keep_(keep), settled_(settled) {}
    void apply(double* x, int n, Random* noise) override {
        if (!noise) return;
        const bool first = walk_.empty();
        if (first) walk_.assign(size_t(n), 0.0);
        for (int k = 0; k < n; ++k) {
            double& w = walk_[size_t(k)];
            w = first && settled_ > 0 ? noise->normal() * settled_ : keep_ * w + noise->normal() * sigma_;
            x[k] += w;
        }
    }

private:
    double sigma_, keep_, settled_;
    std::vector<double> walk_;
};

// White noise: sigma per sample, the axes drawn in order.
class WhiteNoise : public Stage {
public:
    explicit WhiteNoise(double sigma) : sigma_(sigma) {}
    void apply(double* x, int n, Random* noise) override {
        if (noise)
            for (int k = 0; k < n; ++k) x[k] += noise->normal() * sigma_;
    }

private:
    double sigma_;
};

// A first-order low-pass: y += a (x - y), each axis its own memory.
class LowPass : public Stage {
public:
    explicit LowPass(double a) : a_(a) {}
    void apply(double* x, int n, Random*) override {
        state_.resize(size_t(n));
        for (int k = 0; k < n; ++k) x[k] = state_[size_t(k)] += a_ * (x[k] - state_[size_t(k)]);
    }

private:
    double a_;
    std::vector<double> state_;
};

// Latency: a sample leaves `samples` later; until then the first one held.
class Delay : public Stage {
public:
    explicit Delay(int samples) : line_(size_t(samples)) {}
    void apply(double* x, int n, Random*) override {
        if (!filled_) line_.assign(line_.size(), std::vector<double>(x, x + n)), filled_ = true;
        std::vector<double>& slot = line_[next_];
        for (int k = 0; k < n; ++k) std::swap(x[k], slot[size_t(k)]);
        next_ = (next_ + 1) % line_.size();
    }

private:
    std::vector<std::vector<double>> line_; // the samples on their way, the oldest at next_
    size_t next_ = 0;
    bool filled_ = false;
};

// The converter: held within +-range, in counts of a step when it counts (the word one count short of +range).
class Converter : public Stage {
public:
    Converter(double range, double step) : range_(range), step_(step) {}
    void apply(double* x, int n, Random*) override {
        saturated_ = false;
        for (int k = 0; k < n; ++k) {
            if (step_ > 0) {
                const double top = range_ > 0 ? std::floor(range_ / step_ + 0.5) : 1e300, c = std::floor(x[k] / step_ + 0.5);
                saturated_ = saturated_ || c >= top - 1 || c <= -top;
                x[k] = std::clamp(c, -top, top - 1) * step_;
            } else {
                saturated_ = saturated_ || std::fabs(x[k]) > range_;
                x[k] = std::clamp(x[k], -range_, range_);
            }
        }
    }
    bool saturated() const override { return saturated_; }

private:
    double range_, step_;
    bool saturated_ = false;
};

} // namespace

// The filter always: a = 1 without a bandwidth passes the sample through, as the one-class chain did.
Channel3::Channel3(const ChannelSpec& spec) : spec_(spec) {
    const double f = spec.rateHz, sigma = spec.noiseSigma + spec.noiseDensity * std::sqrt(f / 2);
    if (spec.driftDensity > 0 && spec.driftTime > 0) {
        const double keep = ke::exp(-1 / (f * spec.driftTime)), settled = spec.driftDensity * std::sqrt(spec.driftTime / 2);
        stages_.push_back(std::make_unique<Drift>(settled * std::sqrt(1 - keep * keep), keep, settled));
    } else if (spec.driftDensity > 0) {
        stages_.push_back(std::make_unique<Drift>(spec.driftDensity * std::sqrt(1 / f), 1, 0));
    }
    stages_.push_back(std::make_unique<WhiteNoise>(sigma));
    stages_.push_back(std::make_unique<LowPass>(spec.bandwidthHz > 0 ? 1 - ke::exp(-2 * 3.14159265358979323846 * spec.bandwidthHz / f) : 1));
    if (const long long late = std::llround(spec.latency * f); late > 0) stages_.push_back(std::make_unique<Delay>(int(late)));
    if (spec.step > 0 || spec.range > 0) stages_.push_back(std::make_unique<Converter>(spec.range, spec.step));
}

bool Channel3::saturated() const {
    return std::any_of(stages_.begin(), stages_.end(), [](const std::unique_ptr<Stage>& s) { return s->saturated(); });
}

void Channel3::drawOffset(Random& r) {
    for (int k = 0; k < 3; ++k) offset[k] = Real(r.normal() * spec_.offsetSigma);
}

void Channel3::drawScale(Random& r) {
    for (int k = 0; k < 3; ++k) scale[k] = Real(1 + r.normal() * spec_.scaleSigma);
}

// Row by row, the other two axes in order.
void Channel3::drawCross(Random& r) {
    if (spec_.crossSigma <= 0) return;
    for (int k = 0; k < 3; ++k)
        for (int j = 0; j < 3; ++j) cross[k][j] = j == k ? 0.0_r : Real(r.normal() * spec_.crossSigma);
}

// The draws go x, y, z.
Vector3 Channel3::sample(const Vector3& truth, Random* noise) {
    Vector3 t = truth;
    if (spec_.crossSigma > 0)
        for (int k = 0; k < 3; ++k) t[k] = truth[k] + dot(cross[k], truth);
    double x[3];
    for (int k = 0; k < 3; ++k) x[k] = double(scale[k] * t[k] + offset[k]);
    for (const std::unique_ptr<Stage>& s : stages_) s->apply(x, 3, noise);
    return Vector3(Real(x[0]), Real(x[1]), Real(x[2]));
}

Real Channel3::sample(Real truth, Random* noise) {
    double x = double(scale[0] * truth + offset[0]);
    for (const std::unique_ptr<Stage>& s : stages_) s->apply(&x, 1, noise);
    return Real(x);
}

} // namespace ke
