// The stereo matchers against a pair with a known disparity, on every matcher built in (stereoMatchers(): main.cpp runs the list once a
// matcher, stereoTestsOn telling which): a textured right picture, the left one made from it by a disparity map of two planes - a far
// one and a near box - so the true answer of every pixel is known. What a matcher must hold: most pixels found, nearly all of them
// within a pixel, the two planes told apart; and the depth a pair of that focal length and baseline reads is f B / d.
#include "Tests.h"

#include "core/Random.h"
#include "devices/StereoMatcher.h"
#include "TestRunner.h"

#include <cmath>
#include <cstdio>

using namespace ke;

namespace {

std::string gMatcher;

constexpr int kW = 320, kH = 192, kFar = 12, kNear = 34;

// The right picture: noise smoothed at two scales, the way a textured surface looks; the left one the right shifted by the plane's disparity.
void makePair(GrayImage& left, GrayImage& right, DisparityMap& truth) {
    Random rng(7);
    std::vector<Real> noise(size_t(kW) * kH);
    for (Real& v : noise) v = rng.uniform();
    const auto blurred = [&](int radius) {
        std::vector<Real> out(noise.size());
        for (int y = 0; y < kH; ++y)
            for (int x = 0; x < kW; ++x) {
                Real sum = 0;
                int n = 0;
                for (int dy = -radius; dy <= radius; ++dy)
                    for (int dx = -radius; dx <= radius; ++dx) {
                        const int xx = x + dx, yy = y + dy;
                        if (xx >= 0 && xx < kW && yy >= 0 && yy < kH) sum += noise[size_t(yy) * kW + size_t(xx)], ++n;
                    }
                out[size_t(y) * kW + size_t(x)] = sum / Real(n);
            }
        return out;
    };
    const std::vector<Real> fine = blurred(1), coarse = blurred(4);
    right.width = left.width = kW, right.height = left.height = kH;
    right.pixels.resize(noise.size()), left.pixels.resize(noise.size());
    truth.width = kW, truth.height = kH, truth.disparity.assign(noise.size(), 0);
    for (size_t i = 0; i < noise.size(); ++i) {
        const Real v = 0.6_r * fine[i] + 0.4_r * coarse[i];
        right.pixels[i] = uint8_t(std::min<Real>(255, std::max<Real>(0, (v - 0.3_r) * 2.2_r * 255)));
    }
    for (int y = 0; y < kH; ++y)
        for (int x = 0; x < kW; ++x) {
            const bool box = x > 120 && x < 200 && y > 50 && y < 140;
            const int d = box ? kNear : kFar;
            truth.disparity[size_t(y) * kW + size_t(x)] = Real(d);
            left.pixels[size_t(y) * kW + size_t(x)] = x - d >= 0 ? right.pixels[size_t(y) * kW + size_t(x - d)] : 0;
        }
}

} // namespace

void stereoTestsOn(const std::string& matcher) { gMatcher = matcher; }

void testStereoMatchesKnownPair() {
    GrayImage left, right;
    DisparityMap truth, found;
    makePair(left, right, truth);
    StereoSettings settings;
    settings.maxDisparity = 64;
    const auto matcher = makeStereoMatcher(gMatcher, settings);
    CHECK(matcher != nullptr, "the matcher «%s» is in the table", gMatcher.c_str());
    if (!matcher) return;
    std::string error;
    CHECK(matcher->compute(left, right, found, error), "the matcher computes: %s", error.c_str());
    int valid = 0, within = 0, total = 0, nearRight = 0, nearTotal = 0, farRight = 0, farTotal = 0;
    for (int y = 20; y < kH - 20; ++y)
        for (int x = kNear + 20; x < kW - 20; ++x) { // clear of the borders and of the box's edges, where the left picture sees what the right cannot
            const bool edge = (x > 110 && x < 125) || (x > 195 && x < 245) || y < 45 || (y > 135 && y < 150);
            if (edge) continue;
            ++total;
            const Real d = found.at(x, y), t = truth.at(x, y);
            if (d <= 0) continue;
            ++valid, within += std::fabs(d - t) <= 1;
            if (t == Real(kNear)) ++nearTotal, nearRight += std::fabs(d - t) <= 1;
            else ++farTotal, farRight += std::fabs(d - t) <= 1;
        }
    std::printf("  %s: %.1f%% of %d pixels found, %.1f%% of them within 1 px (the box %d/%d, the wall %d/%d)\n", matcher->name().c_str(), 100.0 * valid / total,
                total, valid ? 100.0 * within / valid : 0.0, nearRight, nearTotal, farRight, farTotal);
    CHECK(valid > 0.9 * total, "most pixels of a textured pair are found (%d of %d)", valid, total);
    CHECK(within > 0.98 * valid, "nearly all of them within a pixel of the truth (%d of %d)", within, valid);
    CHECK(nearTotal > 0 && nearRight > 0.9 * nearTotal && farRight > 0.9 * farTotal, "the near box and the far wall are both told (%d/%d, %d/%d)", nearRight, nearTotal, farRight, farTotal);
}

// Needs no matcher: the arithmetic of the distance and the colours of the scale.
void testStereoDepthAndColours() {
    const Real f = 500, B = 0.12_r;
    CHECK(std::fabs(depthFromDisparity(f, B, 30) - 2.0_r) < 1e-5_r && std::fabs(depthFromDisparity(f, B, 60) - 1.0_r) < 1e-5_r,
          "Z = f B / d: 500 px and 12 cm at 30 px are 2 m, at 60 px 1 m");
    CHECK(depthFromDisparity(f, B, 0) == 0 && depthFromDisparity(f, B, DisparityMap::kNone) == 0, "no disparity, no distance");
    const Rgb8 cold = turbo(0.15_r), hot = turbo(0.95_r); // the ends of the polynomial are dark; the middle of each half is the colour
    CHECK(cold.b > cold.r && hot.r > hot.b, "the scale runs from blue to red (%d %d %d, %d %d %d)", cold.r, cold.g, cold.b, hot.r, hot.g, hot.b);
}
