#pragma once
// The boundary to a stereo matcher: a pair of grey pictures from the two lenses of a stereo camera in, the disparity of every
// pixel out - the number of pixels a point of the left picture stands to the right of its place in the right one - and what turns
// it into the distance the robot reads: Z = f B / d. Each algorithm is a plugin (plugins/vision/<name>, the only place that
// includes its library) and a row of the table plugins/vision/StereoMatchers.cpp; the contract's tests (tests/StereoTests.cpp) run on
// every row. What a camera reads is the matcher's estimate, never the renderer's true depth: that one is the verifier's
// (docs/contracts/sensors.md, «Стереозрение»).
//
// Disparity is in pixels of the pictures given; the focal length of the pair is in the same pixels, the baseline in metres.
#include "math/Real.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ke {

// A grey picture, 8 bits a pixel, rows from the top.
struct GrayImage {
    int width = 0, height = 0;
    std::vector<uint8_t> pixels;
    uint8_t at(int x, int y) const { return pixels[size_t(y) * size_t(width) + size_t(x)]; }
};

// A disparity for every pixel of the left picture; kNone where the matcher found none (no texture, an occlusion, outside the pair).
struct DisparityMap {
    static constexpr Real kNone = -1;
    int width = 0, height = 0;
    std::vector<Real> disparity;
    Real at(int x, int y) const { return disparity[size_t(y) * size_t(width) + size_t(x)]; }
};

// The knobs every matcher has; one that has no use for one leaves it.
struct StereoSettings {
    int maxDisparity = 96;     // the largest disparity looked for, pixels (a matcher may round it up to its step)
    int window = 5;            // the matching window's side, pixels (odd)
    bool fillHoles = true;     // a filter that fills what the matcher did not find from what is around it
    std::string model;         // the network's file, for a matcher that is one (stereoMatcherNeedsModel); a matcher without one leaves it
    std::string recipe;        // ... and its recipe (devices/ModelRecipe.h; ModelRecipe::find)
    std::string engine;        // ... and the inference engine that runs it (devices/Inference.h; "": by the file's extension)
    std::string device;        // ... and where: "auto", "cpu", "GPU"
};

class StereoMatcher {
public:
    virtual ~StereoMatcher() = default;
    virtual std::string name() const = 0; // "OpenCV StereoSGBM 3-way + WLS 4.5.4"
    // `error` says why not: the pictures differ in size or are empty. The disparity is of the left picture.
    virtual bool compute(const GrayImage& left, const GrayImage& right, DisparityMap& out, std::string& error) = 0;

    // The optional way that never leaves the GPU (devices/Inference.h, InferenceModel::runOnGl): a network that takes its input as textures. The caller draws the
    // pair at `width` x `height` (the network's own size, known only once the model is open: that is what this asks), and the matcher's recipe -
    // how the picture becomes the input - is `normalise`, for the shader that fills the input textures. The disparity comes back in the texture `output`
    // (R32F, `width` x `height`, rows from the picture's top), in pixels of that size.
    struct GpuInput {
        int width = 0, height = 0;
        float scale = 1.0f / 255.0f, mean[3] = {0, 0, 0}, deviation[3] = {1, 1, 1};
        std::string leftName, rightName; // the model's inputs that take the left picture and the right
    };
    virtual bool gpuInput(GpuInput& out, std::string& error) { return error = "this matcher has no GPU-resident path", (void)out, false; }
    virtual bool computeOnGl(uint32_t leftTexture, uint32_t rightTexture, uint32_t outputTexture, std::string& error) {
        return error = "this matcher has no GPU-resident path", (void)leftTexture, (void)rightTexture, (void)outputTexture, false;
    }
};

// The matchers built in, by the word a caller names one with (the first is the default).
const std::vector<std::string>& stereoMatchers();
// What a person reads in a list of matchers, and whether the matcher is a network that wants a model file (StereoSettings::model).
std::string stereoMatcherTitle(const std::string& word);
bool stereoMatcherNeedsModel(const std::string& word);
// Null when the word is none of them.
std::unique_ptr<StereoMatcher> makeStereoMatcher(const std::string& word, const StereoSettings& settings = {});

// The distance of a point of disparity d (pixels) seen by a pair of focal length f (pixels) and baseline B (m); 0 where there is no disparity.
inline Real depthFromDisparity(Real focalPixels, Real baseline, Real d) { return d > 0 ? focalPixels * baseline / d : Real(0); }

// A colour for a value 0..1 on the «turbo» scale (a perceptually even rainbow: dark blue near, red far when 0 is the nearest), 0..255
// a channel. Google's polynomial approximation of the scale.
struct Rgb8 { uint8_t r, g, b; };
inline Rgb8 turbo(Real t) {
    t = t < 0 ? Real(0) : t > 1 ? Real(1) : t;
    const Real t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
    const Real r = 0.13572138_r + 4.61539260_r * t - 42.66032258_r * t2 + 132.13108234_r * t3 - 152.94239396_r * t4 + 59.28637943_r * t5;
    const Real g = 0.09140261_r + 2.19418839_r * t + 4.84296658_r * t2 - 14.18503333_r * t3 + 4.27729857_r * t4 + 2.82956604_r * t5;
    const Real b = 0.10667330_r + 12.64194608_r * t - 60.58204836_r * t2 + 110.36276771_r * t3 - 89.90310912_r * t4 + 27.34824973_r * t5;
    const auto byte = [](Real v) { return uint8_t(v < 0 ? 0 : v > 1 ? 255 : v * 255 + 0.5_r); };
    return {byte(r), byte(g), byte(b)};
}

} // namespace ke
