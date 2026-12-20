// Stereo Sprint: normalized optical depth and support, three 4x4 convolutions and a joystick head.
#include "devices/StereoPilot.h"

#include <algorithm>
#include <cmath>

namespace ke::sprint {

bool pool(const std::int16_t* disparity, double fx, double baseline, float* image) {
    if (!(fx > 0 && baseline > 0 && fx*baseline > 0 && fx*baseline < 1000)) return false;
    const float numerator = float(16.*fx*baseline);
    constexpr float far = 3.5f;
    for (int row = 0; row < 32; ++row) {
        for (int col = 0; col < 64; ++col) {
            float sum = 0;
            int valid = 0;
            for (int dy = 0; dy < 8; ++dy) {
                const auto* tile = disparity + (8*row + dy)*512 + 8*col;
                // Match the four-pixel accumulation order of the reference INTER_AREA path.
                for (int dx = 0; dx < 8; dx += 4) {
                    float group = 0;
                    for (int k = 0; k < 4; ++k) {
                        const int d = tile[dx + k];
                        if (d <= 8 || d >= 46*16) continue;
                        group += std::min(numerator / float(d), far) * (1.f/far);
                        ++valid;
                    }
                    sum += group;
                }
            }
            const int i = row*64 + col;
            image[i] = sum / 64.f;
            image[i + features/2] = float(valid) / 64.f;
        }
    }
    return true;
}

namespace {

// CHW input, OIHW kernels, stride 2 and one implicit zero around each channel.
template<int channels, int height, int width, int outputs, bool last = false>
void convolution(const float* input, const float*& weights, float* out) {
    const float* bias = weights + outputs*channels*16;
    for (int o = 0; o < outputs; ++o) {
        for (int y = -1; y < height - 1; y += 2) {
            for (int x = -1; x < width - 1; x += 2) {
                float sum = 0;
                for (int c = 0; c < channels; ++c) {
                    const float* kernel = weights + (o*channels + c)*16;
                    const float* plane = input + c*height*width;
                    for (int j = std::max(0, -y); j < std::min(4, height-y); ++j)
                        for (int k = std::max(0, -x); k < std::min(4, width-x); ++k)
                            sum += plane[(y+j)*width + x+k] * kernel[j*4+k];
                }
                sum += bias[o];
                *out++ = last ? std::tanh(sum) : std::max(sum, 0.f);
            }
        }
    }
    weights = bias + outputs;
}

template<int inputs, int outputs, bool last = false>
void dense(const float* input, const float*& weights, float* out) {
    const float* bias = weights + inputs*outputs;
    for (int i = 0; i < outputs; ++i) {
        float sum = 0;
        for (int k = 0; k < inputs; ++k) sum += input[k]*weights[i*inputs + k];
        sum += bias[i];
        out[i] = last ? sum : std::tanh(sum);
    }
    weights = bias + outputs;
}

} // namespace

bool infer(const float* image, const float* weights, float* output) {
    auto* second = output + 8*16*32;
    auto* third = second + 12*8*16;
    auto* hidden = third + 2*4*8;
    auto* code = hidden + 24;
    auto* stick = code + 8;
    convolution<2,32,64,8>(image, weights, output);
    convolution<8,16,32,12>(output, weights, second);
    convolution<12,8,16,2,true>(second, weights, third);
    dense<64,24>(third, weights, hidden);
    dense<24,8>(hidden, weights, code);
    dense<8,2,true>(code, weights, stick);
    if (!std::all_of(output, output + activations, [](float x) { return std::isfinite(x); })) return false;
    constexpr float limit = float(1.2 / 1.28);
    stick[0] = std::clamp(stick[0], -limit, limit);
    stick[1] = std::clamp(stick[1], -1.f, 1.f);
    return true;
}

} // namespace ke::sprint
