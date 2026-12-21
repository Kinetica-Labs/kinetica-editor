// Fixed layout of the trained stereo Sprint model. No rendering, files, clocks or device access.
#pragma once

#include <cstddef>
#include <cstdint>

namespace ke::sprint {

constexpr std::size_t pixels = 256 * 512;
constexpr std::size_t features = 2 * 32 * 64;
constexpr std::size_t parameters = 8*(2*16+1) + 12*(8*16+1) + 2*(12*16+1) + 24*65 + 8*25 + 2*9;
constexpr std::size_t activations = 8*16*32 + 12*8*16 + 2*4*8 + 24 + 8 + 2;

// Caller provides separate contiguous buffers of the sizes above. Disparities have four fractional bits.
bool pool(const std::int16_t* disparity, double fx, double baseline, float* image);
// Parameters: weights then biases per layer. Output retains each layer for the network inspector.
bool infer(const float* image, const float* weights, float* output);

} // namespace ke::sprint
