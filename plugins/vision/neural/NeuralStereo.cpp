// A stereo matcher that is a neural network - any: the network is a file, how to feed it and read it is its recipe (devices/ModelRecipe.h,
// data beside the file), and the engine that runs it is whatever opens the file (devices/Inference.h). Every picture is resized to the input
// it feeds (a model's input named «right» gets the right one, the others the left) and normalised by the recipe; the answer is the recipe's
// channel of the model's first output, in the model's own pixels, brought back to the pair's (resized, times the width ratio). Nothing here
// is of one model. The model loads on the first pair.
#include "devices/Inference.h"
#include "devices/ModelRecipe.h"
#include "devices/StereoMatcher.h"

#include <algorithm>
#include <cmath>
#include <thread>

namespace ke {

namespace {

// Bilinear resample of a plane of floats, a band of rows per thread: the taps of each axis are made once, not per pixel.
struct Taps {
    std::vector<int> i0, i1;
    std::vector<float> t;
    Taps(int src, int dst) : i0(size_t(dst)), i1(size_t(dst)), t(size_t(dst)) {
        for (int i = 0; i < dst; ++i) {
            const float f = std::max(0.0f, (float(i) + 0.5f) * float(src) / float(dst) - 0.5f);
            i0[size_t(i)] = std::min(int(f), src - 1), i1[size_t(i)] = std::min(i0[size_t(i)] + 1, src - 1), t[size_t(i)] = f - float(i0[size_t(i)]);
        }
    }
};

template <class Row>
void inBands(int rows, const Row& row) {
    const int threads = int(std::min<unsigned>(std::max(1u, std::thread::hardware_concurrency()), 8u));
    if (threads == 1 || rows < 64) return row(0, rows);
    std::vector<std::thread> pool;
    for (int k = 0; k < threads; ++k) pool.emplace_back([&, k] { row(rows * k / threads, rows * (k + 1) / threads); });
    for (std::thread& t : pool) t.join();
}

// `value(x, y)` is the source's sample; the result of the resample goes to `put(index, value)`.
template <class Get, class Put>
void resample(const Get& at, int sw, int sh, int dw, int dh, const Put& put) {
    const Taps ty(sh, dh), tx(sw, dw);
    inBands(dh, [&](int from, int to) {
        for (int y = from; y < to; ++y) {
            const int y0 = ty.i0[size_t(y)], y1 = ty.i1[size_t(y)];
            const float wy = ty.t[size_t(y)];
            for (int x = 0; x < dw; ++x) {
                const int x0 = tx.i0[size_t(x)], x1 = tx.i1[size_t(x)];
                const float wx = tx.t[size_t(x)];
                put(size_t(y) * size_t(dw) + size_t(x), (at(x0, y0) * (1 - wx) + at(x1, y0) * wx) * (1 - wy) + (at(x0, y1) * (1 - wx) + at(x1, y1) * wx) * wy);
            }
        }
    });
}

class NeuralStereo final : public StereoMatcher {
public:
    explicit NeuralStereo(const StereoSettings& s) : path_(s.model), recipePath_(s.recipe), engine_(s.engine), device_(s.device.empty() ? "auto" : s.device) {}
    std::string name() const override { return model_ ? "Neural stereo, " + model_->describe() : "Neural stereo (" + path_ + ")"; }

    bool compute(const GrayImage& left, const GrayImage& right, DisparityMap& out, std::string& error) override {
        if (left.width <= 0 || left.width != right.width || left.height != right.height) return error = "the pictures differ in size or are empty", false;
        if (!model_ && !open(error)) return false;
        std::vector<Tensor> in;
        for (const TensorSpec& spec : model_->inputs()) {
            if (spec.shape.size() != 4 || spec.shape[1] != 3) return error = "the input " + spec.name + " is not a picture [1, 3, H, W]", false;
            Tensor t = Tensor::zeros(spec.name, TensorType::Float32, spec.shape);
            feed(spec.name.find("right") != std::string::npos ? right : left, int(spec.shape[3]), int(spec.shape[2]), t);
            in.push_back(std::move(t));
        }
        std::vector<Tensor> result;
        if (!model_->run(in, result, error)) return false;
        if (result.empty() || result[0].type != TensorType::Float32 || result[0].shape.size() < 3) return error = "the model's output is not a disparity map", false;
        const std::vector<int64_t>& shape = result[0].shape;
        const int oh = int(shape[shape.size() - 2]), ow = int(shape[shape.size() - 1]);
        const size_t channels = shape.size() == 4 ? size_t(shape[1]) : 1, plane = size_t(oh) * size_t(ow);
        if (size_t(recipe_.channel) >= channels) return error = "the recipe asks for output channel " + std::to_string(recipe_.channel) + ", the model has " + std::to_string(channels), false;
        const float* d = result[0].f32() + size_t(recipe_.channel) * plane;
        const float scale = float(left.width) / float(ow); // the model's pixels are wider or narrower than the pair's
        out.width = left.width, out.height = left.height;
        out.disparity.resize(size_t(left.width) * size_t(left.height));
        Real* o = out.disparity.data();
        resample([&](int x, int y) { return d[size_t(y) * size_t(ow) + size_t(x)]; }, ow, oh, left.width, left.height,
                 [&](size_t i, float v) { o[i] = v > 0.1f ? Real(v * scale) : DisparityMap::kNone; });
        return true;
    }

    // The GPU-resident path (StereoMatcher::gpuInput): a model whose inputs are all one picture size, on an engine that shares memory with OpenGL.
    bool gpuInput(GpuInput& out, std::string& error) override {
        if (!model_ && !open(error)) return false;
        if (!model_->supportsGl()) return error = "the engine " + model_->describe() + " has no GPU-resident path", false;
        const std::vector<TensorSpec> specs = model_->inputs();
        if (specs.empty()) return error = "the model has no inputs", false;
        for (const TensorSpec& s : specs) {
            if (s.shape.size() != 4 || s.shape[1] != 3 || s.shape[2] != specs[0].shape[2] || s.shape[3] != specs[0].shape[3]) return error = "the model's inputs are not all one picture size", false;
            (s.name.find("right") != std::string::npos ? out.rightName : out.leftName) = s.name;
        }
        out.width = int(specs[0].shape[3]), out.height = int(specs[0].shape[2]);
        out.scale = recipe_.scale;
        for (int c = 0; c < 3; ++c) out.mean[c] = recipe_.mean[c], out.deviation[c] = recipe_.deviation[c];
        return true;
    }
    bool computeOnGl(uint32_t leftTexture, uint32_t rightTexture, uint32_t outputTexture, std::string& error) override {
        if (!model_ && !open(error)) return false;
        std::vector<InferenceModel::GlTensor> in;
        for (const TensorSpec& s : model_->inputs()) in.push_back({s.name, s.name.find("right") != std::string::npos ? rightTexture : leftTexture});
        return model_->runOnGl(in, outputTexture, error);
    }

private:
    bool open(std::string& error) {
        if (path_.empty()) return error = "no model file: choose one in the panel or set KE_STEREO_MODEL", false;
        if (recipePath_.empty()) return error = "no recipe for " + path_ + ": put <model>.json beside it (devices/ModelRecipe.h)", false;
        if (!ModelRecipe::read(recipePath_, recipe_, error)) return false;
        if (recipe_.task != "stereo") return error = "the recipe " + recipePath_ + " is for «" + recipe_.task + "», not stereo", false;
        InferenceOptions options;
        options.device = device_;
        model_ = loadModel(path_, engine_, options, error);
        return model_ != nullptr;
    }
    // x' = (x * scale - mean) / deviation, the grey value in all three channels.
    void feed(const GrayImage& g, int mw, int mh, Tensor& t) const {
        float* p = t.f32();
        const size_t plane = size_t(mw) * size_t(mh);
        const uint8_t* px = g.pixels.data();
        resample([&](int x, int y) { return float(px[size_t(y) * size_t(g.width) + size_t(x)]); }, g.width, g.height, mw, mh, [&](size_t i, float v) {
            for (int c = 0; c < 3; ++c) p[size_t(c) * plane + i] = (v * recipe_.scale - recipe_.mean[c]) / recipe_.deviation[c];
        });
    }
    std::string path_, recipePath_, engine_, device_;
    ModelRecipe recipe_;
    std::unique_ptr<InferenceModel> model_;
};

} // namespace

std::unique_ptr<StereoMatcher> makeNeuralStereo(const StereoSettings& settings) { return std::make_unique<NeuralStereo>(settings); }

} // namespace ke
