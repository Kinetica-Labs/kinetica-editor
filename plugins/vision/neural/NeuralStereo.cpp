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

namespace ke {

namespace {

// Bilinear resample of a plane of floats.
void resample(const std::vector<float>& src, int sw, int sh, std::vector<float>& dst, int dw, int dh) {
    dst.resize(size_t(dw) * size_t(dh));
    for (int y = 0; y < dh; ++y) {
        const float fy = std::max(0.0f, (float(y) + 0.5f) * float(sh) / float(dh) - 0.5f);
        const int y0 = std::min(int(fy), sh - 1), y1 = std::min(y0 + 1, sh - 1);
        const float ty = fy - float(y0);
        for (int x = 0; x < dw; ++x) {
            const float fx = std::max(0.0f, (float(x) + 0.5f) * float(sw) / float(dw) - 0.5f);
            const int x0 = std::min(int(fx), sw - 1), x1 = std::min(x0 + 1, sw - 1);
            const float tx = fx - float(x0);
            const auto at = [&](int xx, int yy) { return src[size_t(yy) * size_t(sw) + size_t(xx)]; };
            dst[size_t(y) * size_t(dw) + size_t(x)] = (at(x0, y0) * (1 - tx) + at(x1, y0) * tx) * (1 - ty) + (at(x0, y1) * (1 - tx) + at(x1, y1) * tx) * ty;
        }
    }
}

class NeuralStereo final : public StereoMatcher {
public:
    NeuralStereo(std::string model, std::string recipe) : path_(std::move(model)), recipePath_(std::move(recipe)) {}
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
        const std::vector<float> small(d, d + plane);
        std::vector<float> big;
        resample(small, ow, oh, big, left.width, left.height);
        const float scale = float(left.width) / float(ow); // the model's pixels are wider or narrower than the pair's
        out.width = left.width, out.height = left.height;
        out.disparity.resize(big.size());
        for (size_t i = 0; i < big.size(); ++i) out.disparity[i] = big[i] > 0.1f ? Real(big[i] * scale) : DisparityMap::kNone;
        return true;
    }

private:
    bool open(std::string& error) {
        if (path_.empty()) return error = "no model file: choose one in the panel or set KE_STEREO_MODEL", false;
        if (recipePath_.empty()) return error = "no recipe for " + path_ + ": put <model>.json beside it (devices/ModelRecipe.h)", false;
        if (!ModelRecipe::read(recipePath_, recipe_, error)) return false;
        if (recipe_.task != "stereo") return error = "the recipe " + recipePath_ + " is for «" + recipe_.task + "», not stereo", false;
        model_ = loadModel(path_, "", {}, error);
        return model_ != nullptr;
    }
    // x' = (x * scale - mean) / deviation, the grey value in all three channels.
    void feed(const GrayImage& g, int mw, int mh, Tensor& t) const {
        std::vector<float> plane(g.pixels.begin(), g.pixels.end()), scaled;
        resample(plane, g.width, g.height, scaled, mw, mh);
        float* p = t.f32();
        for (int c = 0; c < 3; ++c)
            for (size_t i = 0; i < scaled.size(); ++i) p[size_t(c) * scaled.size() + i] = (scaled[i] * recipe_.scale - recipe_.mean[c]) / recipe_.deviation[c];
    }
    std::string path_, recipePath_;
    ModelRecipe recipe_;
    std::unique_ptr<InferenceModel> model_;
};

} // namespace

std::unique_ptr<StereoMatcher> makeNeuralStereo(const StereoSettings& settings) { return std::make_unique<NeuralStereo>(settings.model, settings.recipe); }

} // namespace ke
