// A stereo matcher that is a neural network: the pair is resized to the model's input, normalised the way the network was trained
// (ImageNet mean and deviation on three channels - a grey picture is given to all three), run on an inference engine of src/devices/Inference.h,
// and the model's disparity is brought back to the pair's own pixels (resized, and multiplied by the width ratio). It knows nothing of the
// engine under the model: TensorRT, ONNX Runtime or whatever the table of engines has opens the file. The model loads on the first pair.
#include "devices/Inference.h"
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
    explicit NeuralStereo(std::string model) : path_(std::move(model)) {}
    std::string name() const override { return model_ ? "LightStereo, " + model_->describe() : "LightStereo (" + path_ + ")"; }

    bool compute(const GrayImage& left, const GrayImage& right, DisparityMap& out, std::string& error) override {
        if (left.width <= 0 || left.width != right.width || left.height != right.height) return error = "the pictures differ in size or are empty", false;
        if (!model_ && !open(error)) return false;
        const std::vector<TensorSpec> specs = model_->inputs();
        if (specs.size() != 2 || specs[0].shape.size() != 4) return error = "the model is not a stereo network of two pictures", false;
        const int mh = int(specs[0].shape[2]), mw = int(specs[0].shape[3]);
        std::vector<Tensor> in = {Tensor::zeros(specs[0].name, TensorType::Float32, specs[0].shape), Tensor::zeros(specs[1].name, TensorType::Float32, specs[1].shape)};
        feed(left, mw, mh, in[0]);
        feed(right, mw, mh, in[1]);
        std::vector<Tensor> result;
        if (!model_->run(in, result, error)) return false;
        if (result.empty() || result[0].type != TensorType::Float32 || result[0].count() < size_t(mw) * size_t(mh)) return error = "the model's output is not a disparity map", false;
        const float* d = result[0].f32() + (result[0].count() - size_t(mw) * size_t(mh)); // the last H*W floats: [1,1,H,W] or [1,H,W]
        const std::vector<float> small(d, d + size_t(mw) * size_t(mh));
        std::vector<float> big;
        resample(small, mw, mh, big, left.width, left.height);
        const float scale = float(left.width) / float(mw); // the model's pixels are wider or narrower than the pair's
        out.width = left.width, out.height = left.height;
        out.disparity.resize(big.size());
        for (size_t i = 0; i < big.size(); ++i) out.disparity[i] = big[i] > 0.1f ? Real(big[i] * scale) : DisparityMap::kNone;
        return true;
    }

private:
    bool open(std::string& error) {
        if (path_.empty()) return error = "no model file: choose one in the panel or set KE_STEREO_MODEL", false;
        model_ = loadModel(path_, "", {}, error);
        return model_ != nullptr;
    }
    // x' = (x / 255 - mean) / deviation, the grey value in all three channels.
    static void feed(const GrayImage& g, int mw, int mh, Tensor& t) {
        std::vector<float> plane(g.pixels.begin(), g.pixels.end()), scaled;
        resample(plane, g.width, g.height, scaled, mw, mh);
        static const float mean[3] = {0.485f, 0.456f, 0.406f}, deviation[3] = {0.229f, 0.224f, 0.225f};
        float* p = t.f32();
        for (int c = 0; c < 3; ++c)
            for (size_t i = 0; i < scaled.size(); ++i) p[size_t(c) * scaled.size() + i] = (scaled[i] / 255.0f - mean[c]) / deviation[c];
    }
    std::string path_;
    std::unique_ptr<InferenceModel> model_;
};

} // namespace

std::unique_ptr<StereoMatcher> makeNeuralStereo(const StereoSettings& settings) { return std::make_unique<NeuralStereo>(settings.model); }

} // namespace ke
