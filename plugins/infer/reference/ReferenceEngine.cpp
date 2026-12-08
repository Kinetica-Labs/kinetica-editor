// The reference inference engine: a model of one line, out = a * in + b over a tensor of floats, from a text file
//   affine <input name> <output name> <a> <b> <dim> <dim> ...
// It runs anywhere (no library, no device) and is what the contract's tests (tests/InferenceTests.cpp) use on a machine with no GPU: a
// model file, the named tensors in and out, the shapes checked, the errors said. Not a model of anything.
#include "devices/Inference.h"

#include <fstream>
#include <sstream>

namespace ke {

namespace {

class ReferenceModel final : public InferenceModel {
public:
    ReferenceModel(std::string path, std::string in, std::string out, float a, float b, std::vector<int64_t> shape)
        : path_(std::move(path)), in_(std::move(in)), out_(std::move(out)), a_(a), b_(b), shape_(std::move(shape)) {}
    std::vector<TensorSpec> inputs() const override { return {{in_, TensorType::Float32, shape_}}; }
    std::vector<TensorSpec> outputs() const override { return {{out_, TensorType::Float32, shape_}}; }
    std::string describe() const override { return "reference engine, cpu, " + path_; }
    bool run(const std::vector<Tensor>& in, std::vector<Tensor>& out, std::string& error) override {
        const Tensor* x = nullptr;
        for (const Tensor& t : in)
            if (t.name == in_) x = &t;
        if (!x) return error = "input «" + in_ + "» is missing", false;
        if (x->type != TensorType::Float32 || x->shape != shape_ || x->bytes.size() != x->count() * sizeof(float)) return error = "input «" + in_ + "» is not the model's shape and type", false;
        Tensor y = Tensor::zeros(out_, TensorType::Float32, shape_);
        for (size_t i = 0; i < x->count(); ++i) y.f32()[i] = a_ * x->f32()[i] + b_;
        out.clear();
        out.push_back(std::move(y));
        return true;
    }

private:
    std::string path_, in_, out_;
    float a_, b_;
    std::vector<int64_t> shape_;
};

class ReferenceEngine final : public InferenceEngine {
public:
    std::string name() const override { return "reference"; }
    std::vector<std::string> extensions() const override { return {".kmodel"}; }
    std::unique_ptr<InferenceModel> load(const std::string& path, const InferenceOptions&, std::string& error) override {
        std::ifstream file(path);
        if (!file) return error = "cannot open " + path, nullptr;
        std::string line, word, in, out;
        std::getline(file, line);
        std::istringstream words(line);
        float a = 1, b = 0;
        if (!(words >> word >> in >> out >> a >> b) || word != "affine") return error = path + " is not a reference model (affine <in> <out> <a> <b> <dims>)", nullptr;
        std::vector<int64_t> shape;
        for (int64_t d; words >> d;) shape.push_back(d);
        if (shape.empty()) return error = "the model has no shape", nullptr;
        for (int64_t d : shape)
            if (d <= 0) return error = "the reference engine runs fixed shapes only", nullptr;
        return std::make_unique<ReferenceModel>(path, in, out, a, b, shape);
    }
};

} // namespace

std::unique_ptr<InferenceEngine> makeReferenceEngine() { return std::make_unique<ReferenceEngine>(); }

} // namespace ke
