#pragma once
// The boundary to a neural-network runtime: a model opened from a file, its inputs and outputs as named tensors, a run that turns the first
// into the second. A runtime is an engine (TensorRT, ONNX Runtime, OpenVINO ...): a plugin (plugins/infer/<engine>, the only place that
// includes its library) and a row of the table plugins/infer/InferenceEngines.cpp; what a model is for - a stereo depth, a detector, a
// controller - is the caller's, the same over every engine. Tensors live in the host's memory: an engine copies them to its device and back,
// and keeps its own buffers between runs (a model of fixed shapes runs again and again without allocating).
//
// A model is found by the engine that opens its file: by the word the caller names, else by the file's extension (each engine says which
// it reads), else the first engine of the table that can open it. The contract's tests (tests/InferenceTests.cpp) run on the engines that
// have a sample model; docs/contracts/sensors.md, «Нейросети».
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ke {

enum class TensorType { Float32, Float16, Int32, Int64, UInt8 };

inline size_t tensorTypeSize(TensorType t) {
    switch (t) {
        case TensorType::Float32: case TensorType::Int32: return 4;
        case TensorType::Float16: return 2;
        case TensorType::Int64: return 8;
        case TensorType::UInt8: return 1;
    }
    return 0;
}

// What a model asks of an input and gives as an output; -1 in a shape is a dimension the model leaves open.
struct TensorSpec {
    std::string name;
    TensorType type = TensorType::Float32;
    std::vector<int64_t> shape;
};

// A tensor in the host's memory, row-major, the bytes of its type.
struct Tensor {
    std::string name;
    TensorType type = TensorType::Float32;
    std::vector<int64_t> shape;
    std::vector<uint8_t> bytes;

    size_t count() const {
        size_t n = shape.empty() ? 0 : 1;
        for (int64_t d : shape) n *= size_t(d < 0 ? 0 : d);
        return n;
    }
    // A tensor of zeros of this name, type and shape.
    static Tensor zeros(const std::string& name, TensorType type, const std::vector<int64_t>& shape) {
        Tensor t;
        t.name = name, t.type = type, t.shape = shape;
        t.bytes.assign(t.count() * tensorTypeSize(type), 0);
        return t;
    }
    float* f32() { return reinterpret_cast<float*>(bytes.data()); }
    const float* f32() const { return reinterpret_cast<const float*>(bytes.data()); }
};

struct InferenceOptions {
    std::string device = "auto"; // "auto", "cpu", "cuda:0": what the engine runs on, where it has the choice
    int threads = 0;             // CPU threads, 0: the engine's own
};

// A model opened and ready to run.
class InferenceModel {
public:
    virtual ~InferenceModel() = default;
    virtual std::vector<TensorSpec> inputs() const = 0;
    virtual std::vector<TensorSpec> outputs() const = 0;
    virtual std::string describe() const = 0; // "TensorRT 10.11, cuda:0, lightstereo_576x960.engine"
    // `in`: a tensor for every input, by name, of the shape and type the model asks. `out`: filled in the model's outputs' order, each
    // with its name, type and shape. False and `error` when an input is missing or of another shape, or the run failed.
    virtual bool run(const std::vector<Tensor>& in, std::vector<Tensor>& out, std::string& error) = 0;

    // The optional way that never leaves the GPU: the inputs are OpenGL textures (R32F, the tensor's floats as they are: an NCHW tensor of C planes is a
    // texture W wide and C*H high, plane after plane), the first output is written into another. Only an engine that shares memory with OpenGL has it
    // (TensorRT through CUDA); the others say so and the caller goes the way of run(). The call returns once the work is issued, not done: the texture
    // is ready for whatever OpenGL draws after it, in the same share group. Textures are named by their OpenGL ids; the context that owns them is current.
    struct GlTensor { std::string name; uint32_t texture; };
    virtual bool supportsGl() const { return false; }
    virtual bool runOnGl(const std::vector<GlTensor>& inputs, uint32_t outputTexture, std::string& error) { return error = "this engine has no GPU-resident path", (void)inputs, (void)outputTexture, false; }
};

// A runtime that opens model files.
class InferenceEngine {
public:
    virtual ~InferenceEngine() = default;
    virtual std::string name() const = 0;                    // "TensorRT 10.11.0"
    virtual std::vector<std::string> extensions() const = 0; // the files it opens, lower case with the dot: ".engine"
    // Null and `error` when the file is not a model of this engine or the engine cannot run it here.
    virtual std::unique_ptr<InferenceModel> load(const std::string& path, const InferenceOptions& options, std::string& error) = 0;
};

// The engines built in, by the word a caller names one with (the first is the default).
const std::vector<std::string>& inferenceEngines();
// What a person reads in a list of engines, and whether the list offers it (the reference engine is for the tests, not for a person).
std::string inferenceEngineTitle(const std::string& word);
bool inferenceEngineListed(const std::string& word);
// Null when the word is none of them.
std::unique_ptr<InferenceEngine> makeInferenceEngine(const std::string& word);
// A model from a file: by the engine named, else by the file's extension, else by the first engine that opens it.
std::unique_ptr<InferenceModel> loadModel(const std::string& path, const std::string& engine, const InferenceOptions& options, std::string& error);

} // namespace ke
