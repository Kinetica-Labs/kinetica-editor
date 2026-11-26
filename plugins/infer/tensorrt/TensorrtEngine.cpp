// The TensorRT inference engine (NVIDIA, TensorRT 10 on CUDA): opens a serialized engine file (.engine, .plan) built for this GPU and
// runs it on the card. The only file that includes NvInfer.h and the CUDA runtime. The device buffers of every tensor are made once at load
// (models of fixed shapes; an open dimension is refused) and reused by every run: copy in, enqueue, copy out, one stream.
#include "devices/Inference.h"

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <cstdio>
#include <fstream>
#include <iterator>

namespace ke {

namespace {

class Logger final : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* message) noexcept override {
        if (severity <= Severity::kERROR) std::fprintf(stderr, "[TensorRT] %s\n", message);
    }
};

Logger& logger() {
    static Logger l;
    return l;
}

bool typeOf(nvinfer1::DataType t, TensorType& out) {
    switch (t) {
        case nvinfer1::DataType::kFLOAT: return out = TensorType::Float32, true;
        case nvinfer1::DataType::kHALF: return out = TensorType::Float16, true;
        case nvinfer1::DataType::kINT32: return out = TensorType::Int32, true;
        case nvinfer1::DataType::kINT64: return out = TensorType::Int64, true;
        case nvinfer1::DataType::kUINT8: return out = TensorType::UInt8, true;
        default: return false;
    }
}

struct Slot {
    TensorSpec spec;
    void* device = nullptr;
    size_t bytes = 0;
};

class TensorrtModel final : public InferenceModel {
public:
    ~TensorrtModel() override {
        for (Slot& s : in_) cudaFree(s.device);
        for (Slot& s : out_) cudaFree(s.device);
        if (stream_) cudaStreamDestroy(stream_);
        delete context_;
        delete engine_;
        delete runtime_;
    }
    std::vector<TensorSpec> inputs() const override { return specs(in_); }
    std::vector<TensorSpec> outputs() const override { return specs(out_); }
    std::string describe() const override { return "TensorRT " + std::to_string(NV_TENSORRT_MAJOR) + "." + std::to_string(NV_TENSORRT_MINOR) + ", cuda:0, " + path_; }

    bool open(const std::string& path, std::string& error) {
        path_ = path;
        std::ifstream file(path, std::ios::binary);
        if (!file) return error = "cannot open " + path, false;
        const std::vector<char> blob((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        if (cudaStreamCreate(&stream_) != cudaSuccess) return error = "no CUDA device", false;
        runtime_ = nvinfer1::createInferRuntime(logger());
        engine_ = runtime_ ? runtime_->deserializeCudaEngine(blob.data(), blob.size()) : nullptr;
        if (!engine_) return error = path + " is not a TensorRT engine of this version and this GPU", false;
        context_ = engine_->createExecutionContext();
        if (!context_) return error = "TensorRT cannot make an execution context", false;
        for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
            const char* name = engine_->getIOTensorName(i);
            Slot s;
            s.spec.name = name;
            if (!typeOf(engine_->getTensorDataType(name), s.spec.type)) return error = std::string("tensor ") + name + " has a type the contract has no word for", false;
            const nvinfer1::Dims d = engine_->getTensorShape(name);
            size_t n = 1;
            for (int k = 0; k < d.nbDims; ++k) {
                if (d.d[k] <= 0) return error = std::string("tensor ") + name + " has an open dimension: the engine runs fixed shapes", false;
                s.spec.shape.push_back(d.d[k]), n *= size_t(d.d[k]);
            }
            s.bytes = n * tensorTypeSize(s.spec.type);
            if (cudaMalloc(&s.device, s.bytes) != cudaSuccess) return error = "out of GPU memory", false;
            context_->setTensorAddress(name, s.device);
            (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT ? in_ : out_).push_back(s);
        }
        return true;
    }

    bool run(const std::vector<Tensor>& in, std::vector<Tensor>& out, std::string& error) override {
        for (Slot& s : in_) {
            const Tensor* t = nullptr;
            for (const Tensor& x : in)
                if (x.name == s.spec.name) t = &x;
            if (!t) return error = "input «" + s.spec.name + "» is missing", false;
            if (t->type != s.spec.type || t->shape != s.spec.shape || t->bytes.size() != s.bytes) return error = "input «" + s.spec.name + "» is not the model's shape and type", false;
            if (cudaMemcpyAsync(s.device, t->bytes.data(), s.bytes, cudaMemcpyHostToDevice, stream_) != cudaSuccess) return error = "copy to the GPU failed", false;
        }
        if (!context_->enqueueV3(stream_)) return error = "TensorRT could not run the model", false;
        out.clear();
        for (Slot& s : out_) {
            Tensor t = Tensor::zeros(s.spec.name, s.spec.type, s.spec.shape);
            if (cudaMemcpyAsync(t.bytes.data(), s.device, s.bytes, cudaMemcpyDeviceToHost, stream_) != cudaSuccess) return error = "copy from the GPU failed", false;
            out.push_back(std::move(t));
        }
        if (cudaStreamSynchronize(stream_) != cudaSuccess) return error = "the GPU run failed", false;
        return true;
    }

private:
    static std::vector<TensorSpec> specs(const std::vector<Slot>& v) {
        std::vector<TensorSpec> r;
        for (const Slot& s : v) r.push_back(s.spec);
        return r;
    }
    std::string path_;
    nvinfer1::IRuntime* runtime_ = nullptr;
    nvinfer1::ICudaEngine* engine_ = nullptr;
    nvinfer1::IExecutionContext* context_ = nullptr;
    cudaStream_t stream_ = nullptr;
    std::vector<Slot> in_, out_;
};

class TensorrtEngine final : public InferenceEngine {
public:
    std::string name() const override { return "TensorRT " + std::to_string(NV_TENSORRT_MAJOR) + "." + std::to_string(NV_TENSORRT_MINOR); }
    std::vector<std::string> extensions() const override { return {".engine", ".plan", ".trt"}; }
    std::unique_ptr<InferenceModel> load(const std::string& path, const InferenceOptions&, std::string& error) override {
        auto m = std::make_unique<TensorrtModel>();
        if (!m->open(path, error)) return nullptr;
        return m;
    }
};

} // namespace

std::unique_ptr<InferenceEngine> makeTensorrtEngine() { return std::make_unique<TensorrtEngine>(); }

} // namespace ke
