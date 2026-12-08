// The OpenVINO inference engine (Intel, OpenVINO 2024+), over OpenVINO's C API: it opens an IR (.xml with its .bin) or an ONNX file and runs it on the
// CPU (or the device the caller names: "GPU", "NPU"). The only file that includes OpenVINO. The C API, not the C++ one: its binary does not depend on the
// standard library the build was made with (the pip wheels use the old std::string). The model is compiled for the device at load - the one slow step -
// and then runs again and again on a request of its own, the input tensors read in place from the caller's memory.
#include "devices/Inference.h"

#include <openvino/c/openvino.h>

#include <cstring>

namespace ke {

namespace {

bool typeOf(ov_element_type_e t, TensorType& out) {
    switch (t) {
        case F32: return out = TensorType::Float32, true;
        case F16: return out = TensorType::Float16, true;
        case I32: return out = TensorType::Int32, true;
        case I64: return out = TensorType::Int64, true;
        case U8: return out = TensorType::UInt8, true;
        default: return false;
    }
}

ov_element_type_e elementOf(TensorType t) {
    switch (t) {
        case TensorType::Float32: return F32;
        case TensorType::Float16: return F16;
        case TensorType::Int32: return I32;
        case TensorType::Int64: return I64;
        case TensorType::UInt8: return U8;
    }
    return F32;
}

std::string versionText() {
    ov_version_t v{};
    std::string text = "OpenVINO";
    if (ov_get_openvino_version(&v) == OK) {
        text += std::string(" ") + v.buildNumber;
        ov_version_free(&v);
    }
    return text;
}

class OpenvinoModel final : public InferenceModel {
public:
    ~OpenvinoModel() override {
        if (request_) ov_infer_request_free(request_);
        if (compiled_) ov_compiled_model_free(compiled_);
        if (model_) ov_model_free(model_);
    }
    std::vector<TensorSpec> inputs() const override { return in_; }
    std::vector<TensorSpec> outputs() const override { return out_; }
    std::string describe() const override { return versionText() + ", " + device_ + ", " + path_; }

    // `core` outlives the model (the engine holds it).
    bool open(ov_core_t* core, const std::string& path, const std::string& device, std::string& error) {
        path_ = path, device_ = device;
        if (ov_core_read_model(core, path.c_str(), nullptr, &model_) != OK) return error = "OpenVINO cannot read " + path, false;
        if (ov_core_compile_model(core, model_, device.c_str(), 0, &compiled_) != OK) return error = "OpenVINO cannot compile " + path + " for " + device, false;
        if (ov_compiled_model_create_infer_request(compiled_, &request_) != OK) return error = "OpenVINO cannot make a request", false;
        size_t n = 0;
        ov_compiled_model_inputs_size(compiled_, &n);
        for (size_t i = 0; i < n; ++i) {
            ov_output_const_port_t* port = nullptr;
            ov_compiled_model_input_by_index(compiled_, i, &port);
            const bool ok = spec(port, in_, error);
            ov_output_const_port_free(port);
            if (!ok) return false;
        }
        ov_compiled_model_outputs_size(compiled_, &n);
        for (size_t i = 0; i < n; ++i) {
            ov_output_const_port_t* port = nullptr;
            ov_compiled_model_output_by_index(compiled_, i, &port);
            const bool ok = spec(port, out_, error);
            ov_output_const_port_free(port);
            if (!ok) return false;
        }
        return true;
    }

    bool run(const std::vector<Tensor>& in, std::vector<Tensor>& out, std::string& error) override {
        for (size_t i = 0; i < in_.size(); ++i) {
            const Tensor* t = nullptr;
            for (const Tensor& x : in)
                if (x.name == in_[i].name) t = &x;
            if (!t) return error = "input «" + in_[i].name + "» is missing", false;
            if (t->type != in_[i].type || t->shape != in_[i].shape || t->bytes.size() != t->count() * tensorTypeSize(t->type)) return error = "input «" + in_[i].name + "» is not the model's shape and type", false;
            ov_shape_t shape{};
            ov_tensor_t* tensor = nullptr;
            bool ok = ov_shape_create(int64_t(t->shape.size()), t->shape.data(), &shape) == OK &&
                      ov_tensor_create_from_host_ptr(elementOf(t->type), shape, const_cast<uint8_t*>(t->bytes.data()), &tensor) == OK && // read in place
                      ov_infer_request_set_input_tensor_by_index(request_, i, tensor) == OK;
            if (tensor) ov_tensor_free(tensor);
            ov_shape_free(&shape);
            if (!ok) return error = "OpenVINO refused the input «" + in_[i].name + "»", false;
        }
        if (ov_infer_request_infer(request_) != OK) return error = "OpenVINO could not run the model", false;
        out.clear();
        for (size_t i = 0; i < out_.size(); ++i) {
            ov_tensor_t* r = nullptr;
            if (ov_infer_request_get_output_tensor_by_index(request_, i, &r) != OK) return error = "OpenVINO gave no output «" + out_[i].name + "»", false;
            Tensor t = Tensor::zeros(out_[i].name, out_[i].type, out_[i].shape);
            size_t bytes = 0;
            void* data = nullptr;
            const bool ok = ov_tensor_get_byte_size(r, &bytes) == OK && ov_tensor_data(r, &data) == OK && bytes == t.bytes.size();
            if (ok) std::memcpy(t.bytes.data(), data, bytes);
            ov_tensor_free(r);
            if (!ok) return error = "the output «" + out_[i].name + "» came in another size", false;
            out.push_back(std::move(t));
        }
        return true;
    }

private:
    static bool spec(const ov_output_const_port_t* port, std::vector<TensorSpec>& into, std::string& error) {
        TensorSpec s;
        char* name = nullptr;
        if (ov_port_get_any_name(port, &name) == OK && name) s.name = name, ov_free(name);
        ov_element_type_e type = UNDEFINED;
        ov_port_get_element_type(port, &type);
        if (!typeOf(type, s.type)) return error = "tensor " + s.name + " has a type the contract has no word for", false;
        ov_partial_shape_t shape{};
        if (ov_port_get_partial_shape(port, &shape) != OK) return error = "tensor " + s.name + " has no shape", false;
        bool fixed = !ov_partial_shape_is_dynamic(shape);
        for (int64_t k = 0; fixed && k < shape.rank.max; ++k) s.shape.push_back(shape.dims[k].max);
        ov_partial_shape_free(&shape);
        if (!fixed) return error = "tensor " + s.name + " has an open dimension: the engine runs fixed shapes", false;
        into.push_back(std::move(s));
        return true;
    }
    std::string path_, device_;
    ov_model_t* model_ = nullptr;
    ov_compiled_model_t* compiled_ = nullptr;
    ov_infer_request_t* request_ = nullptr;
    std::vector<TensorSpec> in_, out_;
};

class OpenvinoEngine final : public InferenceEngine {
public:
    ~OpenvinoEngine() override {
        if (core_) ov_core_free(core_);
    }
    std::string name() const override { return versionText(); }
    std::vector<std::string> extensions() const override { return {".xml", ".onnx"}; }
    std::unique_ptr<InferenceModel> load(const std::string& path, const InferenceOptions& options, std::string& error) override {
        if (!core_ && ov_core_create(&core_) != OK) return error = "OpenVINO cannot start", nullptr;
        const std::string device = options.device == "auto" || options.device == "cpu" ? "CPU" : options.device;
        auto m = std::make_unique<OpenvinoModel>();
        if (!m->open(core_, path, device, error)) return nullptr;
        return m;
    }

private:
    ov_core_t* core_ = nullptr;
};

} // namespace

std::unique_ptr<InferenceEngine> makeOpenvinoEngine() { return std::make_unique<OpenvinoEngine>(); }

} // namespace ke
