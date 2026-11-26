// The inference engines built in: a row each - the word a caller names it with and its factory, defined in its own folder
// (plugins/infer/<engine>, the only place that includes its library). The first row is the default. A new engine is a folder, its sources
// in kecore (CMakeLists.txt) and a row here; the contract's tests (tests/InferenceTests.cpp) then run on it too.
#include "devices/Inference.h"

#include <algorithm>
#include <cctype>

namespace ke {

std::unique_ptr<InferenceEngine> makeReferenceEngine();
#ifdef KE_HAVE_TENSORRT
std::unique_ptr<InferenceEngine> makeTensorrtEngine();
#endif
#ifdef KE_HAVE_OPENVINO
std::unique_ptr<InferenceEngine> makeOpenvinoEngine();
#endif

namespace {

struct Row {
    const char* word;
    const char* title;
    bool listed;
    std::unique_ptr<InferenceEngine> (*make)();
};

const Row kRows[] = {
#ifdef KE_HAVE_TENSORRT
    {"tensorrt", "TensorRT (NVIDIA GPU)", true, makeTensorrtEngine},
#endif
#ifdef KE_HAVE_OPENVINO
    {"openvino", "OpenVINO (CPU, Intel GPU)", true, makeOpenvinoEngine},
#endif
    {"reference", "reference (tests)", false, makeReferenceEngine}, // always there: the contract's tests need an engine on a machine with no GPU
    {nullptr, nullptr, false, nullptr},
};

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return s;
}

} // namespace

const std::vector<std::string>& inferenceEngines() {
    static const std::vector<std::string> words = [] {
        std::vector<std::string> out;
        for (const Row& r : kRows)
            if (r.word) out.push_back(r.word);
        return out;
    }();
    return words;
}

std::string inferenceEngineTitle(const std::string& word) {
    for (const Row& r : kRows)
        if (r.word && word == r.word) return r.title;
    return word;
}

bool inferenceEngineListed(const std::string& word) {
    for (const Row& r : kRows)
        if (r.word && word == r.word) return r.listed;
    return false;
}

std::unique_ptr<InferenceEngine> makeInferenceEngine(const std::string& word) {
    for (const Row& r : kRows)
        if (r.word && word == r.word) return r.make();
    return nullptr;
}

std::unique_ptr<InferenceModel> loadModel(const std::string& path, const std::string& engine, const InferenceOptions& options, std::string& error) {
    if (!engine.empty()) {
        const auto e = makeInferenceEngine(engine);
        if (!e) return error = "no inference engine «" + engine + "» is built in", nullptr;
        return e->load(path, options, error);
    }
    const size_t dot = path.rfind('.');
    const std::string extension = dot == std::string::npos ? "" : lower(path.substr(dot));
    std::string first;
    for (int pass = 0; pass < 2; ++pass) // the engines that name the extension first, then the rest
        for (const Row& r : kRows) {
            if (!r.word) continue;
            const auto e = r.make();
            const std::vector<std::string> mine = e->extensions();
            if ((pass == 0) != (std::find(mine.begin(), mine.end(), extension) != mine.end())) continue;
            std::string why;
            if (auto model = e->load(path, options, why)) return model;
            if (first.empty()) first = std::string(r.word) + ": " + why;
        }
    return error = first.empty() ? "no inference engine is built in" : first, nullptr;
}

} // namespace ke
