// The stereo matchers built in: a row each - the word a caller names it with and its factory, defined in its own folder
// (plugins/vision/<name>, the only place that includes its library). The first row is the default. A new matcher is a folder, its
// sources in kecore (CMakeLists.txt) and a row here; the contract's tests (tests/StereoTests.cpp) then run on it too.
#include "devices/StereoMatcher.h"

#include <algorithm>

namespace ke {

#ifdef KE_HAVE_OPENCV
std::unique_ptr<StereoMatcher> makeOpencvSgbmWls(const StereoSettings& settings);
#endif
std::unique_ptr<StereoMatcher> makeNeuralStereo(const StereoSettings& settings);

namespace {

struct Row {
    const char* word;
    const char* title;
    bool model; // a network: wants a model file
    std::unique_ptr<StereoMatcher> (*make)(const StereoSettings&);
};

const Row kRows[] = {
#ifdef KE_HAVE_OPENCV
    {"opencv-sgbm-wls", "OpenCV StereoSGBM + WLS", false, makeOpencvSgbmWls},
#endif
    {"neural-stereo", "Neural network (a model file)", true, makeNeuralStereo}, // any stereo network and its recipe, on whatever inference engine opens the file
    {nullptr, nullptr, false, nullptr}, // so the table is never empty
};

} // namespace

const std::vector<std::string>& stereoMatchers() {
    static const std::vector<std::string> words = [] {
        std::vector<std::string> out;
        for (const Row& r : kRows)
            if (r.word) out.push_back(r.word);
        return out;
    }();
    return words;
}

std::string stereoMatcherTitle(const std::string& word) {
    for (const Row& r : kRows)
        if (r.word && word == r.word) return r.title;
    return word;
}

bool stereoMatcherNeedsModel(const std::string& word) {
    for (const Row& r : kRows)
        if (r.word && word == r.word) return r.model;
    return false;
}

std::unique_ptr<StereoMatcher> makeStereoMatcher(const std::string& word, const StereoSettings& settings) {
    for (const Row& r : kRows)
        if (r.word && word == r.word) return r.make(settings);
    return nullptr;
}

} // namespace ke
