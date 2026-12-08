// The inference contract (src/devices/Inference.h) on the reference engine, which needs no library or device: a model file is opened by its
// extension, its inputs and outputs are named tensors, a run gives a * x + b, and a wrong input or file is refused with a reason.
#include "Tests.h"

#include "devices/Inference.h"
#include "devices/ModelRecipe.h"
#include "TestRunner.h"

#include <cstdio>
#include <filesystem>
#include <fstream>

using namespace ke;

void testInferenceReference() {
    const std::filesystem::path temp = std::filesystem::temp_directory_path(); // not /tmp: Windows has none
    const std::string path = (temp / "ke-test-affine.kmodel").string();
    { std::ofstream(path) << "affine x y 2 1 1 3 2 2\n"; }
    std::string error;
    auto model = loadModel(path, "", {}, error); // by the extension
    CHECK(model != nullptr, "the .kmodel file opens by its extension: %s", error.c_str());
    if (!model) return;
    CHECK(model->inputs().size() == 1 && model->inputs()[0].name == "x" && model->inputs()[0].shape == std::vector<int64_t>({1, 3, 2, 2}), "the model names its input and its shape");
    Tensor x = Tensor::zeros("x", TensorType::Float32, {1, 3, 2, 2});
    for (size_t i = 0; i < x.count(); ++i) x.f32()[i] = float(i);
    std::vector<Tensor> out;
    CHECK(model->run({x}, out, error), "a run with the named input succeeds: %s", error.c_str());
    CHECK(out.size() == 1 && out[0].name == "y" && out[0].count() == 12 && out[0].f32()[5] == 11.0f, "the output y is 2 x + 1");
    Tensor wrong = Tensor::zeros("x", TensorType::Float32, {1, 3, 4, 4});
    CHECK(!model->run({wrong}, out, error) && !error.empty(), "an input of another shape is refused with a reason");
    CHECK(!model->run({}, out, error), "a missing input is refused");
    std::string why;
    CHECK(!loadModel((temp / "ke-no-such.kmodel").string(), "", {}, why) && !why.empty(), "a file that is not there is refused with a reason");
    CHECK(!loadModel(path, "no-such-engine", {}, why) && !why.empty(), "an unknown engine word is refused");
    std::remove(path.c_str());
}

void testModelRecipe() {
    ModelRecipe r;
    std::string error;
    CHECK(ModelRecipe::parse(R"({"task": "stereo", "normalise": {"scale": 0.5, "mean": [1, 2, 3], "deviation": [4, 5, 6]}, "output": {"channel": 1}})", r, error), "a recipe parses: %s", error.c_str());
    CHECK(r.task == "stereo" && r.scale == 0.5f && r.mean[2] == 3.0f && r.deviation[0] == 4.0f && r.channel == 1, "its numbers are read");
    CHECK(ModelRecipe::parse(R"({"task": "stereo"})", r, error) && r.deviation[1] == 1.0f && r.mean[0] == 0.0f && r.channel == 0, "what it leaves out is the identity: no mean, deviation 1, channel 0");
    CHECK(!ModelRecipe::parse(R"({"normalise": {}})", r, error) && !error.empty(), "a recipe names its task");
    CHECK(!ModelRecipe::parse(R"({"task": "stereo", "normalise": {"deviation": [1, 0, 1]}})", r, error), "a deviation of zero is refused");
    CHECK(!ModelRecipe::parse("not json", r, error), "text that is not JSON is refused");
    CHECK(ModelRecipe::find("/no/such/dir/lightstereo_x.engine", "").empty(), "no recipe beside a file that is not there, none in no folder");
}
