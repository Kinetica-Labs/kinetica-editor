// The inference contract (src/devices/Inference.h) on the reference engine, which needs no library or device: a model file is opened by its
// extension, its inputs and outputs are named tensors, a run gives a * x + b, and a wrong input or file is refused with a reason.
#include "Tests.h"

#include "devices/Inference.h"
#include "TestRunner.h"

#include <cstdio>
#include <fstream>

using namespace ke;

void testInferenceReference() {
    const std::string path = "/tmp/ke-test-affine.kmodel";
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
    CHECK(!loadModel("/tmp/ke-no-such.kmodel", "", {}, why) && !why.empty(), "a file that is not there is refused with a reason");
    CHECK(!loadModel(path, "no-such-engine", {}, why) && !why.empty(), "an unknown engine word is refused");
    std::remove(path.c_str());
}
