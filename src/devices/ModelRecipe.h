#pragma once
// What a network needs to be used for a task, as data beside its file - not code: how a picture becomes its input (the scale and the
// mean and deviation it was trained with) and which channel of its output is the answer. A model that arrives is a file and a recipe
// (<model>.json, or data/models/<family>.json for every file of a family: the name up to its first "_"); the task's matcher
// (plugins/vision/neural) reads the recipe and runs any model over any inference engine (Inference.h) the same way. Which of a
// stereo model's inputs gets the left picture and which the right is read from their names ("right" in it: the right one), each picture
// resized to the input it feeds.
//   {"task": "stereo",
//    "normalise": {"scale": 0.00392157, "mean": [0.485, 0.456, 0.406], "deviation": [0.229, 0.224, 0.225]},   // x' = (x * scale - mean) / deviation
//    "output": {"channel": 0}}   // of [1, C, H, W]: the disparity, in the model's own pixels
#include <string>

namespace ke {

struct ModelRecipe {
    std::string task;
    float scale = 1.0f / 255.0f;
    float mean[3] = {0.0f, 0.0f, 0.0f};
    float deviation[3] = {1.0f, 1.0f, 1.0f};
    int channel = 0;

    // False and `error` when the text is not a recipe.
    static bool parse(const std::string& json, ModelRecipe& out, std::string& error);
    static bool read(const std::string& path, ModelRecipe& out, std::string& error);
    // The file that holds the recipe of the model at `modelPath`: <model>.json beside it, else <recipesDir>/<family>.json; "" when neither is there.
    static std::string find(const std::string& modelPath, const std::string& recipesDir);
};

} // namespace ke
