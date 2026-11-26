// The recipe of a network (ModelRecipe.h): read from JSON, found beside the model or by its family.
#include "devices/ModelRecipe.h"

#include "core/Json.h"

#include <filesystem>
#include <fstream>
#include <sstream>

namespace ke {

bool ModelRecipe::parse(const std::string& json, ModelRecipe& out, std::string& error) {
    Value v;
    if (!parseJson(json, v, error)) return false;
    ModelRecipe r;
    r.task = v["task"].text("");
    if (r.task.empty()) return error = "the recipe names no task", false;
    const Value& n = v["normalise"];
    r.scale = float(n["scale"].number(double(r.scale)));
    for (int c = 0; c < 3; ++c) {
        if (n["mean"].items().size() == 3) r.mean[c] = float(n["mean"].items()[size_t(c)].number());
        if (n["deviation"].items().size() == 3) r.deviation[c] = float(n["deviation"].items()[size_t(c)].number());
        if (r.deviation[c] == 0.0f) return error = "a deviation of zero", false;
    }
    r.channel = int(v["output"]["channel"].integer(0));
    if (r.channel < 0) return error = "the output channel is not negative", false;
    return out = r, true;
}

bool ModelRecipe::read(const std::string& path, ModelRecipe& out, std::string& error) {
    std::ifstream file(path);
    if (!file) return error = "cannot open the recipe " + path, false;
    std::stringstream text;
    text << file.rdbuf();
    return parse(text.str(), out, error) || (error = path + ": " + error, false);
}

std::string ModelRecipe::find(const std::string& modelPath, const std::string& recipesDir) {
    namespace fs = std::filesystem;
    const fs::path model = fs::u8path(modelPath);
    const fs::path beside = fs::path(model).replace_extension(".json");
    std::error_code ec;
    if (fs::exists(beside, ec)) return beside.u8string();
    const std::string stem = model.stem().u8string();
    const fs::path family = fs::u8path(recipesDir) / (stem.substr(0, stem.find('_')) + ".json");
    return !recipesDir.empty() && fs::exists(family, ec) ? family.u8string() : std::string();
}

} // namespace ke
