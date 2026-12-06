// The C facade (kinetica.h) over the core's host (api/Scene.h): JSON in, the same JSON out, every exception an answer.
#include "api/kinetica.h"

#include "api/Scene.h"
#include "core/Json.h"

#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

struct ke_scene {
    ke::Scene scene;
    std::string error; // the last call's, "" when it went well
};

namespace {

std::string openError; // why the last ke_open gave null

char* copied(const std::string& s) {
    char* out = static_cast<char*>(std::malloc(s.size() + 1));
    if (out) std::memcpy(out, s.c_str(), s.size() + 1);
    return out;
}

} // namespace

extern "C" {

ke_scene* ke_open(const char* data_dir) {
    try {
        openError.clear();
        return new ke_scene{ke::Scene(data_dir ? data_dir : ""), {}};
    } catch (const std::exception& e) {
        openError = e.what();
        return nullptr;
    }
}

char* ke_call(ke_scene* s, const char* op, const char* args_json) {
    ke::Value answer = ke::Value::map();
    try {
        if (!s) throw std::runtime_error("no scene: ke_open gave null");
        const ke::Value args = args_json && *args_json ? ke::parseJson(args_json) : ke::Value::map();
        answer = s->scene.call(op ? op : "", args);
    } catch (const std::exception& e) {
        answer = ke::Value::map(), answer.set("ok", false), answer.set("error", std::string(e.what()));
    }
    if (s) s->error = answer["ok"].truth() ? std::string() : answer["error"].text("");
    return copied(ke::toJson(answer));
}

const char* ke_error(const ke_scene* s) { return s ? s->error.c_str() : openError.c_str(); }

void ke_free(char* answer) { std::free(answer); }

void ke_close(ke_scene* s) { delete s; }

} // extern "C"
