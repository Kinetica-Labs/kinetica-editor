// The C facade (kinetica.h) over the core's host (api/Scene.h): JSON in, the same JSON out, every exception an answer.
#include "api/kinetica.h"

#include "api/Scene.h"
#include "core/Json.h"
#include "devices/HeadingControl.h"

#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

struct ke_scene {
    ke::Scene scene;
    std::string error; // the last call's, "" when it went well
};

namespace {

thread_local std::string openError; // why the last ke_open gave null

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

void ke_set_graph_callback(ke_scene* s, ke_graph_fn callback, void* user) try {
    if (!s) return;
    if (!callback) return s->scene.setGraphEvaluator({});
    s->scene.setGraphEvaluator([callback,user](int node, const ke::Value& inputs, int64_t ns) {
        char buffer[65536];
        const size_t size = callback(user,node,ns,ke::toJson(inputs).c_str(),buffer,sizeof(buffer));
        ke::Value reply;
        std::string why;
        if (!size || size > sizeof(buffer) || !ke::parseJson(std::string(buffer,size),reply,why) ||
            reply.type() != ke::Value::Type::Map) {
            reply = ke::Value::map();
            reply.set("error","Invalid graph callback reply");
        }
        return reply;
    });
} catch (...) {
    // Allocation failures must not escape through the C ABI or leave the previous service active.
    if (s) s->scene.setGraphEvaluator({});
}

void ke_free(char* answer) { std::free(answer); }

void ke_close(ke_scene* s) { delete s; }

double ke_heading_step(ke_heading_state* state, int mode, double scale, double throttle, double turn,
                       double w, double x, double y, double z, double pitch, double dt) {
    if (!state) return 0;
    ke::HeadingMode control;
    switch (mode) {
    case KE_HEADING_DIRECT: control = ke::HeadingMode::Direct; break;
    case KE_HEADING_RATE: control = ke::HeadingMode::Rate; break;
    case KE_HEADING_COURSE: control = ke::HeadingMode::Course; break;
    default: *state = {}; return 0;
    }
    ke::HeadingControl memory{state->previous, state->target, state->request, state->rate, state->error, state->ready != 0};
    const double result = memory.step(control, scale, throttle, turn, {w,x,y,z}, pitch, dt);
    *state = {memory.previous, memory.target, memory.request, memory.rate, memory.error, memory.ready};
    return result;
}

} // extern "C"
