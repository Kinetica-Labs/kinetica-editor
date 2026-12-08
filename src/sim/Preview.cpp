// The first seconds of Play on a copy of the scene (Preview.h).
#include "sim/Preview.h"

#include "scene/SceneOps.h"
#include "sim/RobotWorld.h"
#include "sim/Simulation.h"

#include <cmath>
#include <map>

namespace ke {

bool previewPlay(const SceneGraph& g, const Value& args, Value& answer, std::string& error) {
    const Real time = Real(args["time"].number(1));
    if (!(time > 0 && time <= 5)) return error = "time is above 0 and up to 5 seconds of Play", false;
    SceneGraph copy = g;
    for (const Value& call : args["ops"].items()) {
        const std::string name = call["op"].text("");
        const SceneOp* op = findSceneOp(name);
        if (!op || !op->edit) return error = "ops: the core's edits of the scene only - '" + name + "' is not one", false;
        Value made = Value::map();
        std::string why;
        if (!op->edit(copy, call["args"], made, why)) return error = name + ": " + why, false;
    }
    std::vector<uint32_t> ids = idsArg(args);
    for (uint32_t id : ids)
        if (!findObject(copy, id)) return error = "ids: no object " + std::to_string(id), false;
    const bool all = ids.empty();
    if (all)
        for (const Entity& e : copy.entities)
            if (e.rigid.dynamic()) ids.push_back(e.id);
    Simulation sim;
    sim.load(copy);
    if (!sim.robot()) return error = "the scene does not build into a world", false;
    std::map<uint32_t, std::vector<Vector3>> paths;
    auto sample = [&] {
        for (uint32_t id : ids)
            if (const SceneObject* o = findObject(sim.robot()->live(), id)) {
                Vector3 p;
                Quaternion q;
                worldPose(sim.robot()->live(), *o, p, q);
                paths[id].push_back(p);
            }
    };
    const int frames = int(std::lround(time * 60)); // Play's frames are 1/60 s; a sample every third
    sample();
    for (int f = 1; f <= frames; ++f) {
        sim.stepFrame();
        if (f % 3 == 0) sample();
    }
    Value out = Value::map();
    for (const auto& [id, path] : paths) {
        if (all && length(path.back() - path.front()) < 0.001_r) continue; // not moving: not said
        Value points = Value::list();
        for (const Vector3& p : path) points.push(vectorValue(p));
        out.set(std::to_string(id), points);
    }
    answer.set("paths", out);
    answer.set("time", double(time));
    return true;
}

} // namespace ke
