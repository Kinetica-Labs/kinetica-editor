// The classifier of an edit while the world plays (scene/LiveEdit.h): one section of the graph against the same section
// of the graph the world was built from, in the order the window always asked.
#include "scene/LiveEdit.h"

namespace ke {

namespace {

std::string devicesText(const SceneGraph& g, bool duties) {
    SceneGraph devices;
    devices.batteries = g.batteries;
    devices.drivers = g.drivers;
    if (!duties)
        for (DriverObject& d : devices.drivers) d.duty = 0;
    devices.controllers = g.controllers;
    devices.sensors = g.sensors;
    for (SensorObject& s : devices.sensors) {
        s.depth = true; // a stereo camera's output is the panel's matter, not what the world is built of
        s.hits = s.rays = s.beam = s.force = true; // a sensor's drawings: the view's, read at each edit
        if (s.kind == SensorKind::Camera || s.kind == SensorKind::Stereo) s.position = Vector3(0.0_r), s.rotationDeg = Vector3(0.0_r); // where a camera looks from: handed over live (cameraSensors)
    }
    devices.wheels = g.wheels;
    return devices.save();
}

// The entities the world is built of, or (handles) the goals it only follows.
std::string entitiesText(const SceneGraph& g, bool handles) {
    SceneGraph entities;
    for (const Entity& e : g.entities)
        if (isHandle(e) == handles) entities.entities.push_back(e);
    return entities.save();
}

template <class Section>
bool differ(const SceneGraph& a, const SceneGraph& b, Section SceneGraph::*section) {
    SceneGraph x, y;
    x.*section = a.*section;
    y.*section = b.*section;
    return x.save() != y.save();
}

} // namespace

LiveEdit liveEdit(const SceneGraph& running, const SceneGraph& edited) {
    LiveEdit r;
    SceneGraph was, now; // the play range is the window's clock's matter, not what the world is built of
    was.world = running.world, now.world = edited.world;
    was.world.duration = now.world.duration = 0, was.world.recordFrom = now.world.recordFrom = 0;
    if (was.save() != now.save()) r.reload = LiveEdit::Reload::World;
    else if (differ(running, edited, &SceneGraph::groups)) r.reload = LiveEdit::Reload::Groups;
    else if (differ(running, edited, &SceneGraph::arrays)) r.reload = LiveEdit::Reload::Arrays;
    else if (devicesText(running, false) != devicesText(edited, false)) r.reload = LiveEdit::Reload::Devices;
    else if (entitiesText(running, false) != entitiesText(edited, false)) {
        SceneGraph uncoloured = edited; // a colour is a look: a script paints a body at its first touch, the run goes on
        for (Entity& e : uncoloured.entities)
            if (const Entity* was = findEntity(running, e.id)) {
                e.color = was->color;
                e.emission = was->emission;
                e.cameraGhost = was->cameraGhost;
            }
        if (entitiesText(running, false) != entitiesText(uncoloured, false)) r.reload = LiveEdit::Reload::Bodies;
        else r.colours = true;
    }
    if (r.reload != LiveEdit::Reload::None) return r;
    r.duties = devicesText(running, true) != devicesText(edited, true);
    r.lights = differ(running, edited, &SceneGraph::lights) || differ(running, edited, &SceneGraph::cameras);
    r.goals = entitiesText(running, true) != entitiesText(edited, true);
    r.joints = differ(running, edited, &SceneGraph::joints);
    r.forces = differ(running, edited, &SceneGraph::forces);
    for (const SensorObject& s : edited.sensors) // a camera sensor moved: the world draws it from its new place, nothing rebuilt
        if (s.kind == SensorKind::Camera || s.kind == SensorKind::Stereo)
            for (const SensorObject& was : running.sensors)
                if (was.id == s.id && (was.position.x != s.position.x || was.position.y != s.position.y || was.position.z != s.position.z ||
                                       was.rotationDeg.x != s.rotationDeg.x || was.rotationDeg.y != s.rotationDeg.y || was.rotationDeg.z != s.rotationDeg.z))
                    r.cameraSensors = true;
    return r;
}

const char* reloadWord(LiveEdit::Reload r) {
    switch (r) {
    case LiveEdit::Reload::World: return "world";
    case LiveEdit::Reload::Groups: return "groups";
    case LiveEdit::Reload::Arrays: return "arrays";
    case LiveEdit::Reload::Devices: return "devices";
    case LiveEdit::Reload::Bodies: return "bodies";
    case LiveEdit::Reload::Joints: return "joints";
    case LiveEdit::Reload::None: break;
    }
    return "";
}

} // namespace ke
