// An editor's actions as operations of the core (SceneOps.h, the work itself in SceneActions.h): add a
// shape, a light, a camera; delete, duplicate, group, ungroup, make an array, show everything; give or
// take a role; move, turn and scale. Each answers what a window selects after it - the new shape, the
// copies, the group - so a client with a window shows the same as after the button.
#include "scene/SceneOps.h"

#include "core/Format.h"
#include "scene/Assembly.h"
#include "scene/Collider.h"
#include "scene/FaceFrame.h"
#include "scene/Kinematics.h"
#include "scene/SceneActions.h"
#include "scene/Suggest.h"
#include "spatial/ConvexParts.h"

#include <algorithm>
#include <set>

namespace ke {

namespace {

const char* kShapes[] = {"box", "sphere", "cylinder", "cone", "plane"};
const char* kLights[] = {"sun", "point", "spot"};

template <size_t N>
int wordIndex(const std::string& w, const char* (&words)[N]) {
    for (size_t k = 0; k < N; ++k)
        if (w == words[k]) return int(k);
    return -1;
}

bool device(const SceneGraph& g, uint32_t id) {
    return std::any_of(g.batteries.begin(), g.batteries.end(), [id](const BatteryObject& b) { return b.id == id; }) ||
           std::any_of(g.drivers.begin(), g.drivers.end(), [id](const DriverObject& d) { return d.id == id; }) ||
           std::any_of(g.controllers.begin(), g.controllers.end(), [id](const ControllerObject& c) { return c.id == id; });
}

// The objects named, all of them known: why not ("" - they are).
std::string unknown(const SceneGraph& g, const std::vector<uint32_t>& ids, bool joints = false) {
    for (uint32_t id : ids)
        if (!findObject(g, id) && !device(g, id) && !(joints && findJoint(g, id))) return "no object " + std::to_string(id);
    return ids.empty() ? "no objects to act on: pass ids" : "";
}

// An optional [x, y, z]: absent, or three numbers (a malformed one is refused, not ignored).
bool optionalVector(const Value& a, const char* key, Vector3& out, bool& given, std::string& e) {
    given = vectorArg(a, key, out);
    if (!given && a.has(key)) return e = std::string(key) + " is [x, y, z]", false;
    return true;
}

Value answerOf(const std::vector<uint32_t>& ids) { return selected(ids, ids.empty() ? 0 : ids.back()); }

void merge(Value& into, const Value& from) {
    for (size_t k = 0; k < from.keys().size(); ++k) into.set(from.keys()[k], from.at(k));
}

bool addShapeOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const int shape = wordIndex(a["shape"].text("box"), kShapes);
    if (shape < 0) return e = "shape is box, sphere, cylinder, cone or plane", false;
    Vector3 position, size, rotation, anchor, axis;
    bool at = false, sized = false, turned = false, anchored = false, aligned = false;
    if (!optionalVector(a, "position", position, at, e) || !optionalVector(a, "size", size, sized, e) || !optionalVector(a, "rotation", rotation, turned, e) ||
        !optionalVector(a, "anchor", anchor, anchored, e) || !optionalVector(a, "axis", axis, aligned, e))
        return false;
    if (sized && !(size.x > 0 && size.y > 0 && size.z > 0)) return e = "size is [x, y, z], each above 0 m", false;
    if (at && anchored) return e = "position (the centre) or anchor (the point it stands on), not both", false;
    if (turned && aligned) return e = "rotation (Euler degrees) or axis (where its own y looks), not both", false;
    if (aligned && !(length2(axis) > 0)) return e = "axis is [x, y, z], a direction: not zero", false;
    const uint32_t id = addShape(g, ShapeKind(shape));
    Entity& x = *std::find_if(g.entities.begin(), g.entities.end(), [id](const Entity& o) { return o.id == id; });
    if (sized && !at) x.position.y += 0.5_r * (size.y - x.size.y); // still standing as high over the floor
    if (sized) x.size = size;
    if (at) x.position = position;
    if (turned) x.rotationDeg = rotation;
    const FaceFrame frame(aligned ? axis : Vector3(0.0_r, 1.0_r, 0.0_r));
    if (aligned) x.rotationDeg = frame.degrees();
    if (anchored) x.position = frame.standing(anchor, x.size.y);
    if (a.has("name")) x.name = a["name"].text("");
    Role role = Role::Rigid;
    const bool fixed = a["fixed"].truth(false), kinematic = a["kinematic"].truth(false);
    if (fixed && kinematic) return e = "a body is fixed or kinematic, not both", false;
    const bool roled = a.has("role") || fixed || kinematic || a.has("density"); // a fixed, kinematic or weighed shape is a rigid one
    if (roled && !roleOfWord(a["role"].text("rigid"), role)) return e = "role is rigid or collider", false;
    const std::string note = roled ? setRoles(g, {id}, role, true) : std::string();
    const double density = a["density"].number(0);
    if (a.has("density") && (!(density > 0 && density < 1e5) || role != Role::Rigid))
        return e = "density is a rigid body's kg/m³, above 0 (wood 500, water 1000, steel 7850)", false;
    for (Entity& made : g.entities)
        if (made.id == id) made.rigid.fixed = fixed, made.rigid.kinematic = kinematic, made.rigid.density = density > 0 ? Real(density) : made.rigid.density;
    merge(r, answerOf({id}));
    if (!note.empty()) r.set("note", note);
    return true;
}

// The likeliest next steps after a shape (Suggest.h), each a ready call.
bool suggestOp(const SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const int count = int(a["count"].integer(3));
    if (count < 1 || count > 10) return e = "count is 1 to 10 guesses", false;
    const uint32_t after = uint32_t(a["id"].integer(0));
    if (after && !findEntity(g, after)) return e = "id: no shape " + std::to_string(after), false;
    Value ops = Value::list();
    for (const Suggestion& s : suggestNext(g, after, count)) {
        Value op = Value::map();
        op.set("op", s.op), op.set("args", s.args), op.set("note", s.why), op.set("share", double(s.share));
        ops.push(op);
    }
    r.set("ops", ops);
    return true;
}

// «Файл → Импорт…» of a model: its file a new shape at its own size, standing on the floor; position puts it.
bool importOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    Vector3 position;
    bool at = false;
    if (!optionalVector(a, "position", position, at, e)) return false;
    Real scale = 1;
    const uint32_t id = importModel(g, a["file"].text(""), e, &scale);
    if (!id) return false;
    if (scale != 1) r.set("scale", double(scale)); // read as millimetres: said, not done silently
    Entity& x = *std::find_if(g.entities.begin(), g.entities.end(), [id](const Entity& o) { return o.id == id; });
    if (at) x.position = position;
    merge(r, answerOf({id}));
    return r.set("size", vectorValue(x.size)), true;
}

// The name a new object is given, else the one the scene gave it (Лампа 2, Камера 1): the answer with its id.
bool named(SceneGraph& g, uint32_t id, const Value& a, Value& r) {
    if (a.has("name")) const_cast<SceneObject*>(findObject(g, id))->name = a["name"].text("");
    return merge(r, answerOf({id})), true;
}

bool addLightOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const int kind = wordIndex(a["kind"].text("sun"), kLights);
    if (kind < 0) return e = "kind is sun, point or spot", false;
    const AABB box = sceneBounds(g);
    Vector3 at = box.valid() ? box.center() : Vector3(0.0_r), given;
    bool there = false;
    if (!optionalVector(a, "at", given, there, e)) return false;
    if (there) at = given;
    Vector3 position, target = at;
    bool placed = false, aimed = false;
    if (!optionalVector(a, "position", position, placed, e) || !optionalVector(a, "target", target, aimed, e)) return false;
    if (!aimed) target = at;
    return named(g, placed ? placeLight(g, LightKind(kind), position, target) : addLight(g, LightKind(kind), at), a, r);
}

bool addForceOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const int shape = wordIndex(a["shape"].text(""), kForceShapeNames), mode = wordIndex(a["mode"].text(""), kForceModeNames);
    if (shape < 0 || mode < 0) return e = "shape is directional, radial or torque, mode is impulse or constant", false;
    if (ForceShape(shape) == ForceShape::Torque && !a.has("body")) return e = "a torque turns the body it stands on: body is the id of a shape", false;
    const AABB box = sceneBounds(g);
    Vector3 at = box.valid() ? box.center() : Vector3(0.0_r), given, axis;
    bool there = false, aimed = false;
    if (!optionalVector(a, "at", given, there, e) || !optionalVector(a, "axis", axis, aimed, e)) return false;
    if (aimed && length2(axis) < 1e-12_r) return e = "axis is a direction: it is not zero", false;
    if (there) at = given;
    const uint32_t id = addForce(g, ForceShape(shape), ForceMode(mode), at);
    Force& made = g.forces.back();
    if (a.has("body")) { // that body's own force: its child at its centre of mass (or at `at`), sized by its mass
        const Entity* body = findEntity(g, uint32_t(a["body"].integer()));
        if (!body || isHandle(*body) || ForceShape(shape) == ForceShape::Radial)
            return g.forces.pop_back(), e = "body is the id of a shape, and only a directional force or a torque is applied to one body", false;
        applyForceTo(g, made, *body);
    }
    if (there || aimed) { // its own +y the axis given, in the world: as scene_add stands a shape on an anchor and an axis
        Vector3 p;
        Quaternion q;
        worldPose(g, made, p, q);
        setWorldPose(g, made, there ? given : p, aimed ? FaceFrame(axis).turn() : q);
    }
    if (a.has("strength")) made.strength = Real(a["strength"].number(0));
    if (a.has("radius")) made.radius = Real(a["radius"].number(0));
    if (a.has("space")) {
        const int space = wordIndex(a["space"].text(""), kForceSpaceNames);
        if (space < 0) return g.forces.pop_back(), e = "space is local or world", false;
        made.space = ForceSpace(space);
    }
    if (const char* fault = forceFault(made)) return g.forces.pop_back(), e = fault, false;
    return merge(r, answerOf({id})), true;
}

bool addCameraOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const AABB box = sceneBounds(g);
    const Vector3 centre = box.valid() ? box.center() : Vector3(0.0_r, 0.5_r, 0.0_r);
    Vector3 eye = centre + Vector3(2.5_r, 1.5_r, 2.5_r), given;
    bool there = false;
    if (!optionalVector(a, "eye", given, there, e)) return false;
    if (there) eye = given;
    Vector3 target = centre;
    bool aimed = false;
    if (!optionalVector(a, "target", target, aimed, e)) return false;
    if (length(eye - target) < 0.05_r) eye = target + Vector3(0.0_r, 0.5_r, 2.0_r); // an eye at its target looks nowhere
    const std::string kind = a["kind"].text("free");
    if (kind != "free" && kind != "target") return e = "kind is free or target", false;
    const uint32_t at = uint32_t(a["at"].integer(0));
    if (at && !findObject(g, at)) return e = "no object " + std::to_string(at) + " to look at", false;
    if (const SceneObject* o = at ? findObject(g, at) : nullptr) {
        Quaternion turn;
        worldPose(g, *o, target, turn);
    }
    const uint32_t id = addCamera(g, eye, target);
    if (kind == "target" || at) aimCamera(g, id, at, &target);
    return named(g, id, a, r);
}

// camera_aim: a target camera at an object or a point, or a free camera again.
bool aimCameraOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const uint32_t camera = uint32_t(a["camera"].integer(0));
    if (std::none_of(g.cameras.begin(), g.cameras.end(), [camera](const Camera& c) { return c.id == camera; }))
        return e = "no camera " + std::to_string(camera), false;
    if (a["free"].truth(false)) return freeCamera(g, camera), r.set("id", camera), true;
    Vector3 point;
    bool given = false;
    if (!optionalVector(a, "point", point, given, e)) return false;
    const uint32_t at = uint32_t(a["at"].integer(0));
    if (!aimCamera(g, camera, at, given ? &point : nullptr)) return e = "no object " + std::to_string(at) + " to look at", false;
    return r.set("id", camera), true;
}

// Delete, duplicate, group, ungroup, make an array: on the topmost of `ids` (a member goes with its group).
SceneOp treeOp(const char* name, const char* help, const char* args = "{ids}") {
    return {name, std::string(help) + "; the joints hold: what hangs on them comes along (carried names it)", args, {}, [op = std::string(name)](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        const std::vector<uint32_t> named = idsArg(a), roots = topmost(g, named);
        if (!(e = unknown(g, named, op == "scene_delete")).empty()) return false; // a joint is deleted as Del does, not copied or grouped
        Vector3 step, by;
        bool stepped = false, shifted = false;
        const int count = a["count"].integer(5);
        if (!optionalVector(a, "step", step, stepped, e) || !optionalVector(a, "by", by, shifted, e)) return false;
        if (count < 1 || count > 1000) return e = "count is 1..1000 copies", false;
        std::vector<uint32_t> made;
        if (op == "scene_delete") {
            std::vector<uint32_t> gone = roots;
            for (uint32_t id : named) if (device(g, id) || findJoint(g, id)) gone.push_back(id); // a battery, a driver, a joint: no root
            std::set<uint32_t> was;
            eachObjectList(g, [&](const auto& list) { for (const auto& o : list) was.insert(o.id); });
            for (const JointObject& j : g.joints) was.insert(j.id);
            deleteObjects(g, gone);
            eachObjectList(g, [&](const auto& list) { for (const auto& o : list) was.erase(o.id); });
            for (const JointObject& j : g.joints) was.erase(j.id);
            Value deleted = Value::list(); // all that went: the named, what was under them, the joints and sensors they held
            for (uint32_t id : was) deleted.push(int64_t(id));
            r.set("deleted", deleted);
        } else if (op == "scene_ungroup") {
            made = ungroupObjects(g, named);
            if (made.empty()) return e = "no group among the ids", false;
            return merge(r, selected(made, made.front())), true; // the window makes the first member active
        } else if (roots.empty()) {
            return e = "nothing to act on (locked?)", false;
        } else {
            made = op == "scene_duplicate" ? duplicateObjects(g, roots, shifted ? &by : nullptr) : op == "scene_group" ? std::vector<uint32_t>{groupObjects(g, roots)}
                                                                                               : arrayObjects(g, roots);
            if (made.empty()) return e = "no shape to make an array of", false;
            if (op == "scene_array")
                for (ArrayObject& row : g.arrays)
                    if (std::find(made.begin(), made.end(), row.id) != made.end()) row.count[0] = count, row.step = stepped ? step : row.step;
        }
        return merge(r, answerOf(made)), true;
    }, true};
}

// scene_mirror: the objects' mirror images, copies with their joints, in the plane across `normal` through `point` - none
// given, through the centre of what they hang on at the end (mechanismBase of the first link their joints hold to that is
// not among them: a car's chassis for its hub, and for a wheel on that hub), else the world's origin.
bool mirrorOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const std::vector<uint32_t> named = idsArg(a), roots = topmost(g, named);
    if (!(e = unknown(g, named)).empty()) return false;
    if (roots.empty()) return e = "nothing to mirror (locked?)", false;
    Vector3 normal, point(0.0_r);
    bool given = false;
    if (!vectorArg(a, "normal", normal) || length(normal) < 1e-6_r) return e = "normal is the mirror plane's normal [x, y, z], not zero", false;
    if (!optionalVector(a, "point", point, given, e)) return false;
    const auto among = [&](uint32_t id) { // one of the roots or under one
        for (const SceneObject* o = findObject(g, id); o; o = o->parent ? findObject(g, o->parent) : nullptr)
            if (std::find(roots.begin(), roots.end(), o->id) != roots.end()) return true;
        return false;
    };
    for (const JointObject& j : g.joints) {
        if (given) break;
        const uint32_t other = among(j.a) && j.b && !among(j.b) ? j.b : among(j.b) && !among(j.a) ? j.a : 0;
        if (const AABB box = other ? shapeBounds(g, mechanismBase(g, other)) : AABB(); box.valid()) point = box.center(), given = true;
    }
    const std::vector<uint32_t> made = mirrorObjects(g, roots, {point, normalize(normal)});
    r.set("note", format("в плоскости через (%.3f, %.3f, %.3f)", double(point.x), double(point.y), double(point.z)));
    return merge(r, answerOf(made)), true;
}

// scene_set_parent: the objects (topmost) hung under another, kept where they stand in the world.
bool parentOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const std::vector<uint32_t> named = idsArg(a), roots = topmost(g, named);
    if (!(e = unknown(g, named)).empty()) return false;
    if (roots.empty()) return e = "nothing to hang (locked?)", false;
    const uint32_t parent = uint32_t(a["parent"].integer(0));
    if (const Hang h = canHang(g, roots, parent); h != Hang::Yes)
        return e = h == Hang::Missing ? "no object " + std::to_string(parent) : hangWords(h), false;
    setParent(g, roots, parent);
    return merge(r, answerOf(roots)), true;
}

// A tag put on the objects or taken off them - of any kind: a shape, a joint, a sensor, a battery, a sequence.
bool tagOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const std::vector<uint32_t> ids = idsArg(a);
    const std::string word = a["tag"].text("");
    if (!tagWord(word)) return e = "a tag is one word of up to 48 bytes, no spaces or quotes", false;
    if (ids.empty()) return e = "no objects to tag: pass ids", false;
    std::vector<std::vector<std::string>*> all;
    for (uint32_t id : ids) {
        all.push_back(objectTags(g, id));
        if (!all.back()) return e = "no object " + std::to_string(id), false;
    }
    int changed = 0;
    for (std::vector<std::string>* tags : all) {
        const auto at = std::find(tags->begin(), tags->end(), word);
        const bool on = a.has("on") ? a["on"].truth() : at == tags->end();
        if (on && at == tags->end()) tags->push_back(word), ++changed;
        if (!on && at != tags->end()) tags->erase(at), ++changed;
    }
    return r.set("changed", changed), true; // not the ids: a tag is no reason to change what is selected
}

bool roleOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    Role role;
    const std::vector<uint32_t> named = idsArg(a);
    if (!(e = unknown(g, named)).empty()) return false;
    if (!roleOfWord(a["role"].text(""), role)) return e = "role is rigid or collider", false;
    std::vector<uint32_t> entities;
    for (uint32_t id : named)
        if (std::any_of(g.entities.begin(), g.entities.end(), [id](const Entity& x) { return x.id == id; })) entities.push_back(id);
    if (entities.empty()) return e = "no shape among the ids", false;
    bool all = true; // no `on`: switched as a click - added unless all have it already
    for (uint32_t id : entities)
        for (const Entity& x : g.entities) all = all && (x.id != masterOf(g, id) || hasRole(x, role));
    const bool on = a.has("on") ? a["on"].truth() : !all;
    // An IK goal is intent, not matter (the observability contract, CLAUDE.md): a body or a collider would fall and push the arm.
    for (uint32_t id : entities)
        for (const Entity& x : g.entities)
            if (on && x.id == id && isHandle(x)) return e = "«" + x.name + "» - цель: намерение, а не тело, ролей у неё нет", false;
    // A joint holds bodies: one it holds keeps its body until the joint goes, as an editor keeps a component another needs.
    for (uint32_t id : entities)
        for (const JointObject& j : g.joints)
            if (!on && role == Role::Rigid && id != 0 && (j.a == id || j.b == id))
                return e = "«" + findObject(g, id)->name + "» держит сустав «" + j.name + "»: тело не снять, пока он есть - сначала удалите сустав", false;
    const std::string note = setRoles(g, entities, role, on, a["independent"].truth());
    merge(r, answerOf(named));
    if (!note.empty()) r.set("note", note);
    return true;
}

// The collider by numbers (scene/Collider.h): the kind, a box's edges or a round one's diameter and height, its centre and
// turn on the object. What is not given stays as the collider is built now - a fitted one's numbers taken from the
// geometry - so one number changes and the rest do not jump; the fit to the geometry is off after it. Each kind takes
// its own numbers: a sphere's three equal edges were three fields of which one worked (a newcomer's question).
bool colliderOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    static const char* kinds[] = {"box", "sphere", "capsule", "cylinder"};
    static const ColliderKind kindOf[] = {ColliderKind::Box, ColliderKind::Sphere, ColliderKind::Capsule, ColliderKind::Cylinder};
    const uint32_t id = masterOf(g, uint32_t(a["id"].integer())); // an instance collides as its master
    Entity* body = nullptr;
    for (Entity& x : g.entities) body = x.id == id ? &x : body;
    if (!body) return e = "no shape " + std::to_string(a["id"].integer()), false;
    if (isHandle(*body)) return e = "«" + body->name + "» - цель: намерение, а не тело, коллайдера у неё нет", false;
    std::vector<std::string> ignores;
    for (const Value& v : a["ignores"].items()) {
        if (!tagWord(v.text(""))) return e = "ignores is a list of tags, one word each", false;
        if (std::find(ignores.begin(), ignores.end(), v.text("")) == ignores.end()) ignores.push_back(v.text(""));
    }
    // A mesh: the geometry's own triangles on a body that stands, convex parts on one that moves; convex_parts: convex
    // parts either way - how many at most (hulls) and how far each may stand out into the air (concavity). The parts are
    // cut now: a Play does not wait for them.
    const bool meshNumbers = a.has("hulls") || a.has("concavity");
    const std::string asked = a["kind"].text("");
    if (asked == "mesh" || asked == "convex_parts" || (meshNumbers && !a.has("kind"))) {
        ColliderRole& c = body->collider;
        const bool geometric = c.enabled && (c.kind == ColliderKind::Mesh || c.kind == ColliderKind::ConvexParts);
        if (!a.has("kind") && !geometric) return e = "hulls and concavity are a convex_parts or a mesh collider's: give kind convex_parts", false;
        if (a.has("size") || a.has("diameter") || a.has("height") || a.has("offset") || a.has("rotation"))
            return e = "a " + (asked.empty() ? std::string("mesh") : asked) + " collider is the geometry itself: no size, diameter, height, offset or rotation", false;
        const int hulls = a.has("hulls") ? int(a["hulls"].integer()) : c.hulls;
        const Real concavity = a.has("concavity") ? Real(a["concavity"].number()) : c.concavity;
        if (hulls < 1 || hulls > 64) return e = "hulls is a whole number 1..64: the convex parts at most", false;
        if (!(concavity >= 0.005_r && concavity <= 0.5_r)) return e = "concavity is 0.005..0.5: a share of the body's diagonal", false;
        const ColliderKind kind = asked == "convex_parts" ? ColliderKind::ConvexParts : asked == "mesh" ? ColliderKind::Mesh : c.kind;
        c.enabled = true, c.kind = kind, c.hulls = hulls, c.concavity = concavity;
        if (a.has("trigger")) c.trigger = a["trigger"].truth();
        if (a.has("ignores")) c.ignores = ignores;
        double written = 0; // the number as the file writes it, not float's tail: 0.03, not 0.0299999993
        parseNumber(numberText(concavity), written);
        r.set("id", body->id), r.set("kind", kind == ColliderKind::ConvexParts ? "convex_parts" : "mesh"), r.set("hulls", hulls), r.set("concavity", written);
        if (kind == ColliderKind::Mesh && (!body->rigid.enabled || body->rigid.fixed))
            return r.set("note", "it stands: it collides by the triangles themselves, hollows and all; a moving body by convex parts"), true;
        ConvexPartsOptions o;
        o.hulls = hulls, o.concavity = concavity;
        return r.set("hulls_made", int(convexParts(entityLocalMesh(*body, g.baseDirectory), o).size())), true;
    }
    if (!a.has("kind") && !a.has("size") && !a.has("diameter") && !a.has("height") && !a.has("offset") && !a.has("rotation")) {
        ColliderRole& now = body->collider; // what it touches alone: its form stays as it is, a fitted one fitted
        now.enabled = true;
        if (a.has("trigger")) now.trigger = a["trigger"].truth();
        if (a.has("ignores")) now.ignores = ignores;
        Value words = Value::list();
        for (const std::string& t : now.ignores) words.push(t);
        return r.set("id", body->id), r.set("trigger", now.trigger), r.set("ignores", words), true;
    }
    ColliderRole c = heldCollider(*body, entityLocalMesh(*body, g.baseDirectory));
    c.trigger = a.has("trigger") ? a["trigger"].truth() : body->collider.trigger;
    c.ignores = a.has("ignores") ? ignores : body->collider.ignores;
    if (a.has("kind")) {
        const int k = wordIndex(a["kind"].text(""), kinds);
        if (k < 0) return e = "kind is box, sphere, capsule, cylinder, convex_parts or mesh (a hull follows the geometry: scene_set collider kind hull)", false;
        c.size = kindForm(kindOf[k], c.size), c.kind = kindOf[k];
    }
    if (!sizedByNumbers(c.kind)) return e = "the collider is the geometry's hull: give kind box, sphere, capsule or cylinder to size it", false;
    const std::string word = kinds[std::find(kindOf, kindOf + 4, c.kind) - kindOf];
    const bool round = c.kind != ColliderKind::Box, tall = c.kind == ColliderKind::Capsule || c.kind == ColliderKind::Cylinder;
    if (a.has("size") && round) return e = std::string("a ") + word + " is sized by diameter" + (tall ? " and height" : "") + ", not size", false;
    if (a.has("diameter") && !round) return e = "a box is sized by size [x, y, z], not diameter", false;
    if (a.has("height") && !tall) return e = std::string("a ") + word + " has no height" + (round ? ": diameter" : ": size [x, y, z]"), false;
    Vector3 v;
    if (a.has("size") && !vectorArg(a, "size", v)) return e = "size is [x, y, z], metres", false;
    if (a.has("size")) c.size = v;
    if (a.has("diameter")) c.size.x = c.size.z = Real(a["diameter"].number()), c.size.y = tall ? c.size.y : c.size.x;
    if (a.has("height")) c.size.y = Real(a["height"].number());
    if (!(minComp(c.size) >= 0.001_r)) return e = "every size is at least 0.001 m", false;
    if (a.has("offset") && !vectorArg(a, "offset", c.offset)) return e = "offset is [x, y, z], metres in the object's frame", false;
    if (a.has("rotation") && !vectorArg(a, "rotation", c.rotationDeg)) return e = "rotation is [x, y, z], degrees in the object's frame", false;
    c.enabled = true;
    body->collider = c;
    r.set("id", body->id), r.set("kind", word), r.set("offset", vectorValue(c.offset)), r.set("rotation", vectorValue(c.rotationDeg));
    if (round) r.set("diameter", c.size.x);
    if (tall) r.set("height", c.size.y);
    if (!round) r.set("size", vectorValue(c.size));
    return true;
}

// A plugin's components (SceneGraph.h PluginComponent): a value as one word of the scene file - a number, a vector
// "x,y,z", a flag 1/0, a word - and back. The core keeps them word for word; the plugin's schema says what they mean.
std::string componentWord(const Value& v) {
    if (v.type() == Value::Type::List) {
        std::string out;
        for (const Value& x : v.items()) out += (out.empty() ? "" : ",") + numberText(x.number());
        return out;
    }
    if (v.type() == Value::Type::Bool) return v.truth() ? "1" : "0";
    if (v.type() == Value::Type::Number) return numberText(v.number());
    return v.text("");
}

Value componentValue(const std::string& word) {
    Real x = 0;
    if (parseNumber(word, x)) return Value(double(x));
    if (word.find(',') != std::string::npos) {
        Value list = Value::list();
        size_t at = 0;
        while (at <= word.size()) {
            const size_t comma = std::min(word.find(',', at), word.size());
            Real part = 0;
            if (!parseNumber(word.substr(at, comma - at), part)) return Value(word);
            list.push(double(part));
            at = comma + 1;
        }
        return list;
    }
    return Value(word);
}

Entity* entityById(SceneGraph& g, uint32_t id) {
    for (Entity& e : g.entities)
        if (e.id == id) return &e;
    return nullptr;
}

// The components of the object an operation names: an instance's are its master's, as its roles are.
std::vector<PluginComponent>* componentsOf(SceneGraph& g, const Value& a, uint32_t& id, std::string& e) {
    id = uint32_t(a["id"].integer());
    if (entityById(g, id)) id = masterOf(g, id);
    std::vector<PluginComponent>* found = objectComponents(g, id);
    if (!found) e = "no object " + std::to_string(a["id"].integer());
    return found;
}

bool componentSetOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    uint32_t id = 0;
    std::vector<PluginComponent>* components = componentsOf(g, a, id, e);
    const std::string type = a["type"].text("");
    if (!components) return false;
    if (type.find('.') == std::string::npos || type.find(' ') != std::string::npos)
        return e = "type is <plugin>.<component>, e.g. turbines.turbine", false;
    auto it = std::find_if(components->begin(), components->end(), [&](const PluginComponent& c) { return c.type == type; });
    if (it == components->end()) components->push_back({type, {}}), it = components->end() - 1;
    const Value& given = a["values"];
    for (size_t k = 0; k < given.keys().size(); ++k) {
        const std::string& key = given.keys()[k];
        const Value& v = given.at(k);
        if (key.empty() || key.find(' ') != std::string::npos) return e = "a value's key is one word: " + key, false;
        auto at = std::find_if(it->values.begin(), it->values.end(), [&](const auto& kv) { return kv.first == key; });
        if (at == it->values.end()) it->values.push_back({key, componentWord(v)});
        else at->second = componentWord(v);
    }
    r.set("id", id), r.set("type", type);
    return true;
}

bool componentRemoveOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    uint32_t id = 0;
    std::vector<PluginComponent>* components = componentsOf(g, a, id, e);
    const std::string type = a["type"].text("");
    if (!components) return false;
    const auto before = components->size();
    components->erase(std::remove_if(components->begin(), components->end(), [&](const PluginComponent& c) { return c.type == type; }), components->end());
    if (components->size() == before) return e = "object " + std::to_string(id) + " has no component " + type, false;
    r.set("id", id);
    return true;
}

bool componentListOp(const SceneGraph& g, const Value& a, Value& r, std::string&) {
    const std::string type = a["type"].text("");
    Value list = Value::list();
    const auto each = [&](const auto& objects) {
        for (const auto& x : objects) {
            const std::vector<PluginComponent>* shown = &x.components;
            if constexpr (std::is_same_v<std::decay_t<decltype(x)>, Entity>) { // an instance: its master's, as component_set writes them
                if (const Entity* master = x.instanceOf != 0 ? findEntity(g, masterOf(g, x.id)) : nullptr) shown = &master->components;
            }
            for (const PluginComponent& c : *shown) {
                if (!type.empty() && c.type != type) continue;
                Value values = Value::map();
                for (const auto& [key, word] : c.values) values.set(key, componentValue(word));
                Value row = Value::map();
                row.set("id", x.id), row.set("type", c.type), row.set("values", values);
                list.push(row);
            }
        }
    };
    eachObjectList(g, each);
    r.set("components", list);
    return true;
}

// An inverse kinematics goal among `ids` moved or turned: its arm's servos get the new coordinates (Kinematics.h).
void followGoals(SceneGraph& g, const std::vector<uint32_t>& ids) {
    for (uint32_t id : ids)
        if (std::any_of(g.entities.begin(), g.entities.end(), [id](const Entity& x) { return x.id == id && x.goalOf != 0; })) reachGoal(g, id);
}

// Move, turn, scale: from the poses before, on the topmost of `ids`.
bool transformOnce(const std::string& op, SceneGraph& g, const Value& a, std::string& e);

// Move, turn, scale - and the joints hold (holdJoints): what hangs on the objects comes along; the answer's carried names it.
bool transformOp(const std::string& op, SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const SceneGraph before = g;
    if (!transformOnce(op, g, a, e)) return false;
    Value carried = Value::list();
    for (uint32_t id : holdJoints(g, before)) carried.push(int64_t(id));
    if (!carried.items().empty()) r.set("carried", carried);
    return true;
}

bool transformOnce(const std::string& op, SceneGraph& g, const Value& a, std::string& e) {
    const std::vector<uint32_t> ids = topmost(g, idsArg(a));
    if (!(e = unknown(g, idsArg(a))).empty()) return false;
    if (ids.empty()) return e = "nothing to act on (locked?)", false;
    const SceneGraph start = g;
    Vector3 v;
    if (op == "scene_move") return vectorArg(a, "by", v) ? (moveObjects(g, start, ids, v), followGoals(g, ids), true) : (e = "by is [x, y, z], metres", false);
    if (op == "scene_scale") {
        if (!vectorArg(a, "by", v)) v = Vector3(Real(a["by"].number(1.0)));
        return scaleObjects(g, start, ids, v), true;
    }
    const std::string name = a["axis"].text("");
    if (name == "x" || name == "y" || name == "z") v = Vector3(0.0_r), v[name[0] - 'x'] = 1.0_r;
    else if (!vectorArg(a, "axis", v) || length(v) <= 0) return e = "axis is x, y, z or [x, y, z]", false;
    Vector3 pivot;
    Quaternion q;
    if (!vectorArg(a, "pivot", pivot)) worldPose(g, *findObject(g, ids.back()), pivot, q); // the last one's centre
    turnObjects(g, start, ids, pivot, turnOf(v, Real(a["degrees"].number())));
    followGoals(g, ids);
    return true;
}

SceneOp transform(const char* name, const char* help, const char* args) {
    return {name, help, args, {}, [op = std::string(name)](SceneGraph& g, const Value& a, Value& r, std::string& e) { return transformOp(op, g, a, r, e); }, true};
}

} // namespace

std::vector<SceneOp> actionSceneOps() {
    return {
        {"scene_add", "A shape as the toolbar's button adds it: in the air over a free spot, named after its shape; role: a moving body "
                      "(rigid, with its collider) or a static obstacle (collider), as scene_role gives it; fixed: a rigid body held still in the world; "
                      "kinematic: one that moves as its velocity and spin say and pushes what it meets, itself pushed by nothing; density: a rigid "
                      "body's kg/m³ (500 unless given; a light crate 150). A cylinder's axis is its own y; rotation: Euler degrees. anchor: the point it stands "
                      "on - its centre half its height above it; axis: where its own y looks (up unless given) - a face's point and normal stand "
                      "it on that face, as the window's magnet «На грань» does, and a joint there takes the same anchor and axis. Position or "
                      "anchor, rotation or axis",
         "{shape: box|sphere|cylinder|cone|plane, name?: str, position?: [x,y,z], anchor?: [x,y,z], axis?: [x,y,z], size?: [x,y,z], rotation?: [x,y,z], "
         "role?: rigid|collider, fixed?: bool, kinematic?: bool, density?: number}",
         {}, addShapeOp},
        {"scene_suggest", "What a person most likely does next after a shape (id; none: the newest), the likeliest first - each a ready "
                          "call {op, args} with a note of its rule: body (a shape that does not move yet made a rigid body - half the "
                          "shapes in the journal became one), then the next shape: step (the last two alike a step apart, the next one on), "
                          "mirror x|z|xz (through the body it stands on: one leg of a table gives the other three, one wheel the others; a "
                          "place taken or in the air left out). share: how often the rule's guess, shown first, was the step made on the "
                          "edit journal. The window shows the first over the new shape with sim_preview's forecast: Tab does it",
         "{id?: int, count?: int}", suggestOp, {}},
        {"scene_import", "A model's file (OBJ, STL) as a new shape, as «Файл → Импорт…» brings it: named after the file, at its own "
                         "size - a unit of the file is a metre; a file over 50 units at its largest is read as millimetres and answers scale 0.001 "
                         "(scene_set shape size, or scene_scale, to change it) -, standing on the floor "
                         "over a free spot; position puts its centre. A geometry only: its role (scene_role) and collider "
                         "(scene_collider - convex_parts for any shape that moves) come after. A relative path is from where the "
                         "program started",
         "{file: str, position?: [x,y,z]}", {}, importOp},
        {"scene_add_light", "A light as the menu adds it: the sun high at a slant, a lamp or a spot over `at` (else the scene's centre); "
                            "with `position` it stands there shining at `target` (else at `at`)",
         "{kind: sun|point|spot, name?: str, at?: [x,y,z], position?: [x,y,z], target?: [x,y,z]}", {}, addLightOp},
        {"scene_add_force", "A force as the menu adds it: a push along its own +Y axis or a radial burst or pull, once (impulse) or all the time "
                            "(constant). A force with no body is a field: it acts on the bodies whose centres are within its radius (a new directional one: 1.5 m; 0: every body) alike, whatever they weigh - strength: m/s of velocity for an impulse, m/s^2 of acceleration for a constant one; a new one stands at 'at' or in the scene centre. body: a directional force made that shape's own - its child at its centre of mass (or at 'at'), acting on it alone at the force's own point, so off the centre it turns the body; its strength is N s or N and, unless given, is sized by the body's mass (an impulse: 3 m/s of velocity; a constant one: 12 m/s^2). axis: its own +Y in the world - the way a push goes, "
                            "the axis a torque turns about (else up; a face's point and its inward normal: a push into the face). space: a body's "
                            "own force turns with the body (local, as a thruster on it), or keeps the world's way it had at the play (world, as a wind)",
         "{shape: 'directional'|'radial'|'torque', mode: 'impulse'|'constant', at?: [x,y,z], axis?: [x,y,z], strength?: number, radius?: m, body?: int, "
         "space?: 'local'|'world'}", {}, addForceOp},
        {"scene_add_camera", "A camera at `eye`, looking at `target` (else the scene's centre); kind target: a target camera that always "
                             "looks there - at object `at` (wherever it goes) or the point", "{eye?: [x,y,z], target?: [x,y,z], kind?: 'free'|'target', at?: int, name?: str}",
         {}, addCameraOp},
        {"camera_aim", "A target camera: it always looks at object `at` (wherever the running world takes it) or "
                       "at `point`, or (neither) at where it looks now; free: true - a free camera again, looking where it looked",
         "{camera: int, at?: int, point?: [x,y,z], free?: bool}", {}, aimCameraOp},
        treeOp("scene_delete", "Objects deleted as Del does: with everything under them, the joints and sensors they hold (scene_remove: one object, its children kept); a joint named goes alone, its links stay"),
        treeOp("scene_duplicate", "Copies a little above the originals (Ctrl+D), or each `by` metres from its original in the world "
               "([0,0,0]: in its place); the copies are the answer", "{ids, by?: [x,y,z]}"),
        {"scene_mirror", "Mirror images of the objects - copies, a symmetric shape turned to stand as its image - in the plane across `normal` "
                         "through `point` (none: through the centre of what their joints hang them on at the end - a car's chassis -, else the origin), with their joints seen "
                         "in the mirror, those to links not copied too: one hub with its shock and wheel makes the other side's. The copies are the answer",
         "{ids, normal: [x,y,z], point?: [x,y,z]}", {}, mirrorOp, true},
        treeOp("scene_group", "A group at the centre of the objects, their poses kept in the world (Ctrl+G)"),
        treeOp("scene_ungroup", "The groups dissolved, their members kept where they stand (Ctrl+Shift+G)"),
        {"scene_set_parent", "Objects hung under `parent` - 0: the scene's root -, each kept where it stands in the world, as a drag of their "
                             "rows in the Scene list does: a member of a group, a lamp on a body, a sensor moved to another body or joint. A "
                             "sensor goes onto a body or a joint, the rest onto an object that is no sensor; nothing under itself or its own child",
         "{ids, parent: int}", {}, parentOp, true},
        treeOp("scene_array", "Each shape becomes the hidden template of a row of copies: count of them (5), a step apart (its width and a gap, along "
               "x). The row is an object of its own - its pattern line holds the rest (a grid, a circle, a turn a copy: scene_set)",
               "{ids, count?: int, step?: [x,y,z]}"),
        {"scene_show_all", "Every hidden object shown again (Alt+H), not the templates of arrays", "{}", {},
         [](SceneGraph& g, const Value&, Value&, std::string&) { return showAll(g), true; }},
        {"scene_role", "A role given to the shapes or taken from them, as the role bar does; no `on`: switched as a click. "
                       "A body a joint holds keeps its body: taking it is refused while the joint is there",
         "{ids, role: rigid|collider, on?: bool, independent?: bool}", {}, roleOp, true},
        {"scene_tag", "A tag - one word, 'target', 'keep' - put on objects of any kind or taken off them; no `on`: switched. scene_list "
                      "{tag} finds by it, scene_get says an object's tags. For a plugin or a script to find what it is to act on",
         "{ids, tag: str, on?: bool}", {}, tagOp, true},
        {"component_set", "A plugin's component on an object of any kind - a shape, a joint, a light - added if it has none, with these values (a number, [x, y, z], a flag, a "
                          "word); the plugin's schema says what they mean and draws its card. One undo step",
         "{id: int, type: str, values?: {}}", {}, componentSetOp, true},
        {"component_remove", "A plugin's component taken off an object", "{id: int, type: str}", {}, componentRemoveOp, true},
        {"component_list", "Every plugin component in the scene (of one type: <plugin>.<component>): its object and values; an instance of a "
                           "shape is a row too, with its master's values", "{type?: str}",
         componentListOp, {}, false},
        {"scene_collider", "A shape's collider by numbers, apart from what it looks like: the kind; a box's size, a sphere's diameter, a "
                           "capsule's or a cylinder's diameter and height; its centre (offset) and turn (rotation) on the shape, in the shape's "
                           "frame. What is not given stays as the collider is now (a fitted one's numbers from the geometry); fitting is off after. "
                           "What it touches: trigger - a zone that touches nothing and tells what is inside it (sim_state triggers); ignores - the "
                           "tags (scene_tag) of what it has no contact with. No form given (id alone, trigger, ignores) leaves the collider's form as it is, a fitted one fitted. kind "
                           "convex_parts - the geometry cut into convex parts, a body that moves or stands (a convex decomposition); "
                           "mesh - the geometry's own triangles on a body that stands, hollows and all, convex parts on one that moves: "
                           "hulls - at most so many parts (1..64, 32), concavity - how far a part may stand out into the air, a share of "
                           "the body's diagonal (0.005..0.5, 0.05); cut at once, hulls_made says how many came",
         "{id: int, kind?: 'box'|'sphere'|'capsule'|'cylinder'|'convex_parts'|'mesh', size?: [x,y,z], diameter?: m, height?: m, offset?: [x,y,z], rotation?: [x,y,z], "
         "trigger?: bool, ignores?: [str], hulls?: int, concavity?: number}",
         {}, colliderOp, true},
        transform("scene_move", "Objects moved by a step in the world, their angles kept (the gizmo's arrows)", "{ids, by: [x,y,z]}"),
        transform("scene_turn", "Objects turned about an axis by degrees around a pivot (no pivot: the last object's centre) - the rings",
                  "{ids, axis: x|y|z|[x,y,z], degrees: number, pivot?: [x,y,z]}"),
        transform("scene_scale", "Objects scaled by factors along their own axes, a group's spacing too (the cubes)", "{ids, by: [x,y,z] | number}"),
    };
}

} // namespace ke
