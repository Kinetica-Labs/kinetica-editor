// The guess of the next step after a shape (Suggest.h): the body first, then the step of two alike shapes and the
// mirrors through the body it stands on. Bodies are measured as their boxes: a ball or a cylinder holds a guess a
// little farther out than its round side.
#include "scene/Suggest.h"

#include "scene/FaceFrame.h"
#include "scene/SceneOps.h"

#include <algorithm>
#include <cmath>

namespace ke {
namespace {

bool alike(const Entity& a, const Entity& b) {
    return a.shape == b.shape && length(a.size - b.size) < 1e-3_r && length(a.rotationDeg - b.rotationDeg) < 0.5_r;
}

// How far a point is from an entity's box (its own frame, its size): 0 inside or on it.
Real boxDistance(const Entity& e, const Vector3& p) {
    const Vector3 l = entityRotation(e).conjugate().rotate(p - e.position);
    Vector3 out(0.0_r);
    for (int k = 0; k < 3; ++k) out[k] = std::max(std::fabs(l[k]) - 0.5_r * e.size[k], 0.0_r);
    return length(out);
}

Real largest(const Vector3& v) { return std::max(v.x, std::max(v.y, v.z)); }

} // namespace

std::vector<Suggestion> suggestNext(const SceneGraph& g, uint32_t after, int count) {
    std::vector<Suggestion> out;
    const Entity* last = after ? findEntity(g, after) : nullptr;
    for (auto it = g.entities.rbegin(); !after && !last && it != g.entities.rend(); ++it)
        if (!it->locked) last = &*it;
    if (!last || count < 1) return out;
    if (!last->rigid.enabled) {
        Value args = Value::map();
        // A body that collides (the «Авто» collider with it): a body alone falls through the floor and everything - the hint
        // once forecast a cube on the floor falling 491 cm, and a newcomer's ball went to -100 m.
        args.set("ids", idsValue({last->id})), args.set("role", std::string("rigid")), args.set("on", true);
        out.push_back({"scene_role", args, "body", 0.29_r});
    }
    if (last->shape == ShapeKind::Mesh) return out; // a model's copy would need its file: no next shape
    const Real reach = 0.5_r * largest(last->size) + 0.02_r; // a body this near holds the shape up: it stands on it or against it
    auto held = [&](const Vector3& p) {
        if (p.y < 0.0_r) return false; // under the floor
        for (const Entity& e : g.entities)
            if (&e != last && boxDistance(e, p) <= reach) return true;
        return false;
    };
    std::vector<Vector3> offered;
    auto offer = [&](const Vector3& p, const Vector3& degrees, const char* why) {
        if (int(out.size()) >= count || !held(p)) return;
        for (const Entity& e : g.entities)
            if (e.shape == last->shape && length(e.position - p) < 0.01_r) return; // taken
        for (const Vector3& q : offered)
            if (length(q - p) < 0.01_r) return;
        offered.push_back(p);
        Value args = Value::map();
        args.set("shape", std::string(shapeWord(last->shape))), args.set("position", vectorValue(p)), args.set("size", vectorValue(last->size));
        if (length(degrees) > 0) args.set("rotation", vectorValue(degrees));
        out.push_back({"scene_add", args, why, std::string(why) == "step" ? 0.09_r : 0.0_r});
    };
    const Entity* before = nullptr; // the newest alike shape made before it
    for (const Entity& e : g.entities) {
        if (&e == last) break;
        if (alike(e, *last)) before = &e;
    }
    if (before && length(last->position - before->position) > 1e-3_r) offer(2.0_r * last->position - before->position, last->rotationDeg, "step");
    // The base of the mirrors: the body the shape stands on or against, not one of its row (alike) and not the floor.
    const Entity* base = nullptr;
    for (const Entity& e : g.entities)
        if (&e != last && !e.locked && !alike(e, *last) && boxDistance(e, last->position) <= reach &&
            (!base || boxDistance(e, last->position) < boxDistance(*base, last->position)))
            base = &e;
    if (!base) return out;
    const Quaternion turn = entityRotation(*base);
    const Vector3 local = turn.conjugate().rotate(last->position - base->position);
    const Vector3 up = turn.conjugate().rotate(entityRotation(*last).rotate(Vector3(0.0_r, 1.0_r, 0.0_r)));
    static const struct {
        int axes; // bits: x 1, z 4 of the base's own frame - the planes through its up: the same face or the side across
        const char* why;
    } kMirrors[] = {{1, "mirror x"}, {4, "mirror z"}, {5, "mirror xz"}};
    for (const auto& m : kMirrors) {
        Vector3 p = local, u = up;
        bool moved = true;
        for (int k = 0; k < 3; ++k)
            if (m.axes & (1 << k)) moved = moved && std::fabs(p[k]) > 1e-3_r, p[k] = -p[k], u[k] = -u[k];
        if (moved) offer(base->position + turn.rotate(p), FaceFrame(turn.rotate(u)).degrees(), m.why);
    }
    return out;
}

} // namespace ke
