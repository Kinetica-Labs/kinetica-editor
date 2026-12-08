// The assembly tools' shared pieces (AssemblyGhost.h): the pick under the mouse, the ghost's edges and its motion, an
// arrow, the API's vectors.
#include "AssemblyGhost.h"

#include "EditorOps.h"
#include "Gizmo.h"

#include "JointGlyphs.h"
#include "SceneBuilder.h"
#include "Viewport.h"

#include "math/ElementaryFunctions.h"
#include "scene/SceneGraph.h"

#include <QJsonObject>

#include <algorithm>
#include <cmath>

using ke::Vector3;

ToolPlace placeUnder(SceneBuilder* builder, Viewport* view, QPointF pos) {
    ToolPlace p;
    PickHit hit;
    if (!builder->pickShape(view->camera().screenRay(pos, view->size()), hit)) return p;
    return {hit.id, hit.point, hit.normal, hit.polygon, true};
}

std::vector<SnapCandidate> snapCandidates(SceneBuilder* builder, EditorOps* ops, const ToolPlace& p, std::array<Vector3, 2>* face) {
    std::vector<SnapCandidate> out;
    const ke::Entity* e = p.found ? ke::findEntity(builder->graph(), p.target) : nullptr;
    if (!e) return out;
    if (e->shape == ke::ShapeKind::Box) {
        const ke::Quaternion q = ke::entityRotation(*e);
        const Vector3 local = q.conjugate().rotate(p.normal), unit[3] = {Vector3(1, 0, 0), Vector3(0, 1, 0), Vector3(0, 0, 1)};
        const float half[3] = {0.5f * float(e->size.x), 0.5f * float(e->size.y), 0.5f * float(e->size.z)};
        const auto world = [&](const Vector3& v) { return e->position + q.rotate(v); };
        const float n[3] = {float(local.x), float(local.y), float(local.z)};
        const int k = std::fabs(n[0]) >= std::fabs(n[1]) && std::fabs(n[0]) >= std::fabs(n[2]) ? 0 : std::fabs(n[1]) >= std::fabs(n[2]) ? 1 : 2;
        const int i = (k + 1) % 3, j = (k + 2) % 3;
        const Vector3 centre = unit[k] * (n[k] < 0 ? -half[k] : half[k]);
        const Vector3 u = q.rotate(unit[i]), v = q.rotate(unit[j]);
        if (face) *face = {u, v};
        out.push_back({world(centre), p.normal, SnapCandidate::Centre});
        for (float side : {-1.0f, 1.0f}) {
            const Vector3 alongJ = centre + unit[i] * (side * half[i]), alongI = centre + unit[j] * (side * half[j]);
            out.push_back({world(alongJ), v, SnapCandidate::Edge, world(alongJ - unit[j] * half[j]), world(alongJ + unit[j] * half[j])});
            out.push_back({world(alongI), u, SnapCandidate::Edge, world(alongI - unit[i] * half[i]), world(alongI + unit[i] * half[i])});
            for (float other : {-1.0f, 1.0f})
                out.push_back({world(centre + unit[i] * (side * half[i]) + unit[j] * (other * half[j])), p.normal, SnapCandidate::Corner});
        }
    } else if (e->shape != ke::ShapeKind::Cylinder && e->shape != ke::ShapeKind::Sphere) {
        const QJsonObject snap = ops->runNow("assembly_snap", {{"target", int(p.target)}, {"point", jsonOf(p.point)}, {"normal", jsonOf(p.normal)}});
        if (snap.value("ok").toBool()) out.push_back({vecOf(snap.value("anchor").toArray()), p.normal, SnapCandidate::Centre});
    }
    return out;
}

const SnapCandidate* nearestSnap(const std::vector<SnapCandidate>& candidates, const GizmoView& view, const Vector3& at, float px, Vector3& point) {
    const ke::Vector2 mouse = view.project(at);
    const SnapCandidate* best = nullptr;
    float nearest = px;
    for (const SnapCandidate& c : candidates) {
        float d = float(ke::length(view.project(c.point) - mouse));
        if (c.kind == SnapCandidate::Edge) { // the distance to the edge's segment on screen
            const ke::Vector2 a = view.project(c.from), b = view.project(c.to), ab = b - a;
            const float t = std::clamp(float(ke::dot(mouse - a, ab)) / std::max(float(ke::dot(ab, ab)), 1e-6f), 0.0f, 1.0f);
            d = float(ke::length(mouse - (a + ab * t))) + 4.0f; // a corner or the centre nearby wins
        }
        if (d < nearest) nearest = d, best = &c, point = c.point;
    }
    // On an edge the point is where the mouse points along it (the end of a lever, if that is where it points) - the edge's
    // middle only within 12 px of its cross.
    if (best && best->kind == SnapCandidate::Edge && float(ke::length(view.project(best->point) - mouse)) > 12.0f) {
        const Ray ray = view.ray(mouse);
        const Vector3 along = best->to - best->from, w0 = best->from - ray.origin;
        const float a = float(ke::dot(along, along)), b = float(ke::dot(along, ray.dir)), d = float(ke::dot(along, w0)), e = float(ke::dot(ray.dir, w0));
        const float denom = a - b * b;
        if (denom > 1e-9f) point = best->from + along * std::clamp((b * e - d) / denom, 0.0f, 1.0f);
    }
    return best;
}

std::vector<Vector3> ghostEdges(const ke::SceneGraph& g, const ke::Entity& e) {
    const ke::Quaternion q = ke::entityRotation(e);
    const ke::TriMesh m = e.shape == ke::ShapeKind::Box ? ke::TriMesh() : ke::entityLocalMesh(e, g.baseDirectory);
    std::vector<Vector3> out;
    if (m.triangles.empty() || m.triangles.size() > 3000) {
        std::vector<float> lines;
        appendBoxEdges(lines, e.position, q, e.size);
        for (size_t i = 0; i + 4 <= lines.size(); i += 4) out.push_back(Vector3(lines[i], lines[i + 1], lines[i + 2]));
        return out;
    }
    for (const auto& t : m.triangles)
        for (int k = 0; k < 3; ++k) {
            out.push_back(e.position + q.rotate(m.positions[t[k]]));
            out.push_back(e.position + q.rotate(m.positions[t[(k + 1) % 3]]));
        }
    return out;
}

std::vector<float> ghostLines(const std::vector<GhostPart>& parts, float phase) {
    std::vector<float> lines;
    for (const GhostPart& g : parts) {
        const ke::JointVis& j = g.joint;
        int turns = 0;
        for (int d = 3; d < 6; ++d) turns += j.motion[d] != ke::JointMotion::Locked;
        ke::Quaternion q;
        Vector3 shift(0.0f);
        for (int d = 0; d < 6; ++d) {
            if (j.motion[d] == ke::JointMotion::Locked) continue;
            Vector3 e(0.0f);
            e[d % 3] = 1;
            const Vector3 along = j.frameB.rotate(e);
            const float wave = ke::sin((3.0f + 0.6f * float(d)) * phase + 1.3f * float(d));
            const bool limited = j.motion[d] == ke::JointMotion::Limited;
            const float lo = float(j.lowers[d]), hi = float(j.uppers[d]), swing = turns > 1 ? 0.35f : 0.5f;
            if (d < 3) shift = shift + along * (limited ? 0.5f * (lo + hi) + 0.5f * (hi - lo) * wave : 0.5f * g.travel * (1.0f + wave));
            else q = ke::Quaternion::fromAxisAngle(along, g.spins && d == 3 ? 3.0f * phase : limited ? 0.5f * (lo + hi) + std::min(0.5f * (hi - lo), swing) * wave : swing * wave) * q;
        }
        for (const Vector3& p : g.points) {
            const Vector3 m = j.anchorB + q.rotate(p - j.anchorB) + shift;
            lines.insert(lines.end(), {m.x, m.y, m.z, 0});
        }
    }
    return lines;
}

void appendArrow(std::vector<float>& lines, const Vector3& a, const Vector3& b, const Vector3& eye, float head) {
    const Vector3 d = ke::normalize(b - a), side = ke::normalize(ke::cross(d, eye - b));
    lines.insert(lines.end(), {a.x, a.y, a.z, 0.0f, b.x, b.y, b.z, 0.0f});
    for (float k : {-1.0f, 1.0f}) {
        const Vector3 t = b - d * head + side * (0.5f * k * head);
        lines.insert(lines.end(), {b.x, b.y, b.z, 0.0f, t.x, t.y, t.z, 0.0f});
    }
}

Vector3 across(const Vector3& axis) {
    const Vector3 a = ke::normalize(axis);
    return ke::normalize(ke::cross(a, std::fabs(a.y) < 0.9f ? Vector3(0, 1, 0) : Vector3(1, 0, 0)));
}

QJsonArray jsonOf(const Vector3& v) { return QJsonArray{double(v.x), double(v.y), double(v.z)}; }

Vector3 vecOf(const QJsonValue& v) {
    const QJsonArray a = v.toArray();
    return Vector3(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble()));
}
