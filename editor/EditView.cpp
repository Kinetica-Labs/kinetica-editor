// The scene graph drawn and picked as authored (see EditView.h).
#include <QDir>
#include "EditView.h"

#include "scene/Assembly.h"

#include <algorithm>
#include <cmath>

using namespace ke;

namespace {


// Geometry only (no role) is drawn muted: the colour half-way to a cool grey.
Vector3 displayColor(const Entity& e) {
    if (!entityIsGeometryOnly(e)) return e.color;
    return e.color * 0.55f + Vector3(0.56f, 0.59f, 0.64f) * 0.45f;
}

} // namespace

bool rayTriangle(const Vector3& o, const Vector3& d, const Vector3& a, const Vector3& b, const Vector3& c, float& t) {
    const Vector3 e1 = b - a, e2 = c - a, p = cross(d, e2);
    const float det = dot(e1, p);
    if (std::fabs(det) < 1e-12f) return false; // the ray runs along the triangle
    const float inv = 1.0f / det;
    const Vector3 s = o - a;
    const float u = dot(s, p) * inv;
    if (u < 0 || u > 1) return false;
    const Vector3 q = cross(s, e1);
    const float v = dot(d, q) * inv;
    if (v < 0 || u + v > 1) return false;
    t = dot(e2, q) * inv;
    return t > 0;
}

const EditView::Source& EditView::source(const SceneGraph& g, const Entity& e) {
    const std::string key = entityGeometryKey(e, g.baseDirectory);
    if (cache_.size() > 512 && !cache_.count(key)) cache_.clear(); // sizes left behind by scale drags
    Source& s = cache_[key];
    if (s.mesh) return s;
    s.key = key;
    s.mesh = std::make_shared<const TriMesh>(entityLocalMesh(e, g.baseDirectory));
    s.bounds = s.mesh->bounds();
    s.reach = length((s.bounds.lo + s.bounds.hi) * 0.5f) + length((s.bounds.hi - s.bounds.lo) * 0.5f);
    s.bvh.reset();
    if (s.mesh->triangles.size() > 2000) {
        s.bvh = std::make_shared<MeshBVH>();
        s.bvh->build(*s.mesh);
    }
    return s;
}

const EditView::Source& EditView::source(const SceneGraph& g, const Entity& e, Memo& memo) {
    if (memo.source && e.shape == memo.shape && e.size.x == memo.size.x && e.size.y == memo.size.y && e.size.z == memo.size.z &&
        (e.shape != ShapeKind::Mesh || e.meshFile == memo.meshFile))
        return *memo.source;
    const Source& s = source(g, e);
    memo = {&s, e.shape, e.size, e.shape == ShapeKind::Mesh ? e.meshFile : std::string()};
    return s;
}

std::shared_ptr<Frame> EditView::snapshot(const SceneGraph& g, const std::string& name, std::vector<uint32_t>& bodyEntity) {
    auto snap = std::make_shared<Frame>();
    const Vector3 w = g.world.size;
    snap->domain = AABB({-0.5f * w.x, 0.0f, -0.5f * w.z}, {0.5f * w.x, w.y, 0.5f * w.z});
    snap->sceneName = name;
    describeLights(g, *snap); // the scene's lights shade the authored scene as they will the played one
    bodyEntity.clear();
    world_ = worldEntities(g), worldOf_ = &g, ++worldStamp_;
    Memo memo;
    for (const Entity& e : world_) {
        if (!e.visible) continue;
        const Source& s = source(g, e, memo);
        if (s.mesh->triangles.empty()) continue; // an unreadable model file
        Frame::Body b;
        b.object = e.id;
        // The sphere gets smooth normals, a cylinder or cone smooth along its side; everything else, models included, keeps its
        // facets - a low-poly model smoothed looks like a blob (MeshNormals.h).
        b.smooth = e.shape == ShapeKind::Sphere;
        b.rounded = isRoundedShape(e.shape);
        b.pos = e.position;
        b.rot = entityRotation(e);
        b.color = displayColor(e);
        b.emission = e.emission;
        b.mesh = s.mesh;
        b.texture = e.texture;
        for (std::string* file : {&b.texture.file, &b.texture.heightFile, &b.texture.normalFile}) // a relative picture: from the scene file's folder
            if (!file->empty()) *file = QDir(QString::fromStdString(g.baseDirectory)).filePath(QString::fromStdString(*file)).toStdString();
        b.movable = false;
        b.opacity = e.goalOf ? (e.opacity < 1 ? float(e.opacity) : 0.1f) : e.targetOf ? 0.35f : float(e.opacity); // an IK goal: see-through, the hand it drives shows inside (0.3:
                                            // drawn on both faces it hid what the fingers did to a cube); a camera's target: a ghost cube
        b.marker = isHandle(e);             // intent, not matter: the robot's cameras never draw it
        b.goal = e.goalOf != 0;             // where the robot goes: shown with the marks hidden too
        snap->bodies.push_back(b);
        bodyEntity.push_back(e.id);
    }
    for (const WheelObject& w : g.wheels) { // a point wheel as authored: its tyre at the hub, the suspension extended
        if (!effectivelyVisible(g, w)) continue;
        Frame::Body b{};
        b.object = w.id;
        Quaternion frame;
        wheelPose(g, w, b.pos, frame);
        b.rot = frame * wheelMeshTurn();
        b.color = w.color;
        b.mesh = wheelMesh(w);
        b.movable = false;
        snap->bodies.push_back(b);
        bodyEntity.push_back(w.id);
    }
    return snap;
}

bool EditView::raycastLocal(const Source& s, const Vector3& o, const Vector3& d, float& t, int* triangle) const {
    Ray local{o, d};
    float tNear, tFar;
    if (!intersectBox(local, s.bounds, tNear, tFar)) return false;
    if (s.bvh) {
        RayHit hit;
        if (!s.bvh->raycast(o, d, kInf, hit)) return false;
        t = hit.t;
        if (triangle) *triangle = hit.triangle;
        return true;
    }
    t = kInf;
    const TriMesh& m = *s.mesh;
    for (size_t i = 0; i < m.triangles.size(); ++i) {
        const auto& tri = m.triangles[i];
        float ti;
        if (rayTriangle(o, d, m.positions[tri[0]], m.positions[tri[1]], m.positions[tri[2]], ti) && ti < t) {
            t = ti;
            if (triangle) *triangle = int(i);
        }
    }
    return t < kInf;
}

namespace {
// The hit polygon in the world: its corners, and its normal turned to face the ray (the side the mouse sees).
struct HitFace {
    Vector3 normal{0.0f};
    std::array<Vector3, 3> corners{};
};
HitFace hitFace(const TriMesh& m, int triangle, const Matrix3x3& R, const Vector3& origin, const Vector3& dir) {
    HitFace f;
    if (triangle < 0 || triangle >= int(m.triangles.size())) return f;
    const auto& tri = m.triangles[size_t(triangle)];
    for (int k = 0; k < 3; ++k) f.corners[size_t(k)] = origin + R * m.positions[tri[size_t(k)]];
    const Vector3 n = cross(f.corners[1] - f.corners[0], f.corners[2] - f.corners[0]);
    if (length(n) > 0) f.normal = normalize(dot(n, dir) > 0 ? n * -1.0f : n);
    return f;
}
} // namespace

void EditView::buildPickItems(const SceneGraph& g) {
    pickItems_.clear();
    pickItems_.reserve(world_.size());
    Memo memo;
    for (size_t i = 0; i < world_.size(); ++i) {
        const Entity& e = world_[i];
        if (!e.visible || e.locked) continue;
        const Source& s = source(g, e, memo);
        if (s.mesh->triangles.empty()) continue;
        pickItems_.push_back({e.position, s.reach, uint32_t(i)});
    }
    pickStamp_ = worldStamp_;
}

std::vector<PickHit> EditView::pickAll(const SceneGraph& g, const Ray& ray) {
    std::vector<PickHit> hits;
    world(g); // the expansion as the last snapshot left it (renewed for another graph)
    if (pickStamp_ != worldStamp_) buildPickItems(g);
    Memo memo;
    for (const PickItem& item : pickItems_) {
        const Vector3 oc = ray.origin - item.position; // the ray misses the sphere of the entity's bounds: nothing more to ask of it
        const float along = dot(oc, ray.dir);
        if (dot(oc, oc) - along * along > item.reach * item.reach) continue;
        const Entity& e = world_[item.index];
        const Source& s = source(g, e, memo);
        const Matrix3x3 R = entityRotation(e).toMatrix3x3(), Rt = R.transposed(); // the ray in the entity's frame
        float t;
        int triangle = -1;
        if (raycastLocal(s, Rt * (ray.origin - e.position), Rt * ray.dir, t, &triangle)) {
            const HitFace f = hitFace(*s.mesh, triangle, R, e.position, ray.dir);
            hits.push_back({e.id, t, ray.at(t), e.name, f.normal, f.corners});
        }
    }
    std::sort(hits.begin(), hits.end(), [](const PickHit& a, const PickHit& b) { return a.t < b.t; });
    return hits;
}

AABB EditView::worldBounds(const SceneGraph& g, const Entity& e) {
    const Source& s = source(g, e);
    const Matrix3x3 R = entityRotation(e).toMatrix3x3();
    AABB box;
    for (int k = 0; k < 8; ++k) {
        const Vector3 c(k & 1 ? s.bounds.hi.x : s.bounds.lo.x, k & 2 ? s.bounds.hi.y : s.bounds.lo.y, k & 4 ? s.bounds.hi.z : s.bounds.lo.z);
        box.expand(e.position + R * c);
    }
    return box;
}
