// Auto-smooth and faceted normals for the viewer (see MeshNormals.h).
#include "MeshNormals.h"

#include "math/Real.h"

#include <array>
#include <cmath>
#include <map>

using ke::Vector3;

namespace {

// A mesh with this many triangles is a model whose facets are the tessellation of a smooth surface (a CAD export, a scan): flat, each tiny face lights on its own and the
// part looks hammered. Below it the facets are the design.
constexpr size_t kDenseTriangles = 2500;

// For every vertex, the one index all vertices at the same place share (the first of them).
std::vector<uint32_t> weldByPosition(const ke::TriMesh& m) {
    std::map<std::array<float, 3>, uint32_t> first;
    std::vector<uint32_t> welded(m.positions.size());
    for (uint32_t i = 0; i < uint32_t(m.positions.size()); ++i) {
        const Vector3& p = m.positions[i];
        welded[i] = first.emplace(std::array<float, 3>{p.x, p.y, p.z}, i).first->second;
    }
    return welded;
}

} // namespace

std::vector<Vector3> autoSmoothNormals(const ke::TriMesh& m, float creaseDegrees) {
    const size_t triangles = m.triangles.size();
    const std::vector<uint32_t> welded = weldByPosition(m);
    // Each face's unit normal, its normal times its area (big faces weigh more), and which faces
    // touch each (welded) point.
    std::vector<Vector3> unit(triangles), weighted(triangles);
    std::vector<std::vector<uint32_t>> facesAt(m.positions.size());
    for (size_t t = 0; t < triangles; ++t) {
        const auto& tri = m.triangles[t];
        const Vector3 c = ke::cross(m.positions[tri[1]] - m.positions[tri[0]], m.positions[tri[2]] - m.positions[tri[0]]);
        weighted[t] = c * 0.5f;
        unit[t] = ke::normalize(c);
        for (int k = 0; k < 3; ++k) facesAt[welded[tri[k]]].push_back(uint32_t(t));
    }
    // A corner: the faces at its point that bend less than the crease angle from its own face.
    const float creaseCos = std::cos(creaseDegrees * ke::kPi / 180.0f);
    std::vector<Vector3> normals(3 * triangles);
    for (size_t t = 0; t < triangles; ++t)
        for (int k = 0; k < 3; ++k) {
            Vector3 sum(0.0f);
            for (uint32_t f : facesAt[welded[m.triangles[t][k]]])
                if (ke::dot(unit[f], unit[t]) > creaseCos) sum += weighted[f];
            const Vector3 n = ke::normalize(sum);
            normals[3 * t + size_t(k)] = ke::length2(n) > 0 ? n : unit[t];
        }
    return normals;
}

std::vector<Vector3> meshNormals(const ke::TriMesh& m, bool smooth) {
    if (smooth || m.triangles.size() >= kDenseTriangles) return autoSmoothNormals(m);
    std::vector<Vector3> normals(3 * m.triangles.size());
    for (size_t t = 0; t < m.triangles.size(); ++t) normals[3 * t] = normals[3 * t + 1] = normals[3 * t + 2] = m.faceNormal(t);
    return normals;
}

std::vector<float> featureEdges(const ke::TriMesh& m, float creaseDegrees) {
    const std::vector<uint32_t> welded = weldByPosition(m);
    // Every edge (welded ends, smaller first) and the faces on it.
    std::map<std::pair<uint32_t, uint32_t>, std::vector<uint32_t>> faces;
    for (size_t t = 0; t < m.triangles.size(); ++t)
        for (int k = 0; k < 3; ++k) {
            const uint32_t a = welded[m.triangles[t][k]], b = welded[m.triangles[t][(k + 1) % 3]];
            if (a != b) faces[{std::min(a, b), std::max(a, b)}].push_back(uint32_t(t));
        }
    const auto collect = [&](float degrees) {
        const float creaseCos = std::cos(degrees * ke::kPi / 180.0f);
        std::vector<float> out;
        for (const auto& [edge, on] : faces) {
            // an outline (one face), a seam of many, or a fold sharper than the crease; a flat diagonal of a quad is not drawn
            const bool fold = on.size() != 2 || ke::dot(m.faceNormal(on[0]), m.faceNormal(on[1])) < creaseCos;
            if (!fold) continue;
            for (const uint32_t i : {edge.first, edge.second}) {
                const Vector3& p = m.positions[i];
                out.insert(out.end(), {p.x, p.y, p.z, 0.0f});
            }
        }
        return out;
    };
    std::vector<float> edges = collect(creaseDegrees);
    // A smooth shape - a sphere, a scan - has no crease at all: its tessellation is all there is to draw.
    return edges.size() < 6 * 8 ? collect(0.5f) : edges;
}
