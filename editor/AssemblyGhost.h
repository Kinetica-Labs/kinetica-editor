#pragma once
// What the view's two assembly tools share - the magnet (MagnetController: a ready link on a face) and «Сустав» (JointTool:
// two standing parts joined): the shape under the mouse with its polygon's normal, a part's ghost as edges that its joint
// moves (swings, slides, wobbles), an arrow drawn in the world, and the vectors of the API's JSON. The tools themselves
// are in their own files.
#include "math/Math.h"
#include "scene/Visuals.h"

#include <QJsonArray>
#include <QPointF>

#include <array>
#include <cstdint>
#include <vector>

class EditorOps;
class SceneBuilder;
class Viewport;
struct GizmoView;
namespace ke {
struct Entity;
struct SceneGraph;
}

struct ToolPlace {
    uint32_t target = 0;
    ke::Vector3 point{0.0f}, normal{0.0f};
    std::array<ke::Vector3, 3> polygon{}; // the mesh's triangle the ray crossed, its corners in the world
    bool found = false;
};
ToolPlace placeUnder(SceneBuilder* builder, Viewport* view, QPointF pos); // the shape under the mouse: its point, polygon and normal

// The places a tool snaps to on the shape under the mouse, as «Сустав» and «На грань» offer them: a box face's centre (along
// its normal), its four edges (a segment, along it), its four corners (along the normal); another mesh's face centre
// (assembly_snap). A cylinder or a sphere: none - each tool has its own rule for them. `face`: a box face's two directions.
struct SnapCandidate {
    enum Kind { Centre, Edge, Corner };
    ke::Vector3 point{0.0f}, axis{0.0f};
    Kind kind = Centre;
    ke::Vector3 from{0.0f}, to{0.0f}; // an edge's ends
};
std::vector<SnapCandidate> snapCandidates(SceneBuilder* builder, EditorOps* ops, const ToolPlace& p, std::array<ke::Vector3, 2>* face = nullptr);
// The candidate nearest the mouse (at `at` on screen) within `px` - an edge by its segment, a corner or the centre near it
// winning - and the point taken on it: on an edge the one under the mouse, its middle only within 12 px of its cross. Null:
// none near enough.
const SnapCandidate* nearestSnap(const std::vector<SnapCandidate>& candidates, const GizmoView& view, const ke::Vector3& at, float px, ke::Vector3& point);

// A part's ghost: its edges as point pairs and the joint that moves it - every freedom it has; a wheel's turn goes round.
struct GhostPart {
    std::vector<ke::Vector3> points;
    ke::JointVis joint;
    bool spins = false;
    float travel = 0; // how far a free travel goes [m]
};
// The edges of an entity: a box's twelve; any other shape's mesh, every triangle's (its box when too fine to redraw).
std::vector<ke::Vector3> ghostEdges(const ke::SceneGraph& g, const ke::Entity& e);
// The parts moved as their joints let them at `phase` (s), each freedom at its own pace: a turn swings ±30° (±20° when it
// has others; within its limits; a wheel's spins), a travel goes out and back (over its limits) - a hinge swings, a slider
// slides, a cylinder turns as it slides, a ball wobbles, a weld stays. x y z 0 per point, for Viewport::setMagnetPreview.
std::vector<float> ghostLines(const std::vector<GhostPart>& parts, float phase);

// An arrow from `a` to `b`: the shaft and a head of two strokes `head` long, in the plane facing the eye.
void appendArrow(std::vector<float>& lines, const ke::Vector3& a, const ke::Vector3& b, const ke::Vector3& eye, float head);
ke::Vector3 across(const ke::Vector3& axis); // any unit direction square to the axis

QJsonArray jsonOf(const ke::Vector3& v);
ke::Vector3 vecOf(const QJsonValue& v);
