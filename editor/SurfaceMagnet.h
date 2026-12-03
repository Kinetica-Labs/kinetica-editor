#pragma once
// The magnet «На грань» of the scene builder: the shape chosen in «Фигура ▾» put on a body, with no joint. Two operations,
// one after the other: «Фигура ▾» says what, the magnet says where - and its own list says which place of the face under
// the mouse it takes (the arrow, keys 1-4): the point itself, the face's centre, an edge, a corner (the snap points of
// «Сустав», AssemblyGhost.h). Every place is an anchor and an axis: on the point or the centre the primitive stands on the
// anchor along the face's normal; on an edge it is centred on it along the edge (a hinge's barrel), on a corner centred on
// it (a ball's). The ghost (0.2 m) shows it, and lines say why: the triangle of the mesh the ray crossed, its plane, the
// frame of the axis, its tilt from the world's vertical, the snap points of the kind chosen and, over all, the anchor - the
// point a joint to it would take. A click or a drag there draws it, as «Фигура ▾» draws on the floor (CreateTool): from the
// place, the footprint in the face's plane, then the height along its normal; a second click on the place before the footprint
// has a size puts the ready one the ghost shows. One undo step; Esc leaves.
//
// It shares the view's magnet mode with MagnetController (links with joints) and «Сустав» (JointTool): one of the three at a time.
// Everything goes through the API (EditorOps), as an agent's or a script's call would: the shape made is scene_add
// {position, size, axis}, its axis the one a joint there would take too.
#include <QObject>
#include <QPointF>

#include "AssemblyGhost.h"
#include "math/Math.h"
#include "scene/SceneGraph.h"

#include <array>
#include <vector>

class EditorOps;
class QAction;
class QMenu;
class SceneBuilder;
class Viewport;
struct LineLayer;

class SurfaceMagnet : public QObject {
    Q_OBJECT
public:
    enum Source { Point, Centre, Edge, Corner, Sources }; // which place of the face: the list under the arrow, in its order
    // The picture's layers in the view's order, the last on top: the plane, the polygon, the ghost, the tilt, the frame, the
    // snap points, the anchor.
    enum Layer { Plane, Polygon, Ghost, Tilt, AxisX, Normal, AxisZ, Snaps, Anchor, Layers };

    SurfaceMagnet(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent);
    QAction* action() const { return action_; } // the toolbar's button, on / off, named after the place chosen
    bool active() const { return active_; }
    void setActive(bool on);
    void setShape(ke::ShapeKind shape); // what it puts: the choice of «Фигура ▾»

signals:
    void statusMessage(const QString& text); // empty: the magnet has nothing to say
    void started();                          // turned on: the other two tools of the view go off

private:
    // The place taken on the face: the anchor and the axis; centred - the primitive's centre on the anchor, else standing on it.
    struct Target {
        bool found = false, centred = false;
        ke::Vector3 anchor{0.0f}, axis{0.0f};
        std::vector<SnapCandidate> snaps; // the face's places of the kind chosen
        int chosen = -1;                  // the one taken among them
    };
    struct Pose {
        ke::Vector3 position{0.0f}, size{0.0f}; // the primitive there: its centre and size
    };
    QMenu* buildMenu();
    Target targetOf(const ToolPlace& place) const;
    Pose poseOf(const Target& target) const;
    std::vector<LineLayer> picture(const ToolPlace& place, const Target& target, const Pose& pose) const;
    void preview(QPointF pos);
    void press(QPointF pos);
    void drag(QPointF pos);
    void release(QPointF pos);
    void draw(const Target& target, QPointF pos, bool held);
    void key(int key);
    void pick(int source);

    EditorOps* ops_;
    SceneBuilder* builder_;
    Viewport* view_;
    QAction* action_ = nullptr;
    std::array<QAction*, Sources> sourceActs_{};
    ke::ShapeKind shape_ = ke::ShapeKind::Box;
    int source_ = Point;
    bool active_ = false, hasLast_ = false;
    QPointF last_, pressed_; // the mouse's last place; where the left button went down
    Target pressedOn_;        // the place under that press: a drag draws from it
};
