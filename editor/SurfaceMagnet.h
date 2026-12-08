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
// A force of «Сила ▾» chosen with the magnet on is what it puts next instead (setForce): a click puts it at the place, one
// call of scene_add_force {shape, mode, body, at, axis} - a push or a thrust the body's own, into the face (Tab: out of it),
// at that point, so off the centre it turns the body; a torque about the face's normal, or along the edge taken; a blast or a
// pull a field round the point. Its ghost is the force's own mark, made by the core on a copy of the scene: what the click makes.
//
// A rope or a spring of «Сила ▾» (setTether) is drawn between two places: pressed on a face, dragged to a face of another body
// or into the air (a point of the world on the plane through the first facing the eye), released - one call of assembly_joint
// {type: rope|spring, a, b, anchor, to}. Its ghost is its own glyph, a rope straight, a spring coiled. A face snaps the far end
// only when it is not far behind that plane (else a rope dragged up over the floor would land on the floor far away); the
// floor and any still obstacle (a collider with no body) hold it as the world does. Of two bodies the lower end is a - it
// hangs - and the higher b: a shape that was geometry only becomes a body, b's fixed, whichever way it was dragged.
//
// Held with it (setJoint, setMirror), «Сустав ▾» and «Отразить ▾» are words of one phrase: a click puts the shape, joined to the
// body there and mirrored to the other side, in one undo step - «На грань + Шарнир + Слева направо» makes a car's wheel pair.
//
// It shares the view's magnet mode with MagnetController (links with joints) and «Сустав» (JointTool): one of the three at a time.
// Everything goes through the API (EditorOps), as an agent's or a script's call would: the shape made is scene_add
// {position, size, axis}, its axis the one a joint there would take too.
#include <QJsonObject>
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
struct CreateWhat;

class SurfaceMagnet : public QObject {
    Q_OBJECT
public:
    enum Source { Point, Centre, Edge, Corner, Sources }; // which place of the face: the list under the arrow, in its order
    // The picture's layers in the view's order, the last on top: the plane, the polygon, the ghost, the tilt, the frame, the
    // snap points, the anchor.
    enum Layer { Plane, Polygon, Ghost, Tilt, AxisX, Normal, AxisZ, Snaps, Anchor, MirrorShape, JointAxes, Layers };

    SurfaceMagnet(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent);
    QAction* action() const { return action_; } // the toolbar's button, on / off, named after the place chosen
    bool active() const { return active_; }
    bool takesWords() const { return active_ && !force_ && !tether_; } // the phrase: a shape takes a joint and a mirror, a force or a rope none
    void setActive(bool on);
    void setShape(ke::ShapeKind shape); // what it puts: the choice of «Фигура ▾»
    void setForce(ke::ForceShape shape, ke::ForceMode mode); // or a force of «Сила ▾»: its menu chosen with the magnet on
    void setTether(bool spring); // or a rope (a spring) of «Сила ▾»: the magnet goes on with it
    // Words held with it for the shape it puts (its phrase): a joint of «Сустав ▾» that holds the shape on the body (its kind;
    // auto - by the place: a corner a ball, else a hinge about the place's axis), a mirror of «Отразить ▾» that makes the shape's
    // image too, across `normal` through the centre of the body's mechanism (zero: none). Off, the magnet lets both go.
    void setJoint(const QString& kind);
    void setMirror(const ke::Vector3& normal);
    void setPhysicsWords(bool rigid, bool collider);
    QString phrase() const; // the held words as the status line says them: « + шарнир + отражение», empty without

signals:
    void statusMessage(const QString& text); // empty: the magnet has nothing to say
    void started();                          // turned on: the other two tools of the view go off
    void wordsChanged(bool takes);           // takesWords() may have changed: the buttons that cannot join the phrase grey

private:
    // The place taken on the face: the anchor and the axis; centred - the primitive's centre on the anchor, else standing on it.
    struct Target {
        bool found = false, centred = false;
        ke::Vector3 anchor{0.0f}, axis{0.0f}, normal{0.0f}; // normal: the face's under the mouse
        uint32_t body = 0;                                  // the shape that face is of
        std::vector<SnapCandidate> snaps; // the face's places of the kind chosen
        int chosen = -1;                  // the one taken among them
    };
    QMenu* buildMenu();
    Target targetOf(const ToolPlace& place) const;
    CreateWhat shapeAt(const Target& target) const;
    std::vector<LineLayer> picture(const ToolPlace& place, const Target& target) const;
    void preview(QPointF pos);
    void press(QPointF pos);
    void drag(QPointF pos);
    void release(QPointF pos);
    void draw(const Target& target, QPointF pos, bool held);
    ke::Vector3 jointAxis(const Target& target) const; // the phrase's joint: the axis A picked among the core's (jointAxes)
    QString jointWord() const;                         // the joint word held, the place's guess for ★
    QJsonObject forceArgs(const Target& target) const; // scene_add_force's arguments for the force at the place
    QString forceWords() const;                        // which way it acts, in the window's words
    void showForce(const ToolPlace& place, const Target& target); // its ghost and the status line
    void pull(QPointF pos);
    void putForce(const Target& target);
    void stretch(QPointF pos); // a rope's or a spring's far end follows the mouse
    void putTether();
    bool stillObstacle(uint32_t id) const;
    void key(int key);
    bool hasShapeWords() const { return rigidWord_ || colliderWord_ || !joint_.isEmpty() || ke::length2(mirror_) > 0; }
    void wordsMayChange(); // what it puts or whether it is on changed: the words it cannot take go
    void pick(int source);

    EditorOps* ops_;
    SceneBuilder* builder_;
    Viewport* view_;
    QAction* action_ = nullptr;
    std::array<QAction*, Sources> sourceActs_{};
    ke::ShapeKind shape_ = ke::ShapeKind::Box;
    bool force_ = false, flip_ = false; // a force is what it puts, not shape_; Tab: the other way
    ke::ForceShape forceShape_ = ke::ForceShape::Directional;
    ke::ForceMode forceMode_ = ke::ForceMode::Impulse;
    int source_ = Point;
    bool active_ = false, hasLast_ = false;
    QPointF last_, pressed_; // the mouse's last place; where the left button went down
    ToolPlace pressedPlace_;  // the face under that press
    Target pressedOn_;        // the place there: a drag draws from it, a force goes there
    float pulled_ = 0;        // a force's drag off the face, m: a push's arrow, a field's radius; 0 - a click, the core's sizes
    int tether_ = 0;          // 1 a rope, 2 a spring is what it puts (not shape_ or a force)
    bool rigidWord_ = false, colliderWord_ = false;
    QString joint_;           // held: the joint's kind (empty: none)
    int axisPick_ = 0;        // A: which of the joint's axes, the likeliest first
    ke::Vector3 mirror_{0.0f}; // held: the mirror's normal (zero: none)
    bool stretched_ = false;  // ... dragged out: its far end is end_, on endBody_ (0: the world, in the air)
    ke::Vector3 end_{0.0f};
    uint32_t endBody_ = 0;
};
