#pragma once
// Mouse interaction strategies for the Viewport (Strategy pattern): the viewport forwards mouse
// events to the active tool - the camera, grabbing a body in play, editing, the assembly magnet,
// making shapes - so a new tool plugs in without touching it.
// Which button moves the camera is the control scheme's business (ControlScheme.h); the tools ask
// the viewport for it, so the left button never moves the camera unless Alt is held.

#include "ColliderGuides.h"
#include "ControlScheme.h"
#include "Gizmo.h"
#include "OrbitCamera.h"
#include "scene/FaceFrame.h"
#include "scene/SceneGraph.h"

#include <QPoint>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <QVector3D>

#include <vector>

class QKeyEvent;
class QMouseEvent;
class Viewport;

class ViewportTool {
public:
    virtual ~ViewportTool() = default;
    virtual void press(Viewport&, QMouseEvent*) {}
    virtual void move(Viewport&, QMouseEvent*) {}
    virtual void release(Viewport&, QMouseEvent*) {}
};

// The camera: what a drag does is decided at the press from the button, the keys held and the
// scheme - orbit around the point under the cursor (it stays where it is on screen), pan, zoom, or
// look around in place. While the right button is held and W A S D fly the camera, a drag looks
// around instead of orbiting.
// A plugin's tool (PluginHost: @command(tool=True)): a left click - not a drag - is where it acts; the point, the
// surface's normal and the object under the mouse go to its command (Viewport::clickTool). A tool whose command takes
// `to` is a drag: from the press to the release, a line between them meanwhile
// (Viewport::dragTool); its click is a drag of no length.
class PluginTool : public ViewportTool {
public:
    void press(Viewport&, QMouseEvent* e) override;
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;
    bool dragging() const { return dragging_; }
    QPointF from() const { return pressed_; }
    QPointF to() const { return now_; }

private:
    QPointF pressed_, now_;
    bool dragging_ = false;
};

class CameraTool : public ViewportTool {
public:
    void press(Viewport& v, QMouseEvent* e) override;
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;
    CameraMove active() const { return move_; }

private:
    QPoint last_;
    CameraMove move_ = CameraMove::None;
    QVector3D pivot_;
};

// Play mode: the left button grabs a body of the running world with a mouse joint - the cursor ray
// picks the body (its mesh), the hit point becomes the anchor, and dragging moves the target on the
// plane through the anchor facing the camera. Other buttons (and Alt+left) move the camera.
class GrabTool : public ViewportTool {
public:
    void press(Viewport& v, QMouseEvent* e) override;
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;

private:
    bool grabbing_ = false;
    ke::Vector3 planePoint_, planeNormal_;
    CameraTool camera_;
};

// An IK goal taken by the mouse while the scene plays: its centre follows in the plane across the view through the
// point taken; with Ctrl held at the press the drag turns it - about the view's up for a sideways drag, about its right
// for an up-down one, half a degree a pixel. Every step the viewport says goalDragged; the scene builder puts the goal
// there by the core's assembly_goal_pose, and the arm follows by its motors.
class GoalTool : public ViewportTool {
public:
    void begin(Viewport& v, QMouseEvent* e, uint32_t goal, const ke::Vector3& taken);
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;

private:
    uint32_t goal_ = 0;
    bool turning_ = false, moved_ = false;
    QPointF from_;
    ke::Vector3 taken_, centre_, position_;
    ke::Quaternion turn_, now_;
};

// Edit mode (the scene builder, nothing simulated):
//   left button - on a gizmo handle: drag it; a click on an object selects it (again on the same
//     spot: the one behind it; Shift or Ctrl + click adds or takes it away); a click on empty space
//     selects nothing; a drag from empty space draws a selection box (Shift adds, Ctrl takes away);
//     Shift + drag of an object slides it across the floor; Shift held when a handle drag starts
//     clones the selection (the popover asks how many); Shift pressed during a drag is "finer";
//   right button - a click opens the menu, a drag moves the camera (the scheme says how);
//   middle button, Alt + any button - the camera.
// With no button pressed the handle or object under the mouse is highlighted. During a keyboard
// transform the left button confirms it and the right one cancels it.
class EditTool : public ViewportTool {
public:
    void press(Viewport& v, QMouseEvent* e) override;
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;
    bool boxSelecting() const { return box_; }
    bool cloning() const { return cloning_; } // this handle drag began with Shift: it clones
    QRectF boxRect() const { return QRectF(pressPos_, boxEnd_).normalized(); }
    // A collider point being dragged (the collider mode): which, as it was when pressed; Esc puts it back.
    bool draggingHandle() const { return handle_ >= 0; }
    int draggedIndex() const { return handle_; }
    const ShapeHandle& draggedHandle() const { return handleStart_; }
    ke::Vector3 draggedTo() const { return handleAt_; } // where it is now (the value next to the cursor)
    void cancelHandle(Viewport& v);

private:
    bool pressTransform(Viewport& v, QMouseEvent* e); // a keyboard transform or a handle drag takes the press
    void pressLeft(Viewport& v, QMouseEvent* e);
    bool moveGizmo(Viewport& v, QMouseEvent* e);      // true: the gizmo took the move
    void startLeftDrag(Viewport& v, QMouseEvent* e);  // a floor slide or the selection box
    void hover(Viewport& v, QMouseEvent* e);
    void startFloorDrag(Viewport& v, QMouseEvent* e);

    int handle_ = -1;                         // a point pressed: the drag reports where the mouse takes it (Viewport::handlePoint)
    ShapeHandle handleStart_;                 // ... its line as it was when pressed: the thing moves under it, the line not
    ke::Vector3 handleAt_;
    GizmoHandle pending_ = GizmoHandle::None; // a handle pressed; the drag starts after 3 px
    bool floorDrag_ = false;                  // Shift+drag of an object (Shift is not "fine" then)
    bool pressShift_ = false;                 // Shift was down at the left press
    bool cloning_ = false;                    // the handle drag clones (Shift at its start)
    bool cloneShiftHeld_ = false;             // ... and that Shift is still down: not "finer" yet
    bool clickPending_ = false, rightClickPending_ = false, box_ = false;
    uint32_t pressedEntity_ = 0;              // the object under the left press (0: empty space)
    QPointF pressPos_, rightPressPos_, boxEnd_;
    ke::Vector2 virtualMouse_, lastMouse_;    // Shift slows a handle drag to a tenth of the mouse
    CameraTool camera_;
};

// The assembly magnet (edit mode; the window answers its signals): with no button pressed the face under the mouse shows
// where a new link would go; the left button pressed there opens the pie of ready links, the drag
// picks one, the release puts it (a release without a drag: the suggested one). The other buttons
// (and Alt + left) move the camera.
class MagnetTool : public ViewportTool {
public:
    void press(Viewport& v, QMouseEvent* e) override;
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;

private:
    bool clickPending_ = false; // the left button went down on the magnet's business
    QPointF pressPos_;
    CameraTool camera_;
};

// Separate strokes so the reflected shape and the actual joint axes remain legible through the support.
struct ShapeGuides {
    std::vector<float> outline, image, axes;
    void clear() { outline.clear(); image.clear(); axes.clear(); }
};

// What the creation mode makes: a shape of «Фигура ▾», a light of «Свет ▾» or a camera.
struct CreateWhat {
    enum class Kind { Shape, Light, Camera };
    Kind kind = Kind::Shape;
    ke::ShapeKind shape = ke::ShapeKind::Box;
    ke::LightKind light = ke::LightKind::Point;
    bool target = false; // a camera that always looks at its target: the object (or point) its third click aims at
    // The magnet «На грань»'s phrase (SurfaceMagnet.h): the shape put on body `on`, at the face through `face` with `normal`;
    // held with it a joint of kind `joint` (empty: none) that holds it there, and a mirror across `mirror` (zero: none)
    // through `mirrorAt` that makes its image too - all one undo step (MainWindow::addDrawn).
    uint32_t on = 0;
    QString joint;
    ke::Vector3 face{0.0f}, normal{0.0f}, jointAxis{0.0f}, mirror{0.0f}, mirrorAt{0.0f};
    ke::Vector3 readySize() const;
    ke::Vector3 readyCentre(const ke::Vector3& anchor, const ke::FaceFrame& frame, bool centred) const;
    ke::Vector3 jointAnchor(const ke::Vector3& centre) const;
    void shapeGuides(ShapeGuides& guides, const ke::Vector3& centre, const ke::Vector3& size, const ke::FaceFrame& frame) const;
};

// Where a drawing begins when the magnet «На грань» hands it over (SurfaceMagnet.h): the place on a face and the face's frame;
// centred - a shape of the default size goes with its centre there (an edge's, a corner's place), else stands on it.
struct DrawStart {
    ke::Vector3 at{0.0f};
    ke::FaceFrame frame;
    bool centred = false;
    QPointF press;     // the mouse over the place
    bool held = false; // the button still down (a drag): its release ends the first step; up (a click): the next click does
};

// Making a thing with the mouse (edit mode), in steps - the same on the floor and, handed over by the magnet «На грань»
// (SurfaceMagnet.h, begin), on any face in its frame:
//   a box, a plane: a corner, the opposite corner, (the box) its height;
//   a cylinder, a cone: the centre, the radius, the height; a sphere: the centre, the radius;
//   a lamp: its place, its height; the sun, a spot, a camera: the place, the height, where it looks.
// Each step ends with a click, or with the release of a drag begun at the step before (press, drag, release: the footprint
// at once). The words go where the eyes are: by the cursor what the step sets and its size, what a click does now, the keys
// of a size typed (label: «Радиус 0.12 м / щелчок — высота / 0–9 Enter — размер числом»); the status bar holds the same in
// one line with the step and the keys (hint: «Цилиндр · шаг 2/3 ●●○ · радиус 0.12 м · ...»). A size may be typed instead while its
// step goes - digits, a point or a comma for the decimals, a box's two sides apart by a space or ';' -, Enter takes it. A
// second click on the first one's spot before the footprint has a size puts the ready shape - 0.2 m, a plane 1 m - standing
// there. A place starts on the surface under the cursor - the top of an object (its face looks mostly up), else the floor y = 0 -
// where a small cross waits; on a face handed over, the footprint lies in its plane and the height goes along its normal (the
// shape made turned so). The height follows the mouse along that up through its foot as the view shows it. The thing being made
// is drawn as a wireframe; Ctrl snaps to 5 cm; Backspace goes a step back; Esc or a right
// click drops the thing begun, and with nothing begun leaves the mode (the magnet's: back to the magnet). The middle button,
// Alt + any button and a right drag move the camera. Done, the viewport emits `created` and the window makes it with one API
// call (one undo step, one console line). One thing made, the mode ends (the new thing selected, the gizmo back): a newcomer is
// not left in a tool that starts the next one; Shift held keeps it on for one more.
class CreateTool : public ViewportTool {
public:
    void press(Viewport& v, QMouseEvent* e) override;
    void move(Viewport& v, QMouseEvent* e) override;
    void release(Viewport& v, QMouseEvent* e) override;
    void reset();                                              // waiting for the first click, nothing drawn
    void begin(Viewport& v, const DrawStart& start); // the first step done on a face
    bool takes(const CreateWhat& what, const QKeyEvent* e) const; // the key belongs to a size typed now (not to the window's shortcuts)
    bool type(Viewport& v, const QKeyEvent* e);                  // a key of a size typed; Enter ends the step with it (false: not one)
    bool back(Viewport& v);                                    // Backspace: a step back (false: nothing begun)
    bool cancel(Viewport& v);                                  // Esc: the thing begun dropped (false: nothing begun)
    const ShapeGuides& guides() const { return guides_; }
    QString hint(const CreateWhat& what) const;                // the status bar: the step, its words, the keys - one line
    QString label(const CreateWhat& what) const;               // by the cursor: the step's words, a line each

private:
    enum class Step { Place, Base, Height, Aim }; // the first click; the footprint; the height; where it looks
    std::vector<Step> stepsOf(const CreateWhat& what) const;
    QString nameOf(const CreateWhat& what, Step step) const; // what the step sets: «радиус», «высота»
    QStringList words(const CreateWhat& what) const;         // what it sets and its size, what a click does, the typing keys
    bool surfaceAt(Viewport& v, const QPointF& pos, ke::Vector3& at) const; // a top face or the floor
    bool done(const CreateWhat& what) const;                // the step now has a size worth keeping
    void made(Viewport& v, const CreateWhat& what, const QPointF& pos, bool snap); // emitted; the mode ends unless Shift
    void readyMade(Viewport& v, const QPointF& pos, bool snap);                    // a click: the shape of its default size
    void confirm(Viewport& v, const QPointF& pos, bool snap); // the step ends there: the next one, or made
    void advance(Viewport& v, const CreateWhat& what, const QPointF& pos, bool snap); // the step ends with its size: the next, or made
    void track(Viewport& v, const QPointF& pos, bool snap);   // the step now to the cursor, the ghost
    void build(Viewport& v, bool snap);                       // the thing and its ghost from the steps' points and height
    void mark(Viewport& v, const ke::Vector3& at, float pixels); // a cross on the floor's plane, `pixels` across

    int step_ = 0;                            // index into stepsOf: 0 waits for the first click
    ke::Vector3 start_{0.0f}, end_{0.0f};     // the first click on the surface; the footprint's far point
    ke::Vector3 target_{0.0f};                // where a light or a camera looks
    ke::FaceFrame frame_;                     // the footprint's plane (x, z) and the height's way (up): the floor's, or a face's given
    float height_ = 0;
    bool given_ = false, centred_ = false;    // the first step was the magnet's (begin): back to it when dropped; its DrawStart::centred
    bool again_ = false;                      // the press was on the first click's spot, the footprint sizeless: its release puts the ready one
    QString typed_;                           // a size typed during the step: "0.4 0.3"
    bool armed_ = false, rightClick_ = false; // a left press of this tool; a right press that may be a click
    bool keep_ = false;                       // Shift held at the last press or release: the mode stays after this one
    QPointF pressPos_, risePos_, rightPos_, lastPos_;
    ke::Vector3 position_{0.0f}, size_{0.0f}; // the shape as it stands now: its centre and size; a light's place
    ShapeGuides guides_;
    CameraTool camera_;
};
