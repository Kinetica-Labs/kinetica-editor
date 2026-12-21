// What the mouse does in the view (see ViewportTools.h): the camera tool (orbit, pan, zoom, look
// around), the grab tool of play mode (a mouse joint on a body), the edit tool (select, box select,
// gizmo drags, Shift-clone, keyboard transforms), the assembly magnet's tool and making shapes.
#include "ViewportTools.h"
#include "UiLanguage.h"

#include "ColliderGuides.h"
#include "SceneMarkers.h"
#include "Viewport.h"
#include "scene/SceneActions.h"

#include <QKeyEvent>
#include <QLineF>
#include <QMouseEvent>

#include <algorithm>
#include <cmath>

static ke::Vector2 pixel(const QMouseEvent* e) { return ke::Vector2(float(e->position().x()), float(e->position().y())); }

// ---------------------------------------------------------------------------
// The camera
// ---------------------------------------------------------------------------
void CameraTool::press(Viewport& v, QMouseEvent* e) {
    last_ = e->pos();
    move_ = v.cameraMoveFor(e->button(), e->modifiers());
    if (move_ == CameraMove::Orbit) pivot_ = v.followedBody() ? v.camera().target() : v.pointUnderCursor(e->position());
    if (move_ == CameraMove::Dolly) pivot_ = v.camera().target();
    v.setOrbitPivot(pivot_, move_ == CameraMove::Orbit && !v.flying()); // the mark on the point it turns around
}

void CameraTool::move(Viewport& v, QMouseEvent* e) {
    const QPoint d = e->pos() - last_;
    last_ = e->pos();
    CameraMove m = move_;
    if (v.flying() && (m == CameraMove::Orbit || m == CameraMove::Look)) m = CameraMove::Look; // W A S D held: look around
    OrbitCamera& cam = v.camera();
    if (v.followedBody()) {
        if (m==CameraMove::Orbit || m==CameraMove::Look) cam.rotate(float(d.x()),float(d.y()));
        else if (m==CameraMove::Dolly) cam.zoom(float(-d.y())/40.0f);
        v.setOrbitPivot(cam.target(),m==CameraMove::Orbit);
        v.update(); return;
    }
    switch (m) {
    case CameraMove::Orbit: cam.orbitAround(pivot_, float(d.x()), float(d.y())); break;
    case CameraMove::Look: cam.orbitAround(cam.eye(), float(d.x()), float(d.y())); break;
    case CameraMove::Pan: cam.pan(float(d.x()), float(d.y())); break;
    case CameraMove::Dolly: cam.zoomToward(pivot_, float(-d.y()) / 40.0f); break;
    case CameraMove::None: return;
    }
    v.update();
}

void CameraTool::release(Viewport& v, QMouseEvent* e) {
    if (e->buttons() != Qt::NoButton) return;
    move_ = CameraMove::None;
    v.setOrbitPivot(pivot_, false);
}

// ---------------------------------------------------------------------------
// Play mode: grab a body
// ---------------------------------------------------------------------------
void GrabTool::press(Viewport& v, QMouseEvent* e) {
    if (e->button() == Qt::LeftButton && !(e->modifiers() & Qt::AltModifier)) {
        Ray ray = v.camera().screenRay(e->position(), v.size());
        int body;
        ke::Vector3 hit;
        const bool push = e->modifiers() == Qt::ShiftModifier;
        if (v.pickBody(ray, body, hit, !push)) {
            if (push) {
                // A single tap along the exact ray. sim_impulse addresses the scene object, not a physics index.
                for (const auto& link : v.snapshot()->bodies)
                    if (link.body == body) {
                        emit v.impulseRequested(link.object, hit, ray.dir * ke::Real(0.3));
                        break;
                    }
                return;
            }
            const QVector3D f = v.camera().forward();
            planeNormal_ = ke::Vector3(f.x(), f.y(), f.z());
            planePoint_ = hit;
            grabbing_ = true;
            emit v.grabStarted(body, hit);
            return;
        }
    }
    camera_.press(v, e);
}

void GrabTool::move(Viewport& v, QMouseEvent* e) {
    if (!grabbing_) {
        camera_.move(v, e);
        return;
    }
    Ray ray = v.camera().screenRay(e->position(), v.size());
    float denom = ke::dot(ray.dir, planeNormal_);
    if (std::fabs(denom) < 1e-6f) return;
    float t = ke::dot(planePoint_ - ray.origin, planeNormal_) / denom;
    if (t <= 0) return;
    emit v.grabMoved(ray.at(t));
}

void GrabTool::release(Viewport& v, QMouseEvent* e) {
    if (grabbing_ && e->button() == Qt::LeftButton) {
        grabbing_ = false;
        emit v.grabReleased();
    }
    camera_.release(v, e);
}

void GoalTool::begin(Viewport& v, QMouseEvent* e, uint32_t goal, const ke::Vector3& taken) {
    goal_ = goal, taken_ = taken, from_ = e->position(), moved_ = false;
    turning_ = e->modifiers() & Qt::ControlModifier;
    for (const ke::Frame::Body& b : v.snapshot()->bodies)
        if (b.marker && b.object == goal) centre_ = position_ = b.pos, turn_ = now_ = b.rot;
}

void GoalTool::move(Viewport& v, QMouseEvent* e) {
    if (!goal_ || (!moved_ && QLineF(e->position(), from_).length() < 3)) return;
    moved_ = true;
    if (turning_) {
        const QVector3D up = v.camera().up(), right = v.camera().right();
        const QPointF d = e->position() - from_;
        const ke::Real deg = ke::kPi / 360; // half a degree a pixel
        now_ = ke::Quaternion::fromAxisAngle({up.x(), up.y(), up.z()}, ke::Real(d.x()) * deg) *
               ke::Quaternion::fromAxisAngle({right.x(), right.y(), right.z()}, ke::Real(d.y()) * deg) * turn_;
    } else {
        const Ray ray = v.camera().screenRay(e->position(), v.size());
        const QVector3D f = v.camera().forward();
        const ke::Vector3 n(f.x(), f.y(), f.z());
        const float along = ke::dot(ray.dir, n);
        if (std::fabs(along) < 1e-6f) return;
        const float t = ke::dot(taken_ - ray.origin, n) / along;
        if (t <= 0) return;
        position_ = centre_ + (ray.at(t) - taken_);
    }
    emit v.goalDragged(goal_, position_, now_, false);
}

void GoalTool::release(Viewport& v, QMouseEvent* e) {
    if (e->button() != Qt::LeftButton || !goal_) return;
    if (moved_) emit v.goalDragged(goal_, position_, now_, true);
    goal_ = 0;
}

// ---------------------------------------------------------------------------
// Edit mode
// ---------------------------------------------------------------------------
void EditTool::press(Viewport& v, QMouseEvent* e) {
    if (pressTransform(v, e)) return;
    const CameraMove cam = v.cameraMoveFor(e->button(), e->modifiers());
    if (e->button() == Qt::RightButton && !(e->modifiers() & Qt::AltModifier)) { // a click (no drag) opens the menu
        rightClickPending_ = true;
        rightPressPos_ = e->position();
    }
    if (cam != CameraMove::None || e->button() != Qt::LeftButton) {
        camera_.press(v, e);
        return;
    }
    pressLeft(v, e);
}

// A keyboard transform: left confirms, right cancels. A handle drag: the right button puts it back.
void EditTool::cancelHandle(Viewport& v) {
    if (handle_ < 0) return;
    const int h = handle_;
    handle_ = -1;
    emit v.shapeHandleDragged(h, handleStart_.centre + handleStart_.axis * handleStart_.reach, 3);
}

bool EditTool::pressTransform(Viewport& v, QMouseEvent* e) {
    if (handle_ >= 0) {
        if (e->button() == Qt::RightButton) cancelHandle(v);
        return true;
    }
    if (v.gizmo().modal()) {
        if (e->button() == Qt::LeftButton) v.finishModal();
        else if (e->button() == Qt::RightButton) v.cancelModal();
        return true;
    }
    if (v.gizmo().dragging()) {
        if (e->button() == Qt::RightButton) v.cancelGizmoDrag();
        return true;
    }
    return false;
}

void EditTool::pressLeft(Viewport& v, QMouseEvent* e) {
    pressPos_ = boxEnd_ = e->position();
    pressShift_ = e->modifiers() & Qt::ShiftModifier;
    if (const int h = v.shapeHandleAt(e->position()); h >= 0) { // a collider point: before the gizmo, it sits on the collider
        handle_ = h, handleStart_ = v.shapeHandles()[size_t(h)], handleAt_ = handleStart_.centre + handleStart_.axis * handleStart_.reach;
        emit v.shapeHandleDragged(h, handleAt_, 0);
        return;
    }
    if (v.gizmoShown()) {
        pending_ = v.gizmo().hitTest(v.gizmoView(), pixel(e));
        if (pending_ != GizmoHandle::None) return; // the drag starts once the mouse has moved 3 px
    }
    pressedEntity_ = v.pickEntity(v.camera().screenRay(e->position(), v.size()));
    clickPending_ = true;
}

void EditTool::startFloorDrag(Viewport& v, QMouseEvent* e) {
    const ke::Vector2 press(float(pressPos_.x()), float(pressPos_.y()));
    ke::Vector3 hit;
    if (!v.pickEntity(v.camera().screenRay(pressPos_, v.size()), &hit)) return;
    emit v.entityClicked(pressedEntity_); // the builder selects it and puts the gizmo on it
    v.gizmo().beginFloorDrag(v.gizmoView(), press, hit);
    floorDrag_ = true;
    virtualMouse_ = lastMouse_ = press;
    emit v.gizmoStarted();
    moveGizmo(v, e);
}

// The left button went 4 px from where it was pressed: on an object a floor slide - with the move tool on as with Shift, so
// the tool takes an object by its body (a newcomer dragged the IK goal by its body and nothing moved) - from
// empty space the selection box.
void EditTool::startLeftDrag(Viewport& v, QMouseEvent* e) {
    clickPending_ = false;
    const bool slide = (e->modifiers() & Qt::ShiftModifier) || v.gizmo().mode() == GizmoMode::Translate;
    if (pressedEntity_ && slide && !v.colliderMode()) startFloorDrag(v, e); // the collider mode moves the collider, not the body
    else if (!pressedEntity_) box_ = true;
}

bool EditTool::moveGizmo(Viewport& v, QMouseEvent* e) {
    const bool snap = e->modifiers() & Qt::ControlModifier;
    if (v.gizmo().modal()) {
        emit v.gizmoMoved(v.gizmo().drag(v.gizmoView(), pixel(e), snap));
        v.update();
        return true;
    }
    if (pending_ != GizmoHandle::None) { // a pressed handle: a click does not nudge the object
        if (QLineF(e->position(), pressPos_).length() < 3) return true;
        const ke::Vector2 press(float(pressPos_.x()), float(pressPos_.y()));
        v.gizmo().begin(pending_, v.gizmoView(), press);
        pending_ = GizmoHandle::None;
        floorDrag_ = false;
        virtualMouse_ = lastMouse_ = press;
        cloning_ = cloneShiftHeld_ = pressShift_ && v.editMode() && !v.colliderMode(); // Shift: a clone (not of a goal, not of a collider)
        emit v.gizmoStarted();
        if (cloning_) emit v.cloneDragStarted();
    }
    if (!v.gizmo().dragging()) return false;
    const bool shift = e->modifiers() & Qt::ShiftModifier;
    if (!shift) cloneShiftHeld_ = false; // let go: pressed again, it means "finer"
    const float speed = shift && !floorDrag_ && !cloneShiftHeld_ ? 0.1f : 1.0f;
    virtualMouse_ += (pixel(e) - lastMouse_) * speed;
    lastMouse_ = pixel(e);
    emit v.gizmoMoved(v.gizmo().drag(v.gizmoView(), virtualMouse_, snap));
    v.update();
    return true;
}

void EditTool::move(Viewport& v, QMouseEvent* e) {
    if (handle_ >= 0) {
        handleAt_ = v.handlePoint(handleStart_, e->position());
        emit v.shapeHandleDragged(handle_, handleAt_, 1);
        return;
    }
    if (moveGizmo(v, e)) return;
    if (rightClickPending_ && (QLineF(e->position(), rightPressPos_).length() > 4 || v.flying())) rightClickPending_ = false;
    if (box_) {
        boxEnd_ = e->position();
        v.update();
        return;
    }
    if (clickPending_ && (e->buttons() & Qt::LeftButton)) {
        if (QLineF(e->position(), pressPos_).length() > 4) startLeftDrag(v, e);
        return;
    }
    if (e->buttons() != Qt::NoButton) {
        camera_.move(v, e);
        return;
    }
    hover(v, e);
}

void EditTool::hover(Viewport& v, QMouseEvent* e) {
    const int point = v.shapeHandleAt(e->position());
    v.setHoveredHandle(point);
    if (point >= 0) return v.setHoveredEntity(0);
    const GizmoHandle h = v.gizmoShown() ? v.gizmo().hitTest(v.gizmoView(), pixel(e)) : GizmoHandle::None;
    if (h != v.gizmo().hover()) {
        v.gizmo().setHover(h);
        v.setCursor(h != GizmoHandle::None ? Qt::SizeAllCursor : Qt::ArrowCursor);
        v.update();
    }
    v.setHoveredEntity(h == GizmoHandle::None ? v.pickEntity(v.camera().screenRay(e->position(), v.size())) : 0);
}

void EditTool::release(Viewport& v, QMouseEvent* e) {
    if (handle_ >= 0 && e->button() == Qt::LeftButton) {
        const int h = handle_;
        handle_ = -1;
        emit v.shapeHandleDragged(h, handleAt_, 2);
        return;
    }
    camera_.release(v, e);
    if (e->button() == Qt::RightButton) {
        if (rightClickPending_ && !v.flewThisPress()) emit v.editContextMenu(e->position());
        rightClickPending_ = false;
        return;
    }
    if (e->button() != Qt::LeftButton) return;
    if (pending_ != GizmoHandle::None) { // pressed and released on a handle without moving: a plain click nothing - a handle
        pending_ = GizmoHandle::None;    // never changes the selection by accident; Ctrl or Shift asks for it: what stands
        if (e->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier)) // under the handle joins or leaves it (a part's gizmo
            if (const uint32_t under = v.pickEntity(v.camera().screenRay(e->position(), v.size()))) emit v.entityToggled(under); // covers its neighbour)
        return;
    }
    if (v.gizmo().dragging() && !v.gizmo().modal()) {
        if (GizmoPose quarter; !(e->modifiers() & Qt::ShiftModifier) && v.gizmo().settle(quarter)) // a turn let go near a quarter
            emit v.gizmoMoved(quarter);                                                             // of one: completed (Shift: as it is)
        v.gizmo().end();
        floorDrag_ = false;
        const bool cloned = cloning_;
        cloning_ = false;
        emit v.gizmoFinished();
        if (cloned) emit v.cloneDragFinished(e->position()); // the popover opens at the cursor
        v.update();
        return;
    }
    if (box_) {
        box_ = false;
        emit v.boxSelected(boxRect(), e->modifiers());
        v.update();
        return;
    }
    const bool toggle = e->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier);
    if (clickPending_ && toggle && pressedEntity_) emit v.entityToggled(pressedEntity_);
    else if (clickPending_ && !toggle) v.clickSelect(e->position(), false);
    clickPending_ = false;
}

// ---------------------------------------------------------------------------
// MagnetTool
// ---------------------------------------------------------------------------
void MagnetTool::press(Viewport& v, QMouseEvent* e) {
    clickPending_ = e->button() == Qt::LeftButton && !(e->modifiers() & Qt::AltModifier);
    pressPos_ = e->position();
    v.setMouseKeys(e->modifiers());
    if (clickPending_) emit v.magnetPressed(e->position(), e->modifiers());
    else camera_.press(v, e);
}

// With the left button held the mouse picks a sector of the pie; otherwise it hovers (the preview) or
// moves the camera.
void MagnetTool::move(Viewport& v, QMouseEvent* e) {
    if (clickPending_ && (e->buttons() & Qt::LeftButton)) return emit v.magnetDragged(e->position());
    if (e->buttons() != Qt::NoButton) return camera_.move(v, e);
    v.setMouseKeys(e->modifiers());
    emit v.magnetMoved(e->position());
}

void MagnetTool::release(Viewport& v, QMouseEvent* e) {
    v.setMouseKeys(e->modifiers());
    if (clickPending_ && e->button() == Qt::LeftButton) emit v.magnetReleased(e->position());
    else camera_.release(v, e);
    clickPending_ = false;
}

// ---------------------------------------------------------------------------
// Making shapes, lights and cameras
// ---------------------------------------------------------------------------
namespace {

constexpr float kGrid = 0.05f;  // Ctrl: the start point and the sizes in steps of 5 cm
constexpr float kLeast = 0.01f; // no side thinner than 1 cm
const ke::Vector3 kUp(0.0f, 1.0f, 0.0f);

// A size dragged out (its sign: the side the drag went), snapped with Ctrl, never below the least.
float measure(float d, bool snap) {
    const float m = std::max(snap ? snapTo(std::fabs(d), kGrid) : std::fabs(d), snap ? kGrid : kLeast);
    return d < 0 ? -m : m;
}

ke::Vector3 millimetres(const ke::Vector3& v) { // the call's numbers: (0.4, 0.1, -0.25), not 0.40012345
    const auto mm = [](float x) { return std::round(x * 1000.0f) / 1000.0f; };
    return ke::Vector3(mm(v.x), mm(v.y), mm(v.z));
}

void snapFlat(ke::Vector3& p) { p.x = snapTo(p.x, kGrid), p.z = snapTo(p.z, kGrid); }

float plateThickness() { // a plane's thickness as the core makes it
    ke::SceneGraph g;
    ke::addShape(g, ke::ShapeKind::Plane);
    return g.entities.back().size.y;
}

bool isRound(ke::ShapeKind s) { return s == ke::ShapeKind::Sphere || s == ke::ShapeKind::Cylinder || s == ke::ShapeKind::Cone; }
bool isPlaced(const CreateWhat& w) { return w.kind != CreateWhat::Kind::Shape; } // a light or a camera: a place, no size
bool isCamera(const CreateWhat& w) { return w.kind == CreateWhat::Kind::Camera; }

QString titleOf(const CreateWhat& w) {
    if (isCamera(w)) return w.target ? uiText("Kinetica", "Камера с целью") : uiText("Kinetica", "Камера");
    return uiText("Kinetica", w.kind == CreateWhat::Kind::Light ? ke::lightTitle(w.light) : ke::shapeTitle(w.shape));
}

QString metres(float x) { return QString::number(double(x), 'f', 2); }

// Where a light or a camera looks: the nearest surface under the cursor (any side), else the floor,
// else 3 m along the ray (the sky).
ke::Vector3 aimAt(Viewport& v, const QPointF& pos) {
    const Ray ray = v.camera().screenRay(pos, v.size());
    const std::vector<PickHit> hits = v.pickAll(ray);
    const auto nearest = std::min_element(hits.begin(), hits.end(), [](const PickHit& a, const PickHit& b) { return a.t < b.t; });
    if (nearest != hits.end()) return nearest->point;
    ke::Vector3 at;
    return rayPlane(ray, ke::Vector3(0.0f), kUp, at) ? at : ray.origin + ray.dir * 3.0f;
}

// A light or a camera being placed, drawn as its own marker will be (SceneMarkers.h) - made by the core as
// the click will make it - with the spot's cone, the camera's frame and the sun's arrow reaching where it
// looks: the patch of light on the floor, what the camera will see there.
void placedMarker(std::vector<float>& out, const CreateWhat& w, const ke::Vector3& position, const ke::Vector3& target, float aspect) {
    ke::SceneGraph g;
    if (w.kind == CreateWhat::Kind::Camera) ke::addCamera(g, position, target);
    else ke::placeLight(g, w.light, position, target);
    for (SceneMarker m : markersOf(g)) {
        m.reach = ke::length(target - position);
        markerLines(m, aspect, out, out);
    }
}

void segment(std::vector<float>& out, const ke::Vector3& a, const ke::Vector3& b) { out.insert(out.end(), {a.x, a.y, a.z, 0.0f, b.x, b.y, b.z, 0.0f}); }

} // namespace

ke::Vector3 CreateWhat::readySize() const {
    const float across = shape == ke::ShapeKind::Plane ? 1.0f : 0.2f;
    return {across, shape == ke::ShapeKind::Plane ? plateThickness() : across, across};
}

ke::Vector3 CreateWhat::readyCentre(const ke::Vector3& anchor, const ke::FaceFrame& frame, bool centred) const {
    return millimetres(centred ? anchor : frame.standing(anchor, readySize().y));
}

ke::Vector3 CreateWhat::jointAnchor(const ke::Vector3& centre) const {
    const ke::Vector3 n = ke::normalize(normal);
    return centre - n * ke::dot(centre - face, n);
}

void CreateWhat::shapeGuides(ShapeGuides& guides, const ke::Vector3& centre, const ke::Vector3& size, const ke::FaceFrame& frame) const {
    ke::Entity e;
    e.shape = shape;
    e.size = size;
    const auto edges = meshEdgeGuide(ke::entityLocalMesh(e));
    const bool reflected = ke::length2(mirror) > 0;
    const auto m = ke::MirrorPlane{mirrorAt, mirror}.reflection();
    const auto imageOf = [&](const ke::Vector3& p) { return mirrorAt + m * (p - mirrorAt); };
    for (size_t i = 0; i + 1 < edges.size(); i += 2) {
        segment(guides.outline, centre + frame.world(edges[i]), centre + frame.world(edges[i + 1]));
        // scene_mirror gives the new shape the proper rotation M R M, including asymmetric primitives such as a cone.
        if (reflected) segment(guides.image, imageOf(centre + frame.world(m * edges[i])), imageOf(centre + frame.world(m * edges[i + 1])));
    }
    if (joint.isEmpty() || joint == "ball" || joint == "weld") return;
    const auto anchor = jointAnchor(centre);
    const float reach = std::max(0.12f, std::max({size.x, size.y, size.z}) * 0.65f);
    const auto tip = jointAxis * reach;
    segment(guides.axes, anchor - tip, anchor + tip);
    if (reflected) segment(guides.axes, imageOf(anchor - tip), imageOf(anchor + tip));
}

std::vector<CreateTool::Step> CreateTool::stepsOf(const CreateWhat& w) const {
    if (w.kind == CreateWhat::Kind::Shape) {
        if (w.shape == ke::ShapeKind::Sphere || w.shape == ke::ShapeKind::Plane) return {Step::Place, Step::Base};
        return {Step::Place, Step::Base, Step::Height};
    }
    if (w.kind == CreateWhat::Kind::Light && w.light == ke::LightKind::Point) return {Step::Place, Step::Height};
    return {Step::Place, Step::Height, Step::Aim};
}

void CreateTool::reset() {
    step_ = 0;
    armed_ = rightClick_ = given_ = centred_ = again_ = false;
    typed_.clear();
    height_ = 0;
    frame_ = ke::FaceFrame();
    guides_.clear();
}

// The magnet's click or drag (Viewport::drawFrom): the footprint goes on from the place in the face's plane.
void CreateTool::begin(Viewport& v, const DrawStart& start) {
    reset();
    start_ = end_ = target_ = start.at;
    frame_ = start.frame;
    given_ = true;
    centred_ = start.centred;
    armed_ = start.held;
    keep_ = false;
    step_ = 1;
    pressPos_ = risePos_ = lastPos_ = start.press;
    track(v, start.press, false);
}

// The top of an object under the cursor (the nearest hit, its face looking mostly up), else the floor.
bool CreateTool::surfaceAt(Viewport& v, const QPointF& pos, ke::Vector3& at) const {
    const Ray ray = v.camera().screenRay(pos, v.size());
    const std::vector<PickHit> hits = v.pickAll(ray);
    const auto nearest = std::min_element(hits.begin(), hits.end(), [](const PickHit& a, const PickHit& b) { return a.t < b.t; });
    if (nearest != hits.end() && nearest->normal.y > 0.7f) return at = nearest->point, true;
    return rayPlane(ray, ke::Vector3(0.0f), kUp, at);
}

// A left press: the first one starts the thing on the surface; any later one ends the step it is in.
void CreateTool::press(Viewport& v, QMouseEvent* e) {
    const bool alt = e->modifiers() & Qt::AltModifier, snap = e->modifiers() & Qt::ControlModifier;
    if (e->button() == Qt::RightButton && !alt) rightClick_ = true, rightPos_ = e->position(); // a click drops, a drag looks
    if (e->button() != Qt::LeftButton || alt) return camera_.press(v, e);
    armed_ = true;
    keep_ = e->modifiers() & Qt::ShiftModifier;
    pressPos_ = lastPos_ = e->position();
    if (step_ == 1 && !isPlaced(v.createWhat()) && QLineF(e->position(), risePos_).length() <= 4) return void(again_ = true); // its release: the ready one
    if (step_ > 0) return confirm(v, e->position(), snap);
    if (!surfaceAt(v, e->position(), start_)) return void(armed_ = false);
    if (snap) snapFlat(start_);
    end_ = target_ = start_;
    height_ = 0;
    step_ = 1;
    risePos_ = e->position();
    track(v, e->position(), snap);
}

void CreateTool::move(Viewport& v, QMouseEvent* e) {
    if (rightClick_ && (QLineF(e->position(), rightPos_).length() > 4 || v.flying())) rightClick_ = false;
    if (e->buttons() != Qt::NoButton && !(armed_ && (e->buttons() & Qt::LeftButton))) return camera_.move(v, e);
    lastPos_ = e->position();
    track(v, e->position(), e->modifiers() & Qt::ControlModifier);
}

// A release after a drag ends the step the drag was in (press, drag, release: a footprint at once); after a
// click nothing - the next click ends it -, unless that click was the second on the first one's spot: the ready shape.
void CreateTool::release(Viewport& v, QMouseEvent* e) {
    camera_.release(v, e);
    if (e->button() == Qt::RightButton) {
        if (rightClick_ && !v.flewThisPress() && !cancel(v)) v.setCreateMode(false);
        rightClick_ = false;
        return;
    }
    if (e->button() != Qt::LeftButton || !armed_) return;
    armed_ = false;
    keep_ = keep_ || (e->modifiers() & Qt::ShiftModifier);
    const bool snap = e->modifiers() & Qt::ControlModifier;
    const bool again = again_;
    again_ = false;
    if (step_ > 0 && QLineF(e->position(), pressPos_).length() > 4) confirm(v, e->position(), snap);
    else if (again && step_ == 1) readyMade(v, e->position(), snap);
}

// Two clicks on a spot, nothing drawn: the shape of its default size, standing there - 0.2 m (a plane 1 m across).
void CreateTool::readyMade(Viewport& v, const QPointF& pos, bool snap) {
    const CreateWhat what = v.createWhat();
    size_ = what.readySize();
    position_ = what.readyCentre(start_, frame_, centred_);
    made(v, what, pos, snap);
}

void CreateTool::made(Viewport& v, const CreateWhat& what, const QPointF& pos, bool snap) {
    const ke::Vector3 position = position_, size = size_, target = millimetres(target_), axis = millimetres(frame_.up);
    const bool keep = keep_ && !given_;
    reset();
    track(v, pos, snap); // the cross for the next one
    emit v.created(what, position, size, target, axis);
    if (!keep) v.setCreateMode(false); // one thing, then the selection and its gizmo; Shift: one more
}

bool CreateTool::back(Viewport& v) {
    if (step_ == 0) return false;
    if (step_ == 1 && given_) return reset(), v.setCreateMode(false), true; // begun on the magnet's face: back to the magnet
    if (--step_ == 0) reset();
    else if (stepsOf(v.createWhat())[size_t(step_)] == Step::Base) height_ = 0;
    track(v, lastPos_, false);
    return true;
}

bool CreateTool::cancel(Viewport& v) {
    if (step_ == 0) return false;
    if (given_) return reset(), v.setCreateMode(false), true;
    reset();
    track(v, lastPos_, false);
    return true;
}

// A click on the spot where the step began gives it no size: the step waits.
bool CreateTool::done(const CreateWhat& w) const {
    const ke::Vector3 d = frame_.local(end_ - start_);
    switch (stepsOf(w)[size_t(step_)]) {
    case Step::Base: return isRound(w.shape) ? std::hypot(d.x, d.z) >= kLeast : std::fabs(d.x) >= kLeast && std::fabs(d.z) >= kLeast;
    case Step::Height: return height_ >= kLeast;
    case Step::Aim: return ke::length(target_ - position_) >= kLeast;
    default: return true;
    }
}

void CreateTool::confirm(Viewport& v, const QPointF& pos, bool snap) {
    track(v, pos, snap);
    advance(v, v.createWhat(), pos, snap);
}

void CreateTool::advance(Viewport& v, const CreateWhat& what, const QPointF& pos, bool snap) {
    if (!done(what)) return;
    typed_.clear();
    if (size_t(step_) + 1 < stepsOf(what).size()) {
        ++step_;
        risePos_ = pos;
        return track(v, pos, snap);
    }
    made(v, what, pos, snap);
}

// The step now to the cursor: the footprint on the plane of the first click, the height on the frame's up
// through its foot (the point of it nearest to the cursor's ray; looking straight along it, the mouse's way
// up the screen), where a light looks. Before the first click: the cross where it would start.
void CreateTool::track(Viewport& v, const QPointF& pos, bool snap) {
    const CreateWhat what = v.createWhat();
    const Ray ray = v.camera().screenRay(pos, v.size());
    if (step_ == 0) {
        guides_.clear();
        v.update();
        ke::Vector3 at;
        if (!surfaceAt(v, pos, at)) return;
        if (snap) snapFlat(at);
        mark(v, at, 10.0f);
        segment(guides_.outline, at, at + kUp * (10.0f * v.gizmoView().worldPerPixel(at)));
        return;
    }
    const Step step = stepsOf(what)[size_t(step_)];
    ke::Vector3 hit;
    float s = 0;
    if (step == Step::Base && rayPlane(ray, start_, frame_.up, hit)) end_ = hit;
    if (step == Step::Height) {
        const ke::Vector3 foot = isPlaced(what) ? start_ : end_;
        height_ = std::fabs(ke::dot(ray.dir, frame_.up)) < 0.97f && closestOnAxis(ray, foot, frame_.up, s) ? s
                                                                                                         : float(risePos_.y() - pos.y()) * v.gizmoView().worldPerPixel(foot);
    }
    if (step == Step::Aim) {
        target_ = aimAt(v, pos);
        if (snap) snapFlat(target_);
    }
    build(v, snap);
}

// The keys of a size typed during a footprint's or a height's step: digits, a point or a comma, a space or ';' between two
// numbers; Backspace and Enter once something is typed.
bool CreateTool::takes(const CreateWhat& what, const QKeyEvent* e) const {
    if (step_ == 0 || (e->modifiers() & (Qt::ControlModifier | Qt::AltModifier))) return false;
    const Step step = stepsOf(what)[size_t(step_)];
    if (step != Step::Base && step != Step::Height) return false;
    const int k = e->key();
    if (k == Qt::Key_Backspace || k == Qt::Key_Return || k == Qt::Key_Enter) return !typed_.isEmpty();
    return (k >= Qt::Key_0 && k <= Qt::Key_9) || k == Qt::Key_Period || k == Qt::Key_Comma || k == Qt::Key_Space || k == Qt::Key_Semicolon;
}

// Enter: the footprint of the size typed (a radius; a box's two sides, one for a square) the way the mouse has it now, or the
// height; the step ends with it. Not a size above 0: forgotten.
bool CreateTool::type(Viewport& v, const QKeyEvent* e) {
    const CreateWhat what = v.createWhat();
    if (!takes(what, e)) return false;
    v.update();
    const int k = e->key();
    if (k == Qt::Key_Backspace) return typed_.chop(1), true;
    if (k >= Qt::Key_0 && k <= Qt::Key_9) return typed_ += QChar('0' + (k - Qt::Key_0)), true;
    if (k == Qt::Key_Period || k == Qt::Key_Comma) return typed_ += QChar('.'), true;
    if (k == Qt::Key_Space || k == Qt::Key_Semicolon) return typed_ += QChar(' '), true;
    std::vector<float> n;
    for (const QString& part : typed_.split(' ', Qt::SkipEmptyParts)) {
        bool ok = false;
        const float x = part.toFloat(&ok);
        if (!ok || !(x > 0.0f)) return typed_.clear(), true;
        n.push_back(x);
    }
    typed_.clear();
    if (n.empty()) return true;
    if (stepsOf(what)[size_t(step_)] == Step::Height) {
        height_ = n[0];
    } else {
        const ke::Vector3 d = frame_.local(end_ - start_);
        if (isRound(what.shape)) {
            const float along = std::hypot(d.x, d.z);
            end_ = start_ + frame_.world(along > 1e-6f ? ke::Vector3(d.x, 0.0f, d.z) * (n[0] / along) : ke::Vector3(n[0], 0.0f, 0.0f));
        } else {
            end_ = start_ + frame_.world(ke::Vector3(d.x < 0 ? -n[0] : n[0], 0.0f, d.z < 0 ? -n.back() : n.back()));
        }
    }
    build(v, false);
    advance(v, what, lastPos_, false);
    return true;
}

void CreateTool::mark(Viewport& v, const ke::Vector3& at, float pixels) {
    const float r = pixels * v.gizmoView().worldPerPixel(at);
    segment(guides_.outline, at - ke::Vector3(r, 0.0f, 0.0f), at + ke::Vector3(r, 0.0f, 0.0f));
    segment(guides_.outline, at - ke::Vector3(0.0f, 0.0f, r), at + ke::Vector3(0.0f, 0.0f, r));
}

void CreateTool::build(Viewport& v, bool snap) {
    const CreateWhat what = v.createWhat();
    guides_.clear();
    v.update();
    if (isPlaced(what)) { // a stem from the spot, its marker where it stands looking down (raised) or where it aims
        const float up = std::max(height_, 0.0f);
        position_ = millimetres(start_ + kUp * (snap ? snapTo(up, kGrid) : up));
        mark(v, start_, 6.0f);
        segment(guides_.outline, start_, position_);
        if (ke::length(target_ - position_) >= kLeast) placedMarker(guides_.outline, what, position_, target_, float(v.width()) / float(std::max(1, v.height())));
        if (stepsOf(what)[size_t(step_)] == Step::Aim) segment(guides_.outline, position_, target_), mark(v, target_, 8.0f);
        return;
    }
    const ke::ShapeKind shape = what.shape;
    const ke::Vector3 d = frame_.local(end_ - start_); // the footprint in the frame's plane
    const float tall = measure(std::max(height_, 0.0f), snap);
    ke::Vector3 centre = start_;
    if (isRound(shape)) {
        const float r = measure(std::hypot(d.x, d.z), snap);
        size_ = ke::Vector3(2 * r, shape == ke::ShapeKind::Sphere ? 2 * r : tall, 2 * r);
    } else {
        const float dx = measure(d.x, snap), dz = measure(d.z, snap);
        size_ = ke::Vector3(std::fabs(dx), shape == ke::ShapeKind::Plane ? plateThickness() : tall, std::fabs(dz));
        centre += frame_.world(ke::Vector3(0.5f * dx, 0.0f, 0.5f * dz));
    }
    size_ = millimetres(size_);
    position_ = millimetres(frame_.standing(centre, size_.y)); // standing on the surface
    if (step_ == 1 && typed_.isEmpty() && QLineF(lastPos_, risePos_).length() <= 4) {
        const auto size = what.readySize();
        what.shapeGuides(guides_, what.readyCentre(start_, frame_, centred_), size, frame_);
    } else {
        what.shapeGuides(guides_, position_, size_, frame_);
    }
}

// What a step sets: at the first click where it goes, then the footprint, the height, where it looks.
QString CreateTool::nameOf(const CreateWhat& w, Step step) const {
    const bool round = !isPlaced(w) && isRound(w.shape);
    switch (step) {
    case Step::Place:
        return isPlaced(w)                        ? uiText("Kinetica", "место на полу или на теле")
               : w.shape == ke::ShapeKind::Sphere ? uiText("Kinetica", "центр")
               : round                            ? uiText("Kinetica", "центр основания")
               : w.shape == ke::ShapeKind::Plane  ? uiText("Kinetica", "угол")
                                                  : uiText("Kinetica", "угол основания");
    case Step::Base: return round ? uiText("Kinetica", "радиус") : uiText("Kinetica", "основание");
    case Step::Height: return uiText("Kinetica", "высота");
    case Step::Aim: return isCamera(w) ? (w.target ? uiText("Kinetica", "цель") : uiText("Kinetica", "куда смотрит")) : uiText("Kinetica", "куда светит");
    }
    return {};
}

// The step's words, one per line: what it sets with its size so far (or the size typed), what a click does now - on the first
// click's spot, the ready one -, the keys of a size typed. The cursor shows them as lines (label), the status bar in one with
// the keys (hint): the eyes stay where the hand works.
QStringList CreateTool::words(const CreateWhat& w) const {
    const std::vector<Step> steps = stepsOf(w);
    const Step step = steps[size_t(step_)];
    QString sets = nameOf(w, step);
    if (step == Step::Aim) {
        const ke::Vector3 to = target_ - position_;
        const float far = ke::length(to);
        if (far >= kLeast && w.kind == CreateWhat::Kind::Light && w.light == ke::LightKind::Sun)
            sets += ", " + QString::number(qRound(std::asin(std::clamp(-to.y / far, -1.0f, 1.0f)) * 57.29578f)) + uiText("Kinetica", "° к горизонту");
        else if (far >= kLeast) sets += uiText("Kinetica", ", до точки ") + metres(far) + uiText("Kinetica", " м");
    } else if (!typed_.isEmpty()) {
        sets += " = " + typed_;
    } else if (step == Step::Height) {
        sets += " " + metres(isPlaced(w) ? position_.y - start_.y : size_.y) + uiText("Kinetica", " м");
    } else if (step == Step::Base) {
        sets += " " + (isRound(w.shape) ? metres(0.5f * size_.x) : metres(size_.x) + " × " + metres(size_.z)) + uiText("Kinetica", " м");
    }
    QStringList out{sets};
    const QString ready = w.shape == ke::ShapeKind::Plane ? "1" : "0.2";
    if (!typed_.isEmpty()) out << uiText("Kinetica", "Enter — принять");
    else if (step_ == 0 && !isPlaced(w)) out << QString(uiText("Kinetica", "щелчок или протяжка, двойной щелчок — сразу %1 м")).arg(ready);
    else if (step_ == 1 && !isPlaced(w) && QLineF(lastPos_, risePos_).length() <= 4) out << QString(uiText("Kinetica", "щелчок на том же месте — сразу %1 м")).arg(ready);
    else if (step_ > 0) out << (size_t(step_) + 1 == steps.size() ? QString(uiText("Kinetica", "щелчок — готово")) : QString(uiText("Kinetica", "щелчок — %1")).arg(nameOf(w, steps[size_t(step_) + 1])));
    if (typed_.isEmpty() && (step == Step::Base || step == Step::Height)) out << uiText("Kinetica", "0–9 Enter — размер числом");
    return out;
}

// By the cursor: «Радиус 0.12 м / щелчок — высота / 0–9 Enter — размер числом»; before the first click what is made and where.
QString CreateTool::label(const CreateWhat& w) const {
    QStringList lines = words(w);
    if (step_ == 0) lines[0] = titleOf(w) + ": " + lines[0];
    lines[0][0] = lines[0][0].toUpper();
    return lines.join('\n');
}

// The status bar: «Цилиндр · шаг 2/3 ●●○ · радиус 0.12 м · щелчок — высота · 0–9 Enter — размер числом · Backspace — назад ...»
QString CreateTool::hint(const CreateWhat& w) const {
    const size_t count = stepsOf(w).size();
    QString dots;
    for (size_t k = 0; k < count; ++k) dots += int(k) <= step_ ? QString("●") : QString("○");
    QStringList parts{QString(uiText("Kinetica", "%1 · шаг %2/%3 %4")).arg(titleOf(w)).arg(step_ + 1).arg(count).arg(dots)};
    parts << words(w);
    parts << (!typed_.isEmpty() ? uiText("Kinetica", "Backspace — стереть · Esc — отмена")
              : step_ == 0      ? uiText("Kinetica", "Esc — выход")
                                : uiText("Kinetica", "Backspace — назад · Esc — отмена"));
    parts << uiText("Kinetica", "Ctrl — сетка 5 см · Shift — подряд");
    return parts.join(" · ");
}

void PluginTool::press(Viewport&, QMouseEvent* e) { pressed_ = now_ = e->position(), dragging_ = false; }

void PluginTool::move(Viewport& v, QMouseEvent* e) {
    if (!v.pluginToolDrags() || !(e->buttons() & Qt::LeftButton)) return;
    now_ = e->position();
    dragging_ = dragging_ || QLineF(pressed_, now_).length() >= 4;
    v.update();
}

void PluginTool::release(Viewport& v, QMouseEvent* e) {
    if (e->button() != Qt::LeftButton) return;
    const bool dragged = dragging_;
    dragging_ = false;
    if (v.pluginToolDrags()) v.dragTool(pressed_, dragged ? e->position() : pressed_);
    else if (QLineF(pressed_, e->position()).length() < 4) v.clickTool(e->position());
    v.update();
}
