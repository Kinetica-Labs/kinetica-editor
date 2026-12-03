// The magnet «На грань» (SurfaceMagnet.h): the shape of «Фигура ▾» at a place of the face under the mouse - the point, the centre,
// an edge, a corner. The view's magnet mode gives it the mouse; the face is found as the other magnets find it (placeUnder), its
// places as «Сустав» finds them (snapCandidates), the lines say why; a click or a drag there hands the view's drawing of shapes over.
#include "SurfaceMagnet.h"

#include "AssemblyGhost.h"
#include "ColliderGuides.h"
#include "EditorOps.h"
#include "Icons.h"
#include "SceneBuilder.h"
#include "UiLanguage.h"
#include "Viewport.h"
#include "scene/FaceFrame.h"
#include "scene/SceneActions.h"

#include <QAction>
#include <QActionGroup>
#include <QLineF>
#include <QMenu>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

namespace {

constexpr float kAcross = 0.2f; // the primitive's size on a face: 20 cm every way, a plate as thin as a plane is

// The picture's colours: the face's plane faint and its polygon teal (where the ray went), the ghost white (what), the tilt
// grey, the frame in the axes' colours of the whole editor - x red, the axis (the primitive's own y) green, z blue - and the
// anchor yellow, as the joints' glyphs of the other two magnets: the one warm mark, on top, the eye finds it first; the other
// places of its kind the same yellow, faint.
const QVector4D kColours[SurfaceMagnet::Layers] = {{0.3f, 0.9f, 0.8f, 0.2f},   {0.3f, 0.9f, 0.8f, 0.95f}, {0.95f, 0.97f, 1.0f, 0.9f},
                                                   {0.75f, 0.77f, 0.8f, 0.75f}, {1.0f, 0.35f, 0.3f, 1.0f},  {0.4f, 0.95f, 0.4f, 1.0f},
                                                   {0.35f, 0.6f, 1.0f, 1.0f},   {1.0f, 0.85f, 0.25f, 0.5f}, {1.0f, 0.85f, 0.25f, 1.0f}};

// The places of the list: the button's name for each, and its snap kind.
const char* const kSourceNames[SurfaceMagnet::Sources] = {"На грань", "В центр грани", "На ребро", "В угол"};
const char* const kSourceWords[SurfaceMagnet::Sources] = {"point", "centre", "edge", "corner"};
const SnapCandidate::Kind kSourceKinds[SurfaceMagnet::Sources] = {SnapCandidate::Centre, SnapCandidate::Centre, SnapCandidate::Edge, SnapCandidate::Corner};

void segment(std::vector<float>& lines, const ke::Vector3& a, const ke::Vector3& b) {
    lines.insert(lines.end(), {a.x, a.y, a.z, 0.0f, b.x, b.y, b.z, 0.0f});
}

float tiltOf(const ke::FaceFrame& frame) { return float(ke::acos(std::clamp(double(frame.up.y), -1.0, 1.0))); } // from the world's vertical, rad

float plateThickness() {
    ke::SceneGraph g;
    ke::addShape(g, ke::ShapeKind::Plane);
    return g.entities.back().size.y;
}

ke::Vector3 millimetres(const ke::Vector3& v) { // the call's numbers: (0.4, 0.1, -0.25), not 0.40012345
    const auto mm = [](float x) { return std::round(x * 1000.0f) / 1000.0f; };
    return ke::Vector3(mm(v.x), mm(v.y), mm(v.z));
}

// A horseshoe magnet over a slab, its poles down on it.
QIcon surfaceMagnetIcon() {
    QPixmap pm(48, 48);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(120, 128, 142));
    p.drawRoundedRect(QRectF(4, 37, 40, 7), 2, 2);
    p.setBrush(QColor(160, 168, 182));
    p.drawRoundedRect(QRectF(4, 37, 40, 3), 1.5, 1.5);
    QPainterPath u;
    u.moveTo(14, 27);
    u.lineTo(14, 20);
    u.arcTo(14, 6, 20, 28, 180, -180);
    u.lineTo(34, 27);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(200, 205, 215), 8, Qt::SolidLine, Qt::FlatCap));
    p.drawPath(u);
    p.setPen(QPen(QColor(225, 70, 60), 8, Qt::SolidLine, Qt::FlatCap));
    p.drawLine(14, 27, 14, 36);
    p.setPen(QPen(QColor(70, 120, 230), 8, Qt::SolidLine, Qt::FlatCap));
    p.drawLine(34, 27, 34, 36);
    return QIcon(pm);
}

} // namespace

SurfaceMagnet::SurfaceMagnet(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent)
    : QObject(parent), ops_(ops), builder_(builder), view_(view) {
    action_ = new QAction(surfaceMagnetIcon(), uiText("Kinetica", kSourceNames[Point]), this);
    action_->setObjectName("surfaceMagnet");
    action_->setCheckable(true);
    action_->setToolTip(uiText("Kinetica", "<b>Магнит без сустава</b>: фигура из «Фигура ▾» на теле под курсором — на точке грани, в её центре, "
                                           "на ребре или в углу (стрелка, 1–4).<br>Сначала выберите фигуру, потом включите магнит. Щелчок или протяжка — рисовать "
                                           "от этой точки: основание по грани, потом высоту; второй щелчок на месте — готовая; Esc — выход"));
    action_->setMenu(buildMenu());
    connect(action_, &QAction::toggled, this, &SurfaceMagnet::setActive);
    connect(view_, &Viewport::magnetMoved, this, &SurfaceMagnet::preview);
    connect(view_, &Viewport::magnetPressed, this, &SurfaceMagnet::press);
    connect(view_, &Viewport::magnetDragged, this, &SurfaceMagnet::drag);
    connect(view_, &Viewport::magnetReleased, this, &SurfaceMagnet::release);
    connect(view_, &Viewport::magnetKey, this, &SurfaceMagnet::key);
    connect(builder_, &SceneBuilder::modeChanged, this, [this] {
        if (!builder_->editing()) action_->setChecked(false);
    });
}

// The places under the button's arrow, as radio items (the parent is the view, so the API's ui_actions and ui_trigger find them).
QMenu* SurfaceMagnet::buildMenu() {
    auto* menu = new QMenu(view_);
    auto* group = new QActionGroup(menu);
    for (int k = 0; k < Sources; ++k) {
        QAction* a = menu->addAction(QString("%1  %2").arg(k + 1).arg(uiText("Kinetica", kSourceNames[k])));
        a->setObjectName(QString("surfaceMagnet_") + kSourceWords[k]);
        a->setCheckable(true);
        group->addAction(a);
        connect(a, &QAction::triggered, this, [this, k] { pick(k); });
        sourceActs_[size_t(k)] = a;
    }
    sourceActs_[Point]->setChecked(true);
    return menu;
}

void SurfaceMagnet::setShape(ke::ShapeKind shape) {
    shape_ = shape;
    if (active_ && hasLast_) preview(last_);
}

// Another place of the face: the button takes its name, and the magnet goes on with it.
void SurfaceMagnet::pick(int source) {
    source_ = source;
    sourceActs_[size_t(source)]->setChecked(true);
    action_->setText(uiText("Kinetica", kSourceNames[source]));
    if (!active_) return action_->setChecked(true);
    if (hasLast_) preview(last_);
}

void SurfaceMagnet::setActive(bool on) {
    if (on && !builder_->editing()) {
        action_->setChecked(false);
        emit statusMessage(uiText("Kinetica", "Магнит работает в режиме правки — остановите сцену"));
        return;
    }
    if (on && !active_) emit started(); // the other two off first: then the view's mode is this magnet's
    if (!on && !active_) return;
    active_ = on;
    if (action_->isChecked() != on) action_->setChecked(on);
    view_->setMagnetMode(on);
    view_->setMagnetLayers({});
    hasLast_ = false;
    if (on) view_->setFocus(); // the keys go to the view at once, no click needed first
    emit statusMessage(on ? QString(uiText("Kinetica", "%1: наведите на грань тела. Щелчок или протяжка — рисовать фигуру из «Фигура ▾» отсюда, 1–4 — куда, Esc — выход"))
                                .arg(uiText("Kinetica", kSourceNames[source_]))
                          : QString());
}

// The place of the kind chosen on the face under the mouse: the point itself, or the nearest of the face's centre, edges or corners
// on the screen however far (the face has four edges: one of them is meant). A face with none of that kind (a cylinder's, a
// sphere's): not found.
SurfaceMagnet::Target SurfaceMagnet::targetOf(const ToolPlace& place) const {
    Target t;
    if (!place.found || ke::length2(place.normal) == 0.0f) return t;
    t.anchor = place.point, t.axis = place.normal, t.found = source_ == Point;
    if (source_ == Point) return t;
    for (const SnapCandidate& c : snapCandidates(builder_, ops_, place))
        if (c.kind == kSourceKinds[source_]) t.snaps.push_back(c);
    ke::Vector3 point(0.0f);
    const SnapCandidate* best = nearestSnap(t.snaps, view_->gizmoView(), place.point, 1e9f, point);
    if (!best) return t;
    t.found = true, t.chosen = int(best - t.snaps.data()), t.anchor = point, t.centred = source_ == Edge || source_ == Corner;
    t.axis = best->axis.y < 0.0f ? best->axis * -1.0f : best->axis; // an edge goes both ways: the one up, its tilt under 90 degrees
    return t;
}

// The primitive at the place: standing on the anchor along the axis, or its centre on it - as scene_add puts it.
SurfaceMagnet::Pose SurfaceMagnet::poseOf(const Target& t) const {
    Pose pose;
    pose.size = ke::Vector3(kAcross, shape_ == ke::ShapeKind::Plane ? plateThickness() : kAcross, kAcross);
    pose.position = t.centred ? t.anchor : ke::FaceFrame(t.axis).standing(t.anchor, pose.size.y);
    return pose;
}

// Why the primitive stands as it does, in lines, the least needed to see it: the triangle of the mesh the ray crossed and its plane
// as a grid of 5 cm about the point, the ghost, the tilt of the axis from the vertical as an arc, the frame at the anchor - the axis
// as an arrow longer than the ghost, the two others square to it - and the places of the kind chosen: the others faint (an edge as
// its segment, a point as a small cross), a faint line from the mouse to the one taken. Sizes in metres, as the ghost's: they grow
// and shrink with it. The anchor - where a joint to it would hold - is a cross in a ring square to the axis (an edge taken drawn
// bright too), the one mark of a size on the screen (a ring of 9 px): seen at any distance.
std::vector<LineLayer> SurfaceMagnet::picture(const ToolPlace& place, const Target& t, const Pose& pose) const {
    std::vector<LineLayer> layers(Layers);
    for (int k = 0; k < Layers; ++k) layers[size_t(k)].colour = kColours[k];
    const ke::FaceFrame face(place.normal), frame(t.axis);
    const ke::Vector3 p = place.point, a = t.anchor;
    for (int k = 0; k < 3; ++k) segment(layers[Polygon].lines, place.polygon[size_t(k)], place.polygon[size_t((k + 1) % 3)]);
    constexpr int kCells = 4;
    constexpr float kCell = 0.05f;
    for (int i = -kCells; i <= kCells; ++i) {
        const float along = float(i) * kCell, half = float(kCells) * kCell;
        segment(layers[Plane].lines, p + face.x * along - face.z * half, p + face.x * along + face.z * half);
        segment(layers[Plane].lines, p + face.z * along - face.x * half, p + face.z * along + face.x * half);
    }
    ke::Entity e;
    e.shape = shape_;
    e.size = pose.size;
    const std::vector<ke::Vector3> edges = meshEdgeGuide(ke::entityLocalMesh(e));
    for (size_t i = 0; i + 1 < edges.size(); i += 2) segment(layers[Ghost].lines, pose.position + frame.world(edges[i]), pose.position + frame.world(edges[i + 1]));
    const float tilt = tiltOf(frame);
    if (tilt > 0.0087f) { // half a degree: an axis that is not upright
        const ke::Vector3 up(0.0f, 1.0f, 0.0f);
        const ke::Vector3 side = tilt < 3.13f ? ke::normalize(frame.up - up * frame.up.y) : frame.x; // toward the axis, square to the vertical
        segment(layers[Tilt].lines, a, a + up * (0.8f * kAcross));
        const int steps = std::max(4, int(tilt / 0.087f)); // a stroke every 5 degrees
        auto onArc = [&](int k) {
            const float angle = tilt * float(k) / float(steps);
            return a + (up * float(ke::cos(angle)) + side * float(ke::sin(angle))) * (0.6f * kAcross);
        };
        for (int k = 0; k < steps; ++k) segment(layers[Tilt].lines, onArc(k), onArc(k + 1));
    }
    segment(layers[AxisX].lines, a, a + frame.x * (0.8f * kAcross));
    segment(layers[AxisZ].lines, a, a + frame.z * (0.8f * kAcross));
    const GizmoView view = view_->gizmoView();
    appendArrow(layers[Normal].lines, a, a + frame.up * (1.6f * kAcross), view.eye(), 0.15f * kAcross);
    const float px = view.worldPerPixel(a);
    for (size_t k = 0; k < t.snaps.size(); ++k) {
        const SnapCandidate& c = t.snaps[k];
        if (c.kind == SnapCandidate::Edge) segment(layers[int(k) == t.chosen ? Anchor : Snaps].lines, c.from, c.to);
        else if (int(k) != t.chosen)
            for (const ke::Vector3& d : {face.x, face.z}) segment(layers[Snaps].lines, c.point - d * (4.0f * px), c.point + d * (4.0f * px));
    }
    if (source_ != Point) segment(layers[Snaps].lines, p, a);
    const float ring = 9.0f * px;
    constexpr int kRing = 16;
    auto onRing = [&](int k) {
        const float angle = 6.2831853f * float(k) / float(kRing);
        return a + (frame.x * float(ke::cos(angle)) + frame.z * float(ke::sin(angle))) * ring;
    };
    for (int k = 0; k < kRing; ++k) segment(layers[Anchor].lines, onRing(k), onRing(k + 1));
    segment(layers[Anchor].lines, a - frame.x * (1.5f * ring), a + frame.x * (1.5f * ring));
    segment(layers[Anchor].lines, a - frame.z * (1.5f * ring), a + frame.z * (1.5f * ring));
    return layers;
}

void SurfaceMagnet::preview(QPointF pos) {
    if (!active_) return;
    last_ = pos;
    hasLast_ = true;
    const QString name = uiText("Kinetica", kSourceNames[source_]);
    const ToolPlace place = placeUnder(builder_, view_, pos);
    const Target t = targetOf(place);
    if (!t.found) {
        view_->setMagnetLayers({});
        if (place.found && ke::length2(place.normal) > 0.0f) // a face, but not one with such places
            return emit statusMessage(QString(uiText("Kinetica", "%1: у этой грани таких мест нет — подойдёт грань коробки или модели")).arg(name));
        return emit statusMessage(QString(uiText("Kinetica", "%1: наведите на грань тела")).arg(name));
    }
    view_->setMagnetLayers(picture(place, t, poseOf(t)));
    const float degrees = tiltOf(ke::FaceFrame(t.axis)) * 180.0f / 3.14159265f;
    emit statusMessage(QString(uiText("Kinetica", "%1 · %2 · опора %3 · наклон оси %4° — щелчок или протяжка рисует отсюда, 1–4 куда, Esc выход"))
                           .arg(name, uiText("Kinetica", shapeName(shape_)), tuple(millimetres(t.anchor)))
                           .arg(std::lround(degrees)));
}

void SurfaceMagnet::press(QPointF pos) {
    if (!active_) return;
    pressed_ = pos;
    pressedOn_ = targetOf(placeUnder(builder_, view_, pos));
}

// The drawing of «Фигура ▾» from the place, in its frame, the ghost of the ready one away: a click hands it over at the release
// (the footprint follows the mouse, the next click ends it), a drag once the button has gone 4 px (its release ends it).
void SurfaceMagnet::draw(const Target& t, QPointF pos, bool held) {
    CreateWhat what;
    what.shape = shape_;
    DrawStart start;
    start.at = t.anchor, start.frame = ke::FaceFrame(t.axis), start.centred = t.centred, start.press = pos, start.held = held;
    view_->setMagnetLayers({});
    view_->drawFrom(what, start);
}

void SurfaceMagnet::drag(QPointF pos) {
    if (!active_ || !pressedOn_.found || QLineF(pos, pressed_).length() < 4) return;
    const Target t = pressedOn_;
    pressedOn_ = {};
    draw(t, pressed_, true);
}

void SurfaceMagnet::release(QPointF pos) {
    if (!active_) return;
    const Target t = targetOf(placeUnder(builder_, view_, pos));
    if (t.found) draw(t, pos, false);
}

void SurfaceMagnet::key(int key) {
    if (!active_) return;
    if (key == Qt::Key_Escape) return action_->setChecked(false);
    if (key >= Qt::Key_1 && key < Qt::Key_1 + Sources) pick(key - Qt::Key_1);
}
