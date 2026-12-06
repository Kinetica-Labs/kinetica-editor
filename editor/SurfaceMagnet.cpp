// The magnet «На грань» (SurfaceMagnet.h): the shape of «Фигура ▾» at a place of the face under the mouse - the point, the centre,
// an edge, a corner. The view's magnet mode gives it the mouse; the face is found as the other magnets find it (placeUnder), its
// places as «Сустав» finds them (snapCandidates), the lines say why; a click or a drag there hands the view's drawing of shapes over.
// A force of «Сила ▾» instead: a click puts it there (scene_add_force), its ghost the mark the core's force there would have; a drag
// off the face sizes what the mark draws as a length (pull).
#include "SurfaceMagnet.h"

#include "AssemblyGhost.h"
#include "ColliderGuides.h"
#include "EditorOps.h"
#include "JointGlyphs.h"
#include "Icons.h"
#include "SceneBuilder.h"
#include "SceneMarkers.h"
#include "UiLanguage.h"
#include "Viewport.h"
#include "scene/Assembly.h"
#include "scene/FaceFrame.h"
#include "scene/SceneActions.h"
#include "scene/SceneOps.h"

#include <QAction>
#include <QActionGroup>
#include <QLineF>
#include <QLocale>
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
                                                   {0.35f, 0.6f, 1.0f, 1.0f},   {1.0f, 0.85f, 0.25f, 0.5f}, {1.0f, 0.85f, 0.25f, 1.0f}, kMirrorPreviewColour, kJointColour};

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

// The mark of the force those arguments make, made by the core on a copy of the scene (scene_add_force): the click's own.
// `idle`: on a shape with no physics yet, it would push nothing.
// `point`: where it acts and its lever (applicationLines), drawn with the anchor; `reach`: a field's reach, drawn as the selected one's.
std::vector<float> forceMark(const ke::SceneGraph& graph, const QJsonObject& args, bool& idle, std::vector<float>& point, std::vector<float>& reach) {
    ke::SceneGraph copy = graph;
    ke::Value answer;
    std::string error;
    std::vector<float> solid;
    const ke::SceneOp* op = ke::findSceneOp("scene_add_force");
    if (!op || !op->edit(copy, coreValue(args), answer, error)) return solid;
    const uint32_t id = uint32_t(answer["id"].integer());
    for (SceneMarker m : markersOf(copy))
        if (m.id == id) m.selected = true, markerLines(m, 1.0f, solid, reach), applicationLines(m, point), idle = m.idle;
    return solid;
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
                                           "от этой точки: основание по грани, потом высоту; второй щелчок на месте — готовая; Esc — выход.<br>"
                                           "С включённым магнитом «Сила ▾» выбирает силу: щелчок кладёт её в это место тела, протяжка от грани — её величину "
                                           "(у поля — радиус), Tab — в другую сторону"));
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

void SurfaceMagnet::wordsMayChange() {
    if (!takesWords()) joint_.clear(), mirror_ = ke::Vector3(0.0f), axisPick_ = 0;
    emit wordsChanged(takesWords());
}

void SurfaceMagnet::setShape(ke::ShapeKind shape) {
    shape_ = shape, force_ = false, tether_ = 0;
    wordsMayChange();
    if (active_ && hasLast_) preview(last_);
}

void SurfaceMagnet::setForce(ke::ForceShape shape, ke::ForceMode mode) {
    force_ = true, flip_ = false, forceShape_ = shape, forceMode_ = mode, tether_ = 0;
    wordsMayChange();
    if (!active_) return;
    if (hasLast_) return preview(last_);
    emit statusMessage(QString(uiText("Kinetica", "%1: наведите на грань тела — щелчок кладёт силу туда, Tab — в другую сторону, Esc — выход"))
                           .arg(uiText("Kinetica", ke::forceTitle(shape, mode))));
}

void SurfaceMagnet::setTether(bool spring) {
    tether_ = spring ? 2 : 1, force_ = false, stretched_ = false;
    wordsMayChange();
    if (!active_) return action_->setChecked(true); // its toggle turns the magnet on, and setActive comes back here
    if (hasLast_) return preview(last_);
    emit statusMessage(QString(uiText("Kinetica", "%1: нажмите на грань тела и протяните к опоре — к грани другого тела или в воздух; Esc — выход"))
                           .arg(spring ? uiText("Kinetica", "Пружина") : uiText("Kinetica", "Трос")));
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
    hasLast_ = false, pulled_ = 0, stretched_ = false;
    wordsMayChange(); // off: the phrase's words go with it
    if (on) view_->setFocus(); // the keys go to the view at once, no click needed first
    if (on && force_) return setForce(forceShape_, forceMode_);
    if (on && tether_) return setTether(tether_ == 2);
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
    t.anchor = place.point, t.axis = place.normal, t.normal = place.normal, t.body = place.target, t.found = source_ == Point;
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
// Why the primitive stands as it does, in lines, the least needed to see it: the triangle of the mesh the ray crossed and its plane
// as a grid of 5 cm about the point, the ghost, the tilt of the axis from the vertical as an arc, the frame at the anchor - the axis
// as an arrow longer than the ghost, the two others square to it - and the places of the kind chosen: the others faint (an edge as
// its segment, a point as a small cross), a faint line from the mouse to the one taken. Sizes in metres, as the ghost's: they grow
// and shrink with it. The anchor - where a joint to it would hold - is a cross in a ring square to the axis (an edge taken drawn
// bright too), the one mark of a size on the screen (a ring of 9 px): seen at any distance.
std::vector<LineLayer> SurfaceMagnet::picture(const ToolPlace& place, const Target& t) const {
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
    const GizmoView view = view_->gizmoView();
    if (!force_) { // a force's ghost is its own mark (preview): no shape, no frame of one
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
        appendArrow(layers[Normal].lines, a, a + frame.up * (1.6f * kAcross), view.eye(), 0.15f * kAcross);
    }
    const float px = view.worldPerPixel(a);
    for (size_t k = 0; k < t.snaps.size(); ++k) {
        const SnapCandidate& c = t.snaps[k];
        if (c.kind == SnapCandidate::Edge) segment(layers[int(k) == t.chosen ? Anchor : Snaps].lines, c.from, c.to);
        else if (int(k) != t.chosen)
            for (const ke::Vector3& d : {face.x, face.z}) segment(layers[Snaps].lines, c.point - d * (4.0f * px), c.point + d * (4.0f * px));
    }
    if (source_ != Point) segment(layers[Snaps].lines, p, a);
    if (force_ && forceShape_ == ke::ForceShape::Directional) return layers; // a push's own point mark (applicationLines) is its anchor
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
    if (force_) return showForce(place, t);
    if (tether_) {
        std::vector<LineLayer> layers = picture(place, t);
        view_->setMagnetLayers(layers);
        return emit statusMessage(QString(uiText("Kinetica", "%1 от %2 — нажмите и протяните к опоре: к грани другого тела или в воздух; 1–4 куда, Esc выход"))
                                      .arg(tether_ == 2 ? uiText("Kinetica", "Пружина") : uiText("Kinetica", "Трос"), tuple(millimetres(t.anchor))));
    }
    std::vector<LineLayer> layers = picture(place, t);
    const auto what = shapeAt(t);
    const ke::FaceFrame frame(t.axis);
    const auto size = what.readySize();
    ShapeGuides guides;
    what.shapeGuides(guides, what.readyCentre(t.anchor, frame, t.centred), size, frame);
    layers[Ghost].lines = std::move(guides.outline);
    layers[MirrorShape].lines = std::move(guides.image);
    layers[JointAxes].lines = std::move(guides.axes);
    layers[JointAxes].pixels = 2.0f;
    QString axisWords;
    if (!layers[JointAxes].lines.empty()) {
        axisWords = QString(uiText("Kinetica", " · ось %1 из 3, A — другая")).arg(axisPick_ % 3 + 1);
    }
    view_->setMagnetLayers(layers);
    const float degrees = tiltOf(ke::FaceFrame(t.axis)) * 180.0f / 3.14159265f;
    const auto hint = hasShapeWords()
            ? uiText("Kinetica", "%1 · %2%5 · опора %3 · наклон оси %4° — щелчок ставит как показано, протяжка задаёт размер")
            : uiText("Kinetica", "%1 · %2%5 · опора %3 · наклон оси %4° — щелчок или протяжка рисует отсюда, 1–4 куда, Esc выход");
    emit statusMessage(QString(hint)
                           .arg(name, uiText("Kinetica", shapeName(shape_)), tuple(millimetres(t.anchor)))
                           .arg(std::lround(degrees))
                           .arg(phrase() + axisWords));
}

// A force's ghost - its mark as the core makes it, on a copy (forceMark), a field's reach in the tilt's grey - and what a click or
// the drag's release puts.
void SurfaceMagnet::showForce(const ToolPlace& place, const Target& t) {
    std::vector<LineLayer> layers = picture(place, t);
    const QJsonObject args = forceArgs(t);
    bool idle = false;
    layers[Ghost].lines = forceMark(builder_->graph(), args, idle, layers[Anchor].lines, layers[Tilt].lines);
    view_->setMagnetLayers(layers);
    const QString title = uiText("Kinetica", ke::forceTitle(forceShape_, forceMode_));
    if (pulled_ > 0) {
        const QString value = forceShape_ == ke::ForceShape::Radial
                                  ? QString(uiText("Kinetica", "радиус %1 м")).arg(QLocale().toString(args["radius"].toDouble(), 'f', 2))
                                  : QString("%1 %2").arg(QLocale().toString(args["strength"].toDouble(), 'f', 2),
                                                         forceMode_ == ke::ForceMode::Impulse ? uiText("Kinetica", "Н·с") : uiText("Kinetica", "Н"));
        return emit statusMessage(QString(uiText("Kinetica", "%1 %2: %3 — отпустите, чтобы положить; Esc — выход")).arg(title, forceWords(), value));
    }
    const ke::Entity* body = ke::findEntity(builder_->graph(), t.body);
    const QString on = body && forceShape_ != ke::ForceShape::Radial ? QString(uiText("Kinetica", " на «%1»")).arg(QString::fromStdString(body->name)) : QString();
    const QString still = idle ? QString(uiText("Kinetica", " · у тела нет физики: подействует, когда оно станет твёрдым")) : QString();
    const QString drag = forceShape_ == ke::ForceShape::Torque ? QString()
                         : forceShape_ == ke::ForceShape::Radial ? QString(uiText("Kinetica", "протяжка — радиус, "))
                                                                 : QString(uiText("Kinetica", "протяжка — сила, "));
    emit statusMessage(QString(uiText("Kinetica", "%1 %2%3 · %4%5 — щелчок кладёт, %6Tab — в другую сторону, 1–4 куда, Esc выход"))
                           .arg(title, forceWords(), on, uiText("Kinetica", kSourceNames[source_]), still, drag));
}

void SurfaceMagnet::press(QPointF pos) {
    if (!active_) return;
    pressed_ = pos, pulled_ = 0, stretched_ = false;
    pressedPlace_ = placeUnder(builder_, view_, pos);
    pressedOn_ = targetOf(pressedPlace_);
}

// A force's drag off the face: what its mark draws as a length follows the mouse - a push's arrow along the face's normal (as
// strong as it is long: forceUnitPerMetre, as its handle drags it), a field's reach. A torque's mark has no length: its drag
// is a click.
void SurfaceMagnet::pull(QPointF pos) {
    if (forceShape_ == ke::ForceShape::Torque) return;
    const Ray ray = view_->camera().screenRay(pos, view_->size());
    const ke::Vector3 a = pressedOn_.anchor;
    float s = 0.0f;
    if (forceShape_ == ke::ForceShape::Radial) s = ke::length(ray.at(std::max(0.0f, ke::dot(a - ray.origin, ray.dir))) - a);
    else if (!closestOnAxis(ray, a, pressedOn_.normal, s)) return; // the eye looks along the normal: no length to read
    pulled_ = std::clamp(s, 0.05f, float(ke::kForceMaxRadius));
    showForce(pressedPlace_, pressedOn_);
}

// The drawing of «Фигура ▾» from the place, in its frame, the ghost of the ready one away: a click hands it over at the release
// (the footprint follows the mouse, the next click ends it), a drag once the button has gone 4 px (its release ends it).
void SurfaceMagnet::setJoint(const QString& kind) {
    joint_ = kind, axisPick_ = 0;
    if (active_ && hasLast_) preview(last_);
}

void SurfaceMagnet::setMirror(const ke::Vector3& normal) {
    mirror_ = normal;
    if (active_ && hasLast_) preview(last_);
}

void SurfaceMagnet::setPhysicsWords(bool rigid, bool collider) {
    if (rigidWord_ == rigid && colliderWord_ == collider) return;
    rigidWord_ = rigid;
    colliderWord_ = collider;
    if (takesWords() && hasLast_) preview(last_);
}

QString SurfaceMagnet::phrase() const {
    static const std::pair<const char*, const char*> kinds[] = {{"auto", "сустав по месту"}, {"hinge", "шарнир"}, {"slider", "ползун"}, {"ball", "шар"},
                                                                {"weld", "сварка"}, {"cylinder", "цилиндрическое"}, {"universal", "карданное"},
                                                                {"planar", "плоское"}};
    QString out;
    if (rigidWord_) out += " + " + QString(uiText("Kinetica", "Твёрдое тело"));
    else if (!joint_.isEmpty()) out += " + " + QString(uiText("Kinetica", "Твёрдое тело для сустава"));
    if (colliderWord_) out += " + " + QString(uiText("Kinetica", "Коллайдер"));
    for (const auto& [word, text] : kinds)
        if (joint_ == word) out += " + " + QString(uiText("Kinetica", text));
    if (ke::length2(mirror_) > 0.0f) out += uiText("Kinetica", " + отражение");
    return out;
}

QString SurfaceMagnet::jointWord() const {
    return joint_ == "auto" ? QString(source_ == Corner ? "ball" : "hinge") : joint_; // by the place, as «Сустав»'s guess
}

ke::Vector3 SurfaceMagnet::jointAxis(const Target& t) const {
    const bool round = shape_ == ke::ShapeKind::Cylinder || shape_ == ke::ShapeKind::Cone; // turns on its own axis first
    const std::vector<ke::Vector3> axes = ke::jointAxes(builder_->graph(), 0, t.body, t.anchor, t.axis, jointWord().toStdString(), round ? &t.axis : nullptr);
    return axes[size_t(axisPick_) % axes.size()];
}

CreateWhat SurfaceMagnet::shapeAt(const Target& t) const {
    CreateWhat what;
    what.shape = shape_;
    what.on = t.body, what.face = t.anchor, what.normal = t.normal;
    if (!joint_.isEmpty()) what.joint = jointWord(), what.jointAxis = jointAxis(t);
    if (ke::length2(mirror_) > 0.0f) {
        what.mirror = mirror_;
        const ke::AABB base = ke::objectBounds(builder_->graph(), ke::mechanismBase(builder_->graph(), t.body));
        what.mirrorAt = base.valid() ? base.center() : t.anchor;
    }
    return what;
}

void SurfaceMagnet::draw(const Target& t, QPointF pos, bool held) {
    const auto what = shapeAt(t);
    DrawStart start;
    start.at = t.anchor, start.frame = ke::FaceFrame(t.axis), start.centred = t.centred, start.press = pos, start.held = held;
    view_->setMagnetLayers({});
    view_->drawFrom(what, start);
}

void SurfaceMagnet::drag(QPointF pos) {
    if (!active_ || !pressedOn_.found || (pulled_ <= 0 && !stretched_ && QLineF(pos, pressed_).length() < 4)) return;
    if (force_) return pull(pos);
    if (tether_) return stretch(pos);
    const Target t = pressedOn_;
    pressedOn_ = {};
    draw(t, pressed_, true);
}

void SurfaceMagnet::release(QPointF pos) {
    if (!active_) return;
    if (force_) return pressedOn_.found ? putForce(Target(pressedOn_)) : void(); // where the press was, a drag's size kept
    if (tether_) {
        if (stretched_) return putTether();
        pressedOn_ = {};
        return emit statusMessage(uiText("Kinetica", "Протяните от грани: к другому телу или в воздух — щелчок не задаёт второй точки"));
    }
    if (!pressedOn_.found) return;
    const Target t = pressedOn_;
    pressedOn_ = {};
    if (!hasShapeWords()) return draw(t, pos, false);
    const auto what = shapeAt(t);
    const ke::FaceFrame frame(t.axis);
    view_->setMagnetLayers({});
    emit view_->created(what, what.readyCentre(t.anchor, frame, t.centred), what.readySize(), ke::Vector3(0), millimetres(frame.up));
}

// The force at the place as scene_add_force takes it: a push or a thrust into the face (Tab: out of it), a torque about the
// face's normal or along the edge taken (Tab: the other way round), a blast or a pull a field round the point. All but a field
// are the body's own. Dragged (pulled_): a push as strong as its arrow is long, a field as far as it reaches.
QJsonObject SurfaceMagnet::forceArgs(const Target& t) const {
    QJsonObject args{{"shape", ke::kForceShapeNames[int(forceShape_)]}, {"mode", ke::kForceModeNames[int(forceMode_)]}, {"at", jsonOf(millimetres(t.anchor))}};
    const auto hundredths = [](double x) { return std::round(x * 100.0) / 100.0; };
    if (forceShape_ == ke::ForceShape::Radial) {
        if (pulled_ > 0) args["radius"] = hundredths(pulled_);
        return args;
    }
    if (pulled_ > 0 && forceShape_ == ke::ForceShape::Directional) {
        ke::Force probe; // the force about to be: its arrow's metre in its units, by its body's mass
        probe.mode = forceMode_, probe.parent = t.body;
        args["strength"] = hundredths(std::min(double(ke::kForceMaxStrength), double(pulled_) * double(ke::forceUnitPerMetre(builder_->graph(), probe))));
    }
    const ke::Vector3 way = forceShape_ == ke::ForceShape::Directional ? t.normal * -1.0f : source_ == Edge ? t.axis : t.normal;
    args["axis"] = jsonOf(millimetres(flip_ ? way * -1.0f : way));
    args["body"] = int(t.body);
    return args;
}

QString SurfaceMagnet::forceWords() const {
    switch (forceShape_) {
    case ke::ForceShape::Directional: return flip_ ? uiText("Kinetica", "из грани") : uiText("Kinetica", "в грань");
    case ke::ForceShape::Torque: return source_ == Edge ? uiText("Kinetica", "вокруг ребра") : uiText("Kinetica", "вокруг нормали грани");
    default: return forceMode_ == ke::ForceMode::Impulse ? uiText("Kinetica", "из точки") : uiText("Kinetica", "к точке");
    }
}

// One call of the API, as an agent's: one undo step, a line of the journal; the magnet stays on for the next.
void SurfaceMagnet::putForce(const Target& t) {
    const QJsonObject done = ops_->runNow("scene_add_force", forceArgs(t));
    pulled_ = 0, pressedOn_ = {};
    if (!done.value("ok").toBool()) return emit statusMessage(uiText("Kinetica", "Сила: ") + done.value("error").toString());
    emit statusMessage(QString(uiText("Kinetica", "Поставлено: %1 %2 — «Пуск» покажет. Щелчок — ещё, Esc — выход"))
                           .arg(uiText("Kinetica", ke::forceTitle(forceShape_, forceMode_)), forceWords()));
    if (hasLast_) preview(last_);
}

// The far end: a place of another body's face (1-4 as for the first), else a point in the air on the plane through the first
// facing the eye - the world's. The ghost is the joint's own glyph, as long as drawn.
void SurfaceMagnet::stretch(QPointF pos) {
    const ToolPlace place = placeUnder(builder_, view_, pos);
    const Target t = targetOf(place);
    const ke::Vector3 a = pressedOn_.anchor;
    const Ray ray = view_->camera().screenRay(pos, view_->size());
    const ke::Vector3 eye = view_->camera().screenRay(QPointF(view_->width() / 2.0, view_->height() / 2.0), view_->size()).dir;
    const float across = ke::dot(ray.dir, eye);
    if (std::fabs(across) < 1e-4f) return;
    const float plane = ke::dot(a - ray.origin, eye) / across; // along the ray: the air's point
    const ke::Vector3 air = ray.at(plane);
    const bool onBody = t.found && t.body != pressedOn_.body &&
                        ke::dot(t.anchor - ray.origin, ray.dir) < plane + std::max(0.3f, ke::length(air - a)); // not far behind
    end_ = onBody ? t.anchor : air, endBody_ = onBody && !stillObstacle(t.body) ? t.body : 0;
    stretched_ = true;
    std::vector<LineLayer> layers = onBody ? picture(place, t) : picture(pressedPlace_, pressedOn_);
    ke::JointVis v;
    v.type = ke::JointType::Distance, v.anchorA = a, v.anchorB = end_, v.limited = tether_ == 1, v.upper = ke::length(a - end_);
    const ke::Entity* body = ke::findEntity(builder_->graph(), pressedOn_.body);
    JointGlyphLines glyph;
    appendJointGlyph(glyph, v, std::clamp(body ? ke::minComp(body->size) / 2 : 0.05f, 0.02f, 0.08f));
    layers[Ghost].lines = glyph.shape;
    view_->setMagnetLayers(layers);
    const ke::Entity* other = onBody ? ke::findEntity(builder_->graph(), t.body) : nullptr;
    const QString to = other && endBody_ ? "«" + QString::fromStdString(other->name) + "»"
                     : other ? QString(uiText("Kinetica", "«%1» — держит мир")).arg(QString::fromStdString(other->name))
                             : QString(uiText("Kinetica", "точка в воздухе — держит мир"));
    emit statusMessage(QString(uiText("Kinetica", "%1 %2 м: «%3» — %4. Отпустите, чтобы связать; Esc — выход"))
                           .arg(tether_ == 2 ? uiText("Kinetica", "Пружина") : uiText("Kinetica", "Трос"), QLocale().toString(double(v.upper), 'f', 2),
                                body ? QString::fromStdString(body->name) : QString("?"), to));
}

// The floor, a wall: a collider with no body never moves - a rope's end on it is held as by the world, and it stays as it is.
bool SurfaceMagnet::stillObstacle(uint32_t id) const {
    const ke::Entity* e = ke::findEntity(builder_->graph(), id);
    return e && !e->rigid.enabled && e->collider.enabled;
}

// One call, as an agent's: of two bodies the lower end hangs (a), the higher holds (b); in the air the world holds it.
void SurfaceMagnet::putTether() {
    ke::Vector3 pa = pressedOn_.anchor, pb = end_;
    uint32_t a = pressedOn_.body, b = endBody_;
    if (stillObstacle(a)) std::swap(a, b), std::swap(pa, pb), b = 0; // pressed on the floor: it holds as the world does
    if (b != 0 && pb.y < pa.y) std::swap(a, b), std::swap(pa, pb);
    stretched_ = false, pressedOn_ = {};
    if (a == 0) return emit statusMessage(uiText("Kinetica", "Оба конца держит мир — протяните к телу, которое будет висеть"));
    const QJsonObject done = ops_->runNow("assembly_joint", QJsonObject{{"type", tether_ == 2 ? "spring" : "rope"}, {"a", int(a)}, {"b", int(b)},
                                                                        {"anchor", jsonOf(millimetres(pa))}, {"to", jsonOf(millimetres(pb))}});
    const QString what = tether_ == 2 ? uiText("Kinetica", "Пружина") : uiText("Kinetica", "Трос");
    if (!done.value("ok").toBool()) return emit statusMessage(what + ": " + done.value("error").toString());
    const QString note = done.value("note").toString();
    emit statusMessage(QString(uiText("Kinetica", "Поставлено: %1 %2 м — «Пуск» покажет. Ещё протяжка — ещё, Esc — выход%3"))
                           .arg(what, QLocale().toString(done.value("length").toDouble(), 'f', 2), note.isEmpty() ? QString() : " · " + note));
    if (hasLast_) preview(last_);
}

void SurfaceMagnet::key(int key) {
    if (!active_) return;
    if (key == Qt::Key_Escape) return action_->setChecked(false);
    if (key == Qt::Key_Tab && force_) return flip_ = !flip_, pulled_ > 0 ? showForce(pressedPlace_, pressedOn_) : hasLast_ ? preview(last_) : void();
    if (key >= Qt::Key_1 && key < Qt::Key_1 + Sources) pick(key - Qt::Key_1);
    if (key == Qt::Key_A && !joint_.isEmpty()) return ++axisPick_, hasLast_ ? preview(last_) : void();
}
