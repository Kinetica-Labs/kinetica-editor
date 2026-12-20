// The window's own state as objects of the API (EditorOps.h) - what exists only because there is a
// screen and a hand: the selection (which objects an action without ids works on), the gizmo's tool
// and its axes, the view's camera. The scene does not change through them, so they are no undo step;
// a hand's change of the selection and of the tool is still said as its line (editor.select(...),
// editor.gizmo.tool = "rotate"), so a session reads back as the person did it.
#include "EditorOps.h"

#include "SceneBuilder.h"
#include "Viewport.h"

#include <QAction>

#include <algorithm>
#include <cmath>
#include <QWidget>

using namespace ke;

namespace {

const char* kTools[] = {"select", "move", "rotate", "scale"}; // GizmoMode's order
const char* kToolActions[] = {"toolSelect", "toolMove", "toolRotate", "toolScale"};

QJsonArray json(const QVector3D& v) { return QJsonArray{double(v.x()), double(v.y()), double(v.z())}; }

QJsonArray xyz(const Vector3& v) { return {v.x, v.y, v.z}; }

bool vector(const QJsonValue& v, QVector3D& out) {
    const QJsonArray a = v.toArray();
    if (a.size() != 3) return false;
    out = QVector3D(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble()));
    return true;
}

bool known(const SceneGraph& g, uint32_t id) {
    if (findObject(g, id)) return true;
    for (const JointObject& j : g.joints) if (j.id == id) return true;
    for (const BatteryObject& b : g.batteries) if (b.id == id) return true;
    for (const DriverObject& d : g.drivers) if (d.id == id) return true;
    for (const ControllerObject& c : g.controllers) if (c.id == id) return true;
    return false;
}

QAction* action(QWidget* window, const QString& name) {
    for (QAction* a : window->findChildren<QAction*>())
        if (a->objectName() == name) return a;
    return nullptr;
}

} // namespace

// The objects of `ids` selected, as a click would (no `ids`: the selection stays): why not ("" - done).
QString EditorOps::selectArgs(const QJsonObject& a) {
    if (!a.contains("ids")) return builder_->selection().empty() ? "no objects to act on: select them or pass ids" : "";
    std::vector<uint32_t> ids;
    for (const QJsonValue& v : a.value("ids").toArray()) {
        const uint32_t id = uint32_t(v.toInt());
        if (!known(builder_->graph(), id)) return QString("no object %1").arg(id);
        ids.push_back(id);
    }
    if (ids.empty()) return "ids is empty";
    builder_->selectMany(ids);
    return builder_->selection().empty() ? "the objects cannot be selected (locked?)" : "";
}

void EditorOps::addStateOps() {
    addSync("selection_get", "The selected objects, the active one last", "{}", [this](const QJsonObject&) {
        return ok({{"ids", jsonIds(builder_->orderedSelection())}, {"id", int(builder_->selectedId())}});
    });
    addSync("selection_set", "Select these objects as clicks would, the last one active (none: nothing)", "{ids: [int]}", [this](const QJsonObject& a) {
        if (a.value("ids").toArray().isEmpty()) return builder_->selectMany({}), ok({{"ids", QJsonArray()}});
        const QString why = selectArgs(a);
        return why.isEmpty() ? ok({{"ids", jsonIds(builder_->orderedSelection())}}) : error(why);
    });
    auto gizmo = [this] { return ok({{"tool", kTools[int(view_->gizmo().mode())]}, {"local", view_->gizmo().local()}}); };
    addSync("gizmo_get", "The gizmo: its tool (select, move, rotate, scale) and whether its axes are the object's own", "{}",
            [gizmo](const QJsonObject&) { return gizmo(); });
    addSync("gizmo_set", "The gizmo's tool and axes, as the tool shelf sets them (W E R Q, L)", "{tool?: select|move|rotate|scale, local?: bool}",
            [this, gizmo](const QJsonObject& a) {
        if (a.contains("tool")) {
            const int k = int(std::find(std::begin(kTools), std::end(kTools), a.value("tool").toString()) - std::begin(kTools));
            QAction* button = k < 4 ? action(window_, kToolActions[k]) : nullptr;
            if (!button) return error("tool is select, move, rotate or scale");
            button->trigger();
        }
        if (QAction* local = action(window_, "toolLocal"); local && a.contains("local")) local->setChecked(a.value("local").toBool());
        return gizmo();
    });
    addSync("view_get_layout", "Edit view meshes: id, original world bounding box centre (position) and size in metres, opacity, "
            "fixed base and current visual displacement (by). No markers. Use relation_list for attachments.", "{}", [this](const QJsonObject&) {
        if (!builder_->editing() || !view_->snapshot()) return error("view_get_layout requires Edit mode");
        const SceneGraph& graph = builder_->graph();
        std::set<uint32_t> fixed;
        for (const auto& entity : graph.entities) {
            const auto& rigid = resolveInstance(graph, entity).rigid;
            if (rigid.enabled && rigid.fixed) fixed.insert(entity.id);
        }
        const auto& offsets = view_->layoutOffsets();
        QJsonArray objects;
        for (const auto& body : view_->snapshot()->bodies) {
            if (body.marker || !body.mesh || !body.object) continue;
            AABB bounds;
            const auto rotation = body.rot.toMatrix3x3();
            for (const auto& p : body.mesh->positions) bounds.expand(rotation * p);
            if (!bounds.valid()) continue;
            const auto it = offsets.find(body.object);
            objects.append(QJsonObject{{"id", int(body.object)}, {"position", xyz(body.pos + bounds.center())},
                                       {"size", xyz(bounds.extent())}, {"opacity", body.opacity}, {"fixed", fixed.count(body.object) != 0},
                                       {"by", xyz(it == offsets.end() ? Vector3{} : it->second)}});
        }
        return ok({{"objects", objects}});
    });
    addSync("view_set_layout", "Replace the edit view's temporary mesh displacements in world metres. Empty offsets restore the "
            "assembly. glide: seconds (0..30). guides: draw joint attachments. fit: frame the parts. Edits and Play clear the preview. No scene edits.",
            "{offsets: [{id: int, by: [x,y,z]}], glide?: number, guides?: bool, fit?: bool}", [this](const QJsonObject& a) {
        if (!builder_->editing() || !view_->snapshot()) return error("view_set_layout requires Edit mode");
        const double glide = a.value("glide").toDouble();
        if (glide < 0 || glide > 30) return error("glide must be in 0..30 seconds");
        std::set<uint32_t> visible;
        for (const auto& b : view_->snapshot()->bodies)
            if (!b.marker && b.mesh && b.object) visible.insert(b.object);
        Viewport::Offsets offsets;
        for (const auto& value : a.value("offsets").toArray()) {
            const auto item = value.toObject();
            const int id = item.value("id").toInt();
            if (id <= 0 || !visible.count(uint32_t(id))) return error(QString("no mesh for object %1 in the edit view").arg(id));
            const auto by = item.value("by").toArray();
            if (item.size() != 2 || by.size() != 3) return error("each offset needs id and by: [x,y,z]");
            for (const auto& v : by)
                if (!v.isDouble() || !std::isfinite(float(v.toDouble()))) return error("by must hold three finite numbers");
            if (!offsets.emplace(uint32_t(id), Vector3(float(by[0].toDouble()), float(by[1].toDouble()), float(by[2].toDouble()))).second)
                return error(QString("duplicate offset for object %1").arg(id));
        }
        const int count = int(offsets.size());
        if (!offsets.empty() && builder_->lookingThrough()) builder_->lookThrough(0);
        view_->setLayoutOffsets(std::move(offsets), glide, a.value("guides").toBool(), a.value("fit").toBool());
        return ok({{"count", count}});
    });
    addSync("view_get", "The view's camera: the eye, the point it orbits, the distance, the vertical field of view", "{}", [this](const QJsonObject&) {
        const OrbitCamera& c = view_->camera();
        return ok({{"eye", json(c.eye())}, {"target", json(c.target())}, {"distance", double(c.distance())}, {"fov", double(c.fovDeg())}, {"follow_body",int(view_->followedBody())}, {"through", int(builder_->lookingThrough())}});
    });
    addSync("view_look", "The view's camera at an eye, looking at a target (the orbit goes on around the target). glide: seconds to fly "
                         "there, eased in and out along the orbit, as a smooth view (0: at once); orbit: then it turns about the target "
                         "that many degrees a second, a turntable, until a person takes the view (a press, the wheel) - a filmed shot",
            "{eye: [x,y,z], target: [x,y,z], glide?: number, orbit?: number}", [this](const QJsonObject& a) {
        QVector3D eye, target;
        if (!vector(a.value("eye"), eye) || !vector(a.value("target"), target) || (eye - target).length() < 1e-4f)
            return error("eye and target are two different points [x, y, z]");
        const double glide = a.value("glide").toDouble(0), orbit = a.value("orbit").toDouble(0);
        if (glide < 0 || glide > 30) return error("glide: seconds of the flight, from 0 to 30");
        if (std::fabs(orbit) > 90) return error("orbit: degrees a second, from -90 to 90");
        view_->setFollow(0);
        view_->glideTo(eye, target, float(glide), float(orbit));
        return ok();
    });
    addSync("view_follow", "The view's camera follows a body's centre of mass whenever the world plays - now, or from the next ▶ - and orbits "
                           "it as the mouse turns it (Вид → «Следить за выделенным», Shift+F); body 0: the editor's own view again. "
                           "chase: a chase camera as games make it - no jump, it starts where it looks; going forward, a second after the "
                           "mouse last turned it, it swings behind the motion (1.2 s, slower under 2 m/s), and aims 0.3 s ahead of the "
                           "body (Вид → «Камера преследования»); not given: as it was. view_look, view_through, F and Home end it",
            "{body: int, chase?: bool}", [this](const QJsonObject& a) {
        const uint32_t id = uint32_t(a.value("body").toInt());
        if (id && !ke::findEntity(builder_->graph(), id)) return error(QString("no body %1 in the scene").arg(id));
        if (a.contains("chase")) view_->setChase(a.value("chase").toBool());
        view_->setFollow(id);
        return ok({{"follow_body", int(view_->followWish())}, {"chase", view_->chase()}});
    });
    addSync("view_through", "The view looks through a camera of the scene - its eye, its turn and its lens, wherever its keys or the running world take "
                            "it - as «Смотрю через» in the view's corner; or through a camera sensor (camera, or a stereo camera's left eye: its "
                            "picture's angle, its principal point taken as the centre, no lens bending - the lens's grid shows it); no camera (or 0): the "
                            "editor's own view again, as it was",
            "{camera?: int}", [this](const QJsonObject& a) {
        const uint32_t id = uint32_t(a.value("camera").toInt());
        const std::vector<Camera>& cameras = builder_->graph().cameras;
        const auto& sensors = builder_->graph().sensors;
        const bool sensor = std::any_of(sensors.begin(), sensors.end(), [id](const ke::SensorObject& s) { return s.id == id && (s.kind == ke::SensorKind::Camera || s.kind == ke::SensorKind::Stereo); });
        if (id && !sensor && std::none_of(cameras.begin(), cameras.end(), [id](const Camera& c) { return c.id == id; })) return error(QString("no camera %1").arg(id));
        view_->setFollow(0);
        builder_->lookThrough(id);
        return ok({{"through", int(builder_->lookingThrough())}});
    });
}
