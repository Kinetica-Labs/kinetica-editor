// Forces in the scene builder (see SceneBuilder.h): making one from «Сила ▾» and its "Сила" card with the
// «Сработать» button. A force is placed like a sensor, at once: over the selection, else at the scene's
// centre, then moved and turned with the gizmo. Its marks in the view are in SceneMarkers.cpp and picked in
// SceneBuilderLights.cpp; what it does to the bodies while the world runs is the core's (sim/RobotWorld.cpp).
// The card writes the draft and the core judges it: a refusal comes back as the operation's status text.
#include "SceneBuilder.h"
#include "SceneMarkers.h"
#include "UiLanguage.h"

#include "InspectorWidgets.h"
#include "scene/SceneActions.h"

#include <QBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QPushButton>

#include <set>

using namespace ke;

SceneIcon forceIcon(ForceShape s, ForceMode m) {
    const bool once = m == ForceMode::Impulse;
    if (s == ForceShape::Torque) return SceneIcon::ForceTorque;
    return s == ForceShape::Radial ? (once ? SceneIcon::ForceBlast : SceneIcon::ForcePull) : (once ? SceneIcon::ForcePush : SceneIcon::ForceThrust);
}

Force* SceneBuilder::forceById(uint32_t id) {
    for (Force& f : graph_.forces)
        if (id != 0 && f.id == id) return &f;
    return nullptr;
}

void SceneBuilder::addForce(ForceShape shape, ForceMode mode) {
    // With a shape selected a directional force is that shape's own: its child, at its centre of mass, acting on it
    // alone (on nothing while the shape has no physics: forceIdle). A radial one is a field: it stands at the shape's side (at its centre it has no direction to push in).
    // A torque turns the body it stands on: with none chosen there is nothing to make.
    const Entity* body = shape != ForceShape::Radial && selection_.size() == 1 ? findEntity(graph_, selectedId_) : nullptr;
    if (body && isHandle(*body)) body = nullptr;
    if (shape == ForceShape::Torque && !body) return emit statusMessage(uiText("Kinetica", "Момент крутит тело: выберите тело, потом «Сила ▾» → «Момент»"));
    flushCode();
    Vector3 at = spawnTarget();
    if (const AABB box = !body && findObject(graph_, selectedId_) ? boundsOf(selectedId_) : AABB(); box.valid())
        at = box.center() + Vector3(-0.5f * (box.hi.x - box.lo.x) - 0.5f, 0, 0);
    const uint32_t bodyId = body ? body->id : 0;
    remember();
    addObjectDone(coreEdit([&](SceneGraph& g) {
        const uint32_t id = ke::addForce(g, shape, mode, at);
        if (const Entity* on = findEntity(g, bodyId)) applyForceTo(g, g.forces.back(), *on);
        return id;
    }));
    const QString shapeWord = kForceShapeNames[int(shape)], modeWord = kForceModeNames[int(mode)];
    if (bodyId && forceIdle(graph_, *forceById(selectedId_)))
        emit statusMessage(uiText("Kinetica", "У фигуры нет физики: сила подействует, когда дадите ей роль «Твёрдое тело»"));
    if (bodyId)
        return codeAction("scene_add_force", QString("scene.add_force(\"%1\", \"%2\", body=scene.objects[%3])").arg(shapeWord, modeWord).arg(bodyId),
                          {{"shape", shapeWord}, {"mode", modeWord}, {"body", int(bodyId)}}, false);
    codeAction("scene_add_force", QString("scene.add_force(\"%1\", \"%2\")").arg(shapeWord, modeWord),
               {{"shape", shapeWord}, {"mode", modeWord}, {"at", QJsonArray{double(at.x), double(at.y), double(at.z)}}}, false);
}

// The orange points of the one selected force, in edit. The free end of a directional force's arrow (pushArrow) is its whole vector:
// dragged, the force turns to push there and is as strong as the arrow is long (forceUnitPerMetre). A field has one
// more on its reach, dragged along the force's own x: the radius.
std::vector<ShapeHandle> SceneBuilder::forceHandles() {
    std::vector<ShapeHandle> out;
    const Force* f = editing() && selection_.size() == 1 ? forceById(selectedId_) : nullptr;
    if (!f) return out;
    Vector3 p;
    Quaternion q;
    worldPose(graph_, *f, p, q);
    ShapeHandle h;
    h.plugin = true;
    if (f->shape == ForceShape::Directional) {
        SceneMarker m = forceMarker(graph_, *f);
        m.position = p, m.rotation = q;
        Vector3 tail, tip;
        h.free = true, h.axis = Vector3(1, 0, 0), h.reach = 0;
        h.centre = pushArrow(m, tail, tip) ? tail : tip; // its free end
        h.label = uiText("Kinetica", "Вектор силы");
        out.push_back(h);
    }
    if (f->radius > 0 && !forceBody(graph_, *f)) {
        h.free = false, h.centre = p, h.axis = q.rotate(Vector3(1, 0, 0)), h.reach = float(f->radius);
        h.label = uiText("Kinetica", "Радиус");
        out.push_back(h);
    }
    return out;
}

void SceneBuilder::onForceHandle(int index, Vector3 point, int phase) {
    if (phase == 0) {
        componentGraph_ = graph_;
        componentDragging_ = true;
        return;
    }
    const Force* start = nullptr;
    for (const Force& f : componentGraph_.forces)
        if (f.id == selectedId_) start = &f;
    if (!componentDragging_ || !start || index < 0) return;
    const auto shown = [this] {
        refreshLightsAndCameras();
        emitShapeHandles();
        if (const SceneObject* o = selectedObject()) showTransform(*o);
    };
    if (phase == 3) { // Esc: back as it was
        graph_ = componentGraph_;
        componentDragging_ = false;
        return shown();
    }
    Vector3 p;
    Quaternion q;
    worldPose(componentGraph_, *start, p, q);
    const bool vector = start->shape == ForceShape::Directional && index == 0;
    SceneMarker m = forceMarker(componentGraph_, *start);
    m.position = p, m.rotation = q;
    Vector3 tail, tip;
    const bool in = pushArrow(m, tail, tip); // a push into its body is dragged by its tail: it pushes from the mouse to its point
    const auto drag = [&](Force& f) {
        if (!vector) {
            f.radius = std::clamp(dot(point - p, q.rotate(Vector3(1, 0, 0))), 0.05f, float(kForceMaxRadius));
            return;
        }
        const Vector3 to = in ? p - point : point - p;
        const float metres = length(to);
        if (metres < 1e-3f) return; // dropped on the force's own point: no direction
        const Vector3 from = forceAxis(q) * (start->strength < 0 ? -1.0f : 1.0f);
        setWorldPose(graph_, f, p, Quaternion::fromTwoVectors(from, to) * q);
        f.strength = std::min(float(kForceMaxStrength), metres * float(forceUnitPerMetre(componentGraph_, *start))) * (start->strength < 0 ? -1.0f : 1.0f);
        const bool own = forceBody(componentGraph_, *start), impulse = f.mode == ForceMode::Impulse;
        emit statusMessage(QString("%1: %2 %3").arg(QString::fromStdString(f.name), QLocale().toString(std::fabs(double(f.strength)), 'f', 2),
                                                 own ? (impulse ? uiText("Kinetica", "Н·с") : uiText("Kinetica", "Н")) : impulse ? uiText("Kinetica", "м/с") : uiText("Kinetica", "м/с²")));
    };
    if (phase == 1) { // live: the mark follows the mouse; the undo step and the journal's line at the release
        drag(*forceById(selectedId_));
        return shown();
    }
    componentDragging_ = false;
    graph_ = componentGraph_;
    remember();
    drag(*forceById(selectedId_));
    afterCardEdit(selectedId_, true);
    shown();
}

void SceneBuilder::buildForceCard(QVBoxLayout* col) {
    forceCard_ = new ComponentCard(uiText("Kinetica", "Сила"), sceneIcon(SceneIcon::Force, 22));
    forceCard_->setObjectName("forceCard");
    forceCard_->setToolTip(uiText("Kinetica", "Сила толкает твёрдые тела, пока мир идёт, момент крутит своё тело. Цвет — в блоке «Объект»"));
    Force* d = &forceDraft_;
    const auto impulse = [d] { return d->mode == ForceMode::Impulse; };
    forceFields_ = new FieldForm([this](bool click) { commitSelected(forceFields_, forceDraft_, [this](uint32_t id) { return forceById(id); }, &SceneGraph::forces, click); });
    forceFields_->choice(uiText("Kinetica", "Форма"), QStringList{uiText("Kinetica", "Направленная"), uiText("Kinetica", "Радиальная"), uiText("Kinetica", "Момент")},
                         [d] { return double(int(d->shape)); }, [d](double v) {
                             d->shape = ForceShape(int(v));
                             if (d->shape == ForceShape::Radial && d->radius < 0.01f) d->radius = 3.0f; // a radial force needs a reach
                         }).name("forceShape")
        .tip(uiText("Kinetica", "Направленная толкает вдоль своей оси +Y, радиальная — от своей точки (к ней, если сила отрицательная), момент крутит своё тело вокруг своей оси +Y"));
    forceFields_->choice(uiText("Kinetica", "Режим"), QStringList{uiText("Kinetica", "Импульс"), uiText("Kinetica", "Постоянная")},
                         [d] { return double(int(d->mode)); }, [d](double v) { d->mode = ForceMode(int(v)); }).name("forceMode")
        .tip(uiText("Kinetica", "Импульс срабатывает один раз, в заданный момент или кнопкой; постоянная действует всё время"));
    forceFields_->number(uiText("Kinetica", "Импульс, Н·с"), -double(kForceMaxStrength), double(kForceMaxStrength), 1, 2, d->strength)
        .label([this, d] { // a body's own force in N s or N; a field in what it gives every body: m/s or m/s^2
            const bool impulse = d->mode == ForceMode::Impulse;
            if (d->shape == ForceShape::Torque) return QString(impulse ? uiText("Kinetica", "Импульс момента, Н·м·с") : uiText("Kinetica", "Момент, Н·м"));
            if (forceBody(graph_, *d)) return QString(impulse ? uiText("Kinetica", "Импульс, Н·с") : uiText("Kinetica", "Сила, Н"));
            return QString(impulse ? uiText("Kinetica", "Скорость, м/с") : uiText("Kinetica", "Ускорение, м/с²"));
        }).name("forceStrength");
    const auto field = [this, d] { return !forceBody(graph_, *d); }; // a field's own: a body's own force has no reach, falloff or tag
    const auto rocket = [this, d] { return forceBody(graph_, *d) && d->mode == ForceMode::Constant && d->shape == ForceShape::Directional; };
    forceFields_->number(uiText("Kinetica", "Удельный импульс, с"), 0, double(kForceMaxIsp), 10, 1, d->isp).shown(rocket).name("forceIsp")
        .tip(uiText("Kinetica", "Двигатель ракеты: каждый ньютон тяги за секунду сжигает 1 / (Isp·g₀) кг топлива; бак пуст — тяги нет. 0 — топлива не тратит"));
    forceFields_->choice(uiText("Kinetica", "Топливо из"), [this] {
        std::vector<FieldForm::Option> out{{QString(uiText("Kinetica", "Своего тела")), 0.0}};
        for (const Entity& e : graph_.entities)
            if (e.rigid.enabled && e.rigid.propellant > 0) out.push_back({QString::fromStdString(e.name), double(e.id)});
        return out;
    }, [d] { return double(d->feed); }, [d](double v) { d->feed = uint32_t(v); }).shown([rocket, d] { return rocket() && d->isp > 0; }).name("forceFeed")
        .tip(uiText("Kinetica", "Из чьего бака: сопло на карданном шарнире жжёт топливо ступени"));
    forceFields_->choice(uiText("Kinetica", "Направление"), QStringList{uiText("Kinetica", "С телом"), uiText("Kinetica", "По миру")},
                         [d] { return double(int(d->space)); }, [d](double v) { d->space = ForceSpace(int(v)); })
        .shown([field] { return !field(); }).name("forceSpace")
        .tip(uiText("Kinetica", "С телом — сила поворачивается вместе с телом, как двигатель на нём; по миру — держит направление, "
                                "какое было при «Пуске», как ветер"));
    forceFields_->number(uiText("Kinetica", "Радиус, м"), 0, double(kForceMaxRadius), 0.5, 2, d->radius).shown(field).name("forceRadius")
        .tip(uiText("Kinetica", "Сила действует на тела, чьи центры внутри радиуса; 0 у направленной — на все тела"));
    forceFields_->choice(uiText("Kinetica", "Спад"), QStringList{uiText("Kinetica", "Нет"), uiText("Kinetica", "Линейный"), uiText("Kinetica", "Обратный квадрат")},
                         [d] { return double(int(d->falloff)); }, [d](double v) { d->falloff = ForceFalloff(int(v)); }).shown(field).name("forceFalloff");
    forceFields_->number(uiText("Kinetica", "Когда, с"), 0, double(kForceMaxStart), 0.1, 2, d->start).shown(impulse).name("forceStart")
        .tip(uiText("Kinetica", "Время мира от пуска, когда импульс срабатывает сам"));
    forceFields_->choice(uiText("Kinetica", "Действует на"), [this] {
        std::vector<FieldForm::Option> out;
        for (size_t i = 0; i < forceTags_.size(); ++i)
            out.push_back({forceTags_[i].empty() ? QString(uiText("Kinetica", "Все тела")) : QString::fromStdString(forceTags_[i]), double(i)});
        return out;
    }, [this] {
        const auto at = std::find(forceTags_.begin(), forceTags_.end(), forceDraft_.tag);
        return double(at == forceTags_.end() ? 0 : at - forceTags_.begin());
    }, [this](double i) { forceDraft_.tag = forceTags_[size_t(i)]; }).shown(field).name("forceTag")
        .tip(uiText("Kinetica", "Только тела с этой меткой (метки — в блоке «Объект»); пусто — все тела"));
    forceOwner_ = new QLabel;
    forceOwner_->setObjectName("forceOwner");
    forceOwner_->setWordWrap(true);
    forceCard_->body()->addWidget(forceOwner_);
    forceCard_->body()->addWidget(forceFields_);
    forceFire_ = new QPushButton(uiText("Kinetica", "Сработать"));
    forceFire_->setObjectName("forceFire");
    forceFire_->setToolTip(uiText("Kinetica", "Импульс срабатывает сейчас, в идущем мире; когда настанет его момент, он второй раз не сработает"));
    connect(forceFire_, &QPushButton::clicked, this, [this] { emit fireForceRequested(selectedId_); });
    connect(this, &SceneBuilder::modeChanged, this, [this] {
        forceFire_->setEnabled(!editing());
        emitShapeHandles(); // the orange points are the edit's: none while the scene plays
    });
    forceCard_->body()->addWidget(forceFire_);
    connect(forceCard_, &ComponentCard::removeClicked, this, &SceneBuilder::removeSelected);
    col->addWidget(forceCard_);
}

// The active force's values, "—" where the selected ones differ; «Действует на» lists the tags of the scene and of the selected forces.
void SceneBuilder::fillForceCard(const SceneObject& o) {
    const Force* f = forceById(o.id);
    forceCard_->setVisible(f);
    if (!f) return;
    std::set<std::string> tags;
    eachObjectList(graph_, [&](const auto& list) {
        for (const auto& x : list) tags.insert(x.tags.begin(), x.tags.end());
    });
    for (uint32_t id : selection_)
        if (const Force* s = forceById(id); s && !s->tag.empty()) tags.insert(s->tag);
    forceTags_.assign(1, std::string());
    forceTags_.insert(forceTags_.end(), tags.begin(), tags.end());
    fillSelected(forceFields_, forceDraft_, [this](uint32_t id) { return forceById(id); });
    forceFire_->setVisible(f->mode == ForceMode::Impulse);
    forceFire_->setEnabled(!editing());
    const Entity* body = forceBody(graph_, *f);
    const QString name = body ? QString::fromStdString(body->name) : QString();
    const bool idle = forceIdle(graph_, *f);
    forceOwner_->setVisible(f->shape != ForceShape::Radial);
    if (f->shape == ForceShape::Torque && !body) {
        forceOwner_->setStyleSheet("color: #e2b448;");
        forceOwner_->setText(uiText("Kinetica", "⚠ Момент ни на чём: он крутит тело, на котором стоит"));
        forceOwner_->setToolTip(uiText("Kinetica", "Выберите тело и создайте момент: «Сила ▾» → «Момент»"));
        return;
    }
    forceOwner_->setStyleSheet(idle ? "color: #e2b448;" : "");
    forceOwner_->setText(!body ? QString(uiText("Kinetica", "Поле: все тела в радиусе, лёгкие и тяжёлые одинаково"))
                         : !resolveInstance(graph_, *body).rigid.enabled ? QString(uiText("Kinetica", "⚠ У «%1» нет физики")).arg(name)
                         : idle ? QString(uiText("Kinetica", "⚠ «%1» закреплён")).arg(name)
                         : QString(uiText("Kinetica", "Тело: %1")).arg(name));
    forceOwner_->setToolTip(!body ? QString(uiText("Kinetica", "Поле действует на тела внутри своей сферы. Чтобы приложить силу к одному телу, выберите его и создайте силу"))
                            : idle ? QString(uiText("Kinetica", "Сила ничего не толкает, пока у фигуры нет роли «Твёрдое тело» или тело закреплено"))
                            : f->shape == ForceShape::Torque ? QString(uiText("Kinetica", "Момент крутит это тело вокруг своей оси +Y, где бы на теле ни стоял; ось поворачивает гизмо"))
                            : QString(uiText("Kinetica", "Сила приложена к этому телу в своей точке: вне центра масс закручивает его. Конец стрелки — направление и величина")));
}
