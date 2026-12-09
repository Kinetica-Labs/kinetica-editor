// Joints as the meta-objects they are (SceneBuilder.h): in the scene's list each joint is a row under the body it
// moves - as a robot description's link owns its parent joint - with the sensors on it under it, the bodies themselves
// staying a flat list a narrow panel can read; selected, its card «Сочленение»: what it holds on what, its main
// freedom's limit and drive (none, a servo, a velocity motor, a DC motor) and, while the scene plays, its angle, its
// servo's target and its motor's torque - read from the running world (ke::RobotWorld: the engine's poses, the
// privileged loop's truth, not an encoder's count).
#include "SceneBuilder.h"
#include "scene/SceneActions.h"
#include "UiLanguage.h"

#include "Icons.h"
#include "InspectorWidgets.h"
#include "scene/Assembly.h"

#include <QBoxLayout>
#include <QFontDatabase>
#include <QLabel>
#include <QTreeWidget>

#include <set>

#include <algorithm>
#include <cmath>
#include <limits>

using namespace ke;

namespace {

const double kDeg = 180.0 / 3.14159265358979323846;
const char* kAxisWords[] = {QT_TRANSLATE_NOOP("Kinetica", "ход по x"), QT_TRANSLATE_NOOP("Kinetica", "ход по y"), QT_TRANSLATE_NOOP("Kinetica", "ход по z"), QT_TRANSLATE_NOOP("Kinetica", "поворот вокруг x"), QT_TRANSLATE_NOOP("Kinetica", "поворот вокруг y"), QT_TRANSLATE_NOOP("Kinetica", "поворот вокруг z")};

// What the joint turns about or slides along, in the world's words: «поворот вокруг вертикали (Y)», not the frame's own
// "x" (a person who chose "about the vertical" read "about x" and thought it wrong). Another axis: its world vector.
QString worldAxisWords(const SceneGraph& g, const JointObject& j, int dof) {
    if (dof % 3 != 0) return uiText("Kinetica", kAxisWords[dof]);
    Vector3 anchor, axis;
    jointWorldFrame(g, j, anchor, axis);
    const bool turn = dof >= DofRx;
    const char* names[] = {"X", uiText("Kinetica", "вертикали (Y)"), "Z"};
    for (int k = 0; k < 3; ++k)
        if (std::fabs(axis[k]) > 0.999_r) return QString(turn ? uiText("Kinetica", "поворот вокруг ") : uiText("Kinetica", "ход вдоль ")) + names[k] + (!turn && axis[k] < 0 ? uiText("Kinetica", ", к минусу") : "");
    return QString(turn ? uiText("Kinetica", "поворот вокруг оси (%1, %2, %3)") : uiText("Kinetica", "ход вдоль (%1, %2, %3)")).arg(double(axis.x), 0, 'f', 2).arg(double(axis.y), 0, 'f', 2).arg(double(axis.z), 0, 'f', 2);
}

// The drive's kind as the card's list has it: 0 none, 1 servo, 2 velocity motor, 3 DC motor.
int driveKind(const JointDrive& d) { return !d.enabled ? 0 : d.constant > 0 ? 3 : d.stiffness > 0 ? 1 : 2; }

// The joint's kind in words, from its file word: hinge, slider, ball, weld...
QString kindWord(const JointObject& j) {
    const std::string w = jointKindWord(j);
    return w == "hinge" ? uiText("Kinetica", "шарнир") : w == "slider" ? uiText("Kinetica", "ползун") : w == "ball" ? uiText("Kinetica", "шаровой") : w == "weld" ? uiText("Kinetica", "сварка") : w == "cylinder" ? uiText("Kinetica", "цилиндрический")
         : w == "universal" ? uiText("Kinetica", "кардан") : w == "planar" ? uiText("Kinetica", "плоский") : uiText("Kinetica", "6 степеней");
}

QString driveWord(const JointObject& j) {
    const int dof = mainFreedom(j);
    if (dof < 0) return uiText("Kinetica", "сварка");
    const char* kinds[] = {uiText("Kinetica", "без привода"), uiText("Kinetica", "серво"), uiText("Kinetica", "мотор скорости"), uiText("Kinetica", "мотор пост. тока")};
    return kindWord(j) + " · " + kinds[driveKind(j.dof[dof].drive)];
}

} // namespace

JointObject* SceneBuilder::jointById(uint32_t id) {
    for (JointObject& j : graph_.joints)
        if (id != 0 && j.id == id) return &j;
    return nullptr;
}

// The joints' rows: each under the body it moves (its link a; on the world: at the top), the sensors on it under it.
void SceneBuilder::addJointRows(std::map<uint32_t, QTreeWidgetItem*>& rows, std::map<uint32_t, uint32_t>& under) {
    for (const JointObject& j : graph_.joints) {
        auto* item = new QTreeWidgetItem;
        const int dof = mainFreedom(j);
        const bool driven = dof >= 0 && j.dof[dof].drive.enabled;
        item->setText(0, QString::fromStdString(j.name) + " — " + driveWord(j));
        item->setIcon(0, deviceIcon(driven ? DeviceIcon::Effort : DeviceIcon::Joint, 22));
        item->setData(0, Qt::UserRole, j.id);
        const SceneObject* on = findObject(graph_, j.b);
        item->setToolTip(0, uiText("Kinetica", "Сочленение: двигает это тело на «") + (on ? QString::fromStdString(on->name) : QString(uiText("Kinetica", "мире"))) +
                                uiText("Kinetica", "»; выберите — его привод и пределы"));
        rows[j.id] = item;
        under[j.id] = ke::treeParent(graph_, j.id);
    }
    for (const SensorObject& s : graph_.sensors)
        if (findJoint(graph_, s.parent)) under[s.id] = s.parent;
}

// «Связи»: each joint under the body it stands on (b; the world's: at the top), the body it moves (a) under it - the
// chain of a robot as URDF writes it. A body two joints move (a closed loop) hangs under the first; a joint that would
// hang under its own child keeps its place.
void SceneBuilder::linkRows(const std::map<uint32_t, QTreeWidgetItem*>& rows, std::map<uint32_t, uint32_t>& under) {
    std::set<uint32_t> moved;
    const auto below = [&under](uint32_t id, uint32_t ancestor) {
        std::set<uint32_t> seen;
        for (uint32_t up = under[id]; up && seen.insert(up).second; up = under[up])
            if (up == ancestor) return true;
        return false;
    };
    for (const JointObject& j : graph_.joints) {
        if (!rows.count(j.a) || moved.count(j.a)) continue;
        const uint32_t on = rows.count(j.b) ? j.b : 0;
        if (on && (on == j.a || below(on, j.a))) continue; // the body it moves above its own base: a loop, left as it is
        under[j.id] = on, under[j.a] = j.id;
        moved.insert(j.a);
    }
}

void SceneBuilder::buildJointCard(QVBoxLayout* body) {
    jointCard_ = new ComponentCard(uiText("Kinetica", "Сочленение"), deviceIcon(DeviceIcon::Joint, 22));
    jointCard_->setObjectName("jointCard");
    jointCard_->setToolTip(uiText("Kinetica", "Сочленение держит звено на теле; его главная степень свободы — поворот шарнира или ход ползуна"));
    jointMount_ = new QLabel;
    jointMount_->setWordWrap(true);
    jointCard_->body()->addWidget(jointMount_);
    // The joint's main freedom and its drive; a turn in degrees on the card (5° a step), radians in the file.
    const auto free = [this] { return mainFreedom(jointDraft_) >= 0; };
    const auto f = [this]() -> JointFreedom& { return jointDraft_.dof[std::max(mainFreedom(jointDraft_), 0)]; };
    const auto d = [f]() -> JointDrive& { return f().drive; };
    const auto kind = [d] { return driveKind(d()); };
    const auto per = [this](const char* turn, const char* travel, bool angle = true) {
        return [=] { return mainFreedom(jointDraft_) >= DofRx ? FieldForm::Unit{turn, angle ? kDeg : 1, angle ? 5.0 : 0} : FieldForm::Unit{travel, 1, angle ? 0.01 : 0}; };
    };
    const auto when = [kind](std::vector<int> kinds) { return [=] { return std::count(kinds.begin(), kinds.end(), kind()) > 0; }; };
    jointFields_ = new FieldForm([this](bool click) { commitDraft(jointById(selectedId_), jointDraft_, &SceneGraph::joints, click); });
    // Where the joint is and which way its axis points, in the world: a click that set it in the wrong place is mended
    // here (a newcomer's pendulum turned through its post, with nowhere to move the axis).
    const auto frame = [this](Vector3& at, Vector3& axis) { jointWorldFrame(graph_, jointDraft_, at, axis); };
    // A rope's or a spring's own: its length - a rope's most, a spring's at rest -, a spring's stiffness and damping.
    const auto tie = [this] { return jointKind(jointDraft_) == JointType::Distance; };
    const auto spring = [this] { return jointKind(jointDraft_) == JointType::Distance && jointDraft_.distance.drive.enabled; };
    const auto length = [this, spring]() -> Real& { return spring() ? jointDraft_.distance.drive.target : jointDraft_.distance.upper; };
    const auto unit = [](const char* text) { return [=] { return FieldForm::Unit{text}; }; };
    jointFields_->number(uiText("Kinetica", "Длина"), 0.01, 1000, 0.05, 3, [length] { return double(length()); }, [length](double v) { length() = Real(v); })
        .unit(unit(uiText("Kinetica", " м"))).shown(tie).name("tetherLength")
        .tip(uiText("Kinetica", "Трос не пускает точки дальше этой длины, ближе провисает; пружина тянет их к ней в покое"));
    jointFields_->number(uiText("Kinetica", "Жёсткость"), 0.1, 1e7, 10, 1, [this] { return double(jointDraft_.distance.drive.stiffness); },
                         [this](double v) { jointDraft_.distance.drive.stiffness = Real(v); })
        .unit(unit(uiText("Kinetica", " Н/м"))).shown(spring).name("tetherStiffness").tip(uiText("Kinetica", "Сила пружины на метр растяжения: F = k·(L₀ − L)"));
    jointFields_->number(uiText("Kinetica", "Демпфирование"), 0, 1e6, 1, 2, [this] { return double(jointDraft_.distance.drive.damping); },
                         [this](double v) { jointDraft_.distance.drive.damping = Real(v); })
        .unit(unit(uiText("Kinetica", " Н·с/м"))).shown(spring).name("tetherDamping").tip(uiText("Kinetica", "Гасит колебания: сила против скорости растяжения"));
    jointFields_->choice(uiText("Kinetica", "Ось"), {uiText("Kinetica", "X мира"), uiText("Kinetica", "Y мира (вертикаль)"), uiText("Kinetica", "Z мира"), uiText("Kinetica", "своя")}, [=] {
        Vector3 at, axis;
        frame(at, axis);
        for (int k = 0; k < 3; ++k)
            if (std::fabs(std::fabs(axis[k]) - 1) < 1e-3f) return double(k);
        return 3.0;
    }, [=](double k) {
        if (k > 2) return;
        Vector3 at, axis, along(0.0f);
        frame(at, axis);
        along[int(k)] = 1;
        placeJoint(graph_, jointDraft_, at, along);
    }).name("jointAxis").shown(free).tip(uiText("Kinetica", "Ось поворота шарнира или хода ползуна в мире; звенья остаются где стоят"));
    for (int k = 0; k < 3; ++k)
        jointFields_->number(QString(uiText("Kinetica", "Точка оси %1")).arg(QChar('X' + k)), -1e4, 1e4, 0.01, 3, [=] {
            Vector3 at, axis;
            frame(at, axis);
            return double(at[k]);
        }, [=](double v) {
            Vector3 at, axis;
            frame(at, axis);
            at[k] = Real(v);
            placeJoint(graph_, jointDraft_, at, axis);
        }).unit([] { return FieldForm::Unit{uiText("Kinetica", " м")}; }).name(QString("jointAnchor%1").arg(QChar('X' + k))).tip(uiText("Kinetica", "Где на звеньях стоит ось сочленения, в мире"));
    // Its place and axis by the hand, beside the numbers it sets (proximity), as «Сустав» picks them: a face's centre, an
    // edge, a corner (Fusion's «Edit Joint Origin»).
    jointFields_->button(uiText("Kinetica", "Указать в виде…"), [this] { emit pickJointRequested(selectedId_); }).name("jointPick")
        .tip(uiText("Kinetica", "Щёлкните грань, ребро или угол в виде — точка и ось сустава встанут туда; звенья остаются где стоят"));
    jointFields_->toggle(uiText("Kinetica", "Предел"), [=] { return f().motion == JointMotion::Limited; }, [=](double on) { f().motion = on ? JointMotion::Limited : JointMotion::Free; })
        .shown(free).tip(uiText("Kinetica", "Ограничить ход: звено упирается, как у настоящего робота по паспорту"));
    for (Real JointFreedom::*end : {&JointFreedom::lower, &JointFreedom::upper})
        jointFields_->number(end == &JointFreedom::lower ? uiText("Kinetica", "От") : uiText("Kinetica", "До"), -1e4, 1e4, 5, 2, [=] { return f().*end; }, [=](double v) { f().*end = Real(v); })
            .unit(per(" °", uiText("Kinetica", " м"))).shown([=] { return free() && f().motion == JointMotion::Limited; });
    // The freedom's own spring, passive - a shock absorber's: no command, it pulls toward where it is unloaded.
    const auto sprung = [=] { return free() && f().spring.on(); };
    jointFields_->toggle(uiText("Kinetica", "Пружина"), [=] { return f().spring.on(); }, [=](double on) {
        f().spring = on ? JointSpring{2000, 50, 0} : JointSpring{};
    }).shown(free).name("jointSpring").tip(uiText("Kinetica", "Своя пружина с демпфером по степени свободы, как у амортизатора: тянет к точке покоя без команды"));
    const auto springField = [&](const char* label, double max, double step, Real JointSpring::*v) -> FieldForm& {
        return jointFields_->number(label, v == &JointSpring::rest ? -max : 0, max, step, 3, [=] { return f().spring.*v; }, [=](double x) { f().spring.*v = Real(x); });
    };
    springField(uiText("Kinetica", "Жёсткость"), 1e7, 100, &JointSpring::stiffness).unit(per(uiText("Kinetica", " Н·м/рад"), uiText("Kinetica", " Н/м"), false)).shown(sprung).name("jointSpringStiffness");
    springField(uiText("Kinetica", "Демпфирование"), 1e6, 10, &JointSpring::damping).unit(per(uiText("Kinetica", " Н·м·с/рад"), uiText("Kinetica", " Н·с/м"), false)).shown(sprung).name("jointSpringDamping");
    springField(uiText("Kinetica", "Покой"), 1e4, 0.01, &JointSpring::rest).unit(per(" °", uiText("Kinetica", " м"))).shown(sprung).name("jointSpringRest")
        .tip(uiText("Kinetica", "Где пружина не нагружена; амортизатор ставит её на провис под весом, чтобы тело стояло, где нарисовано"));
    jointFields_->choice(uiText("Kinetica", "Привод"), {uiText("Kinetica", "нет"), uiText("Kinetica", "серво: к цели"), uiText("Kinetica", "мотор скорости"), uiText("Kinetica", "мотор постоянного тока")}, kind, [=](double k) {
        JointDrive& drive = d(); // a kind picked starts from its usual numbers
        drive.enabled = k != 0;
        drive.stiffness = k == 1 ? (drive.stiffness > 0 ? drive.stiffness : 2000) : 0;
        drive.damping = k == 1 && drive.damping <= 0 ? 50 : drive.damping;
        drive.constant = k == 3 ? (drive.constant > 0 ? drive.constant : 0.05_r) : 0;
    }).shown(free).tip(uiText("Kinetica", "Привод: сила по степени свободы. Серво и мотор постоянного тока считает код робота, мотор скорости — физический движок"));
    const auto field = [&](const char* label, double min, double max, double step, int decimals, Real JointDrive::*v) -> FieldForm& {
        return jointFields_->number(label, min, max, step, decimals, [=] { return d().*v; }, [=](double x) { d().*v = Real(x); });
    };
    field(uiText("Kinetica", "Цель"), -1e5, 1e5, 5, 3, &JointDrive::target).unit(per(" °", uiText("Kinetica", " м"))).shown(when({1}));
    field(uiText("Kinetica", "Скорость"), -1e5, 1e5, 1, 3, &JointDrive::targetVelocity).unit(per(uiText("Kinetica", " °/с"), uiText("Kinetica", " м/с"))).shown(when({1, 2}));
    field(uiText("Kinetica", "Жёсткость"), 0, 1e7, 100, 1, &JointDrive::stiffness).unit(per(uiText("Kinetica", " Н·м/рад"), uiText("Kinetica", " Н/м"), false)).shown(when({1}));
    field(uiText("Kinetica", "Демпфирование"), 0, 1e6, 10, 2, &JointDrive::damping).unit(per(uiText("Kinetica", " Н·м·с/рад"), uiText("Kinetica", " Н·с/м"), false)).shown(when({1, 2}));
    jointFields_->number(uiText("Kinetica", "Предел силы"), 0, 1e7, 10, 1, [=] { return std::isfinite(d().maxForce) ? d().maxForce : 0; },
                         [=](double v) { d().maxForce = v > 0 ? Real(v) : std::numeric_limits<Real>::infinity(); })
        .unit(per(uiText("Kinetica", " Н·м (0 — без предела)"), uiText("Kinetica", " Н (0 — без предела)"), false)).shown(when({1, 2}));
    field(uiText("Kinetica", "Напряжение"), -1e3, 1e3, 1, 2, &JointDrive::voltage).unit([] { return FieldForm::Unit{uiText("Kinetica", " В")}; }).shown(when({3}));
    field(uiText("Kinetica", "Обмотка"), 1e-4, 1e4, 0.1, 3, &JointDrive::resistance).unit([] { return FieldForm::Unit{uiText("Kinetica", " Ом")}; }).shown(when({3}));
    field(uiText("Kinetica", "Константа K"), 0, 100, 0.01, 4, &JointDrive::constant).shown(when({3}));
    jointCard_->body()->addWidget(jointFields_);
    jointPower_ = new InlineBanner;
    jointPower_->setObjectName("jointPower");
    jointCard_->body()->addWidget(jointPower_);
    jointLive_ = new QLabel;
    jointLive_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    jointLive_->setWordWrap(true);
    jointCard_->body()->addWidget(jointLive_);
    connect(jointCard_, &ComponentCard::removeClicked, this, &SceneBuilder::removeSelected);
    body->addWidget(jointCard_);
}

bool SceneBuilder::placeJointAt(uint32_t joint, const Vector3& at, const Vector3& axis) {
    JointObject* j = jointById(joint);
    if (!j || !editing()) return false;
    remember();
    placeJoint(graph_, *j, at, axis);
    afterCardEdit(joint, true);
    return true;
}

void SceneBuilder::fillJointCard() {
    const JointObject* j = jointById(selectedId_);
    jointCard_->setVisible(j != nullptr);
    if (!j) return;
    jointDraft_ = *j;
    const int dof = std::max(mainFreedom(*j), 0);
    const SceneObject* a = findObject(graph_, j->a);
    const SceneObject* b = findObject(graph_, j->b);
    const bool tie = jointKind(*j) == JointType::Distance;
    const QString what = !tie ? worldAxisWords(graph_, *j, dof) : j->distance.drive.enabled ? uiText("Kinetica", "пружина между точками") : uiText("Kinetica", "трос между точками");
    jointMount_->setText("«" + QString::fromStdString(j->name) + "» · " + what + uiText("Kinetica", " · держит «") + (a ? QString::fromStdString(a->name) : "?") +
                         uiText("Kinetica", "» на ") + (b ? "«" + QString::fromStdString(b->name) + "»" : QString(uiText("Kinetica", "мире"))) +
                         (mainFreedom(*j) < 0 && !tie ? uiText("Kinetica", " · сварено, свободы нет") : ""));
    jointFields_->fill();
    jointLive_->setText(editing() ? uiText("Kinetica", "Угол, цель и момент — при пуске сцены") : "…");
    // A DC motor with nothing to drive it - 0 V of its own and no driver - stands still at ▶ with no word: said here with
    // the driver from the battery a click away (a tester found «Питание от батареи» only in a body's component menu).
    if (jointPower_) {
        const bool motor = std::any_of(std::begin(j->dof), std::end(j->dof), [](const JointFreedom& f) { return f.drive.enabled && f.drive.constant > 0 && f.drive.voltage == 0; });
        const bool driven = std::any_of(graph_.drivers.begin(), graph_.drivers.end(), [&](const DriverObject& d) { return d.joint == j->id; });
        if (motor && !driven) {
            const uint32_t id = j->id;
            jointPower_->showMessage(uiText("Kinetica", "Мотор без питания (0 В, нет драйвера) — на «Пуске» стоит"), uiText("Kinetica", "Питание от батареи"), [this, id] {
                uint32_t made = 0;
                std::string error;
                transact([&](SceneGraph& g, std::string&) { return (made = powerMotor(g, id)) != 0; }, error);
                if (made) emit statusMessage(uiText("Kinetica", "Мотор питается от батареи: ШИМ — в карточке драйвера, двигается и на ходу"));
            });
        } else
            jointPower_->clearMessage();
    }
}

// What a joint does now, read on the simulation's thread: its coordinate, its servo's target, its drive's effort.
QString jointLiveText(const Simulation& sim, uint32_t id) {
    const RobotWorld* robot = sim.robot();
    const JointObject* j = robot ? robot->jointSpec(id) : nullptr;
    Real x[6];
    if (!j || !robot->jointCoordinates(*sim.physics(), id, x)) return j || (robot && findJoint(robot->graph(), id)) ? uiText("Kinetica", "не построено (нет тел)") : QString();
    if (jointKind(*j) == JointType::Distance) // its frames' origins apart, and what pulls: the spring, or the rope held taut
        return QString(j->distance.drive.enabled ? uiText("Kinetica", "длина %1 м\nсила пружины %2 Н") : uiText("Kinetica", "длина %1 м\nнатяжение %2 Н"))
            .arg(double(length(Vector3(x[0], x[1], x[2]))), 0, 'f', 3).arg(double(robot->jointEffort(*sim.physics(), id)), 0, 'f', 2);
    const int dof = std::max(mainFreedom(*j), 0);
    const bool turn = dof >= DofRx;
    const double unit = turn ? kDeg : 1.0;
    const JointDrive& d = j->dof[dof].drive;
    QString t = QString(turn ? uiText("Kinetica", "угол %1 °") : uiText("Kinetica", "ход %1 м")).arg(double(x[dof]) * unit, 0, 'f', 3);
    t += QString(turn ? uiText("Kinetica", " · скорость %1 °/с") : uiText("Kinetica", " · скорость %1 м/с")).arg(double(robot->jointSpeed(*sim.physics(), id)) * unit, 0, 'f', 2);
    if (d.enabled && d.stiffness == 0 && d.constant == 0) // a velocity motor: what it was told beside what it does
        t += QString(turn ? uiText("Kinetica", " (задана %1 °/с)") : uiText("Kinetica", " (задана %1 м/с)")).arg(double(d.targetVelocity) * unit, 0, 'f', 2);
    if (d.enabled && d.stiffness > 0 && d.constant == 0) t += QString(uiText("Kinetica", " · цель %1")).arg(double(d.target) * unit, 0, 'f', 3);
    if (d.enabled) t += QString(turn ? uiText("Kinetica", "\nмомент мотора %1 Н·м") : uiText("Kinetica", "\nсила мотора %1 Н")).arg(double(robot->jointEffort(*sim.physics(), id)), 0, 'f', 3);
    return t;
}

// ---------------------------------------------------------------------------
// The gizmo on a joint: its frame - the point and the axes - as an object's pose
// ---------------------------------------------------------------------------
bool SceneBuilder::jointGizmoTarget() {
    const JointObject* j = jointById(selectedId_);
    if (!j || !editing()) return false;
    Vector3 pa, pb;
    Quaternion qa, qb;
    jointWorldFrames(graph_, *j, pa, qa, pb, qb); // frame b: where it stands on what holds it (jointWorldFrame)
    emit gizmoTarget(true, pb, qb);
    return true;
}

bool SceneBuilder::beginJointDrag() {
    const JointObject* j = jointById(selectedId_);
    if (!j || !editing()) return false;
    flushCode(); // what the hand did before the drag is said before it
    jointDrag_ = j->id;
    jointStart_ = *j;
    return true;
}

// Previewed on the graph itself; the edit goes in on release (finishJointDrag), as the card's numbers do.
void SceneBuilder::moveJoint(const GizmoPose& pose) {
    JointObject* j = jointById(jointDrag_);
    if (!j || pose.mode == GizmoMode::Scale || pose.mode == GizmoMode::Select) return;
    Vector3 pa, pb;
    Quaternion qa, qb;
    jointWorldFrames(graph_, jointStart_, pa, qa, pb, qb);
    if (pose.mode == GizmoMode::Translate) placeJointFrame(graph_, *j, pose.position, qb);
    else placeJointFrame(graph_, *j, pb, pose.rotation);
    refreshView();
}

void SceneBuilder::finishJointDrag(bool cancelled) {
    JointObject* j = jointById(jointDrag_);
    jointDrag_ = 0;
    if (!j) return;
    const JointObject moved = *j;
    *j = jointStart_; // the scene as before the drag: the edit below is the one change, one undo step
    const auto same = [](const Vector3& a, const Vector3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
    const bool changed = !same(moved.anchorA, j->anchorA) || !same(moved.anchorB, j->anchorB) || !same(moved.frameA, j->frameA) || !same(moved.frameB, j->frameB);
    if (!cancelled && changed) commitDraft(j, moved, &SceneGraph::joints, true);
    refreshView();
    updateGizmoTarget();
    fillInspector();
}
