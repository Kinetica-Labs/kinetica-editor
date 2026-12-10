// The IK goal while the scene plays; the gripper button under a goal (UR5e of examples/) (SceneBuilder::followGoals, Viewport::playHandleAt): an arm of two servo
// hinges and a hand; ▶, then «Цель IK» on the hand puts a see-through cube around it with the gizmo on it at
// once; the gizmo's X arrow dragged by the mouse in play moves the cube, the servos get new targets and the
// hand follows by its motors; a click on the cube in play selects it again, not grabbing the hand inside.
#include "SelfTestSupport.h"
#include <QLabel>
#include <QKeyEvent>
#include <QApplication>

#include "EditorOps.h"
#include "IkSolverView.h"
#include "ControllerKeys.h"
#include "Gamepad.h"
#include "MainWindow.h"
#include "PlotPanel.h"
#include "PlotSeries.h"
#include "scene/Kinematics.h"

#include <QCheckBox>
#include <QDockWidget>
#include <QElapsedTimer>
#include <QMenu>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QToolButton>

#include <algorithm>
#include <cmath>

using namespace ke;
using namespace selftest;

namespace {

Entity link(uint32_t id, const char* name, const Vector3& size, const Vector3& at, bool fixed, const Vector3& color) {
    Entity e;
    e.id = id, e.name = name, e.size = size, e.position = at, e.color = color;
    e.rigid.enabled = e.collider.enabled = true;
    e.rigid.fixed = fixed;
    return e;
}

JointObject hinge(uint32_t id, uint32_t a, uint32_t b, const Vector3& anchorA, const Vector3& anchorB) {
    JointObject j;
    j.id = id, j.a = a, j.b = b, j.anchorA = anchorA, j.anchorB = anchorB;
    j.frameA = j.frameB = {0, -90, 0}; // the frames' x along the world z: a turn in the x-y plane
    j.dof[DofRx].motion = JointMotion::Free;
    JointDrive& d = j.dof[DofRx].drive;
    d.enabled = true, d.stiffness = 4000, d.damping = 150, d.maxForce = 400;
    return j;
}

// A planar arm standing up: base, upper arm 0.4 m, forearm 0.3 m on servo hinges about z, a hand welded on.
SceneGraph standingArm() {
    SceneGraph g;
    const Vector3 orange(0.95f, 0.55f, 0.2f);
    g.entities = {link(1, "Основание", {0.3f, 0.1f, 0.3f}, {0, 0.05f, 0}, true, {0.4f, 0.4f, 0.45f}),
                  link(2, "Плечо", {0.08f, 0.4f, 0.08f}, {0, 0.3f, 0}, false, orange),
                  link(3, "Предплечье", {0.06f, 0.3f, 0.06f}, {0, 0.65f, 0}, false, orange),
                  link(4, "Схват", {0.08f, 0.04f, 0.08f}, {0, 0.82f, 0}, false, {0.3f, 0.6f, 0.95f})};
    g.joints = {hinge(10, 2, 1, {0, -0.2f, 0}, {0, 0.05f, 0}), hinge(11, 3, 2, {0, -0.15f, 0}, {0, 0.2f, 0})};
    JointObject weld;
    weld.id = 12, weld.a = 4, weld.b = 3, weld.anchorA = {0, -0.02f, 0}, weld.anchorB = {0, 0.15f, 0};
    g.joints.push_back(weld);
    return g;
}

// The hand's live position: its body in the newest snapshot.
Vector3 handNow(SceneBuilder& b, Viewport* v, uint32_t id = 4) {
    const int body = b.bodyOfEntity(id);
    return v->snapshot() && body >= 0 && size_t(body) < v->snapshot()->bodies.size() ? v->snapshot()->bodies[size_t(body)].pos : Vector3(0.0f);
}

// The gizmo's arrow along world axis k dragged by the mouse, `pixels` along its picture on the screen.
void dragArrow(Viewport* v, int k, float pixels) {
    const GizmoView gv = v->gizmoView();
    Vector3 axis(0.0f);
    axis[k] = 1;
    const Vector2 m0 = gv.project(v->gizmo().position() + v->gizmo().axis(k) * (0.6f * v->gizmo().armLength(gv)));
    const Vector2 dir = normalize(gv.project(v->gizmo().position() + axis) - gv.project(v->gizmo().position()));
    sendMouse(v, QEvent::MouseMove, toPoint(m0), Qt::NoButton, Qt::NoButton);
    sendMouse(v, QEvent::MouseButtonPress, toPoint(m0), Qt::LeftButton, Qt::LeftButton);
    for (int i = 1; i <= 12; ++i) sendMouse(v, QEvent::MouseMove, toPoint(m0 + dir * (pixels * float(i) / 12.0f)), Qt::NoButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, toPoint(m0 + dir * pixels), Qt::LeftButton, Qt::NoButton);
    pump(60);
}

void testGoalInPlay(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    const SceneGraph arm = standingArm();
    QString error;
    c.check(b.restoreSnapshot(QString::fromStdString(arm.save()), QString(), nextId(arm), error), ("the arm loads: " + error).toStdString().c_str());
    v->camera().lookAt(QVector3D(0.9f, 0.9f, 1.9f), QVector3D(0.1f, 0.55f, 0));
    // The top bar: «Фигура ▾» holds the primitives and a model; «Добавить датчик ▾» the six kinds - greyed with nothing selected,
    // all six for the hand, which hangs on a joint.
    auto* shapes = w.findChild<QToolButton*>("shapesButton");
    auto* sensors = w.findChild<QToolButton*>("sensorsButton");
    b.select(0);
    b.updateSensorActions();
    const auto camera = [](QAction* a) { return a->data().toInt() == int(SensorKind::Camera) || a->data().toInt() == int(SensorKind::Stereo); }; // they stand free
    const bool greyed = std::none_of(b.sensorActions().begin(), b.sensorActions().end(), [&](QAction* a) { return !camera(a) && a->isEnabled(); }) &&
                        std::all_of(b.sensorActions().begin(), b.sensorActions().end(), [&](QAction* a) { return !camera(a) || a->isEnabled(); });
    b.select(4);
    b.updateSensorActions();
    const bool open = std::all_of(b.sensorActions().begin(), b.sensorActions().end(), [](QAction* a) { return a->isEnabled(); });
    c.check(shapes && shapes->menu() && shapes->menu()->actions().size() == 7 && sensors && sensors->menu() && greyed && open,
            "the top bar groups the shapes under «Фигура ▾» and the sensors under «Добавить датчик ▾», greyed until a body is selected - but the cameras, which stand free");
    // Before the click, the place: the IMU's item under the cursor shows a dot on the hand's top face and a ray up from it.
    QAction* imuItem = nullptr;
    for (QAction* a : sensors ? sensors->menu()->actions() : QList<QAction*>())
        if (a->text().endsWith("IMU")) imuItem = a;
    if (imuItem) emit sensors->menu()->hovered(imuItem);
    const Viewport::Drawing* shown = v->drawing("ghost:sensor dot");
    const bool rayShown = v->drawing("ghost:sensor ray") != nullptr;
    const ke::Vector3 dot = shown && !shown->points.empty() ? shown->points[0] : ke::Vector3(-1.0f); // a copy: closing clears it
    ke::Vector3 top, look;
    const bool placed = b.sensorPreview(ke::SensorKind::Imu, top, look);
    std::printf("  «%s» hovered: a dot at (%.3f, %.3f, %.3f), looking (%.2f, %.2f, %.2f)\n", imuItem ? qPrintable(imuItem->text()) : "-",
                dot.x, dot.y, dot.z, look.x, look.y, look.z);
    if (sensors) emit sensors->menu()->aboutToHide();
    c.check(imuItem && rayShown && placed && ke::length(dot - top) < 1e-5f && look.y > 0.99f && !v->drawing("ghost:sensor dot"),
            "«Наклон и вращение — IMU»: hovered, the view shows where it will sit - a dot on the top face and its ray - gone when the menu closes");
    b.play();
    waitFrames(v, 30, 10000);
    if (auto* add = w.findChild<QPushButton*>("addGoal")) add->click();
    pump(200);
    const uint32_t goal = b.selectedId();
    const Entity* g = entity(b, goal);
    c.check(g && g->goalOf == 4 && b.mode() == SceneBuilder::Mode::Playing && b.goalSelected() && !v->editMode() && v->gizmoShown(),
            "«Цель IK» while the scene plays: the goal is selected and its gizmo shows at once (the view stays in play)");
    const Vector3 at = g ? g->position : Vector3(0.0f);
    const Real targetBefore = b.graph().joints[1].dof[DofRx].drive.target;
    std::vector<QString> lines;
    b.setCodeReporter([&lines](const QString& op, const QJsonObject&) { lines.push_back(op); });
    dragArrow(v, 1, -60.0f); // down, then aside: the arm standing straight reaches nothing to its side at its full height
    dragArrow(v, 0, 60.0f);
    b.setCodeReporter([&w](const QString& op, const QJsonObject& a) { dynamic_cast<MainWindow&>(w).operators()->report("ui", op, a); });
    g = entity(b, goal);
    const float moved = g ? g->position.x - at.x : 0.0f, lowered = g ? at.y - g->position.y : 0.0f;
    const Real targetAfter = b.graph().joints[1].dof[DofRx].drive.target;
    std::printf("  the goal's Y and X arrows dragged 60 px in play: the goal %.3f m down, %.3f m aside; the elbow's servo target %.3f -> %.3f rad; "
                "%zu lines, the last %s\n", double(lowered), double(moved), double(targetBefore), double(targetAfter), lines.size(),
                lines.empty() ? "none" : lines.back().toStdString().c_str());
    c.check(moved > 0.03f && lowered > 0.03f && std::fabs(targetAfter - targetBefore) < 1e-6_r && lines.size() == 2 && lines.back() == "scene_move",
            "the goal's gizmo drags it while the scene plays, each drag one scene_move line; the scene's servo targets stay - the "
            "running world leads the hand to the goal");
    const uint64_t from = v->snapshot() ? v->snapshot()->frame : 0;
    waitFrames(v, from + 150, 20000);
    const float off = g ? length(handNow(b, v) - g->position) : 1.0f;
    std::printf("  2.5 s later the hand is %.4f m from the goal\n", double(off));
    c.check(off < 0.01f, "the hand follows the goal by its servos (within 1 cm)");
    // The goal selected while the scene runs: its arm in the plots, a chart a motor; its solver under its card.
    auto* plots = w.findChild<PlotPanel*>();
    const PlotSeries* elbow = plots ? plots->series("Шарнир 11/rx coordinate") : nullptr;
    const PlotSeries* miss = plots ? plots->series(entity(b, goal)->name + "/miss") : nullptr;
    if (auto* more = w.findChild<QPushButton*>("ikMore"); more && !more->isChecked()) more->click(); // «Подробно»: the solver
    pump(30);
    auto* ik = dynamic_cast<IkSolverView*>(w.findChild<QWidget*>("ikSolverView"));
    std::printf("  plots: «%s», %zu charts; the elbow's angle %s, the miss %s; the solver's card %s with %zu rounds\n",
                plots ? plots->objectTitle().toStdString().c_str() : "?", plots ? plots->charts().size() : 0, elbow ? "recorded" : "missing",
                miss ? "recorded" : "missing", ik && ik->isVisible() ? "shown" : "hidden", ik ? ik->residual().size() : 0);
    c.check(plots && plots->objectTitle().startsWith("Рука: ") && elbow && miss, "an IK goal selected in play shows its arm's motors and miss in the plots");
    c.check(ik && ik->isVisible() && ik->residual().size() >= 2, "the goal's card shows its solver's residual round by round");
    if (!dir.isEmpty()) windowShot(w).save(dir + "/goal-gizmo-play.png");
    b.select(4); // the hand: no gizmo in play
    pump(60);
    const bool hidden = !v->gizmoShown();
    sendMouse(v, QEvent::MouseButtonPress, toPoint(v->gizmoView().project(g ? g->position : Vector3(0.0f))), Qt::LeftButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, toPoint(v->gizmoView().project(g ? g->position : Vector3(0.0f))), Qt::LeftButton, Qt::NoButton);
    pump(60);
    c.check(hidden && b.selectedId() == goal && v->gizmoShown(), "in play a click on the see-through goal selects it again, the hand inside not grabbed");
    b.stop();
    pump(100);
}

} // namespace

// The UR5e of examples/: in edit mode its goal's gizmo moves the goal, not the arm; its goal's card has «Схват: сжать»; a click closes the fingers (their drives to the far end)
// as one assembly_grip line in the console, the button turns into «Схват: разжать», one undo opens them again; in play the mouse tugs the arm by a link and takes its goal;
// the whole robot selected shows its collider guides at once.
void testGripButton(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    QString error;
    const bool opened = b.openFile(MainWindow::scenesDir() + "/ur5e.kscene", error);
    c.check(opened, "examples/scenes/ur5e.kscene opens");
    if (!opened) return;
    // The whole UR5e selected: its links' collider guides drawn at once - from the points the engine gets (HullPoints.h),
    // not from the hull of each mesh's tens of thousands of points (26 s, the window hung at a click on the arm).
    QElapsedTimer clock;
    clock.start();
    b.select(54);
    pump(30);
    const qint64 selectMs = clock.elapsed();
    std::printf("  the UR5e's group selected with its collider guides in %lld ms\n", static_cast<long long>(selectMs));
    c.check(selectMs < 1000, "selecting the whole UR5e draws its links' collider guides at once (under a second)");
    b.select(52);
    pump(60);
    // In edit mode there are no motors: the goal's gizmo moves the goal, the arm stands; the card forecasts.
    const Vector3 hand = entity(b, 16)->position, goalAt = entity(b, 52)->position;
    dragArrow(v, 1, -60.0f);
    const float goalMoved = length(entity(b, 52)->position - goalAt), handMoved = length(entity(b, 16)->position - hand);
    std::printf("  edit mode, the goal's Y arrow dragged: the goal %.3f m, the hand %.4f m\n", double(goalMoved), double(handMoved));
    c.check(goalMoved > 0.03f && handMoved < 1e-6f,
            "in edit mode the goal's gizmo moves only the goal - the arm stands (no motors without the physics)");
    b.undoAction()->trigger();
    pump(60);
    auto* grip = w.findChild<QPushButton*>("gripToggle");
    auto* dock = w.findChild<QDockWidget*>("consoleDock");
    auto* log = dock ? dock->findChild<QPlainTextEdit*>() : nullptr;
    const auto target = [&] {
        for (const JointObject& j : b.graph().joints)
            if (j.id == 19) return j.dof[0].drive.target;
        return Real(-1);
    };
    const bool offered = grip && grip->isVisible() && grip->text() == "Схват: сжать";
    if (grip) grip->click();
    pump(60);
    const bool closed = target() > 0.0279f && grip && grip->text() == "Схват: разжать" && log &&
                        log->toPlainText().contains("ed.assembly_grip(goal=52, close=True)");
    b.undoAction()->trigger();
    pump(60);
    c.check(offered && closed && target() < 1e-6f && grip->text() == "Схват: сжать",
            "the UR5e's goal offers «Схват: сжать»; a click closes the fingers as one assembly_grip line, one undo opens them");
    // In play the mouse tugs the arm by a link outside its goal - wrist 1: a press inside the see-through goal takes the
    // goal, the hand's handle (testGoalDragInPlay) - and let go, the servos bring the gripper back to where it stood.
    b.select(0); // the goal's gizmo around the hand would take the press: a drag of its handle moves the goal
    b.play();
    const auto frame = [v] { return v->snapshot() ? v->snapshot()->frame : 0; };
    waitFrames(v, frame() + 60, 10000);
    const Vector3 home = handNow(b, v, 16);
    const QPointF from = toPoint(v->gizmoView().project(handNow(b, v, 10))), to = from + QPointF(0, -80);
    sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
    for (int k = 1; k <= 8; ++k) sendMouse(v, QEvent::MouseMove, from + (to - from) * (k / 8.0), Qt::NoButton, Qt::LeftButton), pump(16);
    waitFrames(v, frame() + 60, 10000);
    const float tugged = length(handNow(b, v, 16) - home);
    sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
    waitFrames(v, frame() + 360, 20000);
    const float back = length(handNow(b, v, 16) - home), goalMovedInPlay = length(entity(b, 52)->position - goalAt);
    std::printf("  in play wrist 1 dragged 80 px up: the gripper %.3f m from where it stood; let go, 6 s later %.4f m (the goal moved %.4f m)\n",
                double(tugged), double(back), double(goalMovedInPlay));
    c.check(tugged > 0.05f && back < 0.005f && goalMovedInPlay < 1e-6f,
            "in play the mouse tugs the UR5e by a link, and let go, the arm comes back");
    b.stop();
    pump(100);
}

// The UR5e's goal taken by the mouse while the scene plays, the camera close to the hand: a press on the goal (the
// force-torque sensor's glyph inside it notwithstanding) selects it and a drag moves it in one gesture; Ctrl+drag
// turns it; the gripper follows both and settles; the drag is one undo step and one line, assembly_goal_pose.
void testGoalDragInPlay(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    b.select(52);
    b.frameSelected();
    b.select(0);
    b.play();
    const auto frame = [v] { return v->snapshot() ? v->snapshot()->frame : 0; };
    waitFrames(v, frame() + 60, 10000);
    auto* dock = w.findChild<QDockWidget*>("consoleDock");
    auto* log = dock ? dock->findChild<QPlainTextEdit*>() : nullptr;
    const auto drag = [&](QPointF by, Qt::KeyboardModifiers keys) {
        const QPointF from = toPoint(v->gizmoView().project(entity(b, 52)->position)), to = from + by;
        sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton, keys);
        for (int k = 1; k <= 10; ++k) sendMouse(v, QEvent::MouseMove, from + (to - from) * (k / 10.0), Qt::NoButton, Qt::LeftButton, keys), pump(16);
        sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton, keys);
        waitFrames(v, frame() + 180, 20000); // 3 s: the arm gets there and settles
    };
    const Vector3 start = entity(b, 52)->position, startTurn = entity(b, 52)->rotationDeg;
    const Quaternion startQ = objectRotation(*entity(b, 52));
    drag({80, -40}, Qt::NoModifier);
    const bool selected = b.selectedId() == 52;
    const Vector3 moved = entity(b, 52)->position;
    const float off = length(handNow(b, v, 16) - moved);
    drag({60, 0}, Qt::ControlModifier);
    const Entity* g = entity(b, 52);
    const Quaternion goalTurn = objectRotation(*g);
    const int hand = b.bodyOfEntity(16);
    const Quaternion handTurn = v->snapshot()->bodies[size_t(hand)].rot;
    const float turned = 2 * std::acos(std::min(1.0f, std::fabs(dot(goalTurn, startQ)))) * 180 / 3.14159265f;
    const float turnOff = 2 * std::acos(std::min(1.0f, std::fabs(dot(goalTurn, handTurn)))) * 180 / 3.14159265f;
    const bool line = log && log->toPlainText().contains("ed.assembly_goal_pose(goal=52");
    b.undoAction()->trigger();
    pump(60);
    const bool undone = length(entity(b, 52)->position - moved) < 1e-5f && length(entity(b, 52)->rotationDeg - startTurn) < 1e-3f;
    std::printf("  play, the goal taken by the mouse: selected %s, moved %.3f m with the gripper %.4f m off; Ctrl+drag turned it %.1f deg, "
                "the gripper %.2f deg off; a line %s; one undo takes the turn back %s\n", selected ? "yes" : "no", double(length(moved - start)),
                double(off), double(turned), double(turnOff), line ? "yes" : "no", undone ? "yes" : "no");
    c.check(selected && length(moved - start) > 0.03f && off < 0.005f && turned > 10 && turnOff < 1 && line && undone,
            "in play the mouse takes the IK goal: a drag moves it, Ctrl+drag turns it, the gripper follows; one undo, one line");
    b.stop();
    pump(100);
}

// A pad held as a test says: its controls are what the test set, never unplugged.
class HeldPad : public Gamepad {
public:
    void set(const std::string& control, double v) { state_[control] = v; }
    bool read() override { return !gone; }
    bool gone = false; // unplugged
};

// The UR5e's panel by hand: ▶ gives it the keys (the simulation bar says them); D held 1 s of the simulation takes the IK goal 0.15 m
// along x and the arm after it, and so does the pad's left stick held to the right (its binding left_stick); Space closes
// the gripper - it does not pause; T gives the keys back to the window, and Space pauses again.
void testPanelKeys(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    QString error;
    if (!b.openFile(MainWindow::scenesDir() + "/ur5e.kscene", error)) {
        c.check(false, "examples/scenes/ur5e.kscene opens");
        return;
    }
    b.play();
    if (!waitFrames(v, 30, 15000)) return c.check(false, "the UR5e plays");
    uint32_t effector = 0; // the hand the panel's goal leads
    for (const Entity& e : b.graph().entities)
        if (e.goalOf) effector = e.goalOf;
    const auto goalX = [v, effector] { // the hand, as the frame draws it
        if (v->snapshot())
            for (const auto& body : v->snapshot()->bodies)
                if (body.object == effector) return double(body.pos.x);
        return 0.0;
    };
    const auto key = [&w](QEvent::Type t, Qt::Key k, const QString& text) {
        QWidget* to = QApplication::focusWidget() ? QApplication::focusWidget() : &w;
        QKeyEvent over(QEvent::ShortcutOverride, k, Qt::NoModifier, text);
        QCoreApplication::sendEvent(to, &over);
        if (over.isAccepted() && t == QEvent::ShortcutOverride) return;
        QKeyEvent e(t, k, Qt::NoModifier, text);
        QCoreApplication::sendEvent(to, &e);
    };
    // So many seconds of the simulation's own time pass (the panel moves its goal a step at a time, so a loaded machine
    // moves it as far, only later); a wall-clock cap of ten times as long.
    const auto simSeconds = [v](double seconds) {
        const double t0 = v->snapshot() ? double(v->snapshot()->time) : 0;
        QElapsedTimer wall;
        wall.start();
        while (wall.elapsed() < qint64(seconds * 10000) && (!v->snapshot() || double(v->snapshot()->time) - t0 < seconds)) pump(10);
    };
    auto* keys = w.findChild<ControllerKeys*>();
    const QString note = keys ? keys->note() : QString();
    const double x0 = goalX();
    key(QEvent::KeyPress, Qt::Key_D, "d");
    simSeconds(1);
    key(QEvent::KeyRelease, Qt::Key_D, "d");
    simSeconds(0.3);
    const double moved = goalX() - x0;
    double padMoved = 0, runOn = 1;
    if (keys) {
        auto pad = std::make_unique<HeldPad>();
        HeldPad* held = pad.get();
        keys->usePad(std::move(pad));
        const double x1 = goalX();
        held->set("left_x", 1);
        simSeconds(1);
        held->set("left_x", 0);
        simSeconds(0.3);
        padMoved = goalX() - x1;
        held->set("left_x", 1); // pulled out with the stick held: the arm stops, it does not run on
        pump(300);
        held->gone = true;
        pump(300);
        const double x2 = goalX();
        pump(700);
        runOn = goalX() - x2;
        keys->usePad(nullptr);
    }
    key(QEvent::KeyPress, Qt::Key_Space, " ");
    key(QEvent::KeyRelease, Qt::Key_Space, " ");
    pump(200);
    const bool stillPlaying = b.mode() == SceneBuilder::Mode::Playing;
    key(QEvent::KeyPress, Qt::Key_T, "t");
    key(QEvent::KeyRelease, Qt::Key_T, "t");
    pump(100);
    // The terminal takes text as a field does: its «t» is its own, not the pult's T (it once lost it while a scene played).
    if (auto* terminal = w.findChild<QWidget*>("terminalView"))
        c.check(terminal->testAttribute(Qt::WA_InputMethodEnabled), "the terminal says it takes text: the window's letter keys leave it its keys");
    std::printf("  the UR5e's panel: the bar says «%s»; D held 1 s - the hand %.3f m along x, the pad's stick %.3f m; Space - still playing %s\n",
                note.left(60).toUtf8().constData(), moved, padMoved, stillPlaying ? "yes" : "no");
    c.check(!note.isEmpty() && moved > 0.1 && moved < 0.2 && stillPlaying, "▶ gives the panel the keys: D moves the arm, Space grips, not pauses");
    c.check(padMoved > 0.1 && padMoved < 0.2, "the pad's left stick to the right moves the arm as D does (its binding left_stick)");
    std::printf("  the pad pulled out with its stick held: the hand %.3f m on in 0.7 s (held on: about 0.1 m, the hand settling\n"
                "  on its goal: a few mm)\n", runOn);
    c.check(std::fabs(runOn) < 0.03, "a pad pulled out with its stick held lets go: the arm stops");
    b.stop();
    pump(100);
}

// A goal's path by clicks (its card's «Путь: точки кликом»): the button takes the view; two clicks on the floor make the
// goal's two points at its height over where they were; «Курс по ходу» turns the goal along its way (the first point's
// heading the way from the goal's start to the next point); one undo takes the heading back off; Esc ends the clicks and lights the button off.
void testGoalPathClicks(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    QString error;
    if (!b.openFile(MainWindow::scenesDir() + "/ur5e.kscene", error)) return void(c.check(false, "examples/scenes/ur5e.kscene opens"));
    const uint32_t goal = 52;
    b.select(goal);
    pump(100);
    auto* clicks = w.findChild<QPushButton*>("goalPathClicks");
    auto* face = w.findChild<QCheckBox*>("goalPathFace");
    if (!entity(b, goal) || !entity(b, goal)->goalOf || !clicks || !face || !clicks->isVisibleTo(&w))
        return void(c.check(false, "a goal's card has «Путь: точки кликом» and «Курс по ходу»"));
    const float height = entity(b, goal)->position.y;
    v->camera().lookAt(QVector3D(0.0f, 2.2f, 2.4f), QVector3D(0.0f, 0.0f, 0.0f));
    clicks->click();
    pump(50);
    const bool taken = v->pluginTool() == "assembly_path" && clicks->isChecked();
    const Vector3 p1(0.6f, 0.0f, 0.5f), p2(-0.6f, 0.0f, 0.5f);
    for (const Vector3& p : {p1, p2}) {
        const QPointF at = v->pixelOf(p);
        sendMouse(v, QEvent::MouseButtonPress, at, Qt::LeftButton, Qt::LeftButton);
        sendMouse(v, QEvent::MouseButtonRelease, at, Qt::LeftButton, Qt::NoButton);
        pump(50);
    }
    const Entity* g = entity(b, goal);
    const bool two = g && g->path.size() == 2 && length(g->path[0] - Vector3(p1.x, height, p1.z)) < 0.02f &&
                     length(g->path[1] - Vector3(p2.x, height, p2.z)) < 0.02f && g->pathTurns.empty();
    std::printf("  two clicks on the floor: %zu points, the first (%.3f, %.3f, %.3f), the goal's height %.3f\n", g ? g->path.size() : 0,
                g && !g->path.empty() ? double(g->path[0].x) : 0.0, g && !g->path.empty() ? double(g->path[0].y) : 0.0,
                g && !g->path.empty() ? double(g->path[0].z) : 0.0, double(height));
    face->click();
    pump(50);
    g = entity(b, goal);
    const Vector3 way = g && g->path.size() == 2 ? g->path[1] - g->position : Vector3(1.0f, 0.0f, 0.0f); // its neighbours: the start, the next
    const float expected = std::atan2(-way.z, way.x) * 180.0f / 3.14159265f;
    const bool faces = g && g->pathTurns.size() == 2 && std::fabs(g->pathTurns[0].y - expected) < 0.1f;
    std::printf("  «Курс по ходу»: the first point's heading %.1f degrees, the way %.1f\n", g && !g->pathTurns.empty() ? double(g->pathTurns[0].y) : -999.0,
                double(expected));
    b.undoStep();
    pump(50);
    g = entity(b, goal);
    const bool undone = g && g->path.size() == 2 && g->pathTurns.empty();
    QKeyEvent esc(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QCoreApplication::sendEvent(v, &esc);
    pump(50);
    c.check(taken && two && faces && undone && v->pluginTool().isEmpty() && !clicks->isChecked(),
            "a goal's path by clicks: two points at its height, «Курс по ходу» turns it along the way, one undo takes the heading off, Esc ends");
}

int runGoalTests(QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& shotsDir) {
    Checker c;
    testGoalInPlay(c, w, b, v, shotsDir);
    testGripButton(c, w, b, v);
    testGoalDragInPlay(c, w, b, v);
    testPanelKeys(c, w, b, v);
    testGoalPathClicks(c, w, b, v);
    return c.failures;
}
