// Making things with the mouse (CreateTool, ViewportTools.h), pressed the way a person does it, step by
// step: a box by three clicks (a corner, the opposite corner, the height), the hint naming each step and
// the size; one scene.add(...) line in the console, one undo; a box dragged on the top of the first; a click
// on the same spot waits, Backspace goes a step back, Esc drops what was begun and then leaves; a sphere by
// a drag; a cylinder snapped by Ctrl; a lamp placed and raised; a spot and a camera placed, raised and
// aimed; a right click and a tool of the shelf leave the mode. Then joints, the magnet, held phrases and the trace - one
// function a topic, run in order by runCreateTests. Each check prints one line.
#include "SelfTestSupport.h"
#include "scene/Assembly.h"

#include "EditorOps.h"
#include "JointGlyphs.h"
#include "MainWindow.h"
#include "SceneMarkers.h"
#include "SurfaceMagnet.h"
#include "UiLanguage.h"
#include "Viewport.h"

#include <QDockWidget>
#include <QKeyEvent>
#include <QMenu>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QStatusBar>
#include <QToolButton>
#include <QToolBar>
#include <QRegularExpression>
#include <QJsonArray>

#include <algorithm>
#include <cmath>
#include <set>

using namespace ke;
using namespace selftest;

namespace {

QPointF onScreen(Viewport* v, const Vector3& p) { return toPoint(v->gizmoView().project(p)); }

// «Фигура ▾» or «Свет ▾» → its k-th item, as the menu is clicked.
void choose(QMainWindow& w, int k, const char* button = "shapesButton") {
    auto* menuButton = w.findChild<QToolButton*>(button);
    if (menuButton && menuButton->menu() && k < menuButton->menu()->actions().size()) menuButton->menu()->actions()[k]->trigger();
    pump(30);
}

void key(Viewport* v, int k) {
    QKeyEvent press(QEvent::KeyPress, k, Qt::NoModifier);
    QCoreApplication::sendEvent(v, &press);
    pump(30);
}

// The mouse (no button) over the world points a .. b in steps.
void glide(Viewport* v, const Vector3& a, const Vector3& b, Qt::KeyboardModifiers m = Qt::NoModifier) {
    for (int i = 1; i <= 8; ++i) sendMouse(v, QEvent::MouseMove, onScreen(v, a + (b - a) * (float(i) / 8.0f)), Qt::NoButton, Qt::NoButton, m);
    pump(20);
}

// Where a light shines, or a camera looks: its -y, or its -z, turned by its rotation.
Vector3 looking(const SceneObject& o, const Vector3& local) { return objectRotation(o).rotate(local); }

// The left button pressed over world point a, moved over b in steps, released there, the keys held.
void dragOver(Viewport* v, const Vector3& a, const Vector3& b, Qt::KeyboardModifiers m = Qt::NoModifier) {
    sendMouse(v, QEvent::MouseButtonPress, onScreen(v, a), Qt::LeftButton, Qt::LeftButton, m);
    for (int i = 1; i <= 10; ++i) sendMouse(v, QEvent::MouseMove, onScreen(v, a + (b - a) * (float(i) / 10.0f)), Qt::NoButton, Qt::LeftButton, m);
    sendMouse(v, QEvent::MouseButtonRelease, onScreen(v, b), Qt::LeftButton, Qt::NoButton, m);
    pump(30);
}

void clickAt(Viewport* v, const QPointF& p, Qt::MouseButton button = Qt::LeftButton, Qt::KeyboardModifiers m = Qt::NoModifier) {
    sendMouse(v, QEvent::MouseButtonPress, p, button, button, m);
    sendMouse(v, QEvent::MouseButtonRelease, p, button, Qt::NoButton, m);
    pump(30);
}

// A click begins the drawing (on the floor, or on the face of the magnet «На грань»), a second on the same spot puts the ready shape.
void readyAt(Viewport* v, const QPointF& p) {
    clickAt(v, p);
    clickAt(v, p);
}

// The height phase: the mouse (no button) up the vertical through `corner` to `height`, then a click there.
void raiseAndClick(Viewport* v, const Vector3& corner, float height, Qt::KeyboardModifiers m = Qt::NoModifier) {
    const Vector3 top = corner + Vector3(0.0f, height, 0.0f);
    for (int i = 1; i <= 8; ++i) sendMouse(v, QEvent::MouseMove, onScreen(v, corner + (top - corner) * (float(i) / 8.0f)), Qt::NoButton, Qt::NoButton, m);
    clickAt(v, onScreen(v, top), Qt::LeftButton, m);
}

bool near(const Vector3& a, const Vector3& b) { return length(a - b) < 1e-4f; }

// «Сустав» from the start: it stays on after a joint (the next one waits), so a fresh start - two selected parts taken
// anew - turns it off first.
void jointAnew(QMainWindow& w) {
    if (auto* a = w.findChild<QAction*>("jointTool"); a && a->isChecked()) a->trigger();
    trigger(w, "jointTool");
}

// The console's lines that make a shape.
QStringList addLines(QPlainTextEdit* log) {
    QStringList out;
    for (const QString& line : log->toPlainText().split('\n'))
        if (line.contains("scene.add(")) out << line;
    return out;
}

// A box with a body, by the operation a button calls; its id.
uint32_t put(EditorOps* ops, Vector3 at, Vector3 size) {
    return uint32_t(ops->runNow("scene_add", {{"shape", "box"}, {"role", "rigid"}, {"position", QJsonArray{at.x, at.y, at.z}},
                                              {"size", QJsonArray{size.x, size.y, size.z}}}).value("id").toInt());
}

// The shapes by the mouse: a box by three clicks, typed sizes, on a top face, step back and Esc, a sphere, a cylinder, a lamp, a spot, a camera; leaving the mode.
void shapesByMouse(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit* log, const QString& dir) {
    choose(w, 0); // Куб
    c.check(v->createMode() && v->createWhat().shape == ShapeKind::Box && v->cursor().shape() == Qt::CrossCursor &&
                v->mouseHint().contains("шаг 1/3") && v->mouseHint().contains("двойной щелчок — сразу 0.2 м") && v->mouseHint().contains("Esc") &&
                v->mouseHint().contains("Shift") && v->createLabel().startsWith("Куб: угол основания\nщелчок или протяжка"),
            "«Фигура ▾» → «Куб» starts making a box: a cross cursor; by it and in the status bar where the first click goes, a click or a drag "
            "draws it, a double click puts a ready 0.2 m one");

    // A click begins it, a second on the spot: a ready 0.2 m box standing there, selected, and the mode is over - a newcomer is not
    // left in the tool.
    const size_t before = b.graph().entities.size();
    const Vector3 a(-0.3f, 0.0f, 0.1f);
    clickAt(v, onScreen(v, a));
    const bool begun = v->createMode() && v->mouseHint().contains("шаг 2/3") && b.graph().entities.size() == before;
    clickAt(v, onScreen(v, a));
    const Entity& box = last(b);
    const uint32_t first = box.id;
    const QStringList lines = addLines(log);
    std::printf("  a click made: %s at (%.3f, %.3f, %.3f) size (%.3f, %.3f, %.3f); the console: %s\n", box.name.c_str(), double(box.position.x),
                double(box.position.y), double(box.position.z), double(box.size.x), double(box.size.y), double(box.size.z),
                qPrintable(lines.join(" | ")));
    c.check(begun && b.graph().entities.size() == before + 1 && box.shape == ShapeKind::Box && near(box.size, Vector3(0.2f)) &&
                length(box.position - Vector3(-0.3f, 0.1f, 0.1f)) < 2e-3f && entityIsGeometryOnly(box) && b.selectedId() == first && !v->createMode(),
            "a click begins a box on the floor, a second on the spot makes the ready 0.2 m one there, selected; the mode is over");
    c.check(lines.size() == 1 && lines[0].contains("scene.add(\"box\", position=(") && lines[0].contains("size=(0.2, 0.2, 0.2))"),
            "the console shows it as one line: scene.add(\"box\", position=..., size=...)");
    b.undoAction()->trigger();
    pump(60);
    c.check(b.graph().entities.size() == before && !entity(b, first), "one undo takes the box away");
    b.redoAction()->trigger();
    pump(60);
    c.check(entity(b, first), "redo brings it back");

    // A drag with Shift: the footprint 0.4 x 0.3 m, then its height 0.2 m with a click - each step named; Shift keeps the mode.
    choose(w, 0);
    const Vector3 a2(0.6f, 0.0f, 0.0f), corner = a2 + Vector3(0.4f, 0.0f, 0.3f), top = corner + Vector3(0.0f, 0.2f, 0.0f); // clear of the later ones
    sendMouse(v, QEvent::MouseButtonPress, onScreen(v, a2), Qt::LeftButton, Qt::LeftButton, Qt::ShiftModifier);
    for (int i = 1; i <= 10; ++i) sendMouse(v, QEvent::MouseMove, onScreen(v, a2 + (corner - a2) * (float(i) / 10.0f)), Qt::NoButton, Qt::LeftButton, Qt::ShiftModifier);
    const QString base = v->mouseHint(), baseLabel = v->createLabel();
    sendMouse(v, QEvent::MouseButtonRelease, onScreen(v, corner), Qt::LeftButton, Qt::NoButton, Qt::ShiftModifier);
    pump(30);
    glide(v, corner, top, Qt::ShiftModifier);
    const QString rising = v->mouseHint();
    if (!dir.isEmpty()) windowShot(w).save(dir + "/create-height.png");
    std::printf("  base: %s (%d chars)\n  by the cursor: %s\n  rising: %s\n", qPrintable(base), int(base.size()), qPrintable(QString(baseLabel).replace('\n', " / ")),
                qPrintable(rising));
    c.check(base.contains("шаг 2/3") && base.contains("0.40 × 0.30 м") && rising.contains("шаг 3/3") && rising.contains("высота 0.20 м") &&
                baseLabel == "Основание 0.40 × 0.30 м\nщелчок — высота\n0–9 Enter — размер числом",
            "a drag draws it step by step: 2/3 the footprint with its size, 3/3 its height; by the cursor the size, what a click does, the keys");
    clickAt(v, onScreen(v, top), Qt::LeftButton, Qt::ShiftModifier);
    const Entity& drawn = last(b);
    c.check(drawn.id != first && near(drawn.size, Vector3(0.4f, 0.2f, 0.3f)) && near(drawn.position, Vector3(0.8f, 0.1f, 0.15f)) &&
                b.selectedId() == drawn.id && v->createMode() && v->mouseHint().contains("шаг 1/3"),
            "the drawn box is 0.4 x 0.3 x 0.2 m on the floor, selected; with Shift the mode stays for one more");

    // Sizes typed: a click, «0,45 0.3» Enter - the footprint exactly 0.45 x 0.3 m the way the mouse went -, «0.25» Enter - the height;
    // the hint shows what is typed; Space typed is the size's, not Play's.
    {
        const Vector3 spot(-0.6f, 0.0f, -0.5f);
        clickAt(v, onScreen(v, spot), Qt::LeftButton, Qt::ShiftModifier);
        sendMouse(v, QEvent::MouseMove, onScreen(v, spot + Vector3(0.1f, 0.0f, 0.1f)), Qt::NoButton, Qt::NoButton, Qt::ShiftModifier);
        for (int k : {Qt::Key_0, Qt::Key_Comma, Qt::Key_4, Qt::Key_5}) key(v, k);
        v->setFocus();
        dynamic_cast<MainWindow&>(w).operators()->runNow("ui_key", {{"key", "Space"}, {"window", true}}); // through the window's shortcuts: Play's key
        pump(30);
        for (int k : {Qt::Key_0, Qt::Key_Period, Qt::Key_3}) key(v, k);
        const bool shown = v->mouseHint().contains("основание = 0.45 0.3") && v->createLabel() == "Основание = 0.45 0.3\nEnter — принять";
        key(v, Qt::Key_Return);
        const bool height = v->mouseHint().contains("шаг 3/3");
        for (int k : {Qt::Key_0, Qt::Key_Period, Qt::Key_2, Qt::Key_5, Qt::Key_Return}) key(v, k);
        const Entity& typed = last(b);
        c.check(shown && height && near(typed.size, Vector3(0.45f, 0.25f, 0.3f)) && near(typed.position, spot + Vector3(0.225f, 0.125f, 0.15f)) && b.editing(),
                "sizes typed: a click, «0,45 0.3» Enter, «0.25» Enter - a box of exactly 0.45 x 0.3 x 0.25 m from the spot the way the mouse went");
    }
    // The same through ui_type, as a tester types: «0.3 0.3» Enter, «0.3» Enter - the dots stay dots (they came as unknown keys
    // and «0.3» made a 3 m cube).
    {
        EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
        const Vector3 spot(0.8f, 0.0f, -0.6f);
        clickAt(v, onScreen(v, spot), Qt::LeftButton, Qt::ShiftModifier);
        sendMouse(v, QEvent::MouseMove, onScreen(v, spot + Vector3(0.1f, 0.0f, 0.1f)), Qt::NoButton, Qt::NoButton, Qt::ShiftModifier);
        v->setFocus();
        ops->runNow("ui_type", {{"text", "0.3 0.3"}});
        key(v, Qt::Key_Return);
        ops->runNow("ui_type", {{"text", "0.3"}});
        key(v, Qt::Key_Return);
        const Entity& typed = last(b);
        c.check(near(typed.size, Vector3(0.3f, 0.3f, 0.3f)), ("ui_type «0.3 0.3» Enter, «0.3» Enter draws a 0.3 m cube: " + QString::number(typed.size.x) + " × " +
                QString::number(typed.size.y) + " × " + QString::number(typed.size.z)).toStdString().c_str());
    }

    // On the top of the first box: a box dragged out there stands on its top face.
    const Vector3 onTop(-0.35f, 0.2f, 0.05f), onTopCorner = onTop + Vector3(0.1f, 0.0f, 0.1f);
    dragOver(v, onTop, onTopCorner, Qt::ShiftModifier);
    raiseAndClick(v, onTopCorner, 0.1f, Qt::ShiftModifier);
    const Entity& upper = last(b);
    const Entity* lower = entity(b, first);
    const float gap = lower ? (upper.position.y - 0.5f * upper.size.y) - (lower->position.y + 0.5f * lower->size.y) : 1.0f;
    c.check(upper.id != drawn.id && near(upper.size, Vector3(0.1f, 0.1f, 0.1f)) && std::fabs(gap) < 2e-3f,
            "a box dragged out on the top of another stands on its top face");

    // Backspace goes a step back, Esc drops the thing begun - the mode stays -, Esc again leaves.
    const size_t made = b.graph().entities.size();
    const Vector3 spot(0.5f, 0.0f, 0.5f);
    dragOver(v, spot, spot + Vector3(0.2f, 0.0f, 0.2f), Qt::ShiftModifier);
    const bool rising2 = v->mouseHint().contains("шаг 3/3");
    key(v, Qt::Key_Backspace);
    const bool back = v->mouseHint().contains("шаг 2/3");
    key(v, Qt::Key_Escape);
    const bool dropped = v->createMode() && v->mouseHint().contains("шаг 1/3");
    key(v, Qt::Key_Escape);
    c.check(rising2 && back && dropped && !v->createMode() && b.graph().entities.size() == made,
            "Backspace goes a step back; Esc drops the box begun and the mode stays; Esc with nothing begun leaves");

    // A sphere: «Сфера», a drag of 0.1 m from its centre.
    choose(w, 1);
    const Vector3 centre(0.5f, 0.0f, -0.3f);
    dragOver(v, centre, centre + Vector3(0.1f, 0.0f, 0.0f));
    const Entity& ball = last(b);
    std::printf("  a sphere dragged: %s %s at (%.3f, %.3f, %.3f) size %.3f, selected %s, mode %s\n", ball.name.c_str(),
                ball.shape == ShapeKind::Sphere ? "sphere" : "not a sphere", double(ball.position.x), double(ball.position.y), double(ball.position.z),
                double(ball.size.x), b.selectedId() == ball.id ? "yes" : "no", v->createMode() ? "on" : "off");
    c.check(ball.shape == ShapeKind::Sphere && near(ball.size, Vector3(0.2f)) && near(ball.position, Vector3(0.5f, 0.1f, -0.3f)) &&
                b.selectedId() == ball.id && !v->createMode(),
            "a sphere: its centre and a drag of 0.1 m make a ball of radius 0.1 m on the floor, selected; the mode over");

    // A cylinder with Ctrl held: its centre, radius and height on the 5 cm grid.
    choose(w, 2);
    const Vector3 axis(-0.61f, 0.0f, -0.38f), rim = axis + Vector3(0.12f, 0.0f, 0.0f);
    dragOver(v, axis, rim, Qt::ControlModifier);
    raiseAndClick(v, rim, 0.27f, Qt::ControlModifier);
    const Entity& drum = last(b);
    c.check(drum.shape == ShapeKind::Cylinder && near(drum.size, Vector3(0.2f, 0.25f, 0.2f)) && near(drum.position, Vector3(-0.6f, 0.125f, -0.4f)),
            "Ctrl snaps a cylinder's centre, radius and height to 5 cm");

    // A lamp: its place on the floor, 1 m up, a click.
    choose(w, 1, "lightsButton");
    const size_t lights = b.graph().lights.size();
    const Vector3 lampFoot(0.3f, 0.0f, -0.5f);
    clickAt(v, onScreen(v, lampFoot));
    raiseAndClick(v, lampFoot, 1.0f);
    const Light* lamp = b.graph().lights.size() == lights + 1 ? &b.graph().lights.back() : nullptr;
    std::printf("  a lamp: %zu new, at (%.3f, %.3f, %.3f), mode %s\n", b.graph().lights.size() - lights, lamp ? double(lamp->position.x) : 0.0,
                lamp ? double(lamp->position.y) : 0.0, lamp ? double(lamp->position.z) : 0.0, v->createMode() ? "on" : "off");
    c.check(!v->createMode() && lamp && lamp->kind == LightKind::Point &&
                length(lamp->position - Vector3(0.3f, 1.0f, -0.5f)) < 0.02f && b.selectedId() == lamp->id &&
                log->toPlainText().contains("scene.add_light(\"point\", position=(0.3, 1, -0.5))"),
            "a lamp: a click on the floor, the mouse up 1 m, a click - it hangs there; one scene.add_light line");

    // A spot: its place, 1.2 m up, then aimed at a point of the floor.
    choose(w, 2, "lightsButton");
    const Vector3 spotFoot(-0.5f, 0.0f, 0.5f), lit(0.2f, 0.0f, 0.1f);
    clickAt(v, onScreen(v, spotFoot));
    raiseAndClick(v, spotFoot, 1.2f);
    glide(v, spotFoot + Vector3(0.0f, 1.2f, 0.0f), lit);
    const QString aiming = v->mouseHint();
    if (!dir.isEmpty()) { // seen from further away for the picture: the spot's cone reaches the floor
        const QVector3D eye = v->camera().eye(), centre = v->camera().target();
        v->camera().lookAt(QVector3D(2.6f, 2.2f, 3.2f), QVector3D(0.0f, 0.4f, 0.0f));
        glide(v, lit, lit);
        windowShot(w).save(dir + "/create-spot.png");
        v->camera().lookAt(eye, centre);
        glide(v, lit, lit);
    }
    clickAt(v, onScreen(v, lit));
    const Light& spotlight = b.graph().lights.back();
    const Vector3 shine = looking(spotlight, Vector3(0.0f, -1.0f, 0.0f)), wanted = normalize(lit - spotlight.position);
    std::printf("  spot at (%.3f, %.3f, %.3f) shining (%.3f, %.3f, %.3f); %s\n", double(spotlight.position.x), double(spotlight.position.y),
                double(spotlight.position.z), double(shine.x), double(shine.y), double(shine.z), qPrintable(aiming));
    c.check(spotlight.kind == LightKind::Spot && length(spotlight.position - Vector3(-0.5f, 1.2f, 0.5f)) < 0.02f && dot(shine, wanted) > 0.999f &&
                aiming.contains("шаг 3/3") && aiming.contains("куда светит"),
            "a spot: a place, 1.2 m up, a click on the floor where it shines - it shines there");

    // A camera: the toolbar's «Камера», a place, 0.8 m up, aimed at the first box.
    if (QAction* cam = w.findChild<QAction*>("create_camera")) cam->trigger();
    pump(30);
    const size_t cameras = b.graph().cameras.size();
    const Vector3 camFoot(0.6f, 0.0f, 0.9f), seen(-0.1f, 0.2f, 0.25f);
    clickAt(v, onScreen(v, camFoot));
    raiseAndClick(v, camFoot, 0.8f);
    glide(v, camFoot + Vector3(0.0f, 0.8f, 0.0f), seen);
    if (!dir.isEmpty()) {
        const QVector3D eye = v->camera().eye(), centre = v->camera().target();
        v->camera().lookAt(QVector3D(2.6f, 2.2f, 3.2f), QVector3D(0.0f, 0.4f, 0.0f));
        glide(v, seen, seen);
        windowShot(w).save(dir + "/create-camera.png");
        v->camera().lookAt(eye, centre);
        glide(v, seen, seen);
    }
    clickAt(v, onScreen(v, seen));
    const Camera* camera = b.graph().cameras.size() == cameras + 1 ? &b.graph().cameras.back() : nullptr;
    const Vector3 view = camera ? looking(*camera, Vector3(0.0f, 0.0f, -1.0f)) : Vector3(0.0f);
    c.check(camera && length(camera->position - Vector3(0.6f, 0.8f, 0.9f)) < 0.02f && dot(view, normalize(seen - camera->position)) > 0.995f &&
                log->toPlainText().contains("scene.add_camera(eye=("),
            "a camera: a place, 0.8 m up, a click on the box - it looks at the box; one scene.add_camera line");

    // Leaving the mode: Esc with nothing begun; a right click; a tool of the shelf.
    key(v, Qt::Key_Escape);
    const bool escaped = !v->createMode() && v->cursor().shape() == Qt::ArrowCursor;
    choose(w, 3); // Конус
    const bool cone = v->createMode() && v->createWhat().shape == ShapeKind::Cone;
    clickAt(v, onScreen(v, Vector3(-0.6f, 0.0f, -0.4f)), Qt::RightButton);
    const bool rightOut = !v->createMode();
    choose(w, 2); // Цилиндр
    trigger(w, "toolMove");
    pump(30);
    const size_t now = b.graph().entities.size();
    clickAt(v, onScreen(v, Vector3(-0.6f, 0.0f, -0.4f)));
    c.check(escaped && cone && rightOut && !v->createMode() && b.graph().entities.size() == now,
            "Esc with nothing begun, a right click and the shelf's Move leave the mode: a click then makes nothing");
}

// «Сустав» by the mouse: an edge's hinge, a corner's ball, a bar brought to an edge, the menu's kinds, put again from the card.
void jointByMouse(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit*, const QString&) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    // «Сустав»: a block and a bar lying against it; the mouse on the block's top edge where the bar touches - the guess is a
    // hinge along that edge (a lid's) - a click there, a click on the bar: the bar (the smaller) hangs on the block about the
    // edge, free; the tool is over. Then a corner: a ball.
    b.newScene();
    const uint32_t block = put(ops, {0, 0.1f, 0}, {0.4f, 0.2f, 0.4f}), bar = put(ops, {0.4f, 0.15f, 0}, {0.4f, 0.1f, 0.1f});
    v->camera().lookAt(QVector3D(0.9f, 0.7f, 0.9f), QVector3D(0.3f, 0.1f, 0.0f));
    pump(100);
    jointAnew(w);
    const auto join = [&](Vector3 first, Vector3 second) {
        sendMouse(v, QEvent::MouseMove, onScreen(v, first), Qt::NoButton, Qt::NoButton); // near the edge, not on it: the snap finds it
        pump(30);
        clickAt(v, onScreen(v, first));
        sendMouse(v, QEvent::MouseMove, onScreen(v, second), Qt::NoButton, Qt::NoButton);
        pump(30);
        clickAt(v, onScreen(v, second));
        pump(30);
    };
    join({0.19f, 0.2f, 0.01f}, {0.5f, 0.2f, 0});
    const QJsonArray joints = ops->runNow("scene_list", {{"kind", "joint"}}).value("objects").toArray();
    const QString text = joints.isEmpty() ? QString() : ops->runNow("scene_get", {{"id", joints[0].toObject().value("id").toInt()}}).value("text").toString();
    std::printf("  «Сустав» at the block's edge, then the bar:\n%s", qPrintable(text));
    const ke::JointObject* hinge = nullptr;
    for (const ke::JointObject& j : b.graph().joints)
        if (!joints.isEmpty() && j.id == uint32_t(joints[0].toObject().value("id").toInt())) hinge = &j;
    const auto* jointTool = w.findChild<QAction*>("jointTool");
    c.check(hinge && hinge->a == bar && hinge->b == block && near(hinge->anchorB, Vector3(0.2f, 0.1f, 0.0f)) && text.contains("free rx") &&
                jointTool && jointTool->isChecked(),
            "«Сустав»: a click at the block's edge and one on the bar - the bar hangs on the block about that edge, free; the tool stays on for the next");

    const auto unjoin = [&] { // one pair takes one joint: the one before goes first (Del takes a joint alone)
        QJsonArray ids;
        for (const ke::JointObject& j : b.graph().joints) ids.append(int(j.id));
        if (!ids.isEmpty()) ops->runNow("scene_delete", {{"ids", ids}});
    };
    unjoin();
    jointAnew(w);
    join({-0.19f, 0.2f, -0.19f}, {0.5f, 0.2f, 0});
    const QJsonArray two = ops->runNow("scene_list", {{"kind", "joint"}}).value("objects").toArray();
    const QString cornerJoint = two.size() != 1 ? QString() : ops->runNow("scene_get", {{"id", two[0].toObject().value("id").toInt()}}).value("text").toString();
    std::printf("  «Сустав» at the block's corner:\n%s", qPrintable(cornerJoint));
    c.check(cornerJoint.contains(QRegularExpression("free[^\\n]*rx")) && cornerJoint.contains(QRegularExpression("free[^\\n]*ry")) &&
                cornerJoint.contains(QRegularExpression("free[^\\n]*rz")) && cornerJoint.contains("anchor_b -0.2 0.1 -0.2"),
            "«Сустав» at a corner guesses a ball at the corner: turns free every way");

    // The edge is caught along its whole length: the mouse near its end, not its middle, is still the edge's hinge - there.
    unjoin();
    jointAnew(w);
    join({0.19f, 0.2f, 0.17f}, {0.5f, 0.2f, 0});
    const QJsonArray three = ops->runNow("scene_list", {{"kind", "joint"}}).value("objects").toArray();
    const QString endJoint = three.size() != 1 ? QString() : ops->runNow("scene_get", {{"id", three[0].toObject().value("id").toInt()}}).value("text").toString();
    std::printf("  «Сустав» near the end of the block's edge:\n%s", qPrintable(endJoint));
    c.check(endJoint.contains(QRegularExpression("anchor_b 0\\.2 0\\.1 0\\.1[5-9]")) && endJoint.contains("free rx") && !endJoint.contains("free ry"),
            "«Сустав» near an edge's end catches the edge: a hinge along it, where the mouse points (by the end, not the middle)");

    // Fusion's Joint: a bar lying apart, a click on the block's edge, a click on a snap point of the bar - the bar comes to the
    // edge, face to face, and hangs there; one Ctrl+Z takes back the joint and the move together.
    b.newScene();
    const uint32_t post = put(ops, {0, 0.2f, 0}, {0.4f, 0.4f, 0.4f}), loose = put(ops, {0.9f, 0.05f, 0.6f}, {0.4f, 0.1f, 0.1f});
    ops->runNow("scene_set", {{"id", int(post)}, {"line", "rigid"}, {"key", "fixed"}, {"values", QJsonArray{1}}});
    v->camera().lookAt(QVector3D(1.6f, 1.4f, 2.0f), QVector3D(0.4f, 0.2f, 0.2f));
    pump(100);
    const Vector3 apart = entity(b, loose)->position;
    jointAnew(w);
    sendMouse(v, QEvent::MouseMove, onScreen(v, {0.19f, 0.4f, 0.0f}), Qt::NoButton, Qt::NoButton);
    pump(30);
    clickAt(v, onScreen(v, {0.19f, 0.4f, 0.0f}));
    sendMouse(v, QEvent::MouseMove, onScreen(v, {0.9f, 0.1f, 0.6f}), Qt::NoButton, Qt::NoButton);
    pump(30);
    const QString before = v->magnetLabel(); // over the part apart, before the click: that it comes, and how it would not
    c.check(before.contains("подъедет сюда") && before.contains("Ctrl — соединить там, где стоят"),
            ("«Сустав» over a part apart says before the click that it comes over, and that Ctrl joins them where they stand: «" + before + "»").toStdString().c_str());
    // Ctrl held by the click's own event (as a script's mouse holds it): joined where they stand, nothing moved.
    sendMouse(v, QEvent::MouseMove, onScreen(v, {0.9f, 0.1f, 0.6f}), Qt::NoButton, Qt::NoButton, Qt::ControlModifier);
    pump(30);
    clickAt(v, onScreen(v, {0.9f, 0.1f, 0.6f}), Qt::LeftButton, Qt::ControlModifier);
    pump(30);
    const bool stayed = near(entity(b, loose)->position, apart) && b.graph().joints.size() == 1;
    std::printf("  Ctrl on the second click: the bar at (%.3f %.3f %.3f), %zu joint\n", double(entity(b, loose)->position.x), double(entity(b, loose)->position.y),
                double(entity(b, loose)->position.z), b.graph().joints.size());
    c.check(stayed, "«Сустав» with Ctrl held on the second click joins the parts where they stand: the bar does not move");
    ops->runNow("edit_undo", {});
    pump(30);
    v->setFocus();
    QKeyEvent esc(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QCoreApplication::sendEvent(v, &esc);
    pump(30);
    jointAnew(w);
    join({0.19f, 0.4f, 0.0f}, {0.9f, 0.1f, 0.6f}); // the block's top edge, then the bar's top face's centre
    const Vector3 came = entity(b, loose)->position;
    const size_t aligned = b.graph().joints.size();
    std::printf("  aligned: the bar from (%.3f %.3f %.3f) to (%.3f %.3f %.3f), %zu joint\n", double(apart.x), double(apart.y), double(apart.z),
                double(came.x), double(came.y), double(came.z), aligned);
    ops->runNow("edit_undo", {});
    const bool undone = near(entity(b, loose)->position, apart) && b.graph().joints.empty();
    c.check(aligned == 1 && length(came - apart) > 0.3f && came.y > 0.39f && undone,
            "«Сустав» onto a snap point of a part lying apart brings it there face to face and joins it; one Ctrl+Z takes both back");

    // The menu's other kinds: 5 - a cylinder joint (turns and slides along its axis).
    jointAnew(w);
    key(v, Qt::Key_5);
    join({0.19f, 0.4f, 0.0f}, {0.9f, 0.1f, 0.6f});
    const QString cylinder = b.graph().joints.empty() ? QString() : ops->runNow("scene_get", {{"id", int(b.graph().joints[0].id)}}).value("text").toString();
    std::printf("  key 5, a cylinder joint:\n%s", qPrintable(cylinder));
    c.check(cylinder.contains(QRegularExpression("free[^\\n]*rx")) && cylinder.contains(QRegularExpression("free[^\\n]*tx")),
            "«Сустав» 5: a cylinder joint - it turns and slides along one axis");

    // The card's «Указать в виде…»: the joint selected, the button, one click on the block's top edge by its far end - the joint
    // moves there, the links stay; one undo step.
    const uint32_t cyl = b.graph().joints.empty() ? 0 : b.graph().joints[0].id;
    b.select(cyl);
    pump(60);
    const Vector3 loosePos = entity(b, loose)->position;
    if (auto* pick = w.findChild<QPushButton*>("jointPick")) pick->click();
    pump(30);
    sendMouse(v, QEvent::MouseMove, onScreen(v, {-0.15f, 0.4f, 0.19f}), Qt::NoButton, Qt::NoButton);
    pump(30);
    clickAt(v, onScreen(v, {-0.15f, 0.4f, 0.19f})); // near the block's top edge at z = 0.2, by its -x end
    pump(30);
    const QString moved = ops->runNow("scene_get", {{"id", int(cyl)}}).value("text").toString();
    std::printf("  the cylinder joint put again by «Указать в виде…»:\n%s", qPrintable(moved));
    c.check(moved.contains(QRegularExpression("anchor_b -0\\.1[0-9]* 0\\.2 0\\.2 ")) && near(entity(b, loose)->position, loosePos),
            "«Указать в виде…» on a joint's card: a click on an edge puts the joint there, the links stay");

    // The view's two assembly tools, one at a time: «Сустав» on turns the magnet off and keeps the view's mode; the magnet on, back.
    {
        auto* magnet = w.findChild<QAction*>("magnetTool");
        auto* joint = w.findChild<QAction*>("jointTool");
        bool magnetOnToolbar = false;
        for (auto* toolbar : w.findChildren<QToolBar*>())
            magnetOnToolbar |= toolbar->actions().contains(magnet);
        c.check(!magnetOnToolbar, "the toolbar offers the separate operators without the ready-link Magnet button");
        if (magnet && joint) {
            magnet->setChecked(true);
            joint->setChecked(true);
            const bool jointWon = joint->isChecked() && !magnet->isChecked() && v->magnetMode();
            magnet->setChecked(true);
            const bool magnetWon = magnet->isChecked() && !joint->isChecked() && v->magnetMode();
            magnet->setChecked(false);
            c.check(jointWon && magnetWon && !v->magnetMode(), "the magnet and «Сустав»: one on at a time, the view's mode stays with the one on");
        } else {
            c.check(false, "the editor has the legacy ready-link action and «Сустав»");
        }
    }
}

// The magnet «На грань»: a shape on the face under the mouse by its normal, forces and ropes from a face.
void magnetOnFace(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit* log, const QString&) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    // The magnet «На грань»: the shape of «Фигура ▾» on the face under the mouse, standing by the face's normal, with no joint - the choice
    // first, the magnet after. A block turned 25 degrees, a cylinder chosen, the magnet on (the drawing of the cylinder ends), the mouse on
    // the block's top face: the picture shows the polygon the ray crossed on that face, its plane, the normal, the tilt; a click begins the
    // drawing there and a second on the spot puts the ready cylinder (its up along the normal, the console giving the axis); the cube chosen
    // with the magnet on keeps the magnet; one undo takes a primitive away, Esc leaves; the three tools of the view go one at a time.
    {
        b.newScene();
        const uint32_t block = uint32_t(ops->runNow("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.3, 0.0}}, {"size", QJsonArray{0.6, 0.2, 0.6}},
                                                                {"rotation", QJsonArray{0.0, 0.0, -25.0}}})
                                                    .value("id")
                                                    .toInt());
        const Vector3 normal(std::sin(25.0f * 3.14159265f / 180.0f), std::cos(25.0f * 3.14159265f / 180.0f), 0.0f);
        const Vector3 face = Vector3(0.0f, 0.3f, 0.0f) + normal * 0.1f; // the top face's centre
        v->camera().lookAt(QVector3D(1.2f, 1.2f, 1.5f), QVector3D(0.0f, 0.3f, 0.0f));
        pump(100);
        auto* surface = w.findChild<QAction*>("surfaceMagnet");
        auto* link = w.findChild<QAction*>("magnetTool");
        auto* cylinder = w.findChild<QAction*>("create_cylinder");
        auto* box = w.findChild<QAction*>("create_box");
        if (!surface || !link || !cylinder || !box) {
            c.check(false, "the toolbar has the magnet «На грань» and «Фигура ▾»");
        } else {
            cylinder->trigger();
            surface->setChecked(true);
            c.check(surface->isChecked() && v->magnetMode() && !v->createMode(), "«На грань» after «Фигура ▾ → Цилиндр»: the magnet has the mouse");
            link->setChecked(true);
            const bool linkWon = link->isChecked() && !surface->isChecked() && v->magnetMode();
            surface->setChecked(true);
            const bool surfaceWon = surface->isChecked() && !link->isChecked() && v->magnetMode();
            c.check(linkWon && surfaceWon, "the magnet «На грань», the link magnet and «Сустав»: one on at a time");
            const size_t before = b.graph().entities.size();
            sendMouse(v, QEvent::MouseMove, onScreen(v, face), Qt::NoButton, Qt::NoButton);
            pump(30);
            const std::vector<LineLayer>& layers = v->magnetLayers();
            auto onFace = [&](const std::vector<float>& lines) {
                bool all = !lines.empty();
                for (size_t i = 0; i + 3 <= lines.size(); i += 4) all = all && std::fabs(dot(Vector3(lines[i], lines[i + 1], lines[i + 2]) - face, normal)) < 2e-3f;
                return all;
            };
            const bool drawn = layers.size() == size_t(SurfaceMagnet::Layers);
            const std::vector<float> arrow = drawn ? layers[SurfaceMagnet::Normal].lines : std::vector<float>();
            const Vector3 shaft = arrow.size() >= 8 ? normalize(Vector3(arrow[4] - arrow[0], arrow[5] - arrow[1], arrow[6] - arrow[2])) : Vector3(0.0f);
            Vector3 anchor(0.0f); // the mean of the anchor's ring and cross: the point the cylinder will stand on
            const std::vector<float> mark = drawn ? layers[SurfaceMagnet::Anchor].lines : std::vector<float>();
            for (size_t i = 0; i + 3 <= mark.size(); i += 4) anchor += Vector3(mark[i], mark[i + 1], mark[i + 2]) * (4.0f / float(mark.size()));
            c.check(drawn && layers[SurfaceMagnet::Polygon].lines.size() == 24 && onFace(layers[SurfaceMagnet::Polygon].lines) &&
                        onFace(layers[SurfaceMagnet::Plane].lines) && onFace(layers[SurfaceMagnet::AxisX].lines) && onFace(layers[SurfaceMagnet::AxisZ].lines) &&
                        onFace(mark) && length(anchor - face) < 0.01f &&
                        dot(shaft, normal) > 0.999f && !layers[SurfaceMagnet::Tilt].lines.empty() && !layers[SurfaceMagnet::Ghost].lines.empty(),
                    "«На грань» draws why: the anchor under the mouse, the polygon the ray crossed and its plane on the face, the axes along it, the normal, the tilt");
            readyAt(v, onScreen(v, face));
            const Entity& made = last(b);
            const Vector3 up = objectRotation(made).rotate(Vector3(0.0f, 1.0f, 0.0f));
            const QStringList lines = addLines(log);
            c.check(b.graph().entities.size() == before + 1 && made.shape == ShapeKind::Cylinder && near(made.size, Vector3(0.2f)) && dot(up, normal) > 0.999f &&
                        std::fabs(dot(made.position - face, normal) - 0.1f) < 2e-3f && length(made.position - face - normal * 0.1f) < 0.03f &&
                        !lines.isEmpty() && lines.last().contains("axis=(") && b.selectedId() == made.id && surface->isChecked() && !v->createMode(),
                    "«На грань»: two clicks on a slanted face put the ready cylinder standing on it by the normal; the magnet stays on");
            // The next step guessed over it (NextHint): «Tab — добавить твёрдое тело» a callout on the new cylinder with its share and Play's
            // forecast; Tab, as a real key, makes it a body and takes the callout away; one undo step back.
            const uint32_t madeId = made.id;
            auto* next = w.findChild<QAction*>("nextHint");
            const Viewport::Drawing* hint = v->drawing("next:hint");
            const bool shown = next && next->isEnabled() && hint && hint->object == madeId && hint->leader && !entity(b, madeId)->rigid.enabled;
            // under the words the forecast of Play's first second (sim_preview): the block is no body, so the cylinder falls through it
            const Viewport::Drawing* trail = v->drawing("next:path");
            const bool forecast = hint && hint->text.contains('\n') && hint->text.contains('%') && trail && trail->points.size() == 21 &&
                                  trail->points.back().y < trail->points.front().y - 0.2f;
            c.check(forecast, "the hint says how often the rule met the step made and what Play would do: «упадёт», dots along the fall");
            if (auto* bar = w.findChild<QToolButton*>("scriptButton")) bar->setFocus(); // the keyboard on a bar's button, as a tester had it
            ops->runNow("ui_key", {{"key", "Tab"}, {"window", true}});
            pump(30);
            const bool body = entity(b, madeId) && entity(b, madeId)->rigid.enabled && entity(b, madeId)->collider.enabled && !v->drawing("next:hint") && !v->drawing("next:path") && next && !next->isEnabled();
            b.undoAction()->trigger();
            pump(30);
            c.check(shown && body && entity(b, madeId) && !entity(b, madeId)->rigid.enabled,
                    "a shape made: «Tab — добавить твёрдое тело» over it; Tab makes it a body that collides even with the keyboard on a bar's button, the hint goes; one undo takes the body back");
            box->trigger();
            c.check(surface->isChecked() && v->magnetMode() && !v->createMode(), "«Фигура ▾ → Куб» with «На грань» on: the magnet stays, the cube is what it puts");
            sendMouse(v, QEvent::MouseMove, onScreen(v, face + Vector3(0.1f, -0.045f, 0.0f)), Qt::NoButton, Qt::NoButton); // along the slope
            pump(30);
            readyAt(v, onScreen(v, face + Vector3(0.1f, -0.045f, 0.0f)));
            c.check(b.graph().entities.size() == before + 2 && last(b).shape == ShapeKind::Box, "«На грань» puts the cube chosen in «Фигура ▾»");
            b.undoAction()->trigger();
            pump(60);
            c.check(b.graph().entities.size() == before + 1, "one undo takes one primitive away");
            // The steps of the floor in the face's frame, both ways the floor takes them: a click, the mouse along the slanted face (the
            // radius), a click, the mouse along the normal (the height), a click - or a drag for the radius. Made, the magnet has the
            // mouse again. Esc in the middle drops it, back to the magnet too.
            {
                const Vector3 along(std::cos(25.0f * 3.14159265f / 180.0f), -std::sin(25.0f * 3.14159265f / 180.0f), 0.0f), side(0.0f, 0.0f, 1.0f);
                const Vector3 from = face - along * 0.15f + side * 0.15f, to = from + side * 0.08f, top = to + normal * 0.12f;
                cylinder->trigger();
                auto drawCylinder = [&](bool drag, const char* how) {
                    if (drag) {
                        dragOver(v, from, to);
                    } else {
                        clickAt(v, onScreen(v, from));
                        for (int i = 1; i <= 8; ++i) sendMouse(v, QEvent::MouseMove, onScreen(v, from + (to - from) * (float(i) / 8.0f)), Qt::NoButton, Qt::NoButton);
                        clickAt(v, onScreen(v, to));
                    }
                    const bool drawing = v->createMode() && v->magnetMode() && v->magnetLayers().empty() && v->mouseHint().contains("3/3");
                    for (int i = 1; i <= 8; ++i) sendMouse(v, QEvent::MouseMove, onScreen(v, to + (top - to) * (float(i) / 8.0f)), Qt::NoButton, Qt::NoButton);
                    clickAt(v, onScreen(v, top));
                    const Entity drawn = last(b);
                    const Vector3 up = objectRotation(drawn).rotate(Vector3(0.0f, 1.0f, 0.0f));
                    const Vector3 foot = drawn.position - up * (0.5f * drawn.size.y);
                    const QStringList lines = addLines(log);
                    c.check(drawing && b.graph().entities.size() == before + 2 && drawn.shape == ShapeKind::Cylinder && std::fabs(drawn.size.x - 0.16f) < 0.006f &&
                                drawn.size.x == drawn.size.z && std::fabs(drawn.size.y - 0.12f) < 0.006f && dot(up, normal) > 0.999f && length(foot - from) < 0.003f &&
                                !lines.isEmpty() && lines.last().contains("axis=(") && surface->isChecked() && v->magnetMode() && !v->createMode(),
                            (std::string("«На грань», ") + how + ": the cylinder's radius drawn along the slanted face from the place, its height along the normal").c_str());
                    b.undoAction()->trigger();
                    pump(30);
                };
                drawCylinder(false, "click, move, click");
                drawCylinder(true, "a drag");
                dragOver(v, from, to);
                key(v, Qt::Key_Escape);
                c.check(b.graph().entities.size() == before + 1 && surface->isChecked() && v->magnetMode() && !v->createMode(),
                        "Esc in the middle of a drawing on a face drops it: the magnet has the mouse again");
                box->trigger();
            }
            // The other places of its list, a cube each, taken back after: the face's centre (standing there), an edge (centred on
            // it, along it), a corner (centred on it); the mouse off each, toward it.
            const Vector3 along(std::cos(25.0f * 3.14159265f / 180.0f), -std::sin(25.0f * 3.14159265f / 180.0f), 0.0f), side(0.0f, 0.0f, 1.0f);
            auto putAt = [&](const char* source, const Vector3& hover) {
                if (auto* a = w.findChild<QAction*>(QString("surfaceMagnet_") + source)) a->trigger();
                sendMouse(v, QEvent::MouseMove, onScreen(v, hover), Qt::NoButton, Qt::NoButton);
                pump(30);
                const bool drawn = v->magnetLayers().size() == size_t(SurfaceMagnet::Layers) && !v->magnetLayers()[SurfaceMagnet::Snaps].lines.empty();
                readyAt(v, onScreen(v, hover));
                const Entity made = last(b);
                const bool one = b.graph().entities.size() == before + 2 && drawn;
                b.undoAction()->trigger();
                pump(30);
                return std::make_pair(one, made);
            };
            const auto [centreMade, atCentre] = putAt("centre", face + side * 0.2f);
            c.check(centreMade && length(atCentre.position - (face + normal * 0.1f)) < 2e-3f &&
                        dot(objectRotation(atCentre).rotate(Vector3(0.0f, 1.0f, 0.0f)), normal) > 0.999f,
                    "«В центр грани»: the cube stands on the face's centre, the mouse off it");
            const auto [edgeMade, onEdge] = putAt("edge", face + side * 0.27f);
            c.check(edgeMade && length(onEdge.position - (face + side * 0.3f)) < 0.02f &&
                        std::fabs(dot(objectRotation(onEdge).rotate(Vector3(0.0f, 1.0f, 0.0f)), along)) > 0.999f && addLines(log).last().contains("position=("),
                    "«На ребро»: the cube centred on the edge near the mouse, its y along the edge");
            const auto [cornerMade, inCorner] = putAt("corner", face + along * 0.27f + side * 0.27f);
            c.check(cornerMade && length(inCorner.position - (face + along * 0.3f + side * 0.3f)) < 2e-3f, "«В угол»: the cube centred on the corner near the mouse");
            const QImage cornerPicture = surface->icon().pixmap(24, 24).toImage();
            if (auto* a = w.findChild<QAction*>("surfaceMagnet_centre")) a->trigger();
            const bool pictured = surface->icon().pixmap(24, 24).toImage() != cornerPicture;
            if (auto* a = w.findChild<QAction*>("surfaceMagnet_corner")) a->trigger();
            c.check(surface->text() == uiText("Kinetica", "В угол") && pictured && b.graph().entities.size() == before + 1,
                    "the button is named and pictured after the place chosen (its icon another for «В центр грани»)");
            // A force of «Сила ▾» chosen with the magnet on is what it puts: none made by the menu, its mark the ghost; a click puts a
            // push of the block's own at the point, into the face; Tab - out of it; each one undo step.
            auto* push = w.findChild<QAction*>("addForcePush");
            const Vector3 spot = face + side * 0.2f; // off the cylinder standing on the centre
            if (auto* a = w.findChild<QAction*>("surfaceMagnet_point")) a->trigger();
            if (push) push->trigger();
            const bool waits = push && b.graph().forces.empty() && surface->isChecked();
            sendMouse(v, QEvent::MouseMove, onScreen(v, spot), Qt::NoButton, Qt::NoButton);
            pump(30);
            const bool ghost = v->magnetLayers().size() == size_t(SurfaceMagnet::Layers) && !v->magnetLayers()[SurfaceMagnet::Ghost].lines.empty() &&
                               v->magnetLayers()[SurfaceMagnet::Normal].lines.empty() && w.statusBar()->currentMessage().contains(uiText("Kinetica", "в грань"));
            auto pushAt = [&](Vector3& at) {
                clickAt(v, onScreen(v, spot));
                pump(30);
                if (b.graph().forces.empty()) return Vector3(0.0f);
                Quaternion q;
                worldPose(b.graph(), b.graph().forces.back(), at, q);
                return forceAxis(q);
            };
            Vector3 at(0.0f), at2(0.0f);
            const Vector3 in = pushAt(at);
            const bool own = !b.graph().forces.empty() && b.graph().forces.back().parent == block;
            bool lever = false; // the point it acts at and its lever from the block's centre, drawn over the block
            for (const SceneMarker& m : markersOf(b.graph())) {
                std::vector<float> point;
                applicationLines(m, point);
                lever = lever || (m.applied && length(m.centre - Vector3(0.0f, 0.3f, 0.0f)) < 1e-3f && point.size() > 16 * 8);
            }
            v->setFocus();
            key(v, Qt::Key_Tab);
            const Vector3 out = pushAt(at2);
            c.check(waits && ghost && own && lever && b.graph().forces.size() == 2 && length(at - spot) < 0.01f && length(at2 - spot) < 0.01f &&
                        dot(in, normal) < -0.999f && dot(out, normal) > 0.999f && surface->isChecked(),
                    "«На грань» with «Сила ▾ → Толчок»: the force's mark is the ghost; a click puts the block's own push at the point, into the face, "
                    "its point and lever from the centre drawn; Tab - out");
            // Drawn as on a free-body diagram: the push into the face from outside, its tip at the point; the one out of it from the point.
            bool tipIn = false, tailOut = false;
            for (const SceneMarker& m : markersOf(b.graph())) {
                Vector3 tail, tip;
                const bool ends = m.kind == SceneMarker::Push && pushArrow(m, tail, tip);
                if (m.kind == SceneMarker::Push && m.id == b.graph().forces[0].id) tipIn = ends && length(tip - spot) < 0.01f && dot(tail - spot, normal) > 0.1f;
                if (m.kind == SceneMarker::Push && m.id == b.graph().forces[1].id) tailOut = !ends && length(tail - spot) < 0.01f && dot(tip - spot, normal) > 0.1f;
            }
            c.check(tipIn && tailOut, "a push into the block is drawn outside it, its tip at the point; one out of it starts there");
            // A drag off the face sizes it: a push as strong as its arrow is long, a field's radius the mouse's distance from its point.
            const auto dragOut = [&](float metres) {
                const QPointF from = onScreen(v, spot), to = onScreen(v, spot + normal * metres);
                sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
                for (int k = 1; k <= 6; ++k) sendMouse(v, QEvent::MouseMove, from + (to - from) * (k / 6.0), Qt::NoButton, Qt::LeftButton);
                pump(20);
                const QString said = w.statusBar()->currentMessage();
                sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
                pump(30);
                return said;
            };
            key(v, Qt::Key_Tab); // into the face again
            const QString pulling = dragOut(0.4f);
            const Force* pulled = b.graph().forces.size() == 3 ? &b.graph().forces.back() : nullptr;
            const double unit = pulled ? double(forceUnitPerMetre(b.graph(), *pulled)) : 0.0;
            std::printf("  a drag of 0.4 m: %.2f N s at %.2f a metre of arrow; the status «%s»\n", pulled ? double(pulled->strength) : 0.0, unit, qPrintable(pulling));
            c.check(pulled && pulled->parent == block && std::fabs(double(pulled->strength) - 0.4 * unit) < 0.03 * unit &&
                        std::fabs(forceArrow(b.graph(), *pulled) - 0.4f) < 0.012f && pulling.contains(uiText("Kinetica", "Н·с")),
                    "a drag of 0.4 m off the face: a push of 0.4 m of arrow, its N s in the status while dragged");
            if (auto* blast = w.findChild<QAction*>("addForceBlast")) blast->trigger();
            dragOut(0.5f);
            const Force* field = b.graph().forces.size() == 4 ? &b.graph().forces.back() : nullptr;
            Vector3 fieldAt(0.0f);
            Quaternion fieldTurn;
            if (field) worldPose(b.graph(), *field, fieldAt, fieldTurn);
            std::printf("  a blast dragged 0.5 m off the face along its normal: radius %.2f m\n", field ? double(field->radius) : 0.0);
            c.check(field && field->shape == ForceShape::Radial && field->radius > 0.2f && field->radius <= 0.5f && length(fieldAt - spot) < 0.01f,
                    "a blast dragged off the face reaches as far as the mouse went from its point");
            for (int k = 0; k < 4; ++k) b.undoAction()->trigger();
            pump(30);
            c.check(b.graph().forces.empty(), "four undos take the four forces away");
            // A rope and a spring of «Сила ▾»: pressed on the face, dragged up into the air - the far floor behind does not take
            // the end -, released: one assembly_joint, the block hanging from a point of the world as far as it was dragged.
            const size_t joints = b.graph().joints.size();
            const auto tie = [&](const char* name, const Vector3& to) {
                if (auto* a = w.findChild<QAction*>(name)) a->trigger();
                const QPointF from = onScreen(v, spot), end = onScreen(v, to);
                sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
                for (int k = 1; k <= 8; ++k) sendMouse(v, QEvent::MouseMove, from + (end - from) * (k / 8.0), Qt::NoButton, Qt::LeftButton);
                pump(20);
                const QString said = w.statusBar()->currentMessage();
                const bool ghost = v->magnetLayers().size() == size_t(SurfaceMagnet::Layers) && !v->magnetLayers()[SurfaceMagnet::Ghost].lines.empty();
                sendMouse(v, QEvent::MouseButtonRelease, end, Qt::LeftButton, Qt::NoButton);
                pump(30);
                return ghost ? said : QString();
            };
            const QString roping = tie("addRope", spot + Vector3(0.0f, 0.4f, 0.0f));
            const JointObject* rope = b.graph().joints.size() == joints + 1 ? &b.graph().joints.back() : nullptr;
            Vector3 ra(0.0f), rb(0.0f);
            Quaternion fa, fb;
            if (rope) jointWorldFrames(b.graph(), *rope, ra, fa, rb, fb);
            std::printf("  a rope dragged 0.4 m up into the air: %s, %.3f m long, from (%.3f %.3f %.3f); the status «%s»\n", rope ? jointKindWord(*rope) : "none",
                        rope ? double(rope->distance.upper) : 0.0, double(rb.x), double(rb.y), double(rb.z), qPrintable(roping));
            c.check(rope && std::string(jointKindWord(*rope)) == "rope" && rope->a == block && rope->b == 0 && length(ra - spot) < 0.01f &&
                        rope->distance.upper > 0.25f && rope->distance.upper < 0.6f && rb.y > spot.y + 0.2f && roping.contains(uiText("Kinetica", "Трос")),
                    "«Сила ▾ → Трос» with the magnet: dragged from the face into the air, the block hangs on a rope from a point of the world");
            tie("addSpring", spot + Vector3(0.0f, 0.3f, 0.0f));
            const JointObject* spring = b.graph().joints.size() == joints + 2 ? &b.graph().joints.back() : nullptr;
            c.check(spring && std::string(jointKindWord(*spring)) == "spring" && spring->distance.drive.stiffness > 0 && spring->b == 0,
                    "«Сила ▾ → Пружина» with the magnet: a spring, its stiffness by the block's weight");
            b.undoAction()->trigger(), b.undoAction()->trigger();
            pump(30);
            c.check(b.graph().joints.size() == joints, "two undos take the rope and the spring away");
            box->trigger();
            key(v, Qt::Key_Escape);
            c.check(!surface->isChecked() && !v->magnetMode(), "Esc leaves the magnet «На грань»");
        }
    }
}

// «Сустав ▾» with the parts selected first: the joint and its picture before a click; the tool's guards.
void jointFromSelection(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit*, const QString&) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    // The joint menu offers the seven kinematic kinds. An unused number leaves the chosen slider active.
    b.newScene();
    const uint32_t frame = put(ops, {0, 0.2f, 0}, {0.4f, 0.4f, 0.4f}), hub = put(ops, {0.3f, 0.2f, 0}, {0.2f, 0.1f, 0.1f});
    ops->runNow("scene_set", {{"id", int(frame)}, {"line", "rigid"}, {"key", "fixed"}, {"values", QJsonArray{1}}});
    v->camera().lookAt(QVector3D(1.2f, 1.0f, 1.4f), QVector3D(0.15f, 0.2f, 0.0f));
    pump(100);
    jointAnew(w);
    key(v, Qt::Key_2);
    key(v, Qt::Key_8);
    std::vector<float> previewed; // what the tool draws for the joint before the second click
    {
        const Vector3 first(0.2f, 0.25f, 0.15f), second(0.3f, 0.25f, 0.0f);
        sendMouse(v, QEvent::MouseMove, onScreen(v, first), Qt::NoButton, Qt::NoButton);
        pump(30);
        clickAt(v, onScreen(v, first));
        sendMouse(v, QEvent::MouseMove, onScreen(v, second), Qt::NoButton, Qt::NoButton);
        pump(30);
        if (v->magnetLayers().size() > 1) previewed = v->magnetLayers()[1].lines;
        clickAt(v, onScreen(v, second));
        pump(30);
    }
    const auto& selectedJoints = b.graph().joints;
    c.check(!w.findChild<QAction*>("joint_shock") && selectedJoints.size() == 1 && selectedJoints[0].a == hub &&
                ke::jointKind(selectedJoints[0]) == ke::JointType::Slider && !selectedJoints[0].dof[ke::DofTx].drive.enabled,
            "the Joint menu offers a plain slider on 2; 8 leaves it selected");
    {
        JointGlyphLines made;
        const std::vector<ke::JointVis> vis = ke::jointVisuals(b.graph());
        if (!vis.empty()) appendJointGlyph(made, vis[0], std::max(float(vis[0].size), 28.0f * v->gizmoView().worldPerPixel(vis[0].anchorB)));
        c.check(!made.shape.empty() && std::search(previewed.begin(), previewed.end(), made.shape.begin(), made.shape.end()) != previewed.end(),
                "what «Сустав» draws before the second click is the glyph the joint then has in the scene, line for line");
    }

    // Two parts selected first, then a kind from «Сустав ▾»: the joint stands at once where they meet, drawn and its ghost
    // moving, before any click; Enter makes the very joint drawn. The tool guards: the two selected again - they are joined
    // already, it says so and makes nothing; a click on a third part makes nothing; two fixed parts - it says why.
    {
        b.newScene();
        const uint32_t post = put(ops, {0, 0.3f, 0}, {0.2f, 0.6f, 0.2f}), arm = put(ops, {0.25f, 0.55f, 0}, {0.3f, 0.06f, 0.06f}),
                       third = put(ops, {-0.5f, 0.1f, 0}, {0.2f, 0.2f, 0.2f});
        ops->runNow("scene_set", {{"id", int(post)}, {"line", "rigid"}, {"key", "fixed"}, {"values", QJsonArray{1}}});
        v->camera().lookAt(QVector3D(0.9f, 0.9f, 1.0f), QVector3D(0.0f, 0.4f, 0.0f));
        pump(60);
        b.selectMany({post, arm});
        trigger(w, "joint_universal");
        pump(60);
        const std::vector<float> drawn = v->magnetLayers().size() > 1 ? v->magnetLayers()[1].lines : std::vector<float>();
        const bool ghost = !v->magnetLayers().empty() && !v->magnetLayers()[0].lines.empty();
        const bool says = w.statusBar()->currentMessage().contains("Enter");
        key(v, Qt::Key_Return);
        pump(30);
        const ke::JointObject* made = b.graph().joints.empty() ? nullptr : &b.graph().joints[0];
        JointGlyphLines scene;
        if (!b.graph().joints.empty()) {
            const ke::JointVis vis = ke::jointVisuals(b.graph())[0];
            appendJointGlyph(scene, vis, std::max(float(vis.size), 28.0f * v->gizmoView().worldPerPixel(vis.anchorB)));
        }
        ke::Vector3 at, axis;
        if (made) ke::jointWorldFrame(b.graph(), *made, at, axis);
        std::printf("  two selected, «Карданное», Enter: %zu joint at (%.3f %.3f %.3f) about (%.2f %.2f %.2f), %zu lines drawn before\n",
                    b.graph().joints.size(), double(at.x), double(at.y), double(at.z), double(axis.x), double(axis.y), double(axis.z), drawn.size() / 8);
        c.check(made && made->a == arm && made->b == post && near(at, Vector3(0.1f, 0.55f, 0.0f)) && std::fabs(axis.x) > 0.99f && ghost && says &&
                    !scene.shape.empty() && std::search(drawn.begin(), drawn.end(), scene.shape.begin(), scene.shape.end()) != drawn.end(),
                "two parts selected, a kind of «Сустав ▾»: the joint drawn at once where they meet, its ghost moving; Enter makes that very joint");
        { // two clicks on a pair joined already: said, no second joint (a tester's extra click once added «Шарнир 2»)
            b.select(0);
            pump(30);
            trigger(w, "joint_hinge");
            pump(30);
            for (const Vector3 at : {Vector3(0.3f, 0.55f, 0.03f), Vector3(0.0f, 0.45f, 0.1f)}) { // front faces, hovered first, as a hand does
                sendMouse(v, QEvent::MouseMove, onScreen(v, at), Qt::NoButton, Qt::NoButton);
                pump(30);
                clickAt(v, onScreen(v, at));
                pump(30);
            }
            const QString said = w.statusBar()->currentMessage();
            std::printf("  two clicks on a joined pair: %zu joint(s), «%s»\n", b.graph().joints.size(), qPrintable(said.left(70)));
            c.check(b.graph().joints.size() == 1 && said.contains("уже соединены"), "two clicks of «Сустав» on a pair joined already make no second joint and say why");
            key(v, Qt::Key_Escape);
            trigger(w, "joint_auto"); // the kind back as the next checks expect it
            key(v, Qt::Key_Escape);
            pump(30);
        }
        b.selectMany({post, arm});
        jointAnew(w);
        pump(30);
        const QString joined = w.statusBar()->currentMessage();
        key(v, Qt::Key_Return);
        clickAt(v, onScreen(v, {-0.5f, 0.2f, 0.0f}));
        pump(30);
        const size_t afterJoined = b.graph().joints.size();
        key(v, Qt::Key_Escape);
        ops->runNow("scene_set", {{"id", int(arm)}, {"line", "rigid"}, {"key", "fixed"}, {"values", QJsonArray{1}}});
        ops->runNow("scene_set", {{"id", int(third)}, {"line", "rigid"}, {"key", "fixed"}, {"values", QJsonArray{1}}});
        b.selectMany({arm, third});
        jointAnew(w);
        pump(30);
        const QString fixedBoth = w.statusBar()->currentMessage();
        key(v, Qt::Key_Return);
        pump(30);
        key(v, Qt::Key_Escape);
        std::printf("  guarded: «%s» / «%s»\n", qPrintable(joined), qPrintable(fixedBoth));
        c.check(joined.contains("уже соединены") && fixedBoth.contains("закреплены") && afterJoined == 1 && b.graph().joints.size() == 1,
                "«Сустав» guards two selected parts: joined already, or both fixed - it says why and makes nothing; a third part is not taken");
    }
}

// Held buttons as one phrase: the magnet, a hinge and a mirror together; hubs and wheels joined and mirrored.
void heldPhrases(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit*, const QString&) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    // A phrase of held buttons, narrow to wide: «На грань» on, then «Сустав ▾ → Шарнир» and «Отразить ▾ → Слева направо» held with
    // it - the magnet stays on, both buttons pressed; two clicks on the chassis' side put a cylinder hinged to it about the face's
    // normal and its mirror image on the other side with its own hinge, one undo step; the magnet off, both words let go.
    {
        b.newScene();
        put(ops, {0, 0.3f, 0}, {0.8f, 0.1f, 0.4f});
        const Vector3 side(0.2f, 0.3f, 0.2f); // the chassis' +z face
        v->camera().lookAt(QVector3D(0.7f, 0.7f, 1.7f), QVector3D(0.15f, 0.3f, 0.15f));
        pump(60);
        auto* surface = w.findChild<QAction*>("surfaceMagnet");
        auto* jointAct = w.findChild<QAction*>("jointTool");
        auto* mirror = w.findChild<QToolButton*>("mirrorButton");
        trigger(w, "create_cylinder");
        surface->setChecked(true);
        trigger(w, "toolCollider_cylinder");
        trigger(w, "toolRigidBody_dynamic");
        trigger(w, "joint_hinge");
        trigger(w, "mirrorZ");
        const auto* collider = w.findChild<QToolButton*>("toolCollider");
        const auto* rigid = w.findChild<QToolButton*>("toolRigidBody");
        const bool held = surface->isChecked() && jointAct->isChecked() && mirror->isChecked() &&
                          collider && collider->isChecked() && rigid && rigid->isChecked();
        const QString said = w.statusBar()->currentMessage();
        const size_t shapes = b.graph().entities.size();
        sendMouse(v, QEvent::MouseMove, onScreen(v, side), Qt::NoButton, Qt::NoButton);
        const auto& layers = v->magnetLayers();
        const bool preview = layers.size() == SurfaceMagnet::Layers &&
                             !layers[SurfaceMagnet::Ghost].lines.empty() &&
                             layers[SurfaceMagnet::Ghost].lines.size() == layers[SurfaceMagnet::MirrorShape].lines.size() &&
                             layers[SurfaceMagnet::JointAxes].lines.size() == 16;
        c.check(preview && b.graph().entities.size() == shapes && b.graph().joints.empty(),
                "hover previews both wheel outlines and both hinge axes before creating anything");
        clickAt(v, onScreen(v, side));
        const size_t made = b.graph().entities.size() - shapes, joints = b.graph().joints.size();
        bool physicalPair = made == 2;
        for (size_t k = shapes; k < b.graph().entities.size(); ++k)
            physicalPair = physicalPair && b.graph().entities[k].rigid.dynamic() && b.graph().entities[k].collider.enabled &&
                           b.graph().entities[k].collider.kind == ColliderKind::Cylinder;
        float zs[2] = {0, 0};
        for (size_t k = 0; k < 2 && made == 2; ++k) zs[k] = b.graph().entities[shapes + k].position.z;
        Vector3 at, axis;
        if (joints) ke::jointWorldFrame(b.graph(), b.graph().joints[0], at, axis);
        c.check(!v->createMode() && made == 2 && joints == 2 && physicalPair,
                "one placement click commits both previewed physical wheels and hinges");
        b.undoAction()->trigger();
        pump(30);
        const bool undone = b.graph().entities.size() == shapes && b.graph().joints.empty();
        key(v, Qt::Key_A); // the next of the joint's axes: the upright
        clickAt(v, onScreen(v, side));
        Vector3 at2, other;
        if (!b.graph().joints.empty()) ke::jointWorldFrame(b.graph(), b.graph().joints[0], at2, other);
        b.undoAction()->trigger();
        pump(30);
        trigger(w, "addForcePush"); // a push takes no joint and no mirror: both let go and grey, a shape again gives them back
        const bool greyed = !jointAct->isEnabled() && !mirror->isEnabled() && !jointAct->isChecked() && !mirror->isChecked();
        trigger(w, "create_cylinder");
        const bool back = jointAct->isEnabled() && mirror->isEnabled() && surface->isChecked();
        key(v, Qt::Key_Escape);
        pump(10);
        std::printf("  greyed with a push %d, back with a shape %d\n", int(greyed), int(back));
        std::printf("  «На грань + шарнир + отражение»: %zu shapes at z %.3f, %.3f, %zu joints, the hinge at (%.3f %.3f %.3f) about z %.2f, after A about y %.2f; «%s»\n",
                    made, double(zs[0]), double(zs[1]), joints, double(at.x), double(at.y), double(at.z), double(axis.z), double(other.y), qPrintable(said.left(80)));
        c.check(held && physicalPair && made == 2 && joints == 2 && std::fabs(zs[0] - 0.3f) < 0.01f && std::fabs(zs[1] + 0.3f) < 0.01f && std::fabs(at.z - 0.2f) < 0.005f &&
                    std::fabs(axis.z) > 0.99f && std::fabs(other.y) > 0.99f && undone && greyed && back && !surface->isChecked() && !jointAct->isChecked() && !mirror->isChecked(),
                "a phrase of held buttons: «На грань» + «Шарнир» + «Отразить» put a hinged cylinder and its image in one step, A the next axis; a push greys them; Esc lets the words go");
    }

    // The same phrase on one of two existing hubs puts each wheel on its own hub.
    {
        b.newScene();
        const uint32_t chassis = put(ops, {0, 0.3f, 0}, {0.8f, 0.1f, 0.4f});
        const uint32_t rightHub = put(ops, {0.2f, 0.3f, 0.23f}, {0.06f, 0.06f, 0.06f});
        const uint32_t leftHub = put(ops, {0.2f, 0.3f, -0.23f}, {0.06f, 0.06f, 0.06f});
        for (const uint32_t hub : {rightHub, leftHub})
            ops->runNow("assembly_joint", {{"a", int(hub)}, {"b", int(chassis)}, {"type", "slider"}, {"axis", QJsonArray{0, 1, 0}}});
        v->camera().lookAt(QVector3D(0.7f, 0.7f, 1.7f), QVector3D(0.15f, 0.3f, 0.15f));
        pump(60);
        trigger(w, "create_cylinder");
        w.findChild<QAction*>("surfaceMagnet")->setChecked(true);
        trigger(w, "surfaceMagnet_centre");
        trigger(w, "joint_hinge");
        trigger(w, "mirrorZ");
        const size_t entities = b.graph().entities.size(), joints = b.graph().joints.size();
        clickAt(v, onScreen(v, {0.2f, 0.3f, 0.26f}));
        bool onOppositeHubs = false;
        if (b.graph().entities.size() == entities + 2 && b.graph().joints.size() == joints + 2) {
            const JointObject& right = b.graph().joints[joints];
            const JointObject& left = b.graph().joints[joints + 1];
            Vector3 anchor, axis;
            jointWorldFrame(b.graph(), left, anchor, axis);
            onOppositeHubs = right.b == rightHub && left.b == leftHub && std::fabs(anchor.z + 0.26f) < 1e-3f;
        }
        b.undoAction()->trigger();
        key(v, Qt::Key_Escape);
        c.check(onOppositeHubs && b.graph().entities.size() == entities && b.graph().joints.size() == joints,
                "«В центр грани» + «Шарнир» + «Отразить» attaches the wheels to opposite hubs, one undo step");
    }

    // All the selected at once: «Сустав ▾ → Связать касающиеся» joins a hub to the chassis (the kind ticked: a slider), then a
    // wheel to the hub (a hinge: the wheel hangs on the hub, the part already in a mechanism); «Отразить ▾ → Слева направо»
    // makes the other side's hub and wheel with both their joints - one step, undone in one.
    {
        b.newScene();
        const uint32_t body = put(ops, {0, 0.3f, 0}, {1.0f, 0.1f, 0.5f}), hub = put(ops, {0.35f, 0.2f, 0.22f}, {0.06f, 0.1f, 0.06f}),
                       wheel = put(ops, {0.35f, 0.15f, 0.28f}, {0.3f, 0.3f, 0.06f});
        b.selectMany({hub, body});
        trigger(w, "joint_slider");
        trigger(w, "joint_connect");
        b.selectMany({wheel, hub});
        trigger(w, "joint_hinge");
        trigger(w, "joint_connect");
        pump(30);
        const QString said = w.statusBar()->currentMessage();
        const bool hangs = b.graph().joints.size() == 2 && b.graph().joints[1].a == wheel && b.graph().joints[1].b == hub;
        b.selectMany({hub, wheel});
        trigger(w, "mirrorZ");
        pump(30);
        const size_t joints = b.graph().joints.size(), shapes = b.graph().entities.size();
        const std::vector<uint32_t> images = b.orderedSelection();
        const ke::Entity* image = images.size() == 2 ? ke::findEntity(b.graph(), images[1]) : nullptr;
        b.undoAction()->trigger();
        pump(30);
        std::printf("  connect: «%s»; mirror: %zu joints, %zu shapes, the wheel's image at z %.3f; undone: %zu joints\n", qPrintable(said), joints, shapes,
                    image ? double(image->position.z) : 0.0, b.graph().joints.size());
        c.check(said.startsWith("Связано") && hangs && joints == 4 && image && std::fabs(image->position.z + 0.28f) < 1e-3f && b.graph().joints.size() == 2 &&
                    !w.findChild<QAction*>("jointTool")->isChecked(),
                "«Связать касающиеся» joins the selection (the wheel on its hub); «Отразить» makes the other side with its joints, one undo step");
    }
}

// The pictures of joints: each kind its own, the selected one's axes, a limit red, a servo in play.
void jointPictures(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit*, const QString&) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    // One picture of a joint (JointGlyphs.h): each of the eight kinds drawn in the joints' colour, each its own; the selected one
    // says more (its axes); a freedom at its limit is red.
    {
        b.newScene();
        const char* kinds[] = {"hinge", "slider", "cylinder", "ball", "universal", "planar", "weld", "shock"};
        QJsonArray steps;
        for (int i = 0; i < 8; ++i) {
            const double x = 0.6 * i;
            const QString base = QString("b%1").arg(i), link = QString("l%1").arg(i);
            steps.append(QJsonObject{{"as", base}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{x, 0.15, 0}},
                                                                                               {"size", QJsonArray{0.3, 0.3, 0.3}}, {"fixed", true}}}});
            steps.append(QJsonObject{{"as", link}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{x, 0.45, 0}},
                                                                                               {"size", QJsonArray{0.12, 0.3, 0.12}}, {"role", "rigid"}}}});
            steps.append(QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"a", "$" + link}, {"b", "$" + base}, {"type", kinds[i]},
                                                                                     {"anchor", QJsonArray{x, 0.3, 0}}, {"axis", QJsonArray{0, 1, 0}}}}});
        }
        ops->runNow("scene_batch", {{"ops", steps}});
        std::set<size_t> shapes;
        bool drawn = true, calm = true, more = true;
        QStringList counts;
        for (const ke::JointVis& j : ke::jointVisuals(b.graph())) {
            JointGlyphLines plain, detailed;
            appendJointGlyph(plain, j, 0.05f);
            appendJointGlyph(detailed, j, 0.05f, true);
            drawn = drawn && !plain.shape.empty();
            calm = calm && plain.limit.empty() && plain.axis[0].empty();
            more = more && !detailed.axis[0].empty() && !detailed.axis[1].empty() && !detailed.axis[2].empty();
            shapes.insert(plain.shape.size());
            counts << QString::number(plain.shape.size() / 8);
        }
        std::printf("  eight kinds, segments each: %s\n", qPrintable(counts.join(" ")));
        c.check(b.graph().joints.size() == 8 && drawn && calm && shapes.size() == 8 && more,
                "each of the eight kinds is drawn, each its own shape, calm (no red, no axes); selected, with its frame's axes");
        const uint32_t first = b.graph().joints.empty() ? 0 : b.graph().joints[0].id;
        const QString text = ops->runNow("scene_get", {{"id", int(first)}}).value("text").toString();
        ops->runNow("scene_put", {{"block", QString(text).replace("free rx", "limit rx lower 0 upper 1")}});
        JointGlyphLines stopped;
        for (const ke::JointVis& j : ke::jointVisuals(b.graph()))
            if (j.id == first) appendJointGlyph(stopped, j, 0.05f);
        c.check(stopped.shape.empty() && !stopped.limit.empty(), "a hinge standing at its limit is drawn red");
        // The debug picture in play: a servo's target a wedge, the range between limits filled; a joint the engine could not
        // build red whole - the planar given a third slide, a mix no joint of Box3D holds.
        ops->runNow("assembly_drive", {{"joint", int(first)}, {"kind", "servo"}, {"stiffness", 10}, {"target", 0.5}});
        uint32_t planar = 0;
        for (const ke::JointObject& j : b.graph().joints)
            if (!planar && j.dof[ke::DofTy].motion == ke::JointMotion::Free && j.dof[ke::DofTz].motion == ke::JointMotion::Free) planar = j.id;
        const QString loosened = ops->runNow("scene_get", {{"id", int(planar)}}).value("text").toString();
        ops->runNow("scene_put", {{"block", QString(loosened).replace("free ty", "free tx\n  free ty")}});
        ops->runNow("sim_play", {});
        pump(60);
        JointGlyphLines servo, loose;
        int unheld = 0;
        if (const auto frame = v->snapshot())
            for (const ke::JointVis& j : frame->joints) {
                if (j.id == first) appendJointGlyph(servo, j, 0.05f);
                if (!j.held && !unheld++) appendJointGlyph(loose, j, 0.05f);
            }
        ops->runNow("sim_stop", {});
        std::printf("  in play: the servo's wedge %zu triangles, its range %zu; %d joints the engine did not build\n", servo.target.size() / 12,
                    servo.fill.size() / 12 + servo.limitFill.size() / 12, unheld);
        c.check(!servo.target.empty() && servo.fill.size() + servo.limitFill.size() > 0 && unheld > 0 && loose.shape.empty() && !loose.limit.empty(),
                "the joints in play: a servo's target a wedge, the range between limits filled; a joint the engine does not build red whole");
    }
}

// The trace of an edit and a joint's state.
void editTrace(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, QPlainTextEdit*, const QString&) {
    { // The trace of an edit (EditTrace): what an edit did beyond what was asked glows a moment with a word; a refusal's words stay
        b.newScene();
        pump(30);
        EditorOps* calls = dynamic_cast<MainWindow&>(w).operators();
        const auto idOf = [&](const QJsonObject& a) { return calls->runNow("scene_add", a).value("id").toInt(); };
        const int base = idOf({{"shape", "box"}, {"position", QJsonArray{0, 0.3, 0}}, {"size", QJsonArray{0.4, 0.4, 0.4}}});
        const int wheel = idOf({{"shape", "cylinder"}, {"position", QJsonArray{0.45, 0.3, 0}}, {"size", QJsonArray{0.3, 0.3, 0.3}}});
        const int joint = calls->runNow("assembly_joint", {{"a", wheel}, {"b", base}, {"type", "hinge"}}).value("joint").toInt();
        const auto words = [&](int id) { const Viewport::Drawing* d = v->drawing("trace:word " + QString::number(id)); return d ? d->text : QString(); };
        const bool bodies = words(base) == "стало телом, закреплено" && words(wheel) == "стало телом" && v->drawing("trace:glow " + QString::number(wheel));
        calls->runNow("scene_move", {{"ids", QJsonArray{base}}, {"by", QJsonArray{0, 0, 0.5}}});
        const bool along = words(wheel) == "следом" && words(base).isEmpty();
        calls->runNow("scene_role", {{"ids", QJsonArray{wheel}}, {"role", "rigid"}, {"on", false}});
        const bool refused = words(wheel).contains("держит сустав");
        pump(2000); // held 1.2 s, faded by 1.8 s - the refusal's words too stay only until the next edit, which this is not
        std::printf("  the trace: «%s» over the base, «%s» over the wheel after the refusal and 2 s\n", qPrintable(words(base)), qPrintable(words(wheel)));
        c.check(bodies && along && refused && words(wheel).contains("держит сустав"),
                "the trace: a joint's bodies «стало телом», a link carried «следом», a refusal's words at the wheel, staying");
        // A joint whose frames part stands red with how far until it meets again: set its point on the base 0.5 m up, then undo.
        calls->runNow("scene_set", {{"id", joint}, {"line", "link"}, {"key", "anchor_b"}, {"values", QJsonArray{0.2, 0.5, 0}}});
        const Viewport::Drawing* apart = v->drawing("status:joint " + QString::number(joint));
        const QString said = apart ? apart->text : QString();
        b.undoAction()->trigger();
        pump(30);
        std::printf("  the joint's state: «%s»\n", qPrintable(said));
        c.check(said.contains("разошёлся на 500 мм") && !v->drawing("status:joint " + QString::number(joint)),
                "a joint set apart: «разошёлся на 500 мм» red at its point; undone, it meets and the words go");
        // A servo too weak for its arm and load: red at its point before ▶ with the torque it needs (11.3 N m) and gives (5).
        b.newScene();
        pump(30);
        const int stand = idOf({{"shape", "box"}, {"position", QJsonArray{0, 1, 0}}, {"size", QJsonArray{0.1, 0.1, 0.1}}, {"fixed", true}});
        const int arm = idOf({{"shape", "box"}, {"position", QJsonArray{0.3, 1, 0}}, {"size", QJsonArray{0.5, 0.05, 0.05}}, {"role", "rigid"}});
        const int load = idOf({{"shape", "box"}, {"position", QJsonArray{0.55, 1, 0}}, {"size", QJsonArray{0.1, 0.1, 0.1}}, {"role", "rigid"}, {"density", 2000}});
        calls->runNow("assembly_joint", {{"a", load}, {"b", arm}, {"type", "weld"}});
        const int servo = calls->runNow("assembly_actuator", {{"a", arm}, {"b", stand}, {"axis", QJsonArray{0, 0, 1}}, {"anchor", QJsonArray{0.05, 1, 0}}}).value("joint").toInt();
        calls->runNow("scene_set", {{"id", servo}, {"line", "drive"}, {"key", "force"}, {"values", QJsonArray{5}}});
        const Viewport::Drawing* weak = v->drawing("status:weak " + QString::number(servo));
        const QString weakSaid = weak ? weak->text : QString();
        calls->runNow("scene_set", {{"id", servo}, {"line", "drive"}, {"key", "force"}, {"values", QJsonArray{20}}});
        std::printf("  a weak servo: «%s»\n", qPrintable(weakSaid));
        c.check(weakSaid.contains("не поднимет: нужно 11.3 Н·м, привод даёт 5.0") && !v->drawing("status:weak " + QString::number(servo)),
                "a 5 N m servo under its arm: «не поднимет: нужно 11.3 Н·м, привод даёт 5.0» red at its point; at 20 N m the words go");
        // ▶ with nothing rigid: a tester waited at a still cube - the window says why at once and what makes a body.
        b.newScene();
        pump(30);
        idOf({{"shape", "box"}, {"position", QJsonArray{0, 1, 0}}});
        b.play();
        pump(60);
        const QString still = w.statusBar()->currentMessage();
        b.stop();
        pump(30);
        c.check(still.contains("двигаться нечему") && still.contains("Tab"), ("▶ with no rigid body says so and names Tab: «" + still + "»").toStdString().c_str());
        // «Сцена → Добавить → Фигура → Куб» makes the cube at once and selects it, as a 3D program's menu does: both testers
        // picked it there and waited; the bar's «Фигура ▾» still draws it.
        {
            const size_t before = b.graph().entities.size();
            auto* menuCube = w.findChild<QAction*>("add_box");
            if (menuCube) menuCube->trigger();
            pump(10);
            const ke::Entity* made = b.graph().entities.size() == before + 1 ? &b.graph().entities.back() : nullptr;
            c.check(menuCube && made && made->shape == ke::ShapeKind::Box && b.selectedId() == made->id && !v->createMode(),
                    "the menu's «Куб»: one cube at once, selected, no drawing begun");
        }
    }
}

} // namespace

int runCreateTests(QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    Checker c;
    auto* dock = w.findChild<QDockWidget*>("consoleDock");
    auto* log = dock ? dock->findChild<QPlainTextEdit*>() : nullptr;
    if (!log) return c.check(false, "the window has its console"), c.failures;
    b.newScene();
    v->camera().lookAt(QVector3D(1.2f, 1.4f, 1.8f), QVector3D(0.0f, 0.1f, 0.0f));
    pump(150);
    log->clear();
    for (auto part : {shapesByMouse, jointByMouse, magnetOnFace, jointFromSelection, heldPhrases, jointPictures, editTrace})
        part(c, w, b, v, log, dir);
    b.newScene();
    pump(60);
    return c.failures;
}
