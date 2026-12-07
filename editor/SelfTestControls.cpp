// The keys and the mouse of the edit mode (MainWindowControls.cpp, ControlScheme.h), pressed the way a person presses them: the selection (click,
// Shift+click, the box, Ctrl+A), what works on all of it (move, duplicate, hide, delete), the axis
// keys during a drag, the camera (the point under the cursor stays put when orbiting and zooming,
// the right button with W flies, the navigation cube looks from the top), Esc stops the scene, and
// the G / R / S scheme moves the camera with the middle button. Each check prints one line.
#include "SelfTestSupport.h"

#include "MainWindow.h"

#include <QAction>
#include <QDialog>
#include <QTreeWidgetItemIterator>
#include <QTabWidget>
#include <QTreeWidget>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <functional>

using namespace ke;
using namespace selftest;

namespace {

void click(Viewport* v, const QPointF& p, Qt::KeyboardModifiers m = Qt::NoModifier) {
    sendMouse(v, QEvent::MouseButtonPress, p, Qt::LeftButton, Qt::LeftButton, m);
    sendMouse(v, QEvent::MouseButtonRelease, p, Qt::LeftButton, Qt::NoButton, m);
    pump(30);
}

// A drag with one button from a to b in steps, the keys held all the way.
void drag(Viewport* v, const QPointF& a, const QPointF& b, Qt::MouseButton button, Qt::KeyboardModifiers m = Qt::NoModifier) {
    sendMouse(v, QEvent::MouseButtonPress, a, button, button, m);
    for (int i = 1; i <= 10; ++i) sendMouse(v, QEvent::MouseMove, a + (b - a) * (i / 10.0), Qt::NoButton, button, m);
    sendMouse(v, QEvent::MouseButtonRelease, b, button, Qt::NoButton, m);
    pump(30);
}

void key(Viewport* v, int k, Qt::KeyboardModifiers m = Qt::NoModifier, QEvent::Type type = QEvent::KeyPress) {
    QKeyEvent e(type, k, m);
    QCoreApplication::sendEvent(v, &e);
}

void act(QMainWindow& w, const char* name) {
    if (auto* a = w.findChild<QAction*>(name)) a->trigger();
    pump(30);
}

QPointF onScreen(Viewport* v, const Vector3& p) { return toPoint(v->gizmoView().project(p)); }

// Three cubes in a row on the floor, framed; returns their ids.
std::vector<uint32_t> threeCubes(SceneBuilder& b) {
    b.newScene();
    std::vector<uint32_t> ids;
    for (int i = 0; i < 3; ++i) {
        b.createActions()[0]->trigger();
        ids.push_back(last(b).id);
        b.editEntity(ids.back(), [i](Entity& e) { e.position = Vector3(-0.6f + 0.6f * float(i), 0.1f, 0.0f); });
    }
    b.select(0);
    b.frameAll();
    pump(250);
    return ids;
}

void testSelection(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    const std::vector<uint32_t> ids = threeCubes(b);
    trigger(w, "toolSelect"); // Q: no gizmo over the objects' centres
    const QPointF pa = onScreen(v, entity(b, ids[0])->position), pb = onScreen(v, entity(b, ids[1])->position);
    click(v, pa);
    click(v, pb, Qt::ShiftModifier);
    c.check(b.selection().size() == 2 && b.isSelected(ids[0]) && b.isSelected(ids[1]), "Shift+click adds a second object to the selection");
    click(v, pb, Qt::ControlModifier);
    c.check(b.selection().size() == 1 && b.isSelected(ids[0]), "Ctrl+click on a selected object takes it away");
    // The box from empty space above-left of the first cube to just past the second one.
    const QPointF from(std::min(pa.x(), pb.x()) - 70, std::min(pa.y(), pb.y()) - 90), to(pb.x() + 12, std::max(pa.y(), pb.y()) + 30);
    sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
    for (int i = 1; i <= 10; ++i) sendMouse(v, QEvent::MouseMove, from + (to - from) * (i / 10.0), Qt::NoButton, Qt::LeftButton);
    pump(60);
    if (!dir.isEmpty()) windowShot(w).save(dir + "/controls-box-select.png");
    sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
    pump(30);
    std::printf("  box from (%.0f, %.0f) to (%.0f, %.0f): %zu selected\n", from.x(), from.y(), to.x(), to.y(), b.selection().size());
    c.check(b.selection().size() == 2 && b.isSelected(ids[0]) && b.isSelected(ids[1]) && !b.isSelected(ids[2]),
            "a drag from empty space draws a box: the two cubes inside are selected, the third is not");
    act(w, "actionSelectAll");
    c.check(b.selection().size() == 3, "Ctrl+A selects every object (the locked floor stays out)");
    act(w, "actionSelectNone");
    c.check(b.selection().empty(), "Ctrl+Shift+A selects nothing");
    { // the locked floor unlocked by its lock in the scene list, a cube still selected; pressed again, locked again
        auto* list = w.findChild<QTreeWidget*>("sceneList");
        const uint32_t floor = b.graph().entities.front().id;
        QTreeWidgetItem* row = nullptr;
        for (QTreeWidgetItemIterator it(list); *it && !row; ++it)
            if ((*it)->data(0, Qt::UserRole).toUInt() == floor) row = *it;
        b.select(ids[0]);
        pump(10);
        const auto pressLock = [&] {
            const QPoint at = list->visualItemRect(row).center();
            const QPoint lock(list->header()->sectionViewportPosition(2) + list->columnWidth(2) / 2, at.y());
            for (QEvent::Type t : {QEvent::MouseButtonPress, QEvent::MouseButtonRelease}) {
                QMouseEvent e(t, lock, list->viewport()->mapToGlobal(lock), Qt::LeftButton, t == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton, Qt::NoModifier);
                QCoreApplication::sendEvent(list->viewport(), &e);
            }
            pump(10);
            for (QTreeWidgetItemIterator it(list); *it; ++it) // the list was rebuilt: the floor's row anew
                if ((*it)->data(0, Qt::UserRole).toUInt() == floor) row = *it;
        };
        const bool lockedBefore = b.graph().entities.front().locked;
        if (row) pressLock();
        const bool unlocked = !b.graph().entities.front().locked, kept = b.selection().size() == 1 && b.isSelected(ids[0]);
        if (row) pressLock();
        std::printf("  the floor's lock in the list: locked %d, pressed %d, again %d; the cube still selected %d\n", int(lockedBefore), int(!unlocked),
                    int(b.graph().entities.front().locked), int(kept));
        c.check(row && lockedBefore && unlocked && kept && b.graph().entities.front().locked,
                "the lock in the scene list unlocks the locked floor at a press and locks it again, the selection untouched");
        b.select(0);
        // a row picked in the list keeps the list (the Object tab is a click away), so Ctrl+click can add the next one
        auto* tabs = list->parentWidget();
        while (tabs && !qobject_cast<QTabWidget*>(tabs)) tabs = tabs->parentWidget();
        if (auto* t = qobject_cast<QTabWidget*>(tabs)) t->setCurrentIndex(0);
        const auto clickRow = [&](uint32_t id, Qt::KeyboardModifiers keys) {
            for (QTreeWidgetItemIterator it(list); *it; ++it)
                if ((*it)->data(0, Qt::UserRole).toUInt() == id) {
                    const QPoint at = list->visualItemRect(*it).center() - QPoint(list->width() / 4, 0);
                    for (QEvent::Type t : {QEvent::MouseButtonPress, QEvent::MouseButtonRelease}) {
                        QMouseEvent e(t, at, list->viewport()->mapToGlobal(at), Qt::LeftButton, t == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton, keys);
                        QCoreApplication::sendEvent(list->viewport(), &e);
                    }
                    break;
                }
            pump(10);
        };
        clickRow(ids[0], Qt::NoModifier);
        auto* t = qobject_cast<QTabWidget*>(tabs);
        std::printf("  rows picked in the list: %zu selected, the tab %d\n", b.selection().size(), t ? t->currentIndex() : -1);
        c.check(t && t->currentIndex() == 0 && b.selection().size() == 1 && b.isSelected(ids[0]),
                "a row picked in the scene list selects it and keeps the list in front (Ctrl+click can add the next)");
        for (QTreeWidgetItemIterator it(list); *it; ++it) // a double click on the row opens its card
            if ((*it)->data(0, Qt::UserRole).toUInt() == ids[0]) emit list->itemDoubleClicked(*it, 0);
        c.check(t && t->currentIndex() == 1, "a double click on a row of the scene list opens the object's card");
        if (t) t->setCurrentIndex(0);
        const auto rowOf = [&](uint32_t id) -> QTreeWidgetItem* { // the list is rebuilt after every edit: its row anew
            for (QTreeWidgetItemIterator it(list); *it; ++it)
                if ((*it)->data(0, Qt::UserRole).toUInt() == id) return *it;
            return nullptr;
        };
        const auto key = [](QWidget* to, int k) {
            for (QEvent::Type type : {QEvent::KeyPress, QEvent::KeyRelease}) {
                QKeyEvent e(type, k, Qt::NoModifier);
                QCoreApplication::sendEvent(to, &e);
            }
            pump(20);
        };
        // F2 renames in the row: Enter names it, Esc leaves the name as it was
        b.select(ids[0]);
        if (t) t->setCurrentIndex(0); // a selection made by the program opens the card; the hand is in the list
        pump(10);
        const std::string was = entity(b, ids[0])->name;
        key(list, Qt::Key_F2);
        auto* field = list->viewport()->findChild<QLineEdit*>();
        const bool bare = field && field->text() == QString::fromStdString(was);
        if (field) field->setText(QStringLiteral("Куб Ф2")), key(field, Qt::Key_Return);
        const bool named = waitUntil([&] { // Enter commits the row, then the rename is a core edit with its journal line
            return entity(b, ids[0])->name == "Куб Ф2" && rowOf(ids[0]) && rowOf(ids[0])->text(0).contains(QStringLiteral("Куб Ф2"));
        }, 2000);
        key(list, Qt::Key_F2);
        QLineEdit* again = nullptr;
        for (QLineEdit* f : list->viewport()->findChildren<QLineEdit*>())
            if (!f->isHidden()) again = f; // the first one closed (the window itself is not shown: isHidden, not isVisible)
        if (again) again->setText(QStringLiteral("не то")), key(again, Qt::Key_Escape);
        std::printf("  F2 in the list: a field with the bare name %d, named %d, Esc kept it '%s'\n", int(bare), int(named), entity(b, ids[0])->name.c_str());
        c.check(bare && named && again && entity(b, ids[0])->name == "Куб Ф2", "F2 renames the selected object in its row: Enter names it, Esc does not");
        // ?: every key in one sheet, read from the actions themselves - a new key (P) is there with no list to keep
        if (auto* keys = w.findChild<QAction*>("actionKeys")) {
            keys->trigger();
            auto* sheet = w.findChild<QDialog*>("keySheet");
            auto* list = sheet ? sheet->findChild<QTreeWidget*>("keyList") : nullptr;
            const auto rows = list ? list->findItems(QStringLiteral("Сделать родителем остальных"), Qt::MatchContains | Qt::MatchRecursive) : QList<QTreeWidgetItem*>{};
            bool filtered = false;
            if (auto* filter = sheet ? sheet->findChild<QLineEdit*>("keyFilter") : nullptr) {
                filter->setText("Ctrl+G");
                filtered = !rows.isEmpty() && rows.front()->isHidden();
            }
            c.check(rows.size() == 1 && rows.front()->text(1) == "P" && filtered, "? opens the keys sheet: P is in it by itself, the filter by a key hides the others");
            if (sheet) sheet->close();
        }
        // P: the active one - selected last - holds the others (Maya's key; a drop in the list by the keyboard); Shift+P lets go
        if (auto* parentKey = w.findChild<QAction*>("actionParent"); parentKey && ids.size() >= 2) {
            b.selectMany({ids[0], ids[1]}); // ids[1] last: the parent
            parentKey->trigger();
            const bool held = b.object(ids[0])->parent == ids[1];
            b.selectMany({ids[0]});
            if (auto* unparent = w.findChild<QAction*>("actionUnparent")) unparent->trigger();
            c.check(held && b.object(ids[0])->parent == 0, "P makes the last selected the parent of the others; Shift+P lets them go to the scene's root");
        }
        // a row dragged onto another hangs under it where it stands; under its own child it may not; below the rows - back at the root
        const auto dragRow = [&](uint32_t id, const std::function<QPoint()>& target, const QString& shot) {
            const QPoint from = list->visualItemRect(rowOf(id)).center() - QPoint(list->width() / 4, 0);
            QMouseEvent press(QEvent::MouseButtonPress, from, list->viewport()->mapToGlobal(from), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
            QCoreApplication::sendEvent(list->viewport(), &press);
            const QPoint to = target();
            for (int i = 1; i <= 8; ++i) {
                const QPoint at = from + (to - from) * i / 8;
                QMouseEvent move(QEvent::MouseMove, at, list->viewport()->mapToGlobal(at), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
                QCoreApplication::sendEvent(list->viewport(), &move);
            }
            pump(20);
            if (!dir.isEmpty() && !shot.isEmpty()) windowShot(w).save(dir + "/" + shot);
            QMouseEvent release(QEvent::MouseButtonRelease, to, list->viewport()->mapToGlobal(to), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
            QCoreApplication::sendEvent(list->viewport(), &release);
            pump(20);
        };
        const auto onto = [&](uint32_t id) { return [&, id] { return list->visualItemRect(rowOf(id)).center() - QPoint(list->width() / 4, 0); }; };
        const auto worldAt = [&](uint32_t id) {
            ke::Vector3 p;
            ke::Quaternion q;
            ke::worldPose(b.graph(), *b.object(id), p, q);
            return p;
        };
        const ke::Vector3 at0 = worldAt(ids[0]);
        dragRow(ids[0], onto(ids[1]), "controls-list-drag.png");
        const bool under = b.object(ids[0])->parent == ids[1] && ke::length(worldAt(ids[0]) - at0) < 1e-4f && t && t->currentIndex() == 0;
        dragRow(ids[1], onto(ids[0]), "");
        const bool refused = b.object(ids[1])->parent == 0 && b.object(ids[0])->parent == ids[1];
        dragRow(ids[0], [&] { return QPoint(list->width() / 4, list->viewport()->height() - 6); }, "");
        std::printf("  rows dragged: under the second cube %d, the second under its child refused %d, back at the root %d (%.1e m)\n", int(under),
                    int(refused), int(b.object(ids[0])->parent == 0), double(ke::length(worldAt(ids[0]) - at0)));
        c.check(under && refused && b.object(ids[0])->parent == 0 && ke::length(worldAt(ids[0]) - at0) < 1e-4f,
                "a row dragged onto another hangs under it where it stands (the list stays in front), not under its own child; dropped below the "
                "rows - at the root");
        b.select(0);
    }
    // A selected part's gizmo covers its neighbour (a wheel beside its hub): Ctrl on a handle, not moved, adds what stands under
    // it; a plain click there changes nothing.
    trigger(w, "toolMove");
    b.editEntity(ids[1], [&](Entity& e) { e.position = entity(b, ids[0])->position + Vector3(0.25f, 0.0f, 0.0f); });
    b.select(ids[0]);
    pump(60);
    QPointF onBoth;
    const QPointF qa = onScreen(v, entity(b, ids[0])->position), qb = onScreen(v, entity(b, ids[1])->position);
    for (int i = 0; i <= 40 && onBoth.isNull(); ++i) {
        const QPointF p = qa + (qb - qa) * (i / 40.0);
        if (v->gizmo().hitTest(v->gizmoView(), Vector2(float(p.x()), float(p.y()))) != GizmoHandle::None &&
            v->pickEntity(v->camera().screenRay(p, v->size())) == ids[1])
            onBoth = p;
    }
    click(v, onBoth);
    const bool plainKept = b.selection().size() == 1 && b.isSelected(ids[0]);
    click(v, onBoth, Qt::ControlModifier);
    std::printf("  a handle over the neighbour at (%.0f, %.0f): plain click kept %d, Ctrl+click: %zu selected\n", onBoth.x(), onBoth.y(), int(plainKept),
                b.selection().size());
    c.check(!onBoth.isNull() && plainKept && b.selection().size() == 2 && b.isSelected(ids[1]),
            "Ctrl+click on the gizmo's handle over a neighbour adds the neighbour; a plain click there does nothing");
}

void testActionsOnSelection(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    const std::vector<uint32_t> ids = threeCubes(b);
    b.select(ids[0]);
    b.toggleSelected(ids[1]);
    pump(100);
    const Vector3 a0 = entity(b, ids[0])->position, b0 = entity(b, ids[1])->position;
    trigger(w, "toolMove");
    pump(100);
    const GizmoView gv = v->gizmoView();
    const Vector2 m0 = gv.project(v->gizmo().position() + v->gizmo().axis(0) * (0.6f * v->gizmo().armLength(gv)));
    const Vector2 dir = normalize(gv.project(v->gizmo().position() + Vector3(1, 0, 0)) - gv.project(v->gizmo().position()));
    sendMouse(v, QEvent::MouseMove, toPoint(m0), Qt::NoButton, Qt::NoButton);
    drag(v, toPoint(m0), toPoint(m0 + dir * 60.0f), Qt::LeftButton);
    const float da = entity(b, ids[0])->position.x - a0.x, db = entity(b, ids[1])->position.x - b0.x;
    std::printf("  two selected, the X arrow dragged 60 px: they moved %.3f and %.3f m\n", double(da), double(db));
    c.check(da > 0.03f && std::fabs(da - db) < 1e-5f, "the gizmo moves every selected object by the same step");
    const size_t before = b.graph().entities.size();
    act(w, "actionDuplicate");
    c.check(b.graph().entities.size() == before + 2 && b.selection().size() == 2 && !b.isSelected(ids[0]),
            "Ctrl+D copies both, and the copies become the selection");
    act(w, "actionHide");
    const size_t hidden = size_t(std::count_if(b.graph().entities.begin(), b.graph().entities.end(), [](const Entity& e) { return !e.visible; }));
    act(w, "actionUnhide");
    const bool allBack = std::all_of(b.graph().entities.begin(), b.graph().entities.end(), [](const Entity& e) { return e.visible; });
    c.check(hidden == 2 && allBack, "H hides the selected objects, Alt+H shows everything again");
    b.select(ids[2]);
    act(w, "actionDelete");
    c.check(!entity(b, ids[2]) && b.graph().entities.size() == before + 1, "Delete removes the selected object");
}

// During a free drag (the white centre circle) Y limits the move to the Y axis.
void testAxisKeys(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    const std::vector<uint32_t> ids = threeCubes(b);
    b.select(ids[1]);
    trigger(w, "toolMove");
    pump(150);
    const Vector3 start = entity(b, ids[1])->position;
    const QPointF centre = onScreen(v, v->gizmo().position());
    sendMouse(v, QEvent::MouseMove, centre, Qt::NoButton, Qt::NoButton);
    sendMouse(v, QEvent::MouseButtonPress, centre, Qt::LeftButton, Qt::LeftButton);
    for (int i = 1; i <= 6; ++i) sendMouse(v, QEvent::MouseMove, centre + QPointF(8.0 * i, -10.0 * i), Qt::NoButton, Qt::LeftButton);
    const QString hint = v->mouseHint();
    key(v, Qt::Key_Y);
    sendMouse(v, QEvent::MouseMove, centre + QPointF(50, -64), Qt::NoButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, centre + QPointF(50, -64), Qt::LeftButton, Qt::NoButton);
    pump(50);
    const Vector3 end = entity(b, ids[1])->position;
    std::printf("  free drag, then Y: moved %.3f %.3f %.3f m; the hint said: %s\n", double(end.x - start.x), double(end.y - start.y),
                double(end.z - start.z), qPrintable(hint));
    c.check(end.y - start.y > 0.02f && end.x == start.x && end.z == start.z && hint.contains("X / Y / Z"),
            "Y during a drag keeps the move on the Y axis; the status line tells about X / Y / Z");
}

// The camera: orbiting (right button) and zooming (wheel) keep the point under the cursor in place.
void testCamera(Checker& c, SceneBuilder& b, Viewport* v) {
    const std::vector<uint32_t> ids = threeCubes(b);
    const Vector3 top = entity(b, ids[0])->position + Vector3(0, 0.1f, 0); // the top face of the first cube
    const QPointF p = onScreen(v, top);
    const QVector3D pivot = v->pointUnderCursor(p);
    const Vector3 pv(pivot.x(), pivot.y(), pivot.z());
    drag(v, p, p + QPointF(70, 25), Qt::RightButton);
    const float orbitMiss = length(v->gizmoView().project(pv) - Vector2(float(p.x()), float(p.y())));
    QWheelEvent wheel(p, v->mapToGlobal(p), QPoint(), QPoint(0, 240), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    const float before = v->camera().distance();
    QCoreApplication::sendEvent(v, &wheel);
    const float zoomMiss = length(v->gizmoView().project(pv) - Vector2(float(p.x()), float(p.y())));
    std::printf("  orbit: the point under the cursor moved %.2f px; zoom %.2f -> %.2f m: it moved %.2f px\n", double(orbitMiss),
                double(before), double(v->camera().distance()), double(zoomMiss));
    c.check(orbitMiss < 1.0f, "a right-button drag orbits around the point under the cursor: it stays under the cursor");
    c.check(zoomMiss < 1.0f && v->camera().distance() < before, "the wheel zooms towards the cursor: the point under it stays");
}

// The right button held with W flies forward; the navigation cube's +Y ball looks from the top.
void testFlyAndNavCube(Checker& c, Viewport* v) {
    const QPointF mid(v->width() * 0.5, v->height() * 0.6);
    const QVector3D eye0 = v->camera().eye(), forward = v->camera().forward();
    sendMouse(v, QEvent::MouseButtonPress, mid, Qt::RightButton, Qt::RightButton);
    key(v, Qt::Key_W);
    const QString hint = v->mouseHint();
    waitUntil([&] { return QVector3D::dotProduct(v->camera().eye() - eye0, forward) > 0.1f; }, 3000); // held until it has flown
    key(v, Qt::Key_W, Qt::NoModifier, QEvent::KeyRelease);
    sendMouse(v, QEvent::MouseButtonRelease, mid, Qt::RightButton, Qt::NoButton);
    const float flown = QVector3D::dotProduct(v->camera().eye() - eye0, forward);
    std::printf("  right button + W held: the eye went %.2f m forward\n", double(flown));
    c.check(flown > 0.1f && hint.contains("Полёт"), "right button + W flies forward; the status line lists the flight keys");
    const QPointF ball = v->navCube().ballCentre(2, v->camera().view(), v->size());
    click(v, ball);
    std::printf("  navigation cube, +Y clicked: pitch %.1f degrees\n", double(v->camera().pitch()));
    c.check(v->camera().pitch() > 88.0f, "a click on the cube's Y ball looks at the scene from the top");
}

void testEscAndScheme(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    threeCubes(b);
    b.play();
    pump(200);
    act(w, "actionEscape");
    c.check(b.editing(), "Esc while the scene plays: stop, the scene is as it was before ▶");
    act(w, "scheme1"); // СКМ и клавиши G/R/S
    auto* scale = w.findChild<QAction*>("toolScale");
    auto* del = w.findChild<QAction*>("actionDelete");
    const float yaw0 = v->camera().yaw();
    const QPointF mid(v->width() * 0.5, v->height() * 0.5);
    drag(v, mid, mid + QPointF(60, 0), Qt::RightButton);
    const float afterRight = v->camera().yaw();
    drag(v, mid, mid + QPointF(60, 0), Qt::MiddleButton);
    const float afterMiddle = v->camera().yaw();
    c.check(v->controlScheme() == ControlScheme::Keys && scale && scale->shortcut().isEmpty() && del &&
                del->shortcuts().contains(QKeySequence(Qt::Key_X)) && afterRight == yaw0 && afterMiddle != yaw0,
            "«СКМ и клавиши G/R/S»: the middle button orbits, the right one does not, X deletes, R is free for turning");
    act(w, "scheme0");
    auto* local = w.findChild<QAction*>("toolLocal");
    c.check(v->controlScheme() == ControlScheme::Simple && scale && scale->shortcut() == QKeySequence(Qt::Key_R) && local &&
                local->shortcut() == QKeySequence(Qt::Key_L),
            "back to «Простая»: R scales, L switches world / own axes");
    auto* hint = w.findChild<QLabel*>("mouseHint");
    std::printf("  status line: %s\n", hint ? qPrintable(hint->text()) : "(none)");
    c.check(hint && hint->text().contains("ЛКМ"), "the status bar says what the mouse buttons do");
    if (!dir.isEmpty()) windowShot(w).save(dir + "/controls-nav-cube-status.png");
}

} // namespace

int runControlTests(QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& shotsDir) {
    Checker c;
    const ControlScheme saved = v->controlScheme();
    testSelection(c, w, b, v, shotsDir);
    testActionsOnSelection(c, w, b, v);
    testAxisKeys(c, w, b, v);
    testCamera(c, b, v);
    testFlyAndNavCube(c, v);
    testEscAndScheme(c, w, b, v, shotsDir);
    if (auto* a = w.findChild<QAction*>(QString("scheme%1").arg(int(saved)))) a->trigger(); // the user's own choice back
    return c.failures;
}
