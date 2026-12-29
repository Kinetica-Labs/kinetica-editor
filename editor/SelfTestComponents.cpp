// The component tests of the self-test (see SelfTest.h): the "Объект" tab shows only what an object
// has, "Твёрдое тело" and the collider are independent, a collider alone is a fixed obstacle, the collider never
// changes the geometry, three clicks make a cube fall, and the cards of a joint, a sensor, a battery and a driver edit
// them. Each check prints one line.
#include "SelfTestSupport.h"
#include "scene/SceneActions.h"
#include <QJsonArray>
#include <QMouseEvent>
#include <QKeyEvent>
#include <QApplication>
#include "scene/Animation.h"
#include "SequencerViews.h"
#include "FirstStartHint.h"
#include "scene/Assembly.h"
#include "scene/SensorSpec.h"
#include "sim/RobotWorld.h"
#include "sim/Simulation.h"

#include "ColliderGuides.h"
#include "InspectorWidgets.h"
#include "EditorOps.h"
#include "MainWindow.h"

#include <QAction>
#include <QActionGroup>
#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QSlider>
#include <QDir>
#include <QImage>
#include <QTemporaryDir>
#include <QMenu>
#include <QToolBar>
#include <QPainter>
#include <QPushButton>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QLineEdit>
#include <QScrollArea>
#include <QSettings>
#include <QTabWidget>

#include <algorithm>
#include <cmath>

using namespace ke;
using namespace selftest;

namespace {

// The component cards the "Объект" tab shows now, by title.
QStringList visibleCards(const SceneBuilder& b) {
    QStringList titles;
    for (ComponentCard* card : b.inspectorPanel()->findChildren<ComponentCard*>())
        if (card->isVisibleTo(b.inspectorPanel())) titles << card->title();
    return titles;
}

ComponentCard* cardTitled(const SceneBuilder& b, const QString& title) {
    for (ComponentCard* card : b.inspectorPanel()->findChildren<ComponentCard*>())
        if (card->title() == title) return card;
    return nullptr;
}

// Presses the collider kind's tile (colliderTile: the inspector's order, from the plainest to the truest).
void clickColliderKind(const SceneBuilder& b, ColliderKind kind) {
    const QList<QToolButton*> buttons = b.inspectorPanel()->findChildren<QToolButton*>("colliderButton");
    if (colliderTile(kind) < buttons.size()) buttons[colliderTile(kind)]->click();
}

void testBareObject(Checker& c, QMainWindow& w, SceneBuilder& b, const QString& dir) {
    b.newScene();
    b.createActions()[0]->trigger(); // Куб
    b.frameSelected();
    pump(300);
    auto* tabs = w.findChild<QTabWidget*>("inspectorTabs");
    // its card in sight: «Объект», or «Сцена» where the card stands under the tree
    c.check(tabs && tabs->tabText(1) == "Объект" && (tabs->currentIndex() == 1 || tabs->currentIndex() == 0) && b.inspectorPanel()->isVisible(),
            "a new cube is selected and its card is in sight («Объект», or under the tree of «Сцена»)");
    const QStringList cards = visibleCards(b);
    std::printf("  bare cube: %lld component card(s)\n", static_cast<long long>(cards.size()));
    c.check(cards.isEmpty() && entityIsGeometryOnly(last(b)), "a bare cube shows «Объект» and «Геометрия» only: no component cards");
    auto* mass = b.inspectorPanel()->findChild<QWidget*>("rigidMass");
    auto* collider = b.inspectorPanel()->findChild<QWidget*>("colliderEdit");
    c.check(mass && collider && !mass->isVisibleTo(b.inspectorPanel()) && !collider->isVisibleTo(b.inspectorPanel()) &&
                b.inspectorPanel()->findChildren<QToolButton*>("roleButton").isEmpty(),
            "a new shape shows neither physics fields nor tiles for components it does not own");
    if (!dir.isEmpty()) windowShot(w).save(dir + "/object-tab-bare-cube.png");
}

// Conditional rows follow the common motion of the selected bodies. Hiding a row is not an edit.
void testMotionFields(Checker& c, QMainWindow& w, SceneBuilder& b) {
    b.newScene();
    b.createActions()[int(ShapeKind::Box)]->trigger();
    const uint32_t first = last(b).id;
    trigger(w, "toolRigidBody_dynamic");
    // A body alone, held by no joint: its card says it falls through everything, and one click there adds the collider.
    {
        pump(30);
        auto* loose = b.inspectorPanel()->findChild<InlineBanner*>("looseBody");
        const bool said = loose && loose->isVisibleTo(b.inspectorPanel()) && !loose->message().isEmpty();
        auto* fix = loose ? loose->findChild<QPushButton*>() : nullptr;
        const auto steps = b.undoTaken();
        if (fix) fix->click();
        pump(30);
        c.check(said && last(b).collider.enabled && b.undoTaken() == steps + 1 && loose->message().isEmpty(),
                "a body with no collider says so in its card; «Добавить коллайдер» there adds it in one edit and the words go");
        b.undoAction()->trigger();
        pump(30);
    }
    b.editEntity(first, [](Entity& e) { e.rigid.mass = 7.5f; e.rigid.velocity.x = 1.25f; });
    auto* panel = b.inspectorPanel();
    auto* mass = panel->findChild<QDoubleSpinBox*>("rigidMass");
    auto* density = panel->findChild<QDoubleSpinBox*>("rigidDensity");
    auto* form = mass ? mass->parentWidget() : nullptr;
    while (form && !qobject_cast<ComponentCard*>(form)) form = form->parentWidget();
    auto* card = qobject_cast<ComponentCard*>(form);
    if (!card || !density) return c.check(false, "rigid component fields exist");
    card->setOpen(true);
    auto* group = w.findChild<QAction*>("joint_chain");
    const auto state = [&](const char* name, int expected) {
        pump(35);
        auto vectors = card->findChildren<Vec3Row*>();
        int visible = int(mass->isVisible()) + int(density->isVisible());
        for (auto* v : vectors) visible += int(v->isVisible());
        std::printf("  ablation rigid %s: %d of 4 mass and velocity rows visible\n", name, visible);
        c.check(vectors.size() == 2 && visible == expected, name);
    };
    state("dynamic", 4);
    if (!group) return c.check(false, "batch joint action exists");
    c.check(!group->isVisible(), "one shape has no batch joint actions");
    trigger(w, "toolRigidBody_static");
    state("static", 0);
    trigger(w, "toolRigidBody_kinematic");
    state("kinematic", 2);
    b.createActions()[int(ShapeKind::Box)]->trigger();
    const uint32_t second = last(b).id;
    trigger(w, "toolRigidBody_dynamic");
    for (const auto& ids : {std::vector<uint32_t>{first, second}, std::vector<uint32_t>{second, first}}) {
        b.selectMany(ids);
        state("mixed dynamic and kinematic", 2);
        c.check(group->isVisible(), "two shapes offer batch joint actions");
    }
    b.select(first);
    trigger(w, "toolRigidBody_dynamic");
    state("back to dynamic", 4);
    const auto* restored = entity(b, first);
    c.check(restored && restored->rigid.mass == 7.5f && restored->rigid.velocity.x == 1.25f,
            "changing the motion type preserves authored kilograms and initial velocity");
}

void testWheelMenus(Checker& c, QMainWindow& w, SceneBuilder& b, const QString& dir) {
    b.newScene();
    b.createActions()[int(ShapeKind::Cylinder)]->trigger();
    const auto id = last(b).id;
    const auto before = b.graph().save();
    const size_t steps = b.undoTaken();
    auto* collider = w.findChild<QToolButton*>("toolCollider");
    auto* rigid = w.findChild<QToolButton*>("toolRigidBody");
    auto* cylinder = w.findChild<QAction*>("toolCollider_cylinder");
    if (!collider || !rigid || !cylinder || !collider->menu() || !rigid->menu()) return c.check(false, "both physics buttons have menus");
    auto* bar = w.findChild<QToolBar*>("createBar");
    auto* joint = w.findChild<QAction*>("jointTool");
    if (!bar || !joint) return c.check(false, "the main toolbar has a joint tool");
    const auto actions = bar->actions();
    const auto at = actions.indexOf(joint);
    const auto* magnet = w.findChild<QAction*>("surfaceMagnet");
    const auto* mirror = w.findChild<QToolButton*>("mirrorButton");
    c.check(at >= 6 && actions[at - 6] == magnet && bar->widgetForAction(actions[at - 5]) == mirror && actions[at - 4]->isSeparator() &&
                bar->widgetForAction(actions[at - 3]) == collider && bar->widgetForAction(actions[at - 2]) == rigid && actions[at - 1]->isSeparator(),
            "the work's order: placement (На грань, Отразить), then the body (Коллайдер, Твёрдое тело), then Joint");
    const auto* forces = w.findChild<QToolButton*>("forcesButton");
    const auto* sensors = w.findChild<QToolButton*>("sensorsButton");
    const auto* script = w.findChild<QToolButton*>("scriptButton");
    const auto* graph = w.findChild<QToolButton*>("actionGraphButton");
    const auto* undo = w.findChild<QAction*>("actionUndo");
    const auto* acts = w.findChild<QToolButton*>("actionsButton");
    const auto* composition = w.findChild<QToolButton*>("compositionButton");
    const auto* redo = w.findChild<QAction*>("actionRedo");
    c.check(at >= 0 && at + 15 < actions.size() && forces && sensors && script && magnet && mirror && undo && redo && script->text() == "Скрипт ▾" && script->menu() && script->menu()->actions().size() == 2 &&
            !script->menu()->actions()[0]->icon().isNull() && !script->menu()->actions()[1]->icon().isNull() &&
            actions[0] == undo && actions[1] == redo && actions[2]->isSeparator() &&
            acts && composition && graph && graph->defaultAction() && graph->defaultAction()->objectName() == "actionGraph" &&
            bar->widgetForAction(actions[at + 1]) == forces && actions[at + 3]->isSeparator() &&
            qobject_cast<QToolButton*>(bar->widgetForAction(actions[at + 4])) &&
            qobject_cast<QToolButton*>(bar->widgetForAction(actions[at + 4]))->defaultAction() &&
            qobject_cast<QToolButton*>(bar->widgetForAction(actions[at + 4]))->defaultAction()->objectName() == "actionPlay" &&
            actions[at + 8]->isSeparator() && bar->widgetForAction(actions[at + 9]) == sensors && bar->widgetForAction(actions[at + 10]) == acts &&
            bar->widgetForAction(actions[at + 11]) == composition && actions[at + 12]->isSeparator() &&
            bar->widgetForAction(actions[at + 13]) == graph && bar->widgetForAction(actions[at + 14]) == script && actions[at + 15]->isSeparator(),
            "Undo and Redo first, Joint and Force, run controls, devices, then Graph and Script together");
    EditorOps* ops = static_cast<MainWindow&>(w).operators();
    // Nothing selected, every sensor that needs a body grey (a camera stands free): the menu says why at its top, no hover needed; a body selected, the line goes.
    const auto* why = sensors ? sensors->menu()->findChild<QAction*>("sensorsWhy") : nullptr;
    const auto whyShown = [&](const QJsonArray& ids) {
        ops->runNow("selection_set", {{"ids", ids}});
        emit sensors->menu()->aboutToShow();
        return why->isVisible() ? why->text() : QString();
    };
    const QString bare = why ? whyShown(QJsonArray()) : QString(), onBody = why ? whyShown(QJsonArray{int(id)}) : QString("-");
    c.check(bare.startsWith("Выберите одно тело") && onBody.isEmpty(),
            qPrintable("nothing selected, the sensor menu's top line says why its items are grey («" + bare + "»); a body selected, no such line («" + onBody + "»)"));
    ops->runNow("ui_trigger", {{"text", "toolCollider"}});
    c.check(collider->menu()->isVisible() && b.graph().save() == before && b.undoTaken() == steps, "opening the contact menu leaves the wheel alone");
    ops->runNow("ui_trigger", {{"text", cylinder->text()}});
    c.check(!collider->menu()->isVisible() && b.selectedId() == id && cylinder->isChecked() &&
            last(b).collider.enabled && last(b).collider.kind == ColliderKind::Cylinder && !last(b).rigid.enabled &&
            b.undoTaken() == steps + 1, "Cylinder in the open Collider menu fits the selected wheel in one edit");
    auto* group = rigid->menu()->findChild<QActionGroup*>();
    if (!group || !group->isExclusive() || group->actions().size() != 3)
        return c.check(false, "the body has one radio group of exactly three motion types");
    const auto picked = [group](const char* word) {
        int checked = 0;
        for (auto* action : group->actions()) {
            if (!action->isIconVisibleInMenu() || action->icon().pixmap(24, 24).isNull()) return false;
            checked += action->isChecked();
        }
        return checked == 1 && group->checkedAction() && group->checkedAction()->data().toString() == word;
    };
    auto* removeBody = w.findChild<QAction*>("toolRigidBody_none");
    c.check(!group->checkedAction() && removeBody && !removeBody->isCheckable() && !removeBody->isEnabled(),
            "geometry with no body has no motion type selected");
    trigger(w, "toolRigidBody_kinematic");
    c.check(picked("kinematic") && cylinder->isChecked() && collider->isEnabled() && rigid->isEnabled() &&
            !collider->isChecked() && !rigid->isChecked(),
            "selected components are marked in their menus; both toolbar commands stay available and unpressed");
    auto* kind = b.inspectorPanel()->findChild<QComboBox*>("rigidBodyKind");
    bool matchingIcons = kind && kind->count() == group->actions().size() && kind->currentIndex() == 1;
    for (int i = 0; matchingIcons && i < kind->count(); ++i) {
        const QImage inspectorIcon = kind->itemIcon(i).pixmap(24, 24).toImage();
        matchingIcons = !inspectorIcon.isNull() && !kind->itemText(i).isEmpty() &&
                        inspectorIcon == group->actions()[i]->icon().pixmap(24, 24).toImage();
    }
    c.check(matchingIcons, "all three inspector motion types use the same artwork as the toolbar");
    if (!dir.isEmpty()) {
        if (kind) {
            if (auto* card = cardTitled(b, "Твёрдое тело")) card->setOpen(true);
            pump(100);
            for (QWidget* parent = kind->parentWidget(); parent; parent = parent->parentWidget())
                if (auto* scroll = qobject_cast<QScrollArea*>(parent)) scroll->ensureWidgetVisible(kind);
            pump(60);
            kind->grab().save(dir + "/inspector-motion-current.png");
            kind->showPopup();
            pump(60);
            kind->view()->window()->grab().save(dir + "/inspector-motion-list.png");
            kind->hidePopup();
        }
        rigid->menu()->popup(rigid->mapToGlobal(QPoint(0, rigid->height())));
        pump(60);
        rigid->menu()->grab().save(dir + "/rigid-body-motion.png");
        rigid->menu()->hide();
    }
    trigger(w, "toolRigidBody_static");
    trigger(w, "toolRigidBody_static");
    c.check(picked("static") && last(b).rigid.fixed && !last(b).rigid.kinematic && b.undoTaken() == steps + 3, "a new motion replaces the old; picking it again is not an edit");
    b.undoAction()->trigger();
    c.check(picked("kinematic") && last(b).rigid.kinematic && !last(b).rigid.fixed, "undo restores the prescribed motion");
    trigger(w, "toolRigidBody_dynamic");
    trigger(w, "toolCollider_none");
    c.check(picked("dynamic") && last(b).rigid.dynamic() && !last(b).collider.enabled && !last(b).rigid.autoCollider, "removing contacts leaves the dynamic wheel");
    for (int i = 0; i < 4; ++i) b.undoAction()->trigger();
    c.check(b.graph().save() == before, "undo returns the wheel to its drawn geometry");

    trigger(w, "toolRigidBody_dynamic");
    trigger(w, "toolCollider_cylinder");
    b.createActions()[int(ShapeKind::Box)]->trigger();
    const auto second = last(b).id;
    trigger(w, "toolRigidBody_static");
    b.createActions()[int(ShapeKind::Box)]->trigger();
    const auto third = last(b).id;
    b.selectMany({id, second, third});
    const auto heading = [](QToolButton* button) { return button->menu()->actions().first()->text(); };
    c.check(heading(collider).contains("1 из 3") && heading(rigid).contains("2 из 3") &&
            heading(rigid).contains("разные типы движения") && !group->checkedAction() && !cylinder->isChecked(),
            "mixed selection reports component counts and differing motion types");
    const auto mixed = b.graph().save();
    trigger(w, "toolRigidBody_dynamic");
    c.check(heading(rigid).contains("3 из 3") && picked("dynamic") && !rigid->isChecked(),
            "one batch sets the same motion on every selected shape");
    b.undoAction()->trigger();
    c.check(b.graph().save() == mixed, "one undo restores a mixed selection's original physics");
}

// Both entry points show the same picture even when Box is the current choice.
void testBoxColliderIcon(Checker& c, QMainWindow& w, SceneBuilder& b, const QString& dir) {
    b.newScene();
    b.createActions()[int(ShapeKind::Sphere)]->trigger();
    trigger(w, "toolCollider_box");
    auto* box = w.findChild<QAction*>("toolCollider_box");
    auto* button = w.findChild<QToolButton*>("toolCollider");
    const auto tiles = b.inspectorPanel()->findChildren<QToolButton*>("colliderButton");
    auto* tile = tiles.value(colliderTile(ColliderKind::Box));
    if (!box || !button || !tile) return c.check(false, "the box collider has a menu entry and an inspector tile");
    const auto picture = [](const QIcon& icon) {
        return icon.pixmap(QSize(24, 24), 1.0).toImage().convertToFormat(QImage::Format_ARGB32_Premultiplied);
    };
    const QImage source(":/app/icons/collider-box.png");
    const QImage expected = source.scaled(24, 24, Qt::KeepAspectRatio, Qt::SmoothTransformation).convertToFormat(QImage::Format_ARGB32_Premultiplied);
    c.check(box->isChecked() && box->isIconVisibleInMenu() && !expected.isNull() &&
                picture(tile->icon()) == expected && picture(box->icon()) == expected,
            "the selected box collider shows its embedded artwork in both the menu and inspector");
    if (!dir.isEmpty()) {
        if (auto* card = cardTitled(b, "Коллайдер")) card->setOpen(true);
        pump(50);
        tile->parentWidget()->grab().save(dir + "/box-collider-inspector.png");
        button->menu()->popup(button->mapToGlobal(QPoint(0, button->height())));
        pump(60);
        button->menu()->grab().save(dir + "/box-collider-menu.png");
        button->menu()->hide();
    }
}

void testIndependentRoles(Checker& c, QMainWindow& w, SceneBuilder& b) {
    clickRole(w, RoleIcon::Rigid);
    pump(100);
    c.check(visibleCards(b) == QStringList{"Твёрдое тело"} && !last(b).collider.enabled && !last(b).rigid.autoCollider,
            "one menu choice adds one card and the body has no automatic contacts");
    auto* header = w.findChild<QLabel*>("headerName");
    b.showBanner("a message of the edit, gone with ▶"); // the worst case: a note in edit that play takes away
    pump(50);
    const int editY = header ? header->mapTo(&w, QPoint(0, 0)).y() : -1;
    b.play();
    pump(150);
    const int playY = header ? header->mapTo(&w, QPoint(0, 0)).y() : -2;
    b.stop();
    pump(150);
    std::printf("  the object header at y %d in edit, %d in play\n", editY, playY);
    c.check(header && editY == playY, "▶ does not move the inspector's fields, whatever note comes or goes: the notes are under the cards");
    c.check(last(b).rigid.enabled && !last(b).collider.enabled, "adding only the rigid body leaves contacts off");
    trigger(w, "toolCollider_auto");
    pump(50);
    const QStringList cards = visibleCards(b);
    std::printf("  after «Твёрдое»: cards %s\n", qPrintable(cards.join(", ")));
    c.check(cards.size() == 2 && cards.contains("Твёрдое тело") && cards.contains("Коллайдер") && last(b).collider.enabled &&
                last(b).collider.kind == ColliderKind::Auto,
            "the toolbar adds a collider to the selected body and the inspector shows both cards");
    ComponentCard* collider = cardTitled(b, "Коллайдер");
    if (auto* remove = collider ? collider->findChild<QToolButton*>("cardRemove") : nullptr) remove->click();
    pump(50);
    c.check(visibleCards(b) == QStringList{"Твёрдое тело"} && !last(b).collider.enabled && last(b).rigid.enabled,
            "removing Collider leaves precisely the Rigid Body card");
    b.undoAction()->trigger();
    pump(50);
    c.check(visibleCards(b).size() == 2 && last(b).collider.enabled && last(b).rigid.enabled,
            "undo restores the removed component and its card");
}

void testAddComponentMenu(Checker& c, QMainWindow& w, SceneBuilder& b, const QString& dir) {
    auto* menu = b.inspectorPanel()->findChild<QMenu*>("addComponentMenu");
    auto* button = b.inspectorPanel()->findChild<QPushButton*>("addComponent");
    if (!menu || !button) return c.check(false, "the «+ Добавить компонент» button and its menu exist");
    for (ComponentCard* card : b.inspectorPanel()->findChildren<ComponentCard*>()) card->setOpen(false); // the menu fits below
    for (QWidget* p = button->parentWidget(); p; p = p->parentWidget()) // scrolled into view, as a person would
        if (auto* scroll = qobject_cast<QScrollArea*>(p)) scroll->ensureWidgetVisible(button);
    pump(50);
    emit menu->aboutToShow(); // filled, so its height is known: it opens upwards, inside the window
    menu->popup(button->mapToGlobal(QPoint(0, -menu->sizeHint().height())));
    pump(250);
    QStringList items;
    for (QAction* a : menu->actions())
        if (!a->isSeparator()) items << a->text();
    std::printf("  «+ Добавить компонент» offers: %s\n", qPrintable(items.join(", ")));
    if (!dir.isEmpty()) windowWithPopup(w, menu).save(dir + "/add-component-menu.png");
    QAction* imu = nullptr;
    for (QAction* a : menu->actions())
        if (a->text().endsWith("IMU")) imu = a; // «Наклон и вращение — IMU»: what it answers, then its name
    menu->hide();
    for (ComponentCard* card : b.inspectorPanel()->findChildren<ComponentCard*>()) card->setOpen(true);
    c.check(!items.contains("Твёрдое тело") && !items.contains("Коллайдер") && imu, "the menu offers only what the object does not have");
    const uint32_t cube = last(b).id;
    const size_t sensors = b.graph().sensors.size();
    if (imu) imu->trigger();
    pump(50);
    const bool put = b.graph().sensors.size() == sensors + 1 && b.graph().sensors.back().kind == SensorKind::Imu &&
                     b.graph().sensors.back().parent == cube;
    c.check(put, "choosing «IMU» puts the sensor on the cube");
    b.undoAction()->trigger();
    c.check(b.graph().sensors.size() == sensors, "one undo takes the sensor away");
}

// The robot's visible skin can be smaller than its transparent physical proxy.
void testGrabShell(Checker& c) {
    SceneGraph g;
    Entity body;
    body.id = 1;
    body.rigid.enabled = true;
    body.size = Vector3(0.6_r);
    body.position = {0, 1, 0};
    body.opacity = 0;
    Entity cover;
    cover.id = 2;
    cover.parent = 1;
    cover.size = Vector3(0.1_r);
    Entity button = cover;
    button.id = 3;
    button.parent = 2;
    button.position = {0, 0, 0.15_r};
    g.entities = {body, cover, button};
    Simulation sim;
    sim.load(g);
    auto frame = std::make_shared<Frame>();
    sim.fill(*frame);
    Viewport view;
    view.setSnapshot(frame);
    const Ray ray{{0, 1, 2}, {0, 0, -1}};
    int held = -1;
    Vector3 hit;
    c.check(view.pickBody(ray, held, hit) && held == sim.robot()->bodyOf(1) && std::abs(hit.z - 0.2_r) < 1e-5_r,
            "a nested button pulls its invisible body at the visible surface");
    view.camera().lookAt({0, 1, 2}, {0, 1, 0});
    int pushes = 0, grabs = 0;
    QObject::connect(&view, &Viewport::impulseRequested, &view, [&](uint32_t id, Vector3 point, Vector3 impulse) {
        ++pushes;
        c.check(id == 1 && std::abs(point.z - 0.2_r) < 1e-5_r && std::abs(impulse.z + 0.3_r) < 1e-5_r,
                "the push addresses the owner and uses the surface point and cursor direction");
    });
    QObject::connect(&view, &Viewport::grabStarted, &view, [&](int, Vector3) { ++grabs; });
    const QPoint at(view.width() / 2, view.height() / 2);
    GrabTool tool;
    QMouseEvent down(QEvent::MouseButtonPress, at, at, Qt::LeftButton, Qt::LeftButton, Qt::ShiftModifier);
    tool.press(view, &down);
    tool.move(view, &down);
    c.check(pushes == 1 && grabs == 0, "Shift pushes once without starting a drag");
    view.setUnpickableBodies({1, 0, 0});
    c.check(!view.pickBody(ray, held, hit), "a visual child cannot pull a locked body");
    view.setUnpickableBodies({});
    Entity wall = cover;
    wall.id = 4;
    wall.parent = 0;
    wall.position = {0, 1, 0.5_r};
    wall.collider.enabled = true;
    g.entities.push_back(wall);
    sim.load(g);
    frame = std::make_shared<Frame>();
    sim.fill(*frame);
    view.setSnapshot(frame);
    c.check(!view.pickBody(ray, held, hit), "a static obstacle in front blocks the grab");
}

// A cube with a collider only hangs in the air as a fixed obstacle; a rigid ball dropped on it
// bounces off, and the cube does not move.
void testStaticCollider(Checker& c, SceneBuilder& b, Viewport* v) {
    b.newScene();
    b.createActions()[0]->trigger();
    const uint32_t cube = last(b).id;
    b.editEntity(cube, [](Entity& e) {
        e.size = Vector3(0.6f, 0.2f, 0.6f);
        e.position = Vector3(0.0f, 0.5f, 0.0f);
        e.collider.enabled = true;
    });
    b.createActions()[1]->trigger(); // Сфера
    const uint32_t ball = last(b).id;
    b.editEntity(ball, [](Entity& e) {
        e.size = Vector3(0.2f);
        e.position = Vector3(0.05f, 1.4f, 0.0f);
        e.rigid.enabled = true;
        e.rigid.restitution = 0.8f;
        e.collider.enabled = true;
    });
    b.play();
    float lowest = 1e9f, riseAfterLowest = 0.0f, cubeDrift = 0.0f;
    waitUntil([v] { return v->snapshot() && v->snapshot()->frame < 30; }, 10000); // this run's frames, not the last run's last one
    QElapsedTimer t;
    t.start();
    while (t.elapsed() < 20000 && (!v->snapshot() || v->snapshot()->frame < 120)) {
        pump(15);
        const auto& s = *v->snapshot();
        const int cb = b.bodyOfEntity(cube), bb = b.bodyOfEntity(ball);
        if (cb < 0 || bb < 0 || size_t(std::max(cb, bb)) >= s.bodies.size()) continue;
        cubeDrift = std::max(cubeDrift, length(s.bodies[size_t(cb)].pos - Vector3(0.0f, 0.5f, 0.0f)));
        const float y = s.bodies[size_t(bb)].pos.y;
        if (y < lowest) lowest = y, riseAfterLowest = 0.0f;
        riseAfterLowest = std::max(riseAfterLowest, y - lowest);
    }
    std::printf("  ball on a collider-only cube: lowest y = %.3f m (cube top 0.6 + radius 0.1), bounced up %.3f m; cube moved %.6f m\n",
                double(lowest), double(riseAfterLowest), double(cubeDrift));
    c.check(cubeDrift < 1e-5f && lowest > 0.66f && lowest < 1.0f, "a collider alone is a fixed obstacle: the ball stops on it, the cube stays");
    c.check(riseAfterLowest > 0.02f, "the ball bounces off the collider-only cube");
    b.stop();
    pump(200);
}

// The sphere's mesh: every vertex at the same distance from the centre (within 5 %).
bool looksLikeSphere(const TriMesh& m) {
    if (m.positions.empty()) return false;
    Vector3 centre(0.0f);
    for (const Vector3& p : m.positions) centre += p;
    centre = centre / float(m.positions.size());
    float lo = 1e9f, hi = 0.0f;
    for (const Vector3& p : m.positions) {
        lo = std::min(lo, length(p - centre));
        hi = std::max(hi, length(p - centre));
    }
    return hi > 0.0f && (hi - lo) / hi < 0.05f;
}

// A sphere with a rigid body and a capsule collider: the geometry stays a sphere, the green lines
// are a capsule, the simulated body collides as a capsule and is drawn as the sphere.
void testSphereCapsule(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    b.newScene();
    b.createActions()[1]->trigger(); // Сфера
    clickRole(w, RoleIcon::Rigid);
    clickRole(w, RoleIcon::Collider);
    clickColliderKind(b, ColliderKind::Capsule);
    v->setFocusBox(AABB(last(b).position - Vector3(0.6f, 0.9f, 0.6f), last(b).position + Vector3(0.6f, 0.2f, 0.6f)));
    v->frameScene(); // the ball and the floor it lands on
    pump(300);
    const Entity e = last(b);
    const std::vector<ShapeDesc> shapes = colliderShapes(e, entityLocalMesh(e, b.graph().baseDirectory));
    const bool capsule = shapes.size() == 1 && shapes[0].kind == ShapeDesc::Kind::Capsule;
    const size_t expected = capsule ? capsuleGuide(float(shapes[0].radius), float(shapes[0].halfHeight)).size() : 0;
    const size_t drawn = v->colliderGuides().size() / 4;
    std::printf("  sphere + Твёрдое + Капсула: shape %d, collider %d, guide points %zu (a capsule has %zu)\n", int(e.shape),
                shapes.empty() ? -1 : int(shapes[0].kind), drawn, expected);
    c.check(e.shape == ShapeKind::Sphere && e.collider.kind == ColliderKind::Capsule && expected > 0 && drawn == expected,
            "the capsule button: the geometry stays a sphere, the green wireframe is a capsule");
    // The user's case: a capsule taller than the ball (fit off, typed size) - a barrel around a sphere.
    b.editEntity(e.id, [](Entity& x) {
        x.collider.fitToGeometry = false;
        x.collider.size = Vector3(0.22f, 0.5f, 0.22f);
    });
    pump(300);
    c.check(last(b).shape == ShapeKind::Sphere && v->colliderGuides().size() / 4 == expected,
            "a typed capsule size changes the wireframe only: the geometry stays a sphere");
    if (!dir.isEmpty()) windowShot(w).save(dir + "/collider-sphere-capsule-edit.png");
    b.play();
    waitFrames(v, 40, 15000);
    const int body = b.bodyOfEntity(e.id);
    const auto& s = *v->snapshot();
    int drawnBody = -1;
    for (size_t i = 0; i < s.bodies.size(); ++i)
        if (s.bodies[i].object == e.id) drawnBody = int(i);
    const std::vector<ShapeDesc> typed = colliderShapes(last(b), entityLocalMesh(last(b), b.graph().baseDirectory));
    const bool ok = body >= 0 && drawnBody >= 0 && s.bodies[size_t(drawnBody)].body >= 0 && typed.size() == 1 &&
                    typed[0].kind == ShapeDesc::Kind::Capsule && s.bodies[size_t(drawnBody)].mesh &&
                    looksLikeSphere(*s.bodies[size_t(drawnBody)].mesh) && v->colliderGuides().size() / 4 == expected;
    c.check(ok && !v->colliderGuides().empty(), "play: the body collides as a capsule, is drawn as the sphere, the wireframe follows it");
    if (!dir.isEmpty()) windowShot(w).save(dir + "/collider-sphere-capsule-play.png");
    b.stop();
    pump(200);
}

// The collider mode with a hand (one draggable point per face): a cube, Твёрдое, a fitted box collider,
// «Править коллайдер в виде» - six points, one per face. The mouse drags the +X face's point 0.1 m out: the collider is
// 0.1 m longer along x and its centre 0.05 m along (the -X face stays), the cube itself stays where it stood, one undo
// step; undone, the collider is fitted again. Esc leaves the mode with the cube still selected. A sphere's card asks one
// diameter, and taking the fit off keeps the fitted one (it was reset to 0.2 m).
void testColliderMode(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    b.newScene();
    b.createActions()[0]->trigger(); // Куб
    clickRole(w, RoleIcon::Rigid);
    clickRole(w, RoleIcon::Collider);
    clickColliderKind(b, ColliderKind::Box);
    const Entity before = last(b);
    v->setFocusBox(AABB(before.position - Vector3(0.8f), before.position + Vector3(0.8f)));
    v->frameScene();
    pump(200);
    auto* edit = w.findChild<QPushButton*>("colliderEdit");
    if (!edit) return c.check(false, "the collider card has «Править коллайдер в виде»");
    edit->click();
    pump(100);
    const std::vector<ShapeHandle> points = v->shapeHandles();
    int plusX = -1;
    for (size_t i = 0; i < points.size(); ++i)
        if (!points[i].both && points[i].dimension == 0 && points[i].side == 1) plusX = int(i);
    if (points.size() != 6 || plusX < 0 || !b.colliderEditing())
        return c.check(false, "«Править коллайдер в виде» on a box collider: the mode on, six points");
    const ShapeHandle h = points[size_t(plusX)];
    const QPointF from = v->pixelOf(h.centre + h.axis * h.reach), to = v->pixelOf(h.centre + h.axis * (h.reach + 0.1f));
    const size_t steps = b.undoTaken();
    sendMouse(v, QEvent::MouseMove, from, Qt::NoButton, Qt::NoButton);
    sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
    for (int i = 1; i <= 12; ++i) sendMouse(v, QEvent::MouseMove, from + (to - from) * (i / 12.0), Qt::NoButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
    pump(60);
    const Entity after = last(b);
    const float longer = after.collider.size.x - before.size.x, centre = after.collider.offset.x;
    const bool oneStep = b.undoTaken() == steps + 1;
    std::printf("  the +X point dragged 0.1 m: the collider %.4f m longer, its centre %.4f m along, the cube %s, %zu undo step(s)\n",
                double(longer), double(centre), same(after.position, before.position) ? "unmoved" : "MOVED", b.undoTaken() - steps);
    if (!dir.isEmpty()) windowShot(w).save(dir + "/collider-mode-face.png");
    c.check(std::fabs(longer - 0.1f) < 2e-3f && std::fabs(centre - 0.05f) < 1e-3f && same(after.position, before.position) && oneStep &&
                !after.collider.fitToGeometry,
            "a face's point drags that face: the far face stays, the shape does not move, one undo step");
    b.undoAction()->trigger();
    pump(60);
    const bool back = last(b).collider.fitToGeometry && last(b).collider.kind == ColliderKind::Box && b.colliderEditing();
    trigger(w, "actionEscape");
    pump(60);
    const bool left = !b.colliderEditing() && v->shapeHandles().empty() && b.selectedId() == before.id;
    c.check(back && left, "one undo fits the collider again; Esc leaves the collider mode, the cube still selected");
    clickColliderKind(b, ColliderKind::Sphere);
    pump(60);
    QCheckBox* fit = nullptr;
    for (QCheckBox* box : b.inspectorPanel()->findChildren<QCheckBox*>())
        if (box->text() == "Подогнать под геометрию" && box->isVisibleTo(b.inspectorPanel())) fit = box;
    if (fit && fit->isChecked()) fit->click();
    pump(60);
    auto* diameter = b.inspectorPanel()->findChild<QDoubleSpinBox*>("colliderDiameter");
    const float expected = maxComp(before.size);
    const bool sphere = diameter && diameter->isVisibleTo(b.inspectorPanel()) && std::fabs(diameter->value() - expected) < 1e-3 &&
                        std::fabs(last(b).collider.size.x - expected) < 1e-4f && !last(b).collider.fitToGeometry;
    std::printf("  a sphere unfitted: the diameter field %s %.3f m (the fitted %.3f m)\n", diameter && diameter->isVisibleTo(b.inspectorPanel()) ? "shows" : "missing",
                diameter ? diameter->value() : 0.0, double(expected));
    c.check(sphere, "a sphere's card asks one diameter; the fit taken off keeps the fitted diameter");
}

// The cube of the coordinator's picture: rigid, with a capsule collider standing in it.
void cubeCapsuleShot(QMainWindow& w, SceneBuilder& b, const QString& dir) {
    b.newScene();
    b.createActions()[0]->trigger();
    b.editEntity(last(b).id, [](Entity& e) { e.size = Vector3(0.4f, 0.6f, 0.4f); });
    clickRole(w, RoleIcon::Rigid);
    clickRole(w, RoleIcon::Collider);
    clickColliderKind(b, ColliderKind::Capsule);
    b.frameSelected();
    pump(400);
    windowShot(w).save(dir + "/object-tab-cube-rigid-capsule.png");
}

// A body without a collider falls through the floor.
void testBodyWithoutContacts(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    b.newScene();
    int clicks = 0;
    b.createActions()[0]->trigger(), ++clicks;
    const float start = last(b).position.y;
    clickRole(w, RoleIcon::Rigid), clicks += 2; // open the menu and pick Dynamic
    if (auto* play = w.findChild<QAction*>("actionPlay")) play->trigger(), ++clicks;
    waitFrames(v, 90, 15000);
    float y = 1e9f;
    const int body = b.bodyOfEntity(last(b).id);
    if (body >= 0 && size_t(body) < v->snapshot()->bodies.size()) y = v->snapshot()->bodies[size_t(body)].pos.y;
    std::printf("  %d clicks: the cube went from y = %.2f m to y = %.3f m\n", clicks, double(start), double(y));
    c.check(clicks == 4 && y < -0.3f, "four clicks (Куб, Твёрдое, Динамическое, ▶): the cube falls through the floor");
    b.stop();
    pump(200);
}

// The very first start: the UR5e and the bubble that leads through «Запись», the arm by its keys and ■ Стоп, the
// Sequencer's playhead and what is next - each step by the hand that does it. The user's own "seen it" flag is put back
// afterwards.
void testFirstMinute(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& dir) {
    auto* mw = dynamic_cast<MainWindow*>(&w);
    if (!mw) return c.check(false, "the window is the editor's MainWindow");
    const QVariant seen = QSettings().value("hints/firstMinuteDone");
    mw->setForceFirstStart(true);
    mw->startBuilder(true);
    pump(800);
    const bool robot = !b.graph().controllers.empty() && b.graph().joints.size() >= 6;
    const QString first = mw->firstMinuteText();
    std::printf("  first start: %zu objects, %zu joints; the bubble says: %s\n", b.graph().entities.size(), b.graph().joints.size(), qPrintable(first));
    c.check(robot && first.contains("Запись"), "first start: the UR5e and a bubble pointing at «Запись»");
    if (!dir.isEmpty()) windowShot(w).save(dir + "/first-start.png");
    trigger(w, "actionRecord");
    waitFrames(v, 20, 15000);
    const QString second = mw->firstMinuteText();
    QWidget* to = QApplication::focusWidget() ? QApplication::focusWidget() : &w;
    QKeyEvent press(QEvent::KeyPress, Qt::Key_W, Qt::NoModifier, "w"), release(QEvent::KeyRelease, Qt::Key_W, Qt::NoModifier, "w");
    QCoreApplication::sendEvent(to, &press);
    pump(600);
    QCoreApplication::sendEvent(to, &release);
    pump(200);
    trigger(w, "actionStop");
    waitUntil([mw] { return mw->firstMinuteText().contains("бегунок"); }, 6000); // the take comes from the simulation's thread
    const QString third = mw->firstMinuteText();
    if (!dir.isEmpty()) windowShot(w).save(dir + "/first-start-take.png");
    auto* ruler = w.findChild<QWidget*>("sequencerTimeline");
    const ke::SequenceObject* take = activeSequence(b.graph());
    if (ruler && take) {
        const QPointF at(sequencer::axisOf(take, ruler->width()).x(double(take->length()) / 2), 11);
        QMouseEvent down(QEvent::MouseButtonPress, at, ruler->mapToGlobal(at), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
        QMouseEvent up(QEvent::MouseButtonRelease, at, ruler->mapToGlobal(at), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
        QCoreApplication::sendEvent(ruler, &down), QCoreApplication::sendEvent(ruler, &up);
    }
    pump(200);
    const QString fourth = mw->firstMinuteText();
    std::printf("  then: «%s…» / «%s…» / «%s…»\n", qPrintable(second.left(40)), qPrintable(third.left(40)), qPrintable(fourth.left(40)));
    c.check(second.contains("W S A D") && third.contains("бегунок") && fourth.contains("Приём ▾") &&
                QSettings().value("hints/firstMinuteDone").toBool(),
            "the bubble leads: the arm's keys and ■, the playhead over the take, what is next");
    if (auto* close = w.findChild<FirstStartHint*>()) emit close->closeClicked();
    pump(100);
    c.check(mw->firstMinuteText().isEmpty(), "✕ closes the bubble");
    // a new scene ends it: the bubble led through the UR5e and must not speak of an arm that is gone (a tester saw it stay)
    mw->startBuilder(true);
    pump(800);
    const bool again = !mw->firstMinuteText().isEmpty();
    dynamic_cast<MainWindow&>(w).operators()->runNow("scene_new", {});
    waitUntil([mw] { return mw->firstMinuteText().isEmpty(); }, 2000);
    c.check(again && mw->firstMinuteText().isEmpty(), "a new scene closes the UR5e's bubble: it speaks of the arm alone");
    mw->setForceFirstStart(false);
    if (seen.isValid()) QSettings().setValue("hints/firstMinuteDone", seen);
    else QSettings().remove("hints/firstMinuteDone");
}

// The card «Сочленение» of the UR5e's elbow (a servo hinge): its numbers in degrees and its drive's units; another
// drive picked starts from that drive's usual numbers and shows only its own fields; a target typed in degrees is
// radians in the scene; a limit ticked shows its two ends; each edit one undo step - a number typed right after an undo
// its own, not joined to the step before (it took the scene's opening with it).
void testJointCard(Checker& c, SceneBuilder& b, EditorOps& ops) {
    b.stop(); // the first minute ended playing
    pump(60);
    QString error;
    if (!b.openFile(MainWindow::scenesDir() + "/ur5e.kscene", error) || !findJoint(b.graph(), 7))
        return c.check(false, "examples/scenes/ur5e.kscene opens with its elbow");
    b.select(7);
    pump(60);
    ComponentCard* card = cardTitled(b, "Сочленение");
    const auto driveSpins = [card] { // the drive's numbers, without the axis' place, a rope's own and the freedom's spring
        QList<QDoubleSpinBox*> out;
        if (card)
            for (QDoubleSpinBox* s : card->findChildren<QDoubleSpinBox*>())
                if (!s->objectName().startsWith("jointAnchor") && !s->objectName().startsWith("tether") && !s->objectName().startsWith("jointSpring")) out << s;
        return out;
    };
    const QList<QDoubleSpinBox*> spins = driveSpins();
    QComboBox* drive = nullptr;
    if (card)
        for (QComboBox* x : card->findChildren<QComboBox*>())
            if (x->objectName() != "jointAxis") drive = x;
    auto* limit = card ? card->findChild<QCheckBox*>() : nullptr;
    const auto joint = [&b]() -> const JointObject& { return *findJoint(b.graph(), 7); };
    const auto shows = [card](QWidget* w) { return w && w->isVisibleTo(card); };
    // The spin boxes in the card's order: lower, upper, target, speed, stiffness, damping, force, voltage, winding, K.
    const bool shape = card && card->isVisibleTo(b.inspectorPanel()) && spins.size() == 10 && drive && limit;
    const bool servo = shape && drive->currentIndex() == 1 && spins[4]->value() == 8000 && spins[4]->suffix() == " Н·м/рад" &&
                       spins[2]->suffix() == " °" && shows(spins[2]) && shows(spins[4]) && !shows(spins[7]) && !shows(spins[0]);
    if (!shape) return c.check(false, "the joint's card shows its limit, its drive and ten numbers");
    drive->setCurrentIndex(3);
    pump(30);
    const QList<QDoubleSpinBox*> after = driveSpins();
    const JointDrive& dc = joint().dof[DofRx].drive;
    const bool motor = dc.enabled && dc.stiffness == 0 && std::fabs(dc.constant - 0.05_r) < 1e-6_r && shows(after[7]) && !shows(after[4]);
    b.undoAction()->trigger();
    pump(30);
    const bool undone = joint().dof[DofRx].drive.stiffness == 8000 && drive->currentIndex() == 1;
    driveSpins()[2]->setValue(30);
    pump(30);
    const Real target = joint().dof[DofRx].drive.target;
    // A person clicking the limit should leave the same executable edit a script would use.
    const auto waitForSet = [&](const QString& line, const QString& key = {}) {
        return waitUntil([&] {
            const QJsonArray entries = ops.runNow("journal_lines", {{"last", 1}}).value("lines").toArray();
            if (entries.isEmpty()) return false;
            const QJsonObject entry = entries.last().toObject(), args = entry.value("args").toObject();
            return entry.value("op") == "scene_set" && args.value("id").toInt() == 7 &&
                   args.value("line").toString() == line && args.value("key").toString() == key;
        }, 2000);
    };
    c.check(waitForSet("drive", "target"), "the target edit reaches the journal before the next click");
    limit->setChecked(true);
    pump(30);
    c.check(waitForSet("limit rx"), "ticking the elbow limit records scene_set on limit rx");
    const QList<QDoubleSpinBox*> limited = driveSpins();
    const bool ends = joint().dof[DofRx].motion == JointMotion::Limited && shows(limited[0]) && shows(limited[1]);
    b.undoAction()->trigger();
    pump(30);
    const bool unticked = joint().dof[DofRx].motion == JointMotion::Free && std::fabs(joint().dof[DofRx].drive.target - target) < 1e-6_r;
    b.undoAction()->trigger();
    pump(30);
    const bool back = unticked && findJoint(b.graph(), 7) && joint().dof[DofRx].drive.target == 0;
    limit->setChecked(true);
    c.check(waitForSet("limit rx"), "the second click is recorded independently after undo");
    limit->setChecked(false);
    c.check(waitForSet("free rx"), "unticking the elbow limit records scene_set on free rx");
    std::printf("  the elbow's card: a servo %s; a DC motor picked %s, undone %s; 30 deg typed: %.4f rad; a limit %s; two undos back %s\n",
                servo ? "yes" : "no", motor ? "yes" : "no", undone ? "yes" : "no", double(target), ends ? "shows its ends" : "no", back ? "yes" : "no");
    c.check(servo && motor && undone && std::fabs(target - 0.5236_r) < 1e-3_r && ends && back,
            "a joint's card edits its drive in degrees and its own units, a drive picked shows only its fields, each edit one undo");

    // Its place: the axis turned onto the world's Z, the anchor moved 10 cm along X - each one undo step.
    auto* axisBox = card->findChild<QComboBox*>("jointAxis");
    auto* anchorX = card->findChild<QDoubleSpinBox*>("jointAnchorX");
    Vector3 at0, axis0, at1, axis1, at2, axis2;
    jointWorldFrame(b.graph(), joint(), at0, axis0);
    if (axisBox) axisBox->setCurrentIndex(2);
    pump(30);
    jointWorldFrame(b.graph(), joint(), at1, axis1);
    if (anchorX) anchorX->setValue(anchorX->value() + 0.1);
    pump(30);
    jointWorldFrame(b.graph(), joint(), at2, axis2);
    b.undoAction()->trigger(), pump(30), b.undoAction()->trigger(), pump(30);
    Vector3 at3, axis3;
    jointWorldFrame(b.graph(), joint(), at3, axis3);
    const bool turned = std::fabs(std::fabs(axis1.z) - 1) < 1e-3f && length(at1 - at0) < 1e-4f;
    const bool moved = std::fabs(at2.x - at1.x - 0.1f) < 1e-3f && std::fabs(std::fabs(axis2.z) - 1) < 1e-3f;
    const bool restored = length(at3 - at0) < 1e-4f && length(axis3 - axis0) < 1e-3f;
    std::printf("  its place: the axis onto Z %s; the anchor 10 cm along X %s; two undos back %s\n", turned ? "yes" : "no", moved ? "yes" : "no",
                restored ? "yes" : "no");
    c.check(axisBox && anchorX && turned && moved && restored, "a joint's card turns its axis onto a world axis and moves its anchor, each one undo");

    // The gizmo on the joint, as on an object (Unity's anchor and axis): Rotate turns its axes - a quarter turn about the
    // vertical -, Move its point 5 cm up, the links where they stand; each one undo step; Esc mid-drag changes nothing.
    {
        b.select(7);
        pump(30);
        const auto frameB = [&](Vector3& p, Quaternion& q) {
            Vector3 pa;
            Quaternion qa;
            jointWorldFrames(b.graph(), joint(), pa, qa, p, q);
        };
        const auto linkAt = [&] { return findEntity(b.graph(), joint().a)->position; };
        const Vector3 link0 = linkAt();
        Vector3 p0, p1, p2, axisStart, axisTurned, axisMoved;
        Quaternion q0, q1;
        frameB(p0, q0);
        jointWorldFrame(b.graph(), joint(), p1, axisStart);
        const Quaternion quarter = turnOf(Vector3(0, 1, 0), 90.0f);
        GizmoPose pose;
        b.onGizmoStarted();
        pose.mode = GizmoMode::Rotate, pose.position = p0, pose.rotation = (quarter * q0).normalized();
        b.onGizmoMoved(pose);
        b.onGizmoFinished();
        pump(30);
        jointWorldFrame(b.graph(), joint(), p1, axisTurned);
        frameB(p1, q1);
        b.onGizmoStarted();
        pose.mode = GizmoMode::Translate, pose.position = p1 + Vector3(0, 0.05f, 0), pose.rotation = q1;
        b.onGizmoMoved(pose);
        b.onGizmoFinished();
        pump(30);
        jointWorldFrame(b.graph(), joint(), p2, axisMoved);
        const Vector3 linkAfter = linkAt();
        b.onGizmoStarted(); // Esc mid-drag: back as it was, no undo step
        pose.position = p2 + Vector3(1, 0, 0);
        b.onGizmoMoved(pose);
        b.onGizmoCancelled();
        Vector3 p3, axis3;
        jointWorldFrame(b.graph(), joint(), p3, axis3);
        const bool escaped = length(p3 - p2) < 1e-4f;
        b.undoAction()->trigger(), pump(30), b.undoAction()->trigger(), pump(30);
        Vector3 p4, axis4;
        jointWorldFrame(b.graph(), joint(), p4, axis4);
        const bool turned = length(axisTurned - quarter.rotate(axisStart)) < 1e-3f && length(p1 - p0) < 1e-4f;
        const bool lifted = std::fabs(p2.y - p1.y - 0.05f) < 1e-4f && length(axisMoved - axisTurned) < 1e-3f;
        const bool still = length(linkAfter - link0) < 1e-6f;
        const bool back = length(p4 - p0) < 1e-4f && length(axis4 - axisStart) < 1e-3f;
        std::printf("  the gizmo on the joint: turned %s, lifted %s, links still %s, Esc %s, two undos back %s\n", turned ? "yes" : "no", lifted ? "yes" : "no",
                    still ? "yes" : "no", escaped ? "yes" : "no", back ? "yes" : "no");
        c.check(turned && lifted && still && escaped && back, "the gizmo on a joint turns its axes and moves its point, the links where they stand, each one undo, Esc puts it back");
    }

    // Its own spring: «Пружина» ticked shows its three numbers and writes the line spring; a stiffness typed is the scene's;
    // the spring is no drive - the servo stays; one undo each.
    auto* spring = card->findChild<QCheckBox*>("jointSpring");
    const auto field = [card](const char* name) { return card->findChild<QDoubleSpinBox*>(name); };
    const bool hidden = spring && !spring->isChecked() && !shows(field("jointSpringStiffness"));
    if (spring) spring->setChecked(true);
    pump(30);
    const bool three = shows(field("jointSpringStiffness")) && shows(field("jointSpringDamping")) && shows(field("jointSpringRest"));
    if (field("jointSpringStiffness")) field("jointSpringStiffness")->setValue(1234);
    pump(30);
    const JointFreedom& elbow = joint().dof[DofRx];
    const bool written = elbow.spring.stiffness == 1234 && elbow.drive.enabled && elbow.drive.stiffness > 0;
    b.undoAction()->trigger(), pump(30), b.undoAction()->trigger(), pump(30);
    const bool gone = !joint().dof[DofRx].spring.on() && spring && !spring->isChecked();
    std::printf("  its spring: hidden at first %s, three numbers %s, 1234 written beside the servo %s, two undos back %s\n", hidden ? "yes" : "no",
                three ? "yes" : "no", written ? "yes" : "no", gone ? "yes" : "no");
    c.check(hidden && three && written && gone, "«Пружина» on a joint's card shows its three numbers, writes them beside the drive, each one undo");
}

// The card «Датчик»: an encoder put on the UR5e's shoulder (on its joint: nothing to pick it «относительно») shows
// its lines, its axis and its count-zero reference, its resolution from its lines; an IMU on a cube its datasheet's
// noise and the seed of it. Each edit is the sensor's line in the scene; a tick undone comes back.
// A joint is drawn as the tie it is: from each of its two bodies a line to its pin at the joint's place; one that holds
// its body to the world has the ground under its pin and no second line; while the scene plays the tie goes with the
// body and the pin of a joint to the world stays.
void testJointTies(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    if (!ops) return c.check(false, "the window has its operations");
    b.stop();
    b.newScene();
    const auto add = [&](const char* shape, double x, double y) {
        return ops->runNow("scene_add", {{"shape", shape}, {"position", QJsonArray{x, y, 0.0}}, {"size", QJsonArray{0.2, 0.2, 0.2}}, {"role", "rigid"}}).value("id").toInt();
    };
    const int lower = add("box", -0.6, 0.11), upper = add("box", -0.1, 0.5), weight = add("sphere", 1.5, 0.9);
    const uint32_t hinge = uint32_t(ops->runNow("assembly_joint", {{"a", upper}, {"b", lower}, {"type", "hinge"}, {"anchor", QJsonArray{-0.35, 0.3, 0.0}},
                                                                    {"axis", QJsonArray{0, 0, 1}}}).value("id").toInt());
    const uint32_t hung = uint32_t(ops->runNow("assembly_joint", {{"a", weight}, {"b", 0}, {"type", "hinge"}, {"anchor", QJsonArray{1.0, 1.5, 0.0}},
                                                                   {"axis", QJsonArray{0, 0, 1}}}).value("id").toInt());
    const int aside = add("box", 0.6, 0.3); // a hinge whose axis runs past its bodies, as the UR5e's elbow does
    const uint32_t elbow = uint32_t(ops->runNow("assembly_joint", {{"a", aside}, {"b", upper}, {"type", "hinge"}, {"anchor", QJsonArray{0.3, 0.8, 0.0}},
                                                                    {"axis", QJsonArray{1, 0, 0}}}).value("id").toInt());
    v->setFocusBox(AABB(Vector3(-1.5f, -0.2f, -1.5f), Vector3(2.2f, 2.0f, 1.5f)));
    v->frameScene();
    b.select(0);
    pump(200);
    const auto tieOf = [&](uint32_t id) {
        for (const Viewport::JointTie& t : v->jointTies())
            if (t.id == id) return t;
        return Viewport::JointTie{0, {}, {}, {}, false, {}, {}};
    };
    const auto near = [](const QPointF& a, const QPointF& b) { return std::hypot(a.x() - b.x(), a.y() - b.y()) < 1.5; };
    const Viewport::JointTie two = tieOf(hinge), one = tieOf(hung);
    const bool both = hinge && two.id == hinge && !two.grounded && near(two.pin, v->pixelOf(Vector3(-0.35f, 0.3f, 0))) &&
                      near(two.a, v->pixelOf(Vector3(-0.1f, 0.5f, 0))) && near(two.b, v->pixelOf(Vector3(-0.6f, 0.11f, 0)));
    const bool ground = hung && one.id == hung && one.grounded && near(one.pin, v->pixelOf(Vector3(1.0f, 1.5f, 0))) && near(one.a, v->pixelOf(Vector3(1.5f, 0.9f, 0)));
    c.check(v->jointTies().size() == 3 && both && ground && near(two.bendA, two.pin) && near(two.bendB, two.pin),
            "a joint is drawn as a tie: a line from each of its two bodies to its pin; one to the world has the ground at its pin");
    const Viewport::JointTie bent = tieOf(elbow);
    c.check(elbow && bent.id == elbow && near(bent.pin, v->pixelOf(Vector3(0.3f, 0.8f, 0))) && near(bent.bendA, v->pixelOf(Vector3(0.6f, 0.8f, 0))) &&
                near(bent.bendB, v->pixelOf(Vector3(-0.1f, 0.8f, 0))),
            "a hinge's tie meets its axis square and runs along it to the pin: not through the air when the axis runs past the body");
    QTemporaryDir shots; // a frame as a camera would film it: none of the editor's marks in it
    const QString marked = shots.path() + "/marked.png", bare = shots.path() + "/bare.png";
    ops->runNow("view_screenshot", {{"file", marked}});
    ops->runNow("view_screenshot", {{"file", bare}, {"marks", false}});
    const QColor with = QImage(marked).pixelColor(two.pin.toPoint()), without = QImage(bare).pixelColor(two.pin.toPoint());
    pump(100);
    c.check(std::abs(with.red() - without.red()) + std::abs(with.green() - without.green()) + std::abs(with.blue() - without.blue()) > 60 && tieOf(hinge).id == hinge,
            "a frame asked without the editor's marks has no joint's pin in it, and the view itself keeps them");
    b.play();
    const bool swung = waitUntil([&] { return tieOf(hung).id == hung && std::hypot(tieOf(hung).a.x() - one.a.x(), tieOf(hung).a.y() - one.a.y()) > 25; }, 6000);
    const Viewport::JointTie later = tieOf(hung);
    std::printf("  the hung weight's tie in play: its body's end went %.0f px, its pin %.1f px\n", std::hypot(later.a.x() - one.a.x(), later.a.y() - one.a.y()),
                std::hypot(later.pin.x() - one.pin.x(), later.pin.y() - one.pin.y()));
    c.check(swung && near(later.pin, one.pin), "while the scene plays a tie goes with its body, and the pin of a joint to the world stays");
    b.stop();
    pump(150);
}

void testSensorCard(Checker& c, SceneBuilder& b) {
    QWidget* panel = b.inspectorPanel();
    const auto field = [panel](const char* name) { return panel->findChild<QWidget*>(name); };
    const auto shows = [&](const char* name) { return field(name) && field(name)->isVisibleTo(panel); };
    const auto number = [&](const char* name, double v) {
        if (auto* d = qobject_cast<QDoubleSpinBox*>(field(name))) d->setValue(v), emit d->editingFinished();
        pump(30);
    };
    const auto tick = [&](const char* name, bool on) { if (auto* box = qobject_cast<QCheckBox*>(field(name))) box->setChecked(on); pump(30); };
    const auto says = [panel](const QString& text) {
        for (QLabel* l : panel->findChildren<QLabel*>()) if (l->isVisibleTo(panel) && l->text().contains(text)) return true;
        return false;
    };
    const auto sensor = [&b]() -> const SensorObject* {
        for (const SensorObject& s : b.graph().sensors) if (s.id == b.selectedId()) return &s;
        return nullptr;
    };
    const auto put = [&b](uint32_t on, SensorKind kind) {
        b.select(on);
        b.updateSensorActions();
        b.sensorActions()[size_t(kind)]->trigger();
        pump(60);
    };
    put(4, SensorKind::Encoder);
    const bool encoder = sensor() && sensor()->kind == SensorKind::Encoder && shows("sensorLines") && shows("sensorDof") && !shows("sensorAgainst") &&
                         !shows("sensorNoise") && shows("encoderReferenced");
    number("sensorLines", 1000);
    const bool lines = sensor() && sensor()->lines == 1000 && says("4000 отсчётов/оборот");
    tick("encoderReferenced", true);
    number("encoderReference", 0.5);
    const bool zero = sensor() && sensor()->hasEncoderReference && std::fabs(sensor()->encoderReference - 0.5_r) < 1e-6_r;
    put(23, SensorKind::Imu);
    const bool imu = sensor() && sensor()->kind == SensorKind::Imu && shows("sensorNoise") && shows("sensorSeed") && !shows("sensorLines") &&
                     qobject_cast<QCheckBox*>(field("sensorNoise"))->text() == "Шум и смещения по паспорту";
    // Its datasheet: the table's first model, its numbers in the card; one typed over them is the sensor's, the model said changed.
    auto* model = qobject_cast<QComboBox*>(field("sensorModel"));
    const std::vector<const SensorModel*> imus = sensorCatalog().models(SensorKind::Imu);
    const bool sheet = sensor() && !imus.empty() && sensor()->model == imus.front()->name && shows("sensorModel") && shows("spec_gyro_noise_dps_rthz") &&
                       !shows("spec_min_m") && model && model->currentText() == QString::fromStdString(imus.front()->name);
    number("spec_rate_hz", 200);
    const bool typed = sensor() && specValue(*sensor(), "rate_hz") == 200 && model && model->currentText().contains("изменены");
    tick("sensorNoise", false);
    const bool quiet = sensor() && !sensor()->noise;
    b.undoAction()->trigger();
    pump(30);
    const bool noisy = sensor() && sensor()->noise;
    number("sensorSeed", 7);
    const bool seed = sensor() && sensor()->seed == 7;
    b.play(); // the running world reads it: the robot's reading and the probe's truth beside it
    const bool live = waitUntil([&] { return says("м/с²") && says("истина"); }, 5000);
    b.stop();
    pump(60);
    // A lidar from the menu: its pattern's fields in its card, a ring of 8 typed; playing, the card reads its 8 rays.
    b.select(23);
    b.updateSensorActions();
    QAction* lidarAct = nullptr;
    for (QAction* a : b.sensorActions())
        if (a->data().toInt() == int(SensorKind::Lidar)) lidarAct = a;
    if (lidarAct) lidarAct->trigger();
    pump(60);
    const bool lidar = lidarAct && sensor() && sensor()->kind == SensorKind::Lidar && shows("spec_rays_h") && shows("spec_fov_v_deg") && !shows("spec_beam_deg");
    number("spec_rays_h", 8);
    const bool ring = sensor() && specValue(*sensor(), "rays_h") == 8;
    b.play();
    const bool scans = waitUntil([&] { return says("лучей 8"); }, 5000);
    b.stop();
    pump(60);
    c.check(lidar && ring && scans, "a lidar from the sensor menu: its pattern's fields in the card, 8 rays typed, playing it reads 8 rays");
    std::printf("  the sensor card: an encoder %s, 1000 lines %s, its zero at 0.5 %s; an IMU %s, its model's datasheet %s, 200 Hz typed over it %s; "
                "quiet %s, undone %s, seed 7 %s; playing, it reads %s\n", encoder ? "yes" : "no", lines ? "yes" : "no", zero ? "yes" : "no", imu ? "yes" : "no",
                sheet ? "yes" : "no", typed ? "yes" : "no", quiet ? "yes" : "no", noisy ? "yes" : "no", seed ? "yes" : "no", live ? "yes" : "no");
    c.check(encoder && lines && zero && imu && quiet && noisy && seed, "a sensor's card shows its kind's fields and writes each edit into its line");
    c.check(sheet && typed, "an IMU's card: its model's datasheet from the table, a number typed over it the sensor's, the model said changed");
    c.check(live, "the scene playing, the IMU's card shows what the robot reads and the truth beside it");
}

// The cards «Батарея» and «Драйвер мотора»: the UR5e's elbow made a DC motor and fed (assembly_power: a driver and a
// 3S pack); the pack's cells and charge typed, the driver's duty slid, its stop and its pack picked - each into the
// scene, a pick undone comes back. Playing, the cards read the pack's voltage, current and charge and the motor's
// voltage; the duty slid while it plays goes to the running world - no restart.
void testPowerCards(Checker& c, QMainWindow& w, SceneBuilder& b) {
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    const auto driverIn = [](const SceneGraph& g, uint32_t id) -> const DriverObject* {
        for (const DriverObject& d : g.drivers) if (d.id == id) return &d;
        return nullptr;
    };
    const auto batteryIn = [](const SceneGraph& g, uint32_t id) -> const BatteryObject* {
        for (const BatteryObject& p : g.batteries) if (p.id == id) return &p;
        return nullptr;
    };
    ops->runNow("assembly_drive", {{"joint", 9}, {"kind", "dcmotor"}, {"voltage", 12}, {"resistance", 1}, {"constant", 0.05}});
    const QJsonObject power = ops->runNow("assembly_power", {{"joint", 9}});
    const uint32_t driver = uint32_t(power.value("id").toInt());
    const DriverObject* d = driverIn(b.graph(), driver);
    if (!d) return c.check(false, "assembly_power feeds the elbow's DC motor through a driver");
    const uint32_t pack = d->battery;
    QWidget* panel = b.inspectorPanel();
    const auto field = [panel](const char* name) { return panel->findChild<QWidget*>(name); };
    const auto number = [&](const char* name, double v) {
        if (auto* d = qobject_cast<QDoubleSpinBox*>(field(name))) d->setValue(v);
        else if (auto* s = qobject_cast<QSlider*>(field(name))) s->setValue(int(v));
        pump(30);
    };
    const auto pick = [&](const char* name, int index) { if (auto* box = qobject_cast<QComboBox*>(field(name))) box->setCurrentIndex(index); pump(30); };
    b.select(pack);
    pump(30);
    number("batterySeries", 4);
    number("batteryCharge", 50);
    const BatteryObject* battery = batteryIn(b.graph(), pack);
    const bool cells = battery && battery->series == 4 && std::fabs(battery->soc - 0.5_r) < 1e-6_r;
    b.select(driver);
    pump(30);
    number("driverDuty", 50);
    pick("driverStop", 1);
    const bool duty = driverIn(b.graph(), driver) && std::fabs(driverIn(b.graph(), driver)->duty - 0.5_r) < 1e-6_r && driverIn(b.graph(), driver)->brake;
    pick("driverBattery", 0);
    const bool unfed = driverIn(b.graph(), driver) && driverIn(b.graph(), driver)->battery == 0;
    b.undoAction()->trigger();
    pump(30);
    const bool fed = driverIn(b.graph(), driver) && driverIn(b.graph(), driver)->battery == pack;
    const auto cardSays = [panel](const char* card, const char* text) {
        if (auto* box = panel->findChild<QWidget*>(card))
            for (QLabel* l : box->findChildren<QLabel*>())
                if (l->text().contains(text)) return true;
        return false;
    };
    b.play();
    b.select(pack);
    const bool packLive = waitUntil([&] { return cardSays("batteryCard", " В · ток") && cardSays("batteryCard", "заряд"); }, 5000);
    b.select(driver);
    const bool motorLive = waitUntil([&] { return cardSays("driverCard", "на моторе"); }, 5000);
    number("driverDuty", 100);
    pump(300);
    const bool kept = !b.editing() && motorLive;
    b.stop();
    pump(60);
    std::printf("  the power cards: 4S at 50 %% %s; the driver at 50 %% braking %s, unfed %s, its pack back on undo %s; playing - the pack "
                "reads %s, the motor %s, the duty slid with no restart %s\n", cells ? "yes" : "no", duty ? "yes" : "no", unfed ? "yes" : "no",
                fed ? "yes" : "no", packLive ? "yes" : "no", motorLive ? "yes" : "no", kept ? "yes" : "no");
    c.check(cells && duty && unfed && fed, "a battery's and a driver's cards write their numbers, slider and picks into the scene");
    c.check(packLive && motorLive && kept, "playing, the power cards read the pack and the motor; a duty slid goes to the running world");
}

} // namespace

// «Приём → Энкодер» with a joint selected puts it on that joint; with nothing it can go on, the item is off and says why - a tester's
// press on a selected joint once answered nothing and made nothing.
void testSensorOnJoint(Checker& c, QMainWindow& w, SceneBuilder& b) {
    b.newScene();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    const QJsonObject made = ops->runNow("scene_batch", {{"ops", QJsonArray{
        QJsonObject{{"as", "a"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0, 0.1, 0}}, {"fixed", true}}}},
        QJsonObject{{"as", "b"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0, 0.4, 0}}, {"role", "rigid"}}}},
        QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"a", "$b"}, {"b", "$a"}, {"type", "hinge"}, {"anchor", QJsonArray{0, 0.25, 0}}, {"axis", QJsonArray{0, 0, 1}}}}}}}});
    const uint32_t joint = uint32_t(made.value("results").toArray().at(2).toObject().value("id").toInt());
    b.select(joint);
    pump(30);
    trigger(w, "addSensor0");
    pump(30);
    bool onIt = false;
    for (const ke::SensorObject& s : b.graph().sensors) onIt = onIt || (s.kind == ke::SensorKind::Encoder && s.parent == joint);
    b.select(0);
    pump(30);
    const QAction* encoder = w.findChild<QAction*>("addSensor0");
    const bool closed = encoder && !encoder->isEnabled() && encoder->toolTip().contains("Выберите"); // without its menu opened
    std::printf("  encoder on a selected joint: joint %u, on it %s; with nothing selected the item off: %s\n", joint, onIt ? "yes" : "no", closed ? "yes" : "no");
    c.check(joint && onIt && closed, "an encoder from the bar goes on the selected joint; with nothing selected the item is off and says why");
}

// A lidar's drawings (SensorObject::hits, rays; Isaac Sim's drawPoints, drawLines): a ring by a wall, the view's marks off -
// its dots and rays are drawn all the same; «Лучи» unticked in its card leaves the dots, «Точки попаданий» unticked the
// rest - while it plays, no restart; its line keeps the words of the drawings turned off only.
void testLidarDrawings(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v) {
    b.newScene();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    const QJsonObject made = ops->runNow("scene_batch", {{"ops", QJsonArray{
        QJsonObject{{"as", "post"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0, 0.3, 0}}, {"size", QJsonArray{0.2, 0.6, 0.2}}, {"fixed", true}}}},
        QJsonObject{{"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{1.2, 0.5, 0}}, {"size", QJsonArray{0.2, 1, 3}}, {"fixed", true}}}},
        QJsonObject{{"as", "ring"}, {"op", "assembly_sensor"}, {"args", QJsonObject{{"target", "$post"}, {"kind", "lidar"}, {"face", "+y"}, {"spec", QJsonObject{{"rays_h", 36}}}}}},
        // laid flat, its z up (on the top face it stands as a fan into the floor, which the view does not draw)
        QJsonObject{{"op", "scene_set"}, {"args", QJsonObject{{"id", "$ring"}, {"line", "pose"}, {"key", "rotation"}, {"values", QJsonArray{-90, 0, 0}}}}},
        QJsonObject{{"as", "sonar"}, {"op", "assembly_sensor"}, {"args", QJsonObject{{"target", "$post"}, {"kind", "sonar"}, {"face", "+x"}}}}}}});
    const uint32_t sonar = uint32_t(made.value("results").toArray().at(4).toObject().value("id").toInt());
    const uint32_t ring = uint32_t(made.value("results").toArray().at(2).toObject().value("id").toInt());
    QWidget* panel = b.inspectorPanel();
    const auto tick = [&](const char* name, bool on) { if (auto* box = panel->findChild<QCheckBox*>(name)) box->setChecked(on); pump(30); };
    const auto drawn = [v](bool rays, bool hits) { // a frame painted, what it drew of the lidar
        return waitUntil([&] { v->grabFramebuffer(); return (v->signalRaysDrawn() > 0) == rays && (v->signalHitsDrawn() > 0) == hits; }, 3000);
    };
    v->setMarksVisible(false);
    b.play();
    const bool both = drawn(true, true); // the marks off: the robot's sight stays
    b.select(ring);
    pump(30);
    const bool cards = panel->findChild<QCheckBox*>("sensorHits") && panel->findChild<QCheckBox*>("sensorRays");
    tick("sensorRays", false);
    const bool dots = drawn(false, true) && b.editing() == false;
    tick("sensorHits", false);
    const bool none = drawn(false, false);
    const bool kept = b.graph().save().find("hits 0 rays 0") != std::string::npos; // before Stop: it takes the play's edits back
    // The sonar's beam to the wall: drawn with the marks off; the gate shut, no sensor draws; open, its card's «Луч и эхо» off - gone.
    const auto beams = [v](bool on) { return waitUntil([&] { v->grabFramebuffer(); return (v->signalBeamsDrawn() > 0) == on; }, 3000); };
    const bool beam = beams(true);
    ops->runNow("view_show", {{"signals", false}});
    const bool gate = beams(false) && !w.findChild<QAction*>("toolSignals")->isChecked();
    const auto debug = ops->runNow("view_debug", {{"colliders", true}, {"contacts", true}, {"sensors", true}, {"stride", 2}});
    const bool shot = debug["ok"].toBool() && drawn(true, true) && beams(true) && !v->colliderGuides().empty()
        && !v->marksVisible() && !v->signalsShown() && v->debugLayers().contacts;
    const auto bad = ops->runNow("view_debug", {{"sensors", false}, {"stride", 0}});
    const auto current = ops->runNow("view_debug", {});
    ops->runNow("view_debug", {{"colliders", false}, {"contacts", false}, {"sensors", false}, {"stride", 1}});
    c.check(shot && !bad["ok"].toBool() && current["sensors"].toBool() && current["stride"].toInt() == 2 &&
            drawn(false, false) && beams(false) && !v->debugLayers().colliders && !v->debugLayers().contacts &&
            b.graph().save().find("hits 0 rays 0") != std::string::npos,
            "view_debug adds shot layers without changing the sensor settings, the marks or the signal gate; invalid stride is atomic");
    ops->runNow("view_show", {{"signals", true}});
    b.select(sonar);
    pump(30);
    tick("sensorBeam", false);
    const bool beamOff = beams(false);
    b.stop();
    pump(60);
    v->setMarksVisible(true);
    std::printf("  a lidar's drawings: marks off - rays and dots %s; its card's switches %s; rays off - dots alone %s; dots off - nothing %s; "
                "the scene's text has them off %s; a sonar's beam %s, the gate shut - none %s, its card's switch off - gone %s\n", both ? "yes" : "no",
                cards ? "yes" : "no", dots ? "yes" : "no", none ? "yes" : "no", kept ? "yes" : "no", beam ? "yes" : "no", gate ? "yes" : "no", beamOff ? "yes" : "no");
    c.check(sonar && beam && gate && beamOff, "the gate «Сигналы датчиков» shut, no sensor draws what it senses; open, a sonar's beam goes with its card's switch");
    c.check(ring && both && cards && dots && none && kept, "a lidar's hit points and rays: drawn with the marks off, each turned off in its card while it plays, its line says so");
}

// The bar's role lists (constitution, articles 17-19) put what their names say: «Действие → Мотор вращения» a geared DC motor
// on the hinge the selected arm hangs on, «Линейный мотор» nothing there (a hinge is no slider: the item says why),
// «Драйвер с батареей» its driver and a pack; «Композиция → Сустав с серво» a joint and its servo on a second arm in one
// undo step - one Ctrl+Z takes both away.
void testRoleLists(Checker& c, QMainWindow& w, SceneBuilder& b) {
    b.newScene();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    const QJsonObject made = ops->runNow("scene_batch", {{"ops", QJsonArray{
        QJsonObject{{"as", "post"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0, 0.5, 0}}, {"size", QJsonArray{0.1, 1, 0.1}}, {"fixed", true}}}},
        QJsonObject{{"as", "arm"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0.2, 1.05, 0}}, {"size", QJsonArray{0.4, 0.04, 0.04}}, {"role", "rigid"}}}},
        QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"a", "$arm"}, {"b", "$post"}, {"type", "hinge"}, {"anchor", QJsonArray{0, 1.05, 0}}, {"axis", QJsonArray{0, 0, 1}}}}},
        QJsonObject{{"as", "free"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0, 0.3, 0.6}}, {"size", QJsonArray{0.2, 0.2, 0.2}}, {"role", "rigid"}}}}}}});
    const QJsonArray r = made.value("results").toArray();
    const uint32_t arm = uint32_t(r.at(1).toObject().value("id").toInt()), joint = uint32_t(r.at(2).toObject().value("id").toInt()),
                   free = uint32_t(r.at(3).toObject().value("id").toInt());
    const auto drive = [&] { return ke::findJoint(b.graph(), joint)->dof[ke::DofRx].drive; };
    b.select(arm);
    pump(30);
    trigger(w, "addEmission");
    pump(30);
    const auto lit = [&] { return ke::findEntity(b.graph(), arm)->emission; };
    auto* intensity = b.inspectorPanel()->findChild<QDoubleSpinBox*>("emissionIntensity");
    auto* remove = b.inspectorPanel()->findChild<QPushButton*>("removeEmission");
    c.check(lit().enabled && intensity && remove, "Act adds an emitting surface and opens its controls");
    if (intensity) intensity->setValue(0);
    c.check(lit().enabled && lit().intensity == 0, "zero keeps the emitter");
    if (remove) remove->click();
    c.check(!lit().enabled, "remove emission from the inspector");
    trigger(w, "addMotorLinear");
    pump(30);
    const bool refused = !(drive().constant > 0);
    trigger(w, "addMotorTurn");
    pump(30);
    const bool motor = drive().constant > 0 && drive().ratio == 30;
    trigger(w, "addDriver");
    pump(30);
    const bool fed = b.graph().drivers.size() == 1 && b.graph().drivers[0].joint == joint && b.graph().batteries.size() == 1;
    const size_t joints = b.graph().joints.size();
    b.select(free);
    pump(30);
    trigger(w, "addServoJoint");
    pump(30);
    const bool servo = b.graph().joints.size() == joints + 1 && b.graph().joints.back().a == free && b.graph().joints.back().dof[ke::DofRx].drive.stiffness > 0;
    trigger(w, "actionUndo");
    pump(30);
    const bool oneStep = b.graph().joints.size() == joints;
    // the servo of parts on a fresh hinge: motor, driver with its pack, encoder and the driver's loop on that encoder - one step
    const QJsonObject hinge = ops->runNow("assembly_joint", {{"a", int(free)}, {"b", 0}, {"type", "hinge"}, {"anchor", QJsonArray{0, 0.2, 0.6}}, {"axis", QJsonArray{0, 1, 0}}});
    const uint32_t servoJoint = uint32_t(hinge.value("id").toInt());
    b.select(free);
    pump(30);
    const size_t drivers = b.graph().drivers.size(), sensors = b.graph().sensors.size();
    trigger(w, "addServoOfParts");
    pump(30);
    const ke::DriverObject* looped = nullptr;
    for (const ke::DriverObject& d : b.graph().drivers)
        if (d.joint == servoJoint && d.loopSensor) looped = &d;
    const bool servoOfParts = looped && b.graph().drivers.size() == drivers + 1 && b.graph().sensors.size() == sensors + 1 &&
                              ke::findJoint(b.graph(), servoJoint)->dof[ke::DofRx].drive.ratio == 30 && looped->kp > 0;
    trigger(w, "actionUndo");
    pump(30);
    const bool servoUndone = b.graph().drivers.size() == drivers && b.graph().sensors.size() == sensors;
    std::printf("  role lists: linear on a hinge refused %s, geared motor %s, driver and pack %s, servo joint %s, one undo %s; servo of parts %s, undone %s\n",
                refused ? "yes" : "no", motor ? "yes" : "no", fed ? "yes" : "no", servo ? "yes" : "no", oneStep ? "yes" : "no", servoOfParts ? "yes" : "no",
                servoUndone ? "yes" : "no");
    c.check(refused && motor && fed && servo && oneStep, "«Действие» puts a geared motor and its driver on the selected joint, refuses a linear one on a hinge; "
                                                          "«Композиция» a servo joint in one undo step");
    c.check(servoOfParts && servoUndone, "«Композиция → Серво: мотор + энкодер + PID» puts a geared motor, its driver, an encoder and the driver's loop on it; one undo takes all");
}

// A DC motor at 0 V with no driver says in its joint's card that it stands still, with «Питание от батареи» there; the
// click powers it (a driver and a battery) and the words go - a tester found the power only in a body's component menu.
void testMotorPower(Checker& c, QMainWindow& w, SceneBuilder& b) {
    b.newScene();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    const QJsonObject made = ops->runNow("scene_batch", {{"ops", QJsonArray{
        QJsonObject{{"as", "a"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "box"}, {"position", QJsonArray{0, 0.1, 0}}, {"fixed", true}}}},
        QJsonObject{{"as", "b"}, {"op", "scene_add"}, {"args", QJsonObject{{"shape", "cylinder"}, {"position", QJsonArray{0, 0.4, 0}}, {"role", "rigid"}}}},
        QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"a", "$b"}, {"b", "$a"}, {"type", "hinge"}, {"anchor", QJsonArray{0, 0.25, 0}}, {"axis", QJsonArray{0, 1, 0}}}}}}}});
    const uint32_t joint = uint32_t(made.value("results").toArray().at(2).toObject().value("id").toInt());
    QString text = ops->runNow("scene_get", {{"id", int(joint)}}).value("text").toString();
    text.replace("  free rx\n", "  free rx\n  dcmotor rx voltage 0 resistance 1 constant 0.3\n"); // a DC motor of no volts of its own
    ops->runNow("scene_put", {{"block", text}});
    b.select(joint);
    pump(60);
    auto* banner = w.findChild<InlineBanner*>("jointPower");
    const bool said = banner && banner->isVisibleTo(b.inspectorPanel()) && banner->message().contains("без питания");
    auto* power = banner ? banner->findChild<QPushButton*>() : nullptr;
    if (power) power->click();
    pump(60);
    b.select(joint);
    pump(60);
    const bool driven = std::any_of(b.graph().drivers.begin(), b.graph().drivers.end(), [&](const ke::DriverObject& d) { return d.joint == joint; });
    std::printf("  a DC motor at 0 V, no driver: said %s; «Питание от батареи» made a driver %s; words now «%s»\n", said ? "yes" : "no", driven ? "yes" : "no",
                banner ? qPrintable(banner->message()) : "-");
    c.check(said && driven && banner && banner->message().isEmpty(), "a DC motor with no power says so in its joint's card; «Питание от батареи» there powers it and the words go");
}

// «Найти по имени…» over the scene tree keeps the rows whose name has the words and their parents; cleared, all again.
void testSceneFilter(Checker& c, QMainWindow& w, SceneBuilder& b) {
    b.newScene();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    for (const char* name : {"Шасси", "Ступица 1", "Ступица 2", "Колесо 1"})
        ops->runNow("scene_add", {{"shape", "box"}, {"name", name}});
    pump(30);
    auto* filter = w.findChild<QLineEdit*>("sceneFilter");
    auto* tree = w.findChild<QTreeWidget*>("sceneList");
    const auto shown = [&] {
        QStringList names;
        for (QTreeWidgetItemIterator it(tree); *it; ++it)
            if (!(*it)->isHidden()) names << (*it)->text(0);
        return names;
    };
    if (!filter || !tree) return c.check(false, "the scene tree has «Найти по имени…»");
    filter->setText("ступ");
    pump(30);
    const QStringList found = shown();
    filter->clear();
    pump(30);
    const int all = int(shown().size());
    std::printf("  «ступ» in the tree's search: %s; cleared: %d rows\n", qPrintable(found.join(" | ")), all);
    c.check(found.size() == 2 && found.join(" ").contains("Ступица 1") && found.join(" ").contains("Ступица 2") && all >= 5,
            "«Найти по имени…» keeps the rows whose name has the words, any case; cleared, every row again");
}

// «Связи»: the tree as a robot's chain - the chassis, under it the joint that stands on it, under that the hub it moves,
// the hub's joint, the wheel; off, the scene as made again (an engineer read the chain only in scene_describe's words).
void testSceneLinks(Checker& c, QMainWindow& w, SceneBuilder& b) {
    b.newScene();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    const auto add = [ops](const char* name, double y) {
        return ops->runNow("scene_add", {{"shape", "box"}, {"name", name}, {"role", "rigid"}, {"position", QJsonArray{0, y, 0}}, {"size", QJsonArray{0.2, 0.1, 0.2}}}).value("id").toInt();
    };
    const int chassis = add("Шасси", 0.5), hub = add("Ступица", 0.7), wheel = add("Колесо", 0.9);
    const auto tie = [ops](int a, int b, double y) {
        return ops->runNow("assembly_actuator", {{"a", a}, {"b", b}, {"axis", QJsonArray{0, 0, 1}}, {"anchor", QJsonArray{0, y, 0}}}).value("id").toInt();
    };
    const int steer = tie(hub, chassis, 0.6), axle = tie(wheel, hub, 0.8);
    auto* links = w.findChild<QAction*>("sceneLinks");
    auto* tree = w.findChild<QTreeWidget*>("sceneList");
    if (!links || !tree || !steer || !axle) return c.check(false, "the scene tree has «Связи», and the chain its two joints");
    const auto parentOf = [tree](int id) {
        for (QTreeWidgetItemIterator it(tree); *it; ++it)
            if ((*it)->data(0, Qt::UserRole).toInt() == id) return (*it)->parent() ? (*it)->parent()->data(0, Qt::UserRole).toInt() : 0;
        return -1;
    };
    links->setChecked(true);
    pump(30);
    const int steerOn = parentOf(steer), hubOn = parentOf(hub), axleOn = parentOf(axle), wheelOn = parentOf(wheel), chassisOn = parentOf(chassis);
    links->setChecked(false);
    pump(30);
    const bool back = parentOf(hub) != steer;
    std::printf("  «Связи»: the chassis at %d, its joint under %d, the hub under %d, the axle under %d, the wheel under %d (ids: chassis %d, "
                "steer %d, hub %d, axle %d); off: the hub off its joint %s\n", chassisOn, steerOn, hubOn, axleOn, wheelOn, chassis, steer, hub, axle, back ? "yes" : "no");
    c.check(chassisOn == 0 && steerOn == chassis && hubOn == steer && axleOn == hub && wheelOn == axle && back,
            "«Связи» shows the chain - body, the joint on it, the body it moves - and off the scene as made");
}

int runComponentTests(QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& shotsDir) {
    Checker c;
    if (!shotsDir.isEmpty()) QDir().mkpath(shotsDir);
    testWheelMenus(c, w, b, shotsDir);
    testBoxColliderIcon(c, w, b, shotsDir);
    testBareObject(c, w, b, shotsDir);
    testIndependentRoles(c, w, b);
    testAddComponentMenu(c, w, b, shotsDir);
    testGrabShell(c);
    testStaticCollider(c, b, v);
    testSphereCapsule(c, w, b, v, shotsDir);
    testColliderMode(c, w, b, v, shotsDir);
    testBodyWithoutContacts(c, w, b, v);
    testFirstMinute(c, w, b, v, shotsDir);
    testJointCard(c, b, *dynamic_cast<MainWindow&>(w).operators());
    testSensorCard(c, b);
    testPowerCards(c, w, b);
    testJointTies(c, w, b, v); // a scene of its own: after the cards, which read the arm's
    testSensorOnJoint(c, w, b);  // a scene of its own too
    testLidarDrawings(c, w, b, v); // and this
    testSceneFilter(c, w, b);
    testSceneLinks(c, w, b);
    testMotorPower(c, w, b);
    testRoleLists(c, w, b);
    testMotionFields(c, w, b);
    if (!shotsDir.isEmpty()) cubeCapsuleShot(w, b, shotsDir);
    return c.failures;
}
