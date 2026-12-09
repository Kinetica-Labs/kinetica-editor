// The keys and the mouse schemes of the editor (see MainWindow.h and ControlScheme.h): the "Правка"
// menu holds every key as an action, so the key is written next to it in the menu and in its
// tooltip; "Вид → Управление" switches the mouse scheme; the status bar says what the buttons do.
// Many objects at once live here too: groups, arrays, instances, the selection helpers and the
// "Клонировать" popover after a Shift + gizmo drag; and the cameras: "Вид → Камеры" (the editor's
// view or a camera of the scene), Esc out of a camera. The toolbar is in MainWindowToolbar.cpp.
#include "MainWindow.h"
#include "UiLanguage.h"

#include "CameraPicker.h"

#include <cmath>
#include "devices/Lens.h"
#include "ClonePopover.h"
#include "ControlScheme.h"
#include "PhysicsRoleUi.h"
#include "SceneBuilder.h"
#include "Viewport.h"

#include <QAction>
#include <QActionGroup>
#include <QDialog>
#include <QApplication>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QPushButton>
#include <QSettings>
#include <QJsonObject>
#include <QStatusBar>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>

namespace {

QAction* keyAction(QMenu* menu, const char* id, const QString& text, const QList<QKeySequence>& keys) {
    QAction* a = menu->addAction(text);
    a->setObjectName(id);
    a->setShortcuts(keys);
    a->setShortcutContext(Qt::WindowShortcut);
    return a;
}

} // namespace

// Selecting, deleting, copying, hiding and framing - the same keys as most 3D packages.
void MainWindow::buildEditMenu() {
    auto* menu = new QMenu(uiText("Kinetica", "&Правка"), this);
    menuBar()->insertMenu(menuBar()->findChild<QMenu*>("viewMenu")->menuAction(), menu);
    menu->addAction(builder_->undoAction());
    menu->addAction(builder_->redoAction());
    menu->addSeparator();
    connect(keyAction(menu, "actionSelectAll", uiText("Kinetica", "Выбрать всё"), {QKeySequence("Ctrl+A")}), &QAction::triggered, builder_, &SceneBuilder::selectAll);
    connect(keyAction(menu, "actionSelectNone", uiText("Kinetica", "Снять выделение"), {QKeySequence("Ctrl+Shift+A")}), &QAction::triggered, this,
            [this] { builder_->select(0); });
    menu->addSeparator();
    deleteAct_ = keyAction(menu, "actionDelete", uiText("Kinetica", "Удалить"), {QKeySequence(Qt::Key_Delete), QKeySequence(Qt::Key_Backspace)});
    connect(deleteAct_, &QAction::triggered, builder_, &SceneBuilder::removeSelected);
    duplicateAct_ = keyAction(menu, "actionDuplicate", uiText("Kinetica", "Дублировать"), {QKeySequence("Ctrl+D")});
    connect(duplicateAct_, &QAction::triggered, builder_, &SceneBuilder::duplicateSelected);
    connect(keyAction(menu, "actionHide", uiText("Kinetica", "Скрыть выбранное"), {QKeySequence(Qt::Key_H)}), &QAction::triggered, builder_, &SceneBuilder::hideSelected);
    connect(keyAction(menu, "actionUnhide", uiText("Kinetica", "Показать скрытое"), {QKeySequence("Alt+H")}), &QAction::triggered, builder_, &SceneBuilder::unhideAll);
    menu->addSeparator();
    connect(keyAction(menu, "actionGroup", uiText("Kinetica", "Сгруппировать"), {QKeySequence("Ctrl+G")}), &QAction::triggered, builder_, &SceneBuilder::groupSelected);
    connect(keyAction(menu, "actionUngroup", uiText("Kinetica", "Разгруппировать"), {QKeySequence("Ctrl+Shift+G")}), &QAction::triggered, builder_,
            &SceneBuilder::ungroupSelected);
    connect(keyAction(menu, "actionMakeArray", uiText("Kinetica", "Сделать массивом…"), {}), &QAction::triggered, builder_, &SceneBuilder::makeArrayOfSelected);
    // The hierarchy from the view, as Maya's P (3ds Max: Select and Link; Blender: Ctrl+P, taken here by the snapshot): the
    // active one - selected last - holds the others; they turn and move with it in the edit, each stays where it stands.
    // The same scene_set_parent a row dropped on a row is.
    connect(keyAction(menu, "actionParent", uiText("Kinetica", "Сделать родителем остальных"), {QKeySequence(Qt::Key_P)}), &QAction::triggered, this, [this] {
        const uint32_t parent = builder_->selectedId();
        std::vector<uint32_t> children;
        for (uint32_t id : builder_->orderedSelection())
            if (id != parent) children.push_back(id);
        if (!parent || children.empty())
            return statusBar()->showMessage(uiText("Kinetica", "Родитель: выделите детали, а родителя — последним (Ctrl+щелчок), и нажмите P"), 8000);
        if (!builder_->hangUnder(children, parent))
            statusBar()->showMessage(uiText("Kinetica", "Так нельзя: под себя, под своего ребёнка или датчик не на тело"), 8000);
    });
    connect(keyAction(menu, "actionUnparent", uiText("Kinetica", "Отвязать от родителя"), {QKeySequence("Shift+P")}), &QAction::triggered, this, [this] {
        if (!builder_->hangUnder(builder_->orderedSelection(), 0))
            statusBar()->showMessage(uiText("Kinetica", "Отвязать: выделенное уже в корне сцены"), 6000);
    });
    addSelectHelpers(menu);
    menu->addSeparator();
    connect(keyAction(menu, "actionFrameSelected", uiText("Kinetica", "К выбранному (без выбора — вся сцена)"), {QKeySequence(Qt::Key_F)}), &QAction::triggered, this,
            [this] { builder_->frameSelected(); });
    connect(keyAction(menu, "actionFrameAll", uiText("Kinetica", "Вся сцена"), {QKeySequence(Qt::Key_Home)}), &QAction::triggered, this,
            [this] { builder_->frameAll(); });
    menu->addSeparator();
    auto* esc = keyAction(menu, "actionEscape", uiText("Kinetica", "Стоп / снять выделение"), {QKeySequence(Qt::Key_Escape)});
    esc->setToolTip(uiText("Kinetica", "Идёт симуляция — стоп и сцена как до ▶; в правке — снять выделение"));
    connect(esc, &QAction::triggered, this, [this] {
        if (view_->followWish() || view_->followedBody()) view_->setFollow(0);
        else if (builder_->lookingThrough()) builder_->lookThrough(0); // first out of the camera
        else if (!builder_->editing()) builder_->stop();
        else if (builder_->colliderEditing()) builder_->setColliderEdit(false); // out of the collider first, the body still selected
        else builder_->select(0);
    });
    buildViewKeys(menuBar()->findChild<QMenu*>("viewMenu")); // where a person looks for "from above": the View menu
}

// What works on many objects at once: a group, an array, an instance's link. For the context menu.
void MainWindow::addManyActions(QMenu* menu) {
    const uint32_t id = builder_->selectedId();
    const ke::SceneGraph& g = builder_->graph();
    const bool group = std::any_of(g.groups.begin(), g.groups.end(), [id](const ke::Group& x) { return x.id == id; });
    const bool array = std::any_of(g.arrays.begin(), g.arrays.end(), [id](const ke::ArrayObject& x) { return x.id == id; });
    const bool shape = std::any_of(g.entities.begin(), g.entities.end(), [id](const ke::Entity& x) { return x.id == id; });
    menu->addAction(uiText("Kinetica", "Сгруппировать"), QKeySequence("Ctrl+G"), builder_, &SceneBuilder::groupSelected);
    if (group) menu->addAction(uiText("Kinetica", "Разгруппировать"), QKeySequence("Ctrl+Shift+G"), builder_, &SceneBuilder::ungroupSelected);
    if (shape) menu->addAction(objectIcon(ObjectIcon::ArrayLine, 20), uiText("Kinetica", "Сделать массивом…"), builder_, &SceneBuilder::makeArrayOfSelected);
    if (array) menu->addAction(uiText("Kinetica", "Разобрать на объекты"), this, [this, id] { builder_->explodeArray(id); });
    if (shape && builder_->masterOf(id) != id) menu->addAction(uiText("Kinetica", "Отвязать экземпляр"), this, [this, id] { builder_->unlinkInstance(id); });
}

// "Выбрать все такие же", "Выбрать все с компонентом ▸", "Инвертировать выбор".
void MainWindow::addSelectHelpers(QMenu* menu) {
    QAction* similar = menu->addAction(uiText("Kinetica", "Выбрать все такие же"), builder_, &SceneBuilder::selectSimilar);
    similar->setObjectName("actionSelectSimilar");
    similar->setToolTip(uiText("Kinetica", "Та же форма с теми же компонентами, или экземпляры того же образца"));
    QMenu* byRole = menu->addMenu(uiText("Kinetica", "Выбрать все с компонентом"));
    byRole->setObjectName("menuSelectByRole");
    for (int k = 0; k < int(RoleIcon::Count); ++k) {
        const RoleIcon role = RoleIcon(k);
        byRole->addAction(roleIcon(role, 20), roleTitle(role), this, [this, role] { builder_->selectWithRole(role); });
    }
    menu->addAction(uiText("Kinetica", "Инвертировать выбор"), builder_, &SceneBuilder::invertSelection)->setObjectName("actionInvertSelection");
}

// After a Shift + gizmo drag: how many copies, and of what kind (ClonePopover.h).
void MainWindow::showClonePopover(const QPointF& pos) {
    if (!builder_->clonePending()) return;
    auto* popover = new ClonePopover(this);
    popover->allowKinds(builder_->cloneAllows(SceneBuilder::CloneKind::Instance), builder_->cloneAllows(SceneBuilder::CloneKind::Array));
    connect(popover, &ClonePopover::accepted, builder_, [this](int copies, int kind) {
        builder_->finishClone(copies, SceneBuilder::CloneKind(kind));
    });
    connect(popover, &ClonePopover::cancelled, builder_, &SceneBuilder::cancelClone);
    popover->popup(view_->mapToGlobal(pos.toPoint()));
}

// The axis views (numpad, Ctrl: the opposite side) and the gizmo's size (+ / -).
void MainWindow::buildViewKeys(QMenu* menu) {
    QMenu* views = menu->addMenu(uiText("Kinetica", "Вид вдоль оси"));
    const struct { const char* text; int key; int ball; } axisViews[] = {
        {uiText("Kinetica", "Сверху"), Qt::Key_7, 2}, {uiText("Kinetica", "Снизу"), Qt::Key_7, 3}, {uiText("Kinetica", "Спереди"), Qt::Key_1, 4}, {uiText("Kinetica", "Сзади"), Qt::Key_1, 5}, {uiText("Kinetica", "Справа"), Qt::Key_3, 0}, {uiText("Kinetica", "Слева"), Qt::Key_3, 1}};
    for (int i = 0; i < 6; ++i) {
        const int ctrl = (i % 2) ? int(Qt::ControlModifier) : 0; // the opposite side: Ctrl
        QAction* a = views->addAction(axisViews[i].text);
        a->setShortcut(QKeySequence(int(Qt::KeypadModifier) | ctrl | axisViews[i].key));
        const int ball = axisViews[i].ball;
        connect(a, &QAction::triggered, this, [this, ball] { view_->viewAlong(ball); });
    }
    QAction* bigger = menu->addAction(uiText("Kinetica", "Гизмо крупнее"));
    bigger->setShortcuts({QKeySequence(Qt::Key_Plus), QKeySequence(Qt::Key_Equal), QKeySequence(int(Qt::KeypadModifier) | Qt::Key_Plus)});
    connect(bigger, &QAction::triggered, this, [this] { view_->gizmo().setScreenScale(view_->gizmo().screenScale() * 1.15f), view_->update(); });
    QAction* smaller = menu->addAction(uiText("Kinetica", "Гизмо мельче"));
    smaller->setShortcuts({QKeySequence(Qt::Key_Minus), QKeySequence(int(Qt::KeypadModifier) | Qt::Key_Minus)});
    connect(smaller, &QAction::triggered, this, [this] { view_->gizmo().setScreenScale(view_->gizmo().screenScale() / 1.15f), view_->update(); });
}

// Вид → Управление: the three mouse schemes.
void MainWindow::buildControlsMenu() {
    QMenu* menu = menuBar()->findChild<QMenu*>("viewMenu")->addMenu(uiText("Kinetica", "Управление"));
    schemeGroup_ = new QActionGroup(this);
    const ControlScheme schemes[] = {ControlScheme::Simple, ControlScheme::Keys, ControlScheme::AltFly};
    const char* tips[] = {uiText("Kinetica", "ЛКМ — выбор, ПКМ — осмотр, СКМ — панорама, колесо — зум к курсору; Alt+кнопки мыши — вращать, панорама, зум"),
                          uiText("Kinetica", "СКМ — вращать, Shift+СКМ — панорама, Ctrl+СКМ — зум; G / R / S, X — удалить, Shift+D — копия"),
                          uiText("Kinetica", "Alt+ЛКМ — вращать, Alt+СКМ — панорама, Alt+ПКМ — зум; ПКМ + WASD — полёт")};
    for (int i = 0; i < 3; ++i) {
        QAction* a = menu->addAction(controlSchemeName(schemes[i]));
        a->setObjectName(QString("scheme%1").arg(i));
        a->setCheckable(true);
        a->setToolTip(tips[i]);
        schemeGroup_->addAction(a);
        const ControlScheme s = schemes[i];
        connect(a, &QAction::triggered, this, [this, s] { applyControlScheme(s); });
    }
    menu->setToolTipsVisible(true);
    applyControlScheme(savedControlScheme());
}

// The scheme's keys: the G / R / S scheme has G / R / S transforms (so R is not the scale tool), X
// deletes and Shift+D duplicates; the others keep Q / W / E / R and Ctrl+D.
void MainWindow::applyControlScheme(ControlScheme s) {
    view_->setControlScheme(s);
    saveControlScheme(s);
    const bool letters = letterKeys(s);
    if (auto* scale = findChild<QAction*>("toolScale")) scale->setShortcut(letters ? QKeySequence() : QKeySequence(Qt::Key_R));
    deleteAct_->setShortcuts(letters ? QList<QKeySequence>{Qt::Key_X, Qt::Key_Delete, Qt::Key_Backspace}
                                     : QList<QKeySequence>{Qt::Key_Delete, Qt::Key_Backspace});
    duplicateAct_->setShortcuts(letters ? QList<QKeySequence>{QKeySequence("Shift+D"), QKeySequence("Ctrl+D")}
                                        : QList<QKeySequence>{QKeySequence("Ctrl+D")});
    for (QAction* a : schemeGroup_->actions()) a->setChecked(a->text() == controlSchemeName(s));
    appendShortcutTips();
}

// Every action with a key says it in its tooltip: "Дублировать (Ctrl+D)".
void MainWindow::appendShortcutTips() {
    for (QAction* a : findChildren<QAction*>()) {
        if (a->shortcut().isEmpty()) continue;
        QString tip = a->toolTip();
        const int cut = tip.indexOf("  ["); // the key written by an earlier call
        if (cut >= 0) tip.truncate(cut);
        a->setToolTip(tip + "  [" + a->shortcut().toString(QKeySequence::NativeText) + "]");
    }
}

// The viewport's clicks and boxes go to the builder; its hint goes to the status bar.
void MainWindow::connectViewportControls() {
    connect(view_, &Viewport::entityToggled, builder_, &SceneBuilder::toggleSelected);
    connect(view_, &Viewport::boxSelected, this, [this](QRectF rect, Qt::KeyboardModifiers m) {
        builder_->selectInRect(rect, view_->gizmoView(), m & Qt::ShiftModifier, m & Qt::ControlModifier);
    });
    connect(view_, &Viewport::frameSelectedRequested, builder_, &SceneBuilder::frameSelected);
    hintLabel_ = new QLabel;
    hintLabel_->setObjectName("mouseHint");
    statusBar()->addWidget(hintLabel_, 1);
    connect(view_, &Viewport::hintChanged, hintLabel_, &QLabel::setText);
    hintLabel_->setText(view_->mouseHint());
}

// "Смотрю через: [Вид редактора ▾]" in the corner of the 3D view (CameraPicker.h): the same choice as
// Вид -> Камеры, where the eyes are. It follows the scene: the cameras change (sceneMarkers), the
// view switches another way (cameraView: the inspector's button, the menu, Esc), a scene is loaded.
void MainWindow::buildCameraPicker() {
    cameraPicker_ = new CameraPicker(view_);
    connect(view_, &Viewport::titleEnds, cameraPicker_, &CameraPicker::standBeside);
    connect(cameraPicker_, &CameraPicker::chosen, this, [this](uint32_t id) { view_->setFollow(0); builder_->lookThrough(id); });
    connect(builder_, &SceneBuilder::modeChanged, this, [this] { if (builder_->editing()) view_->followBody(0); });
    // ▶ on a scene whose panel drives a vehicle (drive value: the car's chassis): the camera follows it as a chase camera, as
    // a game follows the player's car - unless a person chose what to follow or looks through a camera. A person's window
    // only: an agent's or a test's view stays where it was put.
    connect(builder_, &SceneBuilder::modeChanged, this, [this] {
        if (builder_->mode() != SceneBuilder::Mode::Playing || !qApp->property("keInteractive").toBool() || view_->followWish() || builder_->lookingThrough())
            return;
        for (const ke::ControllerObject& c : builder_->graph().controllers)
            for (const ke::ControllerAction& a : c.actions)
                if (a.drive == ke::ControlDrive::Value && a.target && ke::findEntity(builder_->graph(), a.target)) {
                    view_->setChase(true);
                    view_->setFollow(a.target);
                    if (auto* chase = findChild<QAction*>("actionChaseCamera")) chase->setChecked(true); // the menu says what the view does
                    return;
                }
    });
    auto follow = [this] {
        std::vector<CameraPicker::Choice> cameras;
        for (const ke::Camera& c : builder_->graph().cameras) cameras.push_back({c.id, QString::fromStdString(c.name)});
        for (const ke::SensorObject& s : builder_->graph().sensors) // the robot's cameras too: their eye (a stereo camera's left one)
            if (s.kind == ke::SensorKind::Camera || s.kind == ke::SensorKind::Stereo) cameras.push_back({s.id, QString::fromStdString(s.name)});
        cameraPicker_->showCameras(cameras, builder_->lookingThrough());
        QString numbers; // a camera sensor looked through: its numbers in the corner instead of its glyph before the eye
        for (const ke::SensorObject& s : builder_->graph().sensors)
            if (s.id == builder_->lookingThrough() && (s.kind == ke::SensorKind::Camera || s.kind == ke::SensorKind::Stereo)) {
                const double f = 0.5 * s.width / std::tan(double(s.fovDeg) * M_PI / 360.0), vertical = 2 * std::atan(0.5 * s.height / f) * 180 / M_PI;
                const QLocale here;
                numbers = QString::fromStdString(s.name) + ": " + here.toString(double(s.fovDeg), 'f', 0) + "° × " + here.toString(vertical, 'f', 0) + "°, " +
                          QString::number(s.width) + " × " + QString::number(s.height) + uiText("Kinetica", " пикс") + ", f " + here.toString(f, 'f', 0) + uiText("Kinetica", " пикс");
                const ke::LensDistortion lens{s.distortion};
                if (!lens.ideal()) {
                    const double x = (s.width - 1) / 2.0 / f, y = (s.height - 1) / 2.0 / f;
                    ke::Real xd, yd;
                    lens.distort(ke::Real(x), ke::Real(y), xd, yd);
                    numbers += uiText("Kinetica", ", дисторсия на краю ") + here.toString((std::hypot(double(xd), double(yd)) / std::hypot(x, y) - 1) * 100, 'f', 1) + " %";
                }
            }
        view_->setThroughSensor(builder_->lookingThrough(), numbers);
        std::array<float, 8> D{}; // the lens the view bends by: the camera sensor's own, a stereo camera's (rectified) none
        float frameX = 0, frameY = 0; // and its picture's half extent on the plane z = 1: the window shows nothing beyond it
        for (const ke::SensorObject& s : builder_->graph().sensors)
            if (s.id == builder_->lookingThrough() && (s.kind == ke::SensorKind::Camera || s.kind == ke::SensorKind::Stereo)) {
                float f = 0.5f * float(s.width) / std::tan(float(s.fovDeg) * 3.14159265f / 360.0f);
                const bool straight = s.kind == ke::SensorKind::Camera && s.rectify >= 0; // made straight: an ideal camera of the rectified focal length
                if (straight)
                    f = float(ke::LensDistortion{s.distortion}.rectified(s.width, s.height, f, s.cx >= 0 ? s.cx : ke::Real(s.width - 1) / 2,
                                                                         s.cy >= 0 ? s.cy : ke::Real(s.height - 1) / 2, s.rectify).f);
                frameX = 0.5f * float(s.width) / f, frameY = 0.5f * float(s.height) / f;
                if (s.kind == ke::SensorKind::Camera && !straight)
                    for (size_t k = 0; k < 8; ++k) D[k] = float(s.distortion[k]);
            }
        view_->setThroughLens(D, frameX, frameY);
        if (auto* grid = findChild<QAction*>("toolLensGrid")) grid->setEnabled(!numbers.isEmpty()); // a camera sensor looked through: its angles may lie over the eye
    };
    connect(builder_, &SceneBuilder::sceneMarkers, this, follow);
    connect(builder_, &SceneBuilder::cameraView, this, follow);
    connect(builder_, &SceneBuilder::modeChanged, this, follow);
    follow();
}

// More lights have "Отбрасывает тени" ticked than the view draws shadows for (Viewport::kMaxShadowLights):
// the status bar names the ones left without a shadow this frame, and says why. `lights` are indices
// into the snapshot's lights - the scene's visible lights, in the scene's order.
void MainWindow::showShadowBudget(const std::vector<int>& lights) {
    if (lights.empty()) return;
    std::vector<QString> visible;
    for (const ke::Light& l : builder_->graph().lights)
        if (ke::effectivelyVisible(builder_->graph(), l)) visible.push_back(QString::fromStdString(l.name));
    QStringList names;
    for (int k : lights)
        if (k >= 0 && k < int(visible.size())) names << QString("«%1»").arg(visible[size_t(k)]);
    statusBar()->showMessage(QString(uiText("Kinetica", "Тени рисуются не больше чем от %1 источников сразу: сейчас без тени %2 — они "
                                     "дальше и тусклее остальных. Каждая тень — лишний проход рендера каждый кадр"))
                                 .arg(Viewport::kMaxShadowLights)
                                 .arg(names.join(", ")),
                             12000);
}

// Вид -> Камеры: the editor's own view, then every camera of the scene; the one looked through is ticked.
void MainWindow::buildCamerasMenu() {
    QMenu* menu = menuBar()->findChild<QMenu*>("viewMenu")->addMenu(sceneIcon(SceneIcon::Camera, 20), uiText("Kinetica", "Камеры"));
    menu->setObjectName("camerasMenu");
    connect(menu, &QMenu::aboutToShow, this, [this, menu] {
        menu->clear();
        QAction* editor = menu->addAction(uiText("Kinetica", "Вид редактора"), this, [this] { view_->setFollow(0); builder_->lookThrough(0); });
        editor->setCheckable(true);
        editor->setChecked(builder_->lookingThrough() == 0 && !view_->followedBody());
        menu->addSeparator();
        for (const ke::Camera& c : builder_->graph().cameras) {
            const uint32_t id = c.id;
            QAction* a = menu->addAction(sceneIcon(SceneIcon::Camera, 20), QString::fromStdString(c.name), this, [this, id] { builder_->lookThrough(id); });
            a->setCheckable(true);
            a->setChecked(builder_->lookingThrough() == id);
        }
        for (const ke::SensorObject& s : builder_->graph().sensors) // the robot's cameras: their eye
            if (s.kind == ke::SensorKind::Camera || s.kind == ke::SensorKind::Stereo) {
                const uint32_t id = s.id;
                QAction* a = menu->addAction(deviceIcon(s.kind == ke::SensorKind::Camera ? DeviceIcon::Camera : DeviceIcon::Stereo, 20), QString::fromStdString(s.name), this,
                                             [this, id] { view_->setFollow(0); builder_->lookThrough(id); });
                a->setCheckable(true);
                a->setChecked(builder_->lookingThrough() == id);
            }
        if (builder_->graph().cameras.empty() && menu->actions().size() <= 2) menu->addAction(uiText("Kinetica", "Камер нет — «Камера» на панели сверху"))->setEnabled(false);
    });
}
