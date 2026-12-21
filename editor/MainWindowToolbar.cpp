// The big bar on top of the window (see MainWindow.h), its groups in the order of the work, each on a soft plate under
// its title (as Fusion names its panels): СОЗДАТЬ (shapes, a model, the lights, a camera), РАЗМЕСТИТЬ (the magnet, the
// mirror), ФИЗИКА (collider, rigid body - «falls under gravity» is found here: a first-click test of a newcomer missed it under
// ТЕЛО), СОЕДИНИТЬ (a joint, a force); УСТРОЙСТВА (devices and assemblies), ЛОГИКА (graph and script),
// ЗАПУСК (run+record / pause / stop), КАДР (render); the laboratory and the plots are the layout's corner toggles. A shape of «Фигура ▾» is drawn
// with the mouse in the view (CreateTool, ViewportTools.h) and made by one call of scene_add.
//
// A narrow window never cuts a word ("Кол...еры"): the bar gives up room step by step instead:
// first the captioned buttons sit closer together, then the
// create buttons drop their captions (the icon and the tooltip stay), then run / step / undo do too,
// then the icons get smaller. fitMainToolbar() picks the first step at which everything fits, on
// every resize of the window.
#include "MainWindow.h"
#include "SettingsDialog.h"
#include "MagnetController.h"
#include "UiLanguage.h"
#include "JointTool.h"
#include "SurfaceMagnet.h"

#include "EditorOps.h"
#include "NodeGraphPanel.h"
#include "Icons.h"
#include "PhysicsRoleUi.h"
#include "scene/Collider.h"
#include "SceneBuilder.h"
#include "Viewport.h"

#include <QAction>
#include <QJsonArray>
#include <QJsonObject>
#include <QLayout>
#include <QActionGroup>
#include <QMenu>
#include <QMenuBar>
#include <QProxyStyle>
#include <QStyleOptionButton>
#include <QStyleOptionMenuItem>
#include <QResizeEvent>
#include <QStatusBar>
#include <set>
#include <QPainter>
#include <QToolBar>
#include <QTabWidget>
#include <QDockWidget>
#include <QToolButton>
#include <QTimer>

#include <memory>

namespace {

// How a button of the bar looks: `tight` - no minimum width and less padding, `iconOnly` - the
// caption goes too. The button's own style sheet (not a property rule of the window's sheet): setting
// it tells the button that its style changed, so it measures itself again.
void setLook(QToolButton* b, bool tight, bool iconOnly) {
    const Qt::ToolButtonStyle style = iconOnly ? Qt::ToolButtonIconOnly : Qt::ToolButtonTextUnderIcon;
    QString sheet = tight ? "QToolButton { min-width: 0; padding: 4px 4px; }" : QString();
    if (!iconOnly && b->popupMode() == QToolButton::MenuButtonPopup) {
        // The separate menu hit target is 18 px wide. Keep the caption outside that strip.
        sheet += "QToolButton { padding-right: 20px; }"
                 "QToolButton::menu-button { right: 0px; }";
    }
    if (iconOnly && b->property("physicsMenu").toBool())
        sheet += "QToolButton::menu-indicator { image: url(:/app/icons/menu-arrow.png); width: 8px; height: 5px; subcontrol-position: bottom right; }";
    if (b->styleSheet() == sheet && b->toolButtonStyle() == style) return;
    b->setStyleSheet(sheet);
    b->setToolButtonStyle(style);
}

// A menu's icons at `size` px, not a menu's usual 16: a picture that differs from its neighbour by small marks.
class MenuIcons : public QProxyStyle {
public:
    explicit MenuIcons(int size) : size_(size) {}
    int pixelMetric(PixelMetric m, const QStyleOption* o, const QWidget* w) const override {
        return m == PM_SmallIconSize ? size_ : QProxyStyle::pixelMetric(m, o, w);
    }

private:
    int size_;
};

// A list of the bar's «УСТРОЙСТВА» group - a robot's role (constitution, articles 17-19): its picture over its words, its
// menu at a press with pictures at 28 px, and over the items the line saying why they are all grey - a tooltip needs a
// hover, and a finger on a tablet has none. Answers the menu and that line.
static std::pair<QMenu*, QAction*> roleList(QToolBar* tb, QToolButton* button, const char* name, const QString& text, const QIcon& icon, const QString& tip) {
    button->setObjectName(name);
    button->setText(text);
    button->setIcon(icon);
    button->setIconSize(tb->iconSize());
    button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    button->setToolTip(tip);
    button->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(button);
    menu->setToolTipsVisible(true);
    auto* icons = new MenuIcons(28);
    icons->setParent(menu);
    menu->setStyle(icons);
    QAction* why = menu->addSection(QString());
    why->setVisible(false);
    button->setMenu(menu);
    tb->addWidget(button);
    return {menu, why};
}

// Keep the selection mark and the component picture visible side by side.
class PhysicsMenuStyle final : public MenuIcons {
public:
    PhysicsMenuStyle() : MenuIcons(24) {}
    QSize sizeFromContents(ContentsType type, const QStyleOption* option, const QSize& contents, const QWidget* widget) const override {
        QSize size = MenuIcons::sizeFromContents(type, option, contents, widget);
        if (type == CT_MenuItem) size.rwidth() += indicatorColumn(option, widget);
        return size;
    }

    void drawControl(ControlElement element, const QStyleOption* option, QPainter* painter, const QWidget* widget) const override {
        const auto* item = qstyleoption_cast<const QStyleOptionMenuItem*>(option);
        if (element != CE_MenuItem || !item || item->menuItemType != QStyleOptionMenuItem::Normal)
            return MenuIcons::drawControl(element, option, painter, widget);

        QStyleOptionMenuItem row(*item);
        row.checkType = QStyleOptionMenuItem::NotCheckable;
        row.checked = false;
        row.icon = {};
        row.maxIconWidth += indicatorColumn(item, widget);
        MenuIcons::drawControl(element, &row, painter, widget);
        if (item->checkType == QStyleOptionMenuItem::NotCheckable) return;

        const bool exclusive = item->checkType == QStyleOptionMenuItem::Exclusive;
        if (exclusive || item->checked) {
            QStyleOptionButton mark;
            mark.palette = item->palette;
            mark.state = (item->state & (State_Enabled | State_Active)) | (item->checked ? State_On : State_Off);
            QRect slot(0, 0, pixelMetric(PM_ExclusiveIndicatorWidth, &mark, widget), pixelMetric(PM_ExclusiveIndicatorHeight, &mark, widget));
            slot.moveCenter(item->rect.center());
            slot.moveLeft(item->rect.left() + 4);
            mark.rect = visualRect(item->direction, item->rect, slot);
            drawPrimitive(exclusive ? PE_IndicatorRadioButton : PE_IndicatorMenuCheckMark, &mark, painter, widget);
        }

        const int px = pixelMetric(PM_SmallIconSize, item, widget);
        QRect picture(0, 0, px, px);
        picture.moveCenter(item->rect.center());
        picture.moveLeft(item->rect.left() + 4 + indicatorColumn(item, widget));
        item->icon.paint(painter, visualRect(item->direction, item->rect, picture),
                         Qt::AlignCenter, item->state & State_Enabled ? QIcon::Normal : QIcon::Disabled);
    }

private:
    int indicatorColumn(const QStyleOption* option, const QWidget* widget) const {
        return pixelMetric(PM_ExclusiveIndicatorWidth, option, widget) + 6;
    }
};

QString physicsChoice(const ke::Entity& e, RoleIcon role) {
    if (!roleEnabled(e, role)) return {};
    if (role == RoleIcon::Collider) return ke::colliderKindWord(e.collider.kind);
    return e.rigid.fixed ? "static" : e.rigid.kinematic ? "kinematic" : "dynamic";
}

// The same edit for an existing master or the "$shape" of a drawing batch. Write only the fields
// that change: contact dimensions, velocities and the other component belong to the object.
void appendPhysicsChoice(QJsonArray& steps, const QJsonValue& id, const ke::Entity& e, RoleIcon role, const QString& choice) {
    const bool on = !choice.isEmpty();
    if (on != roleEnabled(e, role))
        steps.append(QJsonObject{{"op", "scene_role"}, {"args", QJsonObject{{"ids", QJsonArray{id}}, {"role", roleWord(role)},
                                                                            {"on", on}, {"independent", true}}}});
    if (!on) return;
    const auto field = [&](const char* key, const QJsonValue& value) {
        steps.append(QJsonObject{{"op", "scene_set"}, {"args", QJsonObject{{"id", id}, {"line", roleWord(role)}, {"key", key}, {"values", QJsonArray{value}}}}});
    };
    if (role == RoleIcon::Collider) {
        if (choice != ke::colliderKindWord(e.collider.kind)) field("kind", choice);
    } else {
        const bool fixed = choice == "static", kinematic = choice == "kinematic";
        if (fixed != e.rigid.fixed) field("fixed", int(fixed));
        if (kinematic != e.rigid.kinematic) field("kinematic", int(kinematic));
    }
}

// The plates and titles of the bar's groups, drawn under its buttons (a child lowered beneath them, blind to the mouse):
// the eye takes a common region for one thing before it reads a word (Palmer 1992), and the title says which step of the
// work it is. A group is named by its first and last widget; its plate follows them wherever the bar lays them out.
class GroupPlates : public QWidget {
public:
    struct Group { QString title, first, last; };
    GroupPlates(QToolBar* bar, std::vector<Group> groups) : QWidget(bar), bar_(bar), groups_(std::move(groups)) {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        bar->installEventFilter(this);
        lower();
    }

protected:
    bool eventFilter(QObject*, QEvent* e) override {
        if (e->type() == QEvent::Resize || e->type() == QEvent::LayoutRequest || e->type() == QEvent::Show)
            setGeometry(bar_->rect()), lower(), update();
        return false;
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        QFont font = p.font();
        font.setPointSizeF(font.pointSizeF() * 0.78);
        font.setBold(true);
        font.setLetterSpacing(QFont::PercentageSpacing, 108);
        p.setFont(font);
        const QFontMetrics fm(font);
        const QColor plate = palette().color(QPalette::Window).lighter(118), words = palette().color(QPalette::WindowText);
        for (const Group& g : groups_) {
            QRect span;
            bool inside = false;
            for (QAction* a : bar_->actions()) { // the bar's order; a button is known by its action's name or its own
                QWidget* w = bar_->widgetForAction(a);
                if (!w || !w->isVisible()) continue;
                const QString name = a->objectName().isEmpty() ? w->objectName() : a->objectName();
                if (name == g.first) inside = true;
                if (inside) span |= w->geometry();
                if (inside && name == g.last) break;
            }
            if (span.isEmpty()) continue;
            const QRectF box(span.left() - 4, 1, span.width() + 8, height() - 3); // one height for all: a row of plates
            p.setPen(Qt::NoPen);
            p.setBrush(plate);
            p.drawRoundedRect(box, 8, 8);
            if (fm.horizontalAdvance(g.title) > box.width() - 8) continue; // a narrow bar: the plate alone
            p.setPen(QColor(words.red(), words.green(), words.blue(), 190)); // small words: 4.5:1 on the plate at least (WCAG 1.4.3)
            p.drawText(QRectF(box.left(), box.top() + 1, box.width(), fm.height()), Qt::AlignCenter, g.title);
        }
    }

private:
    QToolBar* bar_;
    std::vector<Group> groups_;
};

} // namespace

void MainWindow::buildMainToolbar() {
    auto* tb = new QToolBar(uiText("Kinetica", "Создать"), this);
    createBar_ = tb;
    tb->setObjectName("createBar");
    tb->setMovable(false);
    tb->setIconSize(QSize(48, 48));
    tb->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    addToolBar(Qt::TopToolBarArea, tb);
    std::vector<QAction*> create = shapeCreateActions();
    connect(view_, &Viewport::created, this, &MainWindow::addDrawn);
    auto* modelAct = new QAction(shapeIcon(ke::ShapeKind::Mesh, 48), uiText("Kinetica", "Модель"), this);
    modelAct->setToolTip(uiText("Kinetica", "Модель из файла OBJ / STL: только форма, роль — плитками справа"));
    connect(modelAct, &QAction::triggered, this, &MainWindow::importModel);
    create.push_back(modelAct);
    // The order a person works in (Fusion's Create → Modify → Assemble → Inspect): first the history - undo and redo at
    // the left edge, as Fusion's application bar has them after File and Save (the user chose the world's practice over
    // the middle, 2026-12-11; also in Правка and on Ctrl+Z, Ctrl+Y); then make the things, place them, give them their
    // physics, join them, bring them to life; the run right of the editing, always in one place (Unity, Unreal, Godot);
    // what shows the result at the right.
    for (QAction* a : {builder_->undoAction(), builder_->redoAction()}) {
        tb->addAction(a);
        runButtons_.push_back(qobject_cast<QToolButton*>(tb->widgetForAction(a)));
    }
    tb->addSeparator();
    addShapeButton(tb, create);
    addLightButtons(tb);
    tb->addSeparator();
    const auto addTool = [this, tb](QAction* action) {
        tb->addAction(action);
        if (auto* button = qobject_cast<QToolButton*>(tb->widgetForAction(action))) {
            if (action->menu()) button->setPopupMode(QToolButton::MenuButtonPopup);
            createButtons_.push_back(button);
        }
    };
    addTool(surface_->action()); // where it stands: on a face, mirrored - modify before assemble (Max, Fusion, Houdini)
    addMirrorButton(tb);
    tb->addSeparator();
    addPhysicsButtons(tb); // the body: its collider, its motion
    tb->addSeparator();
    addTool(joint_->action()); // the bond: a joint, a force
    addForceButton(tb);
    auto* spring = new QWidget; // a gap that takes the room left: the run and the behaviour stand together at the right
    spring->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    tb->addWidget(spring);
    tb->addSeparator();
    // The run first, the behaviour after it: ▶ is pressed many times a session and the behaviour set seldom - the frequent
    // one nearer the view (Fitts: about 460 px from the view's centre instead of 760 on a 1850 px window; Space plays too).
    const auto addRun = [this, tb](QAction* a) { // a step: «.», Симуляция
        tb->addAction(a);
        runButtons_.push_back(qobject_cast<QToolButton*>(tb->widgetForAction(a)));
    };
    playPauseButton_ = new QToolButton(tb);
    playPauseButton_->setObjectName("playPauseButton");
    playPauseButton_->setAutoRaise(true);
    playPauseButton_->setDefaultAction(playAct_);
    tb->addWidget(playPauseButton_);
    runButtons_.push_back(playPauseButton_);
    for (QAction* a : {recordAct_, stopAct_}) addRun(a);
    { // the scene built into a game a person installs (game_build): its lines in the «Терминал»
        auto* build = new QToolButton(tb);
        build->setObjectName("gameBuildButton");
        build->setIcon(svgIcon("tools/build", 48)); // Lucide's hammer over ▶, as ▶ and ■ beside it
        build->setIconSize(tb->iconSize());
        build->setText(uiText("Kinetica", "Собрать ▾"));
        build->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        build->setAutoRaise(true);
        build->setToolTip(uiText("Kinetica", "Собрать игру из этой сцены: программа, которая её играет на весь экран. Ход сборки - во вкладке «Терминал»"));
        build->setPopupMode(QToolButton::InstantPopup);
        auto* menu = new QMenu(build);
        for (const auto& [platform, title] : {std::pair{"linux", uiText("Kinetica", "Linux - папка с программой и её архив")},
                                              std::pair{"windows", uiText("Kinetica", "Windows - папка с программой .exe и её архив (программа - из CI)")},
                                              std::pair{"android", uiText("Kinetica", "Android - APK; телефон на USB - ставится и запускается")}}) {
            QAction* a = menu->addAction(svgIcon(QString("platforms/") + platform, 32), title); // their own marks: Tux, the Windows logo, the Android robot
            a->setObjectName(QString("gameBuild_") + platform);
            connect(a, &QAction::triggered, this, [this, platform = QString(platform)] {
                ops_->run("game_build", {{"platform", platform}}, [this](const QJsonObject& r) {
                    if (r.contains("error")) statusBar()->showMessage(r.value("error").toString(), 10000);
                }, "ui");
            });
        }
        build->setMenu(menu);
        tb->addWidget(build);
    }
    tb->addSeparator();
    addSensorButton(tb);
    addActionButton(tb);
    addCompositionButton(tb);
    tb->addSeparator();
    createButtons_.push_back(addNodeGraph(this, tb, ops_, builder_, ctrl_.get(), plots_, controllerKeys_, view_));
    { // Code on the selected object, last of its parts: it reads the sensors and drives the rest.
        auto* script = new QToolButton;
        script->setObjectName("scriptButton");
        script->setText(QString(uiText("Kinetica", "Скрипт")) + " ▾");
        script->setIcon(svgIcon("tools/script", 48));
        script->setIconSize(tb->iconSize());
        script->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        script->setToolTip(uiText("Kinetica", "Свой код на выделенном объекте, на выбранном языке: он сразу на объекте и открыт в редакторе кода"));
        auto* languages = new QMenu(script);
        for (const auto& [word, label] : {std::pair{"python", "Python"}, std::pair{"rust", "Rust"}}) {
            QAction* a = languages->addAction(svgIcon(QString("languages/") + word, 32), label); // the language known before its word is read
            a->setObjectName(QString("script_") + word);
            connect(a, &QAction::triggered, this, [this, language = QString(word)] {
                if (!builder_->selectedId() || !ke::findEntity(builder_->graph(), builder_->selectedId()))
                    return statusBar()->showMessage(uiText("Kinetica", "Скрипт: сначала выделите объект — щелчком в виде или в дереве «Сцена»"), 8000);
                emit builder_->newScriptRequested(builder_->selectedId(), language);
            });
        }
        script->setMenu(languages);
        script->setPopupMode(QToolButton::InstantPopup);
        tb->addWidget(script);
        createButtons_.push_back(script);
    }
    tb->addSeparator();
    addRenderButton(tb); // what the run shows: the view's look, a picture, a film
    addWorldPhysicsAction();
    // The editor itself, last: its settings window (SettingsDialog.h), as the gear in the menu bar's corner. No separator: its
    // plate and title part it from «Рендер», and at 1280 px the bar has no room for one more.
    auto* settings = new QToolButton;
    settings->setObjectName("toolbarSettingsButton");
    settings->setText(uiText("Kinetica", "Настройки"));
    settings->setIcon(deviceIcon(DeviceIcon::Gear, 48));
    settings->setIconSize(tb->iconSize());
    settings->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    settings->setToolTip(uiText("Kinetica", "Настройки редактора: язык, вид, рендер, редактор кода, пути сборки игр (Ctrl+,)"));
    connect(settings, &QToolButton::clicked, this, [this] { SettingsDialog::open(*ops_, this); });
    tb->addWidget(settings);
    createButtons_.push_back(settings); // its caption goes with the others' only when the window is narrow
    // Each group on its plate under its title: the bar tells the steps of the work before a button is read.
    tb->setContentsMargins(0, QFontMetrics(tb->font()).height(), 10, 2); // room for the last title at the window's edge
    new GroupPlates(tb, {{uiText("Kinetica", "ИСТОРИЯ"), "actionUndo", "actionRedo"},
                         {uiText("Kinetica", "СОЗДАТЬ"), "shapesButton", "camerasButton"},
                         {uiText("Kinetica", "РАЗМЕСТИТЬ"), "surfaceMagnet", "mirrorButton"},
                         {uiText("Kinetica", "ФИЗИКА"), "toolCollider", "toolRigidBody"},
                         {uiText("Kinetica", "СОЕДИНИТЬ"), "jointTool", "forcesButton"},
                         {uiText("Kinetica", "ЗАПУСК"), "playPauseButton", "gameBuildButton"},
                         {uiText("Kinetica", "УСТРОЙСТВА"), "sensorsButton", "compositionButton"},
                         {uiText("Kinetica", "ЛОГИКА"), "actionGraphButton", "scriptButton"},
                         {uiText("Kinetica", "КАДР"), "renderButton", "renderButton"},
                         {uiText("Kinetica", "РЕДАКТОР"), "toolbarSettingsButton", "toolbarSettingsButton"}});
}

// The button highlight previews the next shape. The menus also edit the selected shapes.
bool MainWindow::choosingShapePhysics() const {
    return surface_->takesWords() || (view_->createMode() && view_->createWhat().kind == CreateWhat::Kind::Shape);
}

void MainWindow::addPhysicsButtons(QToolBar* tb) {
    const auto add = [this, tb](RoleIcon role, const char* name) {
        auto* button = new QToolButton(tb);
        button->setObjectName(name);
        button->setProperty("physicsMenu", true);
        button->setText(roleTitle(role) + " ▾");
        button->setIcon(roleIcon(role, 48));
        button->setIconSize(tb->iconSize());
        button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        button->setPopupMode(QToolButton::InstantPopup);
        button->setCheckable(true);
        button->setToolTip(roleTip(role) + "\n" + uiText("Kinetica", "При рисовании — компонент новой фигуры. Вне рисования — компонент выделенных фигур."));
        auto* menu = new QMenu(button);
        menu->setToolTipsVisible(true);
        auto* icons = new PhysicsMenuStyle;
        icons->setParent(menu);
        menu->setStyle(icons);
        menu->addSection(QString()); // refreshed with the target of the edit
        // A body has exactly one motion type. Removing the component is a separate command.
        auto* motion = role == RoleIcon::Rigid ? new QActionGroup(menu) : nullptr;
        if (motion) motion->setExclusive(true);

        const auto option = [&](const QString& word, const QString& text, const QIcon& icon = {}, const QString& tip = {}) {
            auto* action = menu->addAction(icon, text);
            action->setObjectName(QString(name) + "_" + (word.isEmpty() ? "none" : word));
            action->setData(word);
            action->setIconVisibleInMenu(!icon.isNull());
            action->setCheckable(!motion || !word.isEmpty());
            if (motion && action->isCheckable()) motion->addAction(action);
            action->setToolTip(tip.isEmpty() ? text : tip);
            connect(action, &QAction::triggered, this, [this, role, word] { choosePhysics(role, word); });
        };
        if (role == RoleIcon::Collider) {
            for (auto kind : kColliderTiles) option(ke::colliderKindWord(kind), colliderName(kind), colliderIcon(kind, 24), colliderTip(kind));
        } else {
            for (const auto& motion : kBodyMotions)
                option(motion.word, uiText("Kinetica", motion.description), QIcon(motion.iconPath));
        }
        menu->addSeparator();
        option({}, role == RoleIcon::Collider ? uiText("Kinetica", "Без коллайдера") : uiText("Kinetica", "Без твёрдого тела"));
        button->setMenu(menu);
        tb->addWidget(button);
        createButtons_.push_back(button);
        return button;
    };
    colliderButton_ = add(RoleIcon::Collider, "toolCollider");
    rigidButton_ = add(RoleIcon::Rigid, "toolRigidBody");
    const auto changed = [this] {
        if (!choosingShapePhysics()) {
            drawRigid_.clear();
            drawCollider_.clear();
            surface_->setPhysicsWords(false, false);
        }
        refreshPhysicsButtons();
    };
    connect(view_, &Viewport::creationModeChanged, this, changed);
    connect(surface_, &SurfaceMagnet::wordsChanged, this, [this, changed](bool takes) {
        // setShape announces even before free drawing starts. Keep roles armed on an empty selection.
        if (!takes && !surface_->active() && !builder_->selectedId()) refreshPhysicsButtons();
        else changed();
    });
    connect(builder_, &SceneBuilder::modeChanged, this, changed);
    connect(builder_, &SceneBuilder::selectionChanged, this, &MainWindow::refreshPhysicsButtons);
    connect(builder_, &SceneBuilder::editSnapshot, this, &MainWindow::refreshPhysicsButtons);
    refreshPhysicsButtons();
}

void MainWindow::choosePhysics(RoleIcon role, const QString& choice) {
    auto* button = role == RoleIcon::Rigid ? rigidButton_ : colliderButton_;
    if (!button->isEnabled()) return;
    if (choosingShapePhysics() || !builder_->selectedId()) {
        (role == RoleIcon::Rigid ? drawRigid_ : drawCollider_) = choice;
        surface_->setPhysicsWords(!drawRigid_.isEmpty(), !drawCollider_.isEmpty());
    } else {
        QJsonArray steps;
        std::set<uint32_t> seen;
        for (uint32_t id : builder_->orderedSelection()) {
            const uint32_t master = builder_->masterOf(id);
            if (seen.insert(master).second)
                appendPhysicsChoice(steps, int(master), *ke::findEntity(builder_->graph(), master), role, choice);
        }
        if (!steps.isEmpty()) {
            const auto result = ops_->runNow("scene_batch", {{"ops", steps}});
            if (!result.value("ok").toBool()) statusBar()->showMessage(result.value("error").toString(), 6000);
        }
    }
    refreshPhysicsButtons();
}

void MainWindow::refreshPhysicsButtons() {
    const bool draw = choosingShapePhysics() || !builder_->selectedId();
    bool enabled = builder_->editing() && (!surface_->active() || surface_->takesWords()) &&
                   (!view_->createMode() || view_->createWhat().kind == CreateWhat::Kind::Shape);
    std::vector<const ke::Entity*> selected;
    if (!draw) {
        for (uint32_t id : builder_->orderedSelection()) {
            const auto* e = ke::findEntity(builder_->graph(), id);
            if (!e || ke::isHandle(*e)) { enabled = false; break; }
            selected.push_back(ke::findEntity(builder_->graph(), builder_->masterOf(id)));
        }
    }
    QString target = uiText("Kinetica", "Для следующей фигуры");
    if (!draw) {
        const auto* active = ke::findEntity(builder_->graph(), builder_->selectedId());
        target = active && selected.size() == 1 ? QString(uiText("Kinetica", "Для «%1»")).arg(QString::fromStdString(active->name))
                                                : uiText("Kinetica", "Для выделенных фигур");
    }
    for (RoleIcon role : {RoleIcon::Collider, RoleIcon::Rigid}) {
        auto* button = role == RoleIcon::Rigid ? rigidButton_ : colliderButton_;
        const QString& next = role == RoleIcon::Rigid ? drawRigid_ : drawCollider_;
        QString heading = target;
        if (enabled && selected.size() > 1) {
            size_t present = 0;
            std::set<QString> kinds;
            for (const auto* entity : selected) {
                const QString kind = physicsChoice(*entity, role);
                if (kind.isEmpty()) continue;
                ++present;
                kinds.insert(kind);
            }
            heading = QString(role == RoleIcon::Collider ? uiText("Kinetica", "Коллайдер у %1 из %2")
                                                  : uiText("Kinetica", "Твёрдое тело у %1 из %2")).arg(present).arg(selected.size());
            if (kinds.size() > 1)
                heading += role == RoleIcon::Collider ? uiText("Kinetica", " · разные формы") : uiText("Kinetica", " · разные типы движения");
        }
        button->menu()->actions().first()->setText(heading);
        button->setEnabled(enabled);
        // A grey button says why: physics is set in edit; its own words come back with it
        if (!button->property("ownTip").isValid()) button->setProperty("ownTip", button->toolTip());
        button->setToolTip(builder_->editing() ? button->property("ownTip").toString()
                                               : QString(uiText("Kinetica", "Физику тел меняют в правке: остановите ■ Стоп")));
        button->setChecked(enabled && draw && !next.isEmpty());
        for (auto* a : button->menu()->actions()) {
            if (a->isSeparator()) continue;
            const QString word = a->data().toString();
            if (!a->isCheckable()) { // remove the component from every selected body that owns it
                a->setEnabled(enabled && (draw ? !next.isEmpty() : std::any_of(selected.begin(), selected.end(),
                    [role](auto* e) { return roleEnabled(*e, role); })));
                continue;
            }
            a->setEnabled(enabled);
            a->setChecked(enabled && (draw ? next == word : std::all_of(selected.begin(), selected.end(),
                [&](auto* e) { return physicsChoice(*e, role) == word; })));
        }
    }
}

// Compact text buttons at the right end: the examples, the Laboratory, the graphs. They keep their words at every width.
// The world's physics is the inspector's «Мир» tab (Симуляция → Физика мира… opens it); the colliders' wireframes
// are a switch of «Вид» (MainWindow.cpp, buildMenus).
// «Физика мира…» of Симуляция. The examples are «Файл → Примеры…», the laboratory and the plots the layout's corner
// toggles and «Вид»: the bar holds the steps of the work alone (three text pills there repeated what had its place).
void MainWindow::addWorldPhysicsAction() {
    auto* physicsAction = new QAction(uiText("Kinetica", "Физика мира…"), this); physicsAction->setObjectName("worldPhysics");
    connect(physicsAction, &QAction::triggered, this, [this] {
        auto* dock = findChild<QDockWidget*>("inspectorDock"); dock->show(); dock->raise();
        inspectorTabs_->setCurrentWidget(worldTab_);
    });
    physicsAction->setToolTip(uiText("Kinetica", "Физика мира: гравитация, шаг и подшаги, контакты, жёсткость суставов — вкладка «Мир» инспектора"));
    menuBar()->findChild<QMenu*>("simulationMenu")->addAction(physicsAction);
}

// "Фигура ▾": the primitives in one list - the
// cube, sphere, cylinder, cone, plane, then a model from a file - so the bar keeps room for the sensors.
void MainWindow::addShapeButton(QToolBar* tb, const std::vector<QAction*>& shapes) {
    auto* button = new QToolButton;
    button->setObjectName("shapesButton");
    button->setText(uiText("Kinetica", "Фигура ▾"));
    button->setIcon(shapeIcon(ke::ShapeKind::Box, 48));
    button->setIconSize(tb->iconSize());
    button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    button->setToolTip(uiText("Kinetica", "Создать фигуру: куб, сфера, цилиндр, конус, плоскость или модель из файла. Физические компоненты задают кнопки рядом"));
    button->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(button);
    menu->setToolTipsVisible(true);
    for (size_t k = 0; k < shapes.size(); ++k) {
        if (k + 1 == shapes.size()) menu->addSeparator(); // the model: from a file, not a primitive
        menu->addAction(shapes[k]);
    }
    button->setMenu(menu);
    tb->addWidget(button);
    createButtons_.push_back(button);
}

// The primitives of «Фигура ▾»: each starts making its shape with the mouse in the view, step by step and
// one after another. The builder's own create actions still add a shape at
// once over a free spot, as scene_add with no place does for a script or an agent.
std::vector<QAction*> MainWindow::shapeCreateActions() {
    const char* tips[] = {uiText("Kinetica", "Куб: щелчок или протяжка — основание, щелчок — высота; двойной щелчок — готовый куб 0,2 м; размер можно набрать и Enter; Shift — ставить подряд"),
                          uiText("Kinetica", "Шар: щелчок или протяжка от центра — радиус; двойной щелчок — готовый шар 0,2 м"),
                          uiText("Kinetica", "Цилиндр: щелчок или протяжка от центра — радиус, щелчок — высота; двойной щелчок — готовый 0,2 м"),
                          uiText("Kinetica", "Конус: щелчок или протяжка от центра — радиус, щелчок — высота; двойной щелчок — готовый 0,2 м"),
                          uiText("Kinetica", "Плоскость: щелчок или протяжка — от угла до угла; двойной щелчок — готовая 1 м")};
    std::vector<QAction*> out;
    for (int k = 0; k < 5; ++k) {
        CreateWhat what;
        what.shape = ke::ShapeKind(k);
        out.push_back(createAction(what, shapeIcon(what.shape, 48), shapeName(what.shape), tips[k], shapeWord(what.shape)));
    }
    return out;
}

// «Сцена → Добавить → Фигура»: a menu's item makes its thing at once, of its ready size on a free spot, and selects it - as a
// menu of a 3D program does; drawing it with the mouse is the bar's «Фигура ▾». Both testers picked «Куб» there and waited.
std::vector<QAction*> MainWindow::shapeAddActions() {
    std::vector<QAction*> out;
    for (int k = 0; k < 5; ++k) {
        const auto shape = ke::ShapeKind(k);
        auto* a = new QAction(shapeIcon(shape, 48), shapeName(shape), this);
        a->setObjectName(QString("add_") + shapeWord(shape));
        a->setToolTip(uiText("Kinetica", "Сразу, готового размера, на свободном месте; нарисовать мышью своего размера — «Фигура ▾» на панели"));
        connect(a, &QAction::triggered, this, [this, shape] {
            if (!builder_->editing()) return statusBar()->showMessage(uiText("Kinetica", "Создавать можно в режиме правки — остановите сцену"), 6000);
            const QJsonObject done = ops_->runNow("scene_add", {{"shape", shapeWord(shape)}, {"_py", QString("scene.add(\"%1\")").arg(shapeWord(shape))}});
            if (!done.value("ok").toBool()) return statusBar()->showMessage(uiText("Kinetica", "Создание: ") + done.value("error").toString(), 6000);
            builder_->selectMany({uint32_t(done.value("id").toInt())});
        });
        out.push_back(a);
    }
    return out;
}

QAction* MainWindow::createAction(const CreateWhat& what, const QIcon& icon, const QString& text, const QString& tip, const QString& name) {
    auto* a = new QAction(icon, text, this);
    a->setObjectName("create_" + name);
    a->setToolTip(tip);
    connect(a, &QAction::triggered, this, [this, what] { startCreating(what); });
    return a;
}

// A shape chosen with the magnet «На грань» on is what the magnet puts next: the choice and the action stay two (SurfaceMagnet.h).
void MainWindow::startCreating(const CreateWhat& what) {
    if (!builder_->editing()) return statusBar()->showMessage(uiText("Kinetica", "Создавать можно в режиме правки — остановите сцену"), 6000);
    if (what.kind == CreateWhat::Kind::Shape) surface_->setShape(what.shape);
    if (what.kind == CreateWhat::Kind::Shape && surface_->active()) return;
    magnet_->setActive(false);
    joint_->setActive(false);
    surface_->setActive(false);
    statusBar()->clearMessage(); // the hint line says what the mouse does now
    view_->setCreateMode(true, what);
    view_->setFocus(); // Esc and Backspace go to the view at once
}

// The thing made with the mouse as one call of the API, the line a script would write: one undo step, a
// line in the console and the journal; the window selects it.
void MainWindow::addDrawn(const CreateWhat& what, const ke::Vector3& position, const ke::Vector3& size, const ke::Vector3& target, const ke::Vector3& axis) {
    const auto array = [](const ke::Vector3& v) { return QJsonArray{double(v.x), double(v.y), double(v.z)}; };
    QString op = "scene_add", py;
    QJsonObject args;
    if (what.kind == CreateWhat::Kind::Shape) {
        args = {{"shape", shapeWord(what.shape)}, {"position", array(position)}, {"size", array(size)}};
        py = QString("scene.add(\"%1\", position=%2, size=%3").arg(shapeWord(what.shape), tuple(position), tuple(size));
        if (!ke::FaceFrame(axis).flat()) args["axis"] = array(axis), py += ", axis=" + tuple(axis); // drawn on a slanted face
        py += ")";
    } else if (what.kind == CreateWhat::Kind::Light) {
        op = "scene_add_light";
        args = {{"kind", lightWord(what.light)}, {"position", array(position)}};
        py = QString("scene.add_light(\"%1\", position=%2").arg(lightWord(what.light), tuple(position));
        if (what.light != ke::LightKind::Point) args["target"] = array(target), py += ", target=" + tuple(target); // a lamp shines everywhere
        py += ")";
    } else {
        op = "scene_add_camera";
        args = {{"eye", array(position)}, {"target", array(target)}};
        py = QString("scene.add_camera(eye=%1, target=%2").arg(tuple(position), tuple(target));
        if (what.target) { // the object the aim lies on, seen from the camera: its target; else the point
            args["kind"] = "target", py += ", kind=\"target\"";
            const ke::Vector3 along = target - position;
            const float far = ke::length(along);
            const std::vector<PickHit> hits = far > 0 ? view_->pickAll(Ray{position, along / far}) : std::vector<PickHit>();
            const auto first = std::min_element(hits.begin(), hits.end(), [](const PickHit& a, const PickHit& b) { return a.t < b.t; });
            if (first != hits.end() && std::fabs(first->t - far) < 0.02f) args["at"] = int(first->id), py += QString(", at=%1").arg(first->id);
        }
        py += ")";
    }
    const bool joined = !what.joint.isEmpty(), mirrored = ke::length2(what.mirror) > 0.0f;
    const bool shape = what.kind == CreateWhat::Kind::Shape;
    if ((shape && (!drawRigid_.isEmpty() || !drawCollider_.isEmpty())) || (what.on && (joined || mirrored))) { // the magnet's phrase: the shape, the joint that holds it, its mirror image - one step
        QJsonArray steps{QJsonObject{{"as", "shape"}, {"op", op}, {"args", args}}};
        if (shape) {
            const ke::Entity fresh;
            appendPhysicsChoice(steps, "$shape", fresh, RoleIcon::Rigid, drawRigid_);
            appendPhysicsChoice(steps, "$shape", fresh, RoleIcon::Collider, drawCollider_);
        }
        const int jointStep = steps.size();
        if (joined) { // on the face, under the shape's centre (a round one's on its axis); about the axis the magnet picked (A)
            const ke::Vector3 anchor = what.jointAnchor(position);
            steps.append(QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"independent", true}, {"a", "$shape"}, {"b", int(what.on)}, {"type", what.joint},
                                                                                      {"anchor", array(anchor)}, {"axis", array(what.jointAxis)}}}});
        }
        if (mirrored)
            steps.append(QJsonObject{{"op", "scene_mirror"}, {"args", QJsonObject{{"ids", QJsonArray{"$shape"}}, {"normal", array(what.mirror)}, {"point", array(what.mirrorAt)}}}});
        const QJsonObject done = ops_->runNow("scene_batch", {{"ops", steps}});
        if (!done.value("ok").toBool()) return statusBar()->showMessage(uiText("Kinetica", "Создание: ") + done.value("error").toString(), 6000);
        const QJsonArray results = done.value("results").toArray();
        builder_->selectMany({uint32_t(results.first().toObject().value("id").toInt())});
        if (const QString note = joined ? results.at(jointStep).toObject().value("note").toString() : QString(); !note.isEmpty()) statusBar()->showMessage(note, 6000);
        return;
    }
    args["_py"] = py;
    const QJsonObject done = ops_->runNow(op, args);
    if (!done.value("ok").toBool()) statusBar()->showMessage(uiText("Kinetica", "Создание: ") + done.value("error").toString(), 6000);
}

// "Свет ▾" opens its three lights at once (no second click on an arrow); "Камера" beside it. Each is placed
// with the mouse: where it stands, how high, where it looks.
void MainWindow::addLightButtons(QToolBar* tb) {
    auto* lights = new QToolButton;
    lights->setObjectName("lightsButton");
    lights->setText(uiText("Kinetica", "Свет ▾"));
    lights->setIcon(sceneIcon(SceneIcon::Bulb, 48));
    lights->setIconSize(tb->iconSize());
    lights->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    lights->setToolTip(uiText("Kinetica", "Свет: солнце, лампа или прожектор. Физика его не видит — он для глаза и скриншотов"));
    lights->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(lights);
    menu->setToolTipsVisible(true);
    const char* tips[] = {uiText("Kinetica", "Солнце: место, высота, куда светит — важно только направление; с тенями"),
                          uiText("Kinetica", "Лампа: место, затем высота; светит во все стороны"), uiText("Kinetica", "Прожектор: место, высота, куда светит — конус света")};
    for (int k = 0; k < 3; ++k) {
        CreateWhat what;
        what.kind = CreateWhat::Kind::Light;
        what.light = ke::LightKind(k);
        menu->addAction(createAction(what, sceneIcon(lightIcon(what.light), 48), lightName(what.light), tips[k], lightWord(what.light)));
    }
    lights->setMenu(menu);
    tb->addWidget(lights);
    createButtons_.push_back(lights);
    // Two kinds: a free camera looks where it is turned; a target camera always looks at its
    // target - the object its third click aims at (a robot's gripper: the camera follows it in play), or a point.
    auto* cameras = new QToolButton;
    cameras->setObjectName("camerasButton");
    cameras->setText(uiText("Kinetica", "Камера ▾"));
    cameras->setIcon(sceneIcon(SceneIcon::Camera, 48));
    cameras->setIconSize(tb->iconSize());
    cameras->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    cameras->setPopupMode(QToolButton::InstantPopup);
    cameras->setToolTip(uiText("Kinetica", "Камера: свободная или с целью. Место, высота, куда смотрит. Через неё — вид и скриншоты"));
    auto* cameraMenu = new QMenu(cameras);
    CreateWhat camera, aimed;
    camera.kind = aimed.kind = CreateWhat::Kind::Camera;
    aimed.target = true;
    cameraMenu->addAction(createAction(camera, sceneIcon(SceneIcon::Camera, 48), uiText("Kinetica", "Свободная камера"),
                                       uiText("Kinetica", "Свободная: смотрит туда, куда повёрнута. Место, высота, куда смотрит"), "camera"));
    cameraMenu->addAction(createAction(aimed, sceneIcon(SceneIcon::Camera, 48), uiText("Kinetica", "Камера с целью"),
                                       uiText("Kinetica", "С целью: всегда смотрит на цель — объект под третьим щелчком (схват робота: камера следит за ним в игре) "
                                       "или точку. Двигаете камеру — она продолжает смотреть на цель"), "camera_target"));
    cameras->setMenu(cameraMenu);
    tb->addWidget(cameras);
    createButtons_.push_back(cameras);
}

// «Приём ▾»: a sensor has no shape of its own - it is put on the selected shape (a face toward the view) or on the
// joint the shape hangs on, as a property.
void MainWindow::addSensorButton(QToolBar* tb) {
    auto* sensors = new QToolButton;
    const auto [menu, why] = roleList(tb, sensors, "sensorsButton", uiText("Kinetica", "Приём ▾"), deviceIcon(DeviceIcon::Sensor, 48),
                                      uiText("Kinetica", "Приём — датчики: читают мир и отдают показания (статья 17). На выбранное тело или на его сочленение, без своей формы"));
    const std::vector<QAction*>& kinds = builder_->sensorActions();
    why->setObjectName("sensorsWhy");
    menu->addSection(uiText("Kinetica", "На тело"));
    for (int k : {1, 10, 9, 8, 2, 7, 11, 6, 3}) // IMU, GNSS, barometer, optical flow, sonar, lidar, camera, stereo, touch (SceneBuilder::sensorActions: the kinds in their order)
        if (size_t(k) < kinds.size()) menu->addAction(kinds[size_t(k)]);
    menu->addSection(uiText("Kinetica", "На сочленение тела"));
    for (int k : {0, 4, 12, 5}) // encoder, wrench, current, effort (the true one last: for checking)
        if (size_t(k) < kinds.size()) menu->addAction(kinds[size_t(k)]);
    connect(menu, &QMenu::aboutToShow, builder_, &SceneBuilder::updateSensorActions);
    connect(menu, &QMenu::aboutToShow, this, [this, why] { // after the items are set: the first one's reason, when none that needs a body is on
        const std::vector<QAction*>& kinds = builder_->sensorActions();
        const auto needsBody = [](QAction* a) { const int k = a->data().toInt(); return k != int(ke::SensorKind::Camera) && k != int(ke::SensorKind::Stereo); }; // a camera stands free
        const bool none = std::none_of(kinds.begin(), kinds.end(), [&](QAction* a) { return needsBody(a) && a->isEnabled(); });
        why->setText(none && !kinds.empty() ? kinds.front()->toolTip() : QString());
        why->setVisible(none);
    });
    // Before the click, the place: the item under the cursor shows in the view where it will sit and which way it looks.
    connect(menu, &QMenu::hovered, this, [this](QAction* a) {
        view_->clearDrawings("ghost:sensor");
        ke::Vector3 at, look;
        if (!a->isEnabled() || a->data().isNull() || !builder_->sensorPreview(ke::SensorKind(a->data().toInt()), at, look)) return;
        Viewport::Drawing dot, ray;
        dot.points = {at}, dot.size = 12, dot.colour = QColor(110, 205, 255);
        const ke::Vector3 tip = at + look * 0.15f;
        ray.segments = {at.x, at.y, at.z, 0, tip.x, tip.y, tip.z, 0}, ray.colour = dot.colour, ray.size = 3;
        view_->setDrawing("ghost:sensor dot", std::move(dot)), view_->setDrawing("ghost:sensor ray", std::move(ray));
    });
    connect(menu, &QMenu::aboutToHide, this, [this] { view_->clearDrawings("ghost:sensor"); });
    createButtons_.push_back(sensors);
}

// The joint the selection names: a selected joint itself, or the one the single selected body hangs on (none: nullptr).
static const ke::JointObject* jointOfSelection(const SceneBuilder& b) {
    if (b.selection().size() != 1) return nullptr;
    const uint32_t id = b.selection().front();
    for (const ke::JointObject& j : b.graph().joints)
        if (j.id == id || j.a == id) return &j;
    return nullptr;
}

// The active selected body (none: nullptr) - the one a composition goes on.
static const ke::Entity* selectedBody(const SceneBuilder& b) { return b.selectedId() ? ke::findEntity(b.graph(), b.selectedId()) : nullptr; }

// A role list's item: its action and why the selection takes it not ("": it does). The run checks the same reason itself:
// the self-test and Ctrl+K trigger an item with no menu opened.
struct RoleItem {
    QAction* action;
    std::function<QString()> misfit;
};

// Each item greyed with its reason, and the first reason over the menu when every item is grey.
static void refreshRoleItems(const std::vector<RoleItem>& items, QAction* why) {
    QString first;
    bool any = false;
    for (const RoleItem& i : items) {
        const QString misfit = i.misfit();
        i.action->setEnabled(misfit.isEmpty());
        i.action->setToolTip(misfit.isEmpty() ? i.action->data().toString() : misfit);
        any = any || misfit.isEmpty();
        if (first.isEmpty()) first = misfit;
    }
    why->setText(first);
    why->setVisible(!any && !first.isEmpty());
}

// One item of a role list: an action named for the self-test, its tip kept in its data, its run refused with its reason.
static void addRoleItem(QMenu* menu, std::vector<RoleItem>& items, QStatusBar* bar, const char* name, const QIcon& icon, const QString& text, const QString& tip,
                        std::function<QString()> misfit, std::function<void()> run) {
    QAction* a = menu->addAction(icon, text);
    a->setObjectName(name);
    a->setData(tip);
    a->setToolTip(tip);
    QObject::connect(a, &QAction::triggered, bar, [misfit, run, bar] {
        if (const QString why = misfit(); !why.isEmpty()) return bar->showMessage(why, 6000);
        run();
    });
    items.push_back({a, std::move(misfit)});
}

// A role list's item ran: its one operation, and why it did not go in the status bar.
void MainWindow::runRoleOp(const QString& op, const QJsonObject& args) {
    const QJsonObject r = ops_->runNow(op, args);
    if (!r.value("ok").toBool(true) || r.contains("error")) statusBar()->showMessage(r.value("error").toString(), 6000);
}

// «Действие ▾» (constitution, article 18): what takes a command and acts on the world - a DC motor on the selected body's
// joint (turning a hinge or moving a slider; its gearbox and numbers in the joint's card) and the driver with a battery that
// feeds it. Each item one core operation: assembly_drive, assembly_power.
void MainWindow::addActionButton(QToolBar* tb) {
    auto* button = new QToolButton;
    const auto [menu, why] = roleList(tb, button, "actionsButton", uiText("Kinetica", "Действие ▾"), svgIcon("joints/rotary-motor", 48),
                                      uiText("Kinetica", "Приводы сочленений, питание и излучение поверхности"));
    auto items = std::make_shared<std::vector<RoleItem>>();
    const auto run = [this](const QString& op, const QJsonObject& args) { runRoleOp(op, args); };
    const QString noJoint = uiText("Kinetica", "Выберите сочленение или тело, которое на нём висит");
    const auto motorOn = [this, noJoint](bool turn) {
        return [this, noJoint, turn]() -> QString {
            const ke::JointObject* j = jointOfSelection(*builder_);
            if (!j) return noJoint;
            const int k = ke::mainFreedom(*j);
            if (k < 0 || (k >= ke::DofRx) != turn) return turn ? uiText("Kinetica", "Это сочленение не вращается: мотору вращения нужен шарнир")
                                                               : uiText("Kinetica", "Это сочленение не ходит: линейному мотору нужен ползун");
            return QString();
        };
    };
    // A small 12 V gear motor (stall K N U / R = 3 N m, 20 rad/s with no load) and a linear one (25 N, 2.4 m/s): the
    // numbers stand in the joint's card, its gearbox too.
    addRoleItem(menu, *items, statusBar(), "addMotorTurn", svgIcon("joints/rotary-motor", 48), uiText("Kinetica", "Мотор вращения — на шарнир"),
                uiText("Kinetica", "Мотор постоянного тока 12 В с редуктором 30 : 1 (упор 3 Н·м) на сочленение; команда — скважность его драйвера"),
                motorOn(true), [this, run] {
                    run("assembly_drive", {{"joint", int(jointOfSelection(*builder_)->id)}, {"kind", "dcmotor"}, {"voltage", 12}, {"resistance", 2.4},
                                           {"constant", 0.02}, {"ratio", 30}});
                });
    addRoleItem(menu, *items, statusBar(), "addMotorLinear", svgIcon("joints/linear-actuator", 48), uiText("Kinetica", "Линейный мотор — на ползун"),
                uiText("Kinetica", "Линейный мотор постоянного тока 12 В (упор 25 Н) на ползун; команда — скважность его драйвера"),
                motorOn(false), [this, run] {
                    run("assembly_drive", {{"joint", int(jointOfSelection(*builder_)->id)}, {"kind", "dcmotor"}, {"voltage", 12}, {"resistance", 2.4}, {"constant", 5}});
                });
    menu->addSection(uiText("Kinetica", "Свет"));
    addRoleItem(menu, *items, statusBar(), "addEmission", sceneIcon(lightIcon(ke::LightKind::Point), 32), uiText("Kinetica", "Излучение"),
                uiText("Kinetica", "Светится сама поверхность. Цвет и интенсивность задаются в инспекторе."),
                [this]() -> QString {
                    bool missing = false;
                    for (uint32_t id : builder_->selection()) {
                        const auto* e = ke::findEntity(builder_->graph(), id);
                        if (!e || ke::isHandle(*e)) return uiText("Kinetica", "Выберите геометрию");
                        if (!ke::resolveInstance(builder_->graph(), *e).emission.enabled) missing = true;
                    }
                    if (builder_->selection().empty()) return uiText("Kinetica", "Выберите геометрию");
                    return missing ? QString() : uiText("Kinetica", "Излучение уже добавлено");
                }, [this, run] {
                    QJsonArray steps;
                    std::set<uint32_t> seen;
                    for (uint32_t id : builder_->selection()) {
                        const uint32_t master = builder_->masterOf(id);
                        const auto* e = ke::findEntity(builder_->graph(), master);
                        if (!e || e->emission.enabled || !seen.insert(master).second) continue;
                        const QJsonObject args{{"id", int(master)}, {"line", "emission"}, {"key", "intensity"}, {"values", QJsonArray{1}}};
                        steps.append(QJsonObject{{"op", "scene_set"}, {"args", args}});
                    }
                    if (steps.size() == 1) run("scene_set", steps.first().toObject()["args"].toObject());
                    else if (!steps.isEmpty()) run("scene_batch", {{"ops", steps}});
                });
    menu->addSection(uiText("Kinetica", "Питание"));
    addRoleItem(menu, *items, statusBar(), "addDriver", deviceIcon(DeviceIcon::Driver, 48), uiText("Kinetica", "Драйвер с батареей"),
                uiText("Kinetica", "H-мост от батареи сцены (нет батареи — появится 3S) к мотору сочленения: скважность, ток, заряд"),
                [this, noJoint]() -> QString {
                    const ke::JointObject* j = jointOfSelection(*builder_);
                    if (!j) return noJoint;
                    const int k = ke::mainFreedom(*j);
                    if (k < 0 || !(j->dof[k].drive.constant > 0)) return uiText("Kinetica", "Сначала мотор постоянного тока на это сочленение");
                    for (const ke::DriverObject& d : builder_->graph().drivers)
                        if (d.joint == j->id) return uiText("Kinetica", "У этого мотора уже есть драйвер");
                    return QString();
                },
                [this, run] { run("assembly_power", {{"joint", int(jointOfSelection(*builder_)->id)}}); });
    connect(menu, &QMenu::aboutToShow, this, [items, why = why] { refreshRoleItems(*items, why); });
    createButtons_.push_back(button);
}

// «Композиция ▾» (constitution, article 19): a few parts with their links in one undo step, laid out again in the scene's
// tree - a joint with its servo, a motor wheel, a stereo camera in its housing. Not whole scenes: an assembly kept as a
// scene file (a car, a stand) is a scene, not a composition of operators.
void MainWindow::addCompositionButton(QToolBar* tb) {
    auto* button = new QToolButton;
    const auto [menu, why] = roleList(tb, button, "compositionButton", uiText("Kinetica", "Композиция ▾"), deviceIcon(DeviceIcon::Composition, 48),
                                      uiText("Kinetica", "Композиция — части со связями и кодом одним шагом отмены (статья 19); в дереве сцены видны её части"));
    auto items = std::make_shared<std::vector<RoleItem>>();
    const auto run = [this](const QString& op, const QJsonObject& args) { runRoleOp(op, args); };
    const auto oneBody = [this]() -> QString {
        const ke::Entity* e = selectedBody(*builder_);
        return e && builder_->selection().size() <= 2 ? QString() : uiText("Kinetica", "Выберите тело: композиция встанет на него");
    };
    const auto array = [](const ke::Vector3& v) { return QJsonArray{v.x, v.y, v.z}; };
    // The servo of parts on the selected joint: a geared DC motor, its driver with a battery, an encoder of 500 lines and
    // the driver board's PID from the encoder's counts to the duty, holding the joint where it stands - one scene_batch.
    addRoleItem(menu, *items, statusBar(), "addServoOfParts", svgIcon("joints/rotary-motor", 48), uiText("Kinetica", "Серво: мотор + энкодер + PID"),
                uiText("Kinetica", "На сочленение выбранного тела: мотор 12 В с редуктором 30 : 1, драйвер с батареей, энкодер на 500 линий и PID на плате драйвера - "
                                   "держит угол по счёту энкодера, как настоящее серво; цель - командой драйверу (target), числа PID - в строке loop драйвера"),
                [this]() -> QString {
                    const ke::JointObject* j = jointOfSelection(*builder_);
                    if (!j) return uiText("Kinetica", "Выберите сочленение или тело, которое на нём висит");
                    const int k = ke::mainFreedom(*j);
                    return k >= ke::DofRx ? QString() : uiText("Kinetica", "Серво вращения - на шарнир: у этого сочленения нет поворота");
                },
                [this, run] {
                    const int joint = int(jointOfSelection(*builder_)->id);
                    const auto loop = [](const char* key, QJsonValue v) {
                        return QJsonObject{{"op", "scene_set"}, {"args", QJsonObject{{"id", "$driver"}, {"line", "loop"}, {"key", key}, {"values", QJsonArray{v}}}}};
                    };
                    run("scene_batch", {{"ops", QJsonArray{
                        QJsonObject{{"op", "assembly_drive"}, {"args", QJsonObject{{"joint", joint}, {"kind", "dcmotor"}, {"voltage", 12}, {"resistance", 2.4},
                                                                                     {"constant", 0.02}, {"ratio", 30}}}},
                        QJsonObject{{"as", "driver"}, {"op", "assembly_power"}, {"args", QJsonObject{{"joint", joint}}}},
                        QJsonObject{{"as", "encoder"}, {"op", "assembly_encoder"}, {"args", QJsonObject{{"joint", joint}, {"lines", 500}}}},
                        loop("sensor", "$encoder"), loop("kp", 2), loop("kd", 0.05),
                        loop("deadband", 2 * 3.14159265358979 / 2000), loop("d_hz", 50)}}}); // one count still, the derivative calmed: no dither
                });
    addRoleItem(menu, *items, statusBar(), "addServoJoint", svgIcon("joints/hinge", 48), uiText("Kinetica", "Сустав с идеальным серво"),
                uiText("Kinetica", "Шарнир и серво, настроенное под то, что он несёт; к миру или ко второму выбранному телу. Серво идеальное: держит угол по "
                                   "истине физики, без энкодера - для проверки; как настоящее - «Серво: мотор + энкодер + PID»"),
                oneBody, [this, run] {
                    const std::vector<uint32_t>& s = builder_->selection();
                    const uint32_t a = selectedBody(*builder_)->id, b = s.size() == 2 ? (s[0] == a ? s[1] : s[0]) : 0;
                    run("assembly_actuator", {{"kind", "rotary"}, {"a", int(a)}, {"b", int(b)}});
                });
    addRoleItem(menu, *items, statusBar(), "addMotorWheel", svgIcon("joints/cylinder", 48), uiText("Kinetica", "Мотор-колесо"),
                uiText("Kinetica", "Колесо с амортизатором, мотором, энкодером, драйвером и батареей на бок тела, ближний к виду"),
                oneBody, [this, run] {
                    const ke::Entity* e = selectedBody(*builder_);
                    ke::Vector3 at, look, p;
                    ke::Quaternion q;
                    builder_->sensorPreview(ke::SensorKind::Sonar, at, look);
                    ke::worldPose(builder_->graph(), *e, p, q);
                    const ke::Vector3 local = q.conjugate().rotate(look); // the body's own frame: left is its -z
                    run("assembly_wheel", {{"target", int(e->id)}, {"side", local.z < 0 ? "left" : "right"}, {"encoder", 500}, {"power", true}});
                });
    addRoleItem(menu, *items, statusBar(), "addHousedCamera", deviceIcon(DeviceIcon::Stereo, 48), uiText("Kinetica", "Стереокамера в корпусе"),
                uiText("Kinetica", "Корпус, крепление и стереопара на грань тела, обращённую к виду"),
                oneBody, [this, run, array] {
                    ke::Vector3 at, look;
                    builder_->sensorPreview(ke::SensorKind::Stereo, at, look);
                    run("assembly_camera", {{"target", int(selectedBody(*builder_)->id)}, {"point", array(at)}, {"normal", array(look)}});
                });
    connect(menu, &QMenu::aboutToShow, this, [items, why = why] { refreshRoleItems(*items, why); });
    createButtons_.push_back(button);
}

// "Рендер ▾": how the 3D view is drawn while a person works - «Быстро» or «Красиво», the picture on the button is the one that is on - and, below, the pictures made for
// output: the traced snapshot and the animation. A choice of this run: never written to the settings, the view starts quick.
void MainWindow::addRenderButton(QToolBar* tb) {
    auto* render = new QToolButton;
    render->setObjectName("renderButton");
    render->setText(uiText("Kinetica", "Рендер ▾"));
    render->setIconSize(tb->iconSize());
    render->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    render->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(render);
    menu->setToolTipsVisible(true);
    auto* icons = new MenuIcons(28); // as the sensors' menu: a picture at 16 px is a smudge
    icons->setParent(menu);
    menu->setStyle(icons);
    auto* choices = new QActionGroup(this);
    // One of the three is always on; the key of «Каркас» pressed again goes back to the way the view was drawn before it
    choices->setExclusionPolicy(QActionGroup::ExclusionPolicy::ExclusiveOptional);
    const auto before = std::make_shared<QAction*>(nullptr);
    const auto add = [&](const char* name, RenderIcon icon, const QString& text, const QString& tip, Viewport::RenderQuality quality, bool checked) {
        QAction* action = menu->addAction(renderIcon(icon, 28), text);
        action->setObjectName(name);
        action->setToolTip(tip);
        action->setCheckable(true);
        action->setChecked(checked);
        choices->addAction(action);
        const auto show = [render, icon, text] { // the button says which way is on
            render->setIcon(renderIcon(icon, 48));
            render->setToolTip(QString(uiText("Kinetica", "Рендер: %1. Как рисуется вид, пока вы работаете; ниже - снимок окна и видео: картинки для вывода лучами")).arg(text.toLower()));
        };
        if (checked) show();
        connect(action, &QAction::toggled, this, [this, quality, show, action, choices, before](bool on) {
            if (!on) {
                QTimer::singleShot(0, this, [=] { // after the group has settled: none on - this one again, or what «Каркас» replaced
                    if (!choices->checkedAction()) (quality == Viewport::RenderQuality::Wire && *before ? *before : action)->setChecked(true);
                });
                return;
            }
            if (quality != Viewport::RenderQuality::Wire) *before = action;
            if (view_) view_->setRenderQuality(quality);
            show();
        });
    };
    menu->addSection(uiText("Kinetica", "Для работы"));
    add("qualityQuick", RenderIcon::Quick, uiText("Kinetica", "Быстро"), uiText("Kinetica", "Сцена как она есть: самое лёгкое для видеокарты"), Viewport::RenderQuality::Quick, true);
    add("qualityBeautiful", RenderIcon::Beautiful, uiText("Kinetica", "Красиво"),
        uiText("Kinetica", "Те же кадры через цепочку шейдеров: тень в складках, свечение вокруг бликов, гладкие края. Несколько миллисекунд видеокарты свыше"),
        Viewport::RenderQuality::Beautiful, false);
    add("qualityWire", RenderIcon::Wire, uiText("Kinetica", "Каркас"),
        uiText("Kinetica", "Только рёбра тел, без заливки: видно, что внутри и позади, - как Wireframe в Blender и 3ds Max. Ещё раз Alt+Z - назад"),
        Viewport::RenderQuality::Wire, false);
    QAction* wire = choices->actions().last();
    wire->setShortcut(QKeySequence("Alt+Z")); // Blender's key for seeing through; plain Z locks the gizmo's axis
    addAction(wire);                          // the key works with the menu shut
    menu->addSection(uiText("Kinetica", "На выход"));
    QAction* traced = menu->addAction(svgIcon("render/still-frame", 28), uiText("Kinetica", "Снимок «точно»…"));
    traced->setObjectName("tracedPicture");
    traced->setToolTip(uiText("Kinetica", "Вид, нарисованный лучами: мягкие тени, отражения в линзах и на блестящем. Секунды на кадр, окно не ждёт; в живой вид не идёт"));
    connect(traced, &QAction::triggered, this, &MainWindow::tracedPicture);
    QAction* animation = menu->addAction(renderIcon(RenderIcon::Output, 28), uiText("Kinetica", "Анимация…"));
    animation->setObjectName("animationRender");
    animation->setToolTip(uiText("Kinetica", "Активная секвенция по кадрам в файлы frame_0001.png и дальше: лучами - точно и долго, или как в окне - быстро. Видео из них собирают потом"));
    connect(animation, &QAction::triggered, this, &MainWindow::animationRender);
    render->setMenu(menu);
    tb->addWidget(render);
    createButtons_.push_back(render); // narrows with the shapes on a narrow window
}

// "Отразить ▾": the selected parts' mirror images (scene_mirror) - with their joints, those to the body they hang on too - in a
// plane through the centre of that body: left to right, front to back, top to bottom. One step to undo; the images selected.
// With «На грань» on, a plane is held instead - a word of the magnet's phrase, the button pressed: each shape it puts gets its
// image too; the same plane again, or the magnet off, lets it go.
void MainWindow::addMirrorButton(QToolBar* tb) {
    auto* mirror = new QToolButton;
    mirror->setObjectName("mirrorButton");
    mirror->setText(uiText("Kinetica", "Отразить ▾"));
    mirror->setIcon(svgIcon("tools/mirror", 48));
    mirror->setIconSize(tb->iconSize());
    mirror->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    mirror->setToolTip(uiText("Kinetica", "Зеркальные копии выбранных деталей вместе с их суставами — и с теми, что держат их на кузове: "
                                          "одна ступица с колесом даёт другую сторону. Плоскость — через центр того, на чём они держатся"));
    mirror->setPopupMode(QToolButton::InstantPopup);
    mirror->setCheckable(true); // pressed while held by the magnet's phrase
    auto* menu = new QMenu(mirror);
    struct Plane { const char* name; const char* text; double x, y, z; };
    const Plane planes[] = {{"mirrorZ", uiText("Kinetica", "Слева направо (поперёк Z)"), 0, 0, 1},
                            {"mirrorX", uiText("Kinetica", "Спереди назад (поперёк X)"), 1, 0, 0},
                            {"mirrorY", uiText("Kinetica", "Сверху вниз (поперёк Y)"), 0, 1, 0}};
    for (const Plane& p : planes) {
        auto* a = menu->addAction(p.text);
        a->setObjectName(p.name);
        connect(a, &QAction::triggered, this, [this, mirror, normal = QJsonArray{p.x, p.y, p.z}] {
            if (surface_->active()) { // a word of the magnet's phrase: held, or let go when held already
                const ke::Vector3 n(float(normal[0].toDouble()), float(normal[1].toDouble()), float(normal[2].toDouble()));
                const bool same = mirror->isChecked() && mirror->property("held").value<QJsonArray>() == normal;
                mirror->setChecked(!same), mirror->setProperty("held", same ? QJsonArray() : normal);
                return surface_->setMirror(same ? ke::Vector3(0.0f) : n);
            }
            if (!builder_->editing()) return statusBar()->showMessage(uiText("Kinetica", "Отражать можно в режиме правки — остановите сцену"), 6000);
            const std::vector<uint32_t> picked = builder_->orderedSelection();
            // a joint alone is no part: it is mirrored with the parts it holds (a tester read «no object 7» here)
            if (std::none_of(picked.begin(), picked.end(), [this](uint32_t id) { return ke::findObject(builder_->graph(), id) != nullptr; }))
                return statusBar()->showMessage(uiText("Kinetica", "Отразить: выделите детали — суставы между ними отразятся вместе с ними"), 6000);
            const QJsonObject done = ops_->runNow("scene_mirror", {{"normal", normal}});
            if (!done.value("ok").toBool()) statusBar()->showMessage(uiText("Kinetica", "Отразить: ") + done.value("error").toString(), 6000);
        });
    }
    mirror->setMenu(menu);
    connect(surface_, &SurfaceMagnet::wordsChanged, mirror, [this, mirror](bool takes) { // a force or a rope is not mirrored: greys
        mirror->setEnabled(takes || !surface_->active());
        if (!takes) mirror->setChecked(false), mirror->setProperty("held", QJsonArray());
    });
    tb->addWidget(mirror);
    createButtons_.push_back(mirror);
}

// "Сила ▾": the five forces, each added at once (over the selection, else at the scene's centre), like a sensor - or, the
// magnet «На грань» on, put by it where a click on a body says (SurfaceMagnet::setForce).
void MainWindow::addForceButton(QToolBar* tb) {
    auto* forces = new QToolButton;
    forces->setObjectName("forcesButton");
    forces->setText(uiText("Kinetica", "Сила ▾"));
    forces->setIcon(sceneIcon(SceneIcon::Force, 48));
    forces->setIconSize(tb->iconSize());
    forces->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    forces->setToolTip(uiText("Kinetica", "Сила: толчок или взрыв разом, тяга или притяжение всё время, момент крутит тело. Действует на тела, пока идёт мир"));
    forces->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(forces);
    menu->setToolTipsVisible(true);
    auto* icons = new MenuIcons(28); // the four differ by small marks: at 16 px they are lost
    icons->setParent(menu);
    menu->setStyle(icons);
    struct Kind { const char* name; ke::ForceShape shape; ke::ForceMode mode; const char* text; };
    const Kind kinds[] = {
        {"addForcePush", ke::ForceShape::Directional, ke::ForceMode::Impulse, uiText("Kinetica", "Толчок")},
        {"addForceThrust", ke::ForceShape::Directional, ke::ForceMode::Constant, uiText("Kinetica", "Тяга")},
        {"addForceTorque", ke::ForceShape::Torque, ke::ForceMode::Constant, uiText("Kinetica", "Момент")},
        {"addForceBlast", ke::ForceShape::Radial, ke::ForceMode::Impulse, uiText("Kinetica", "Взрыв")},
        {"addForcePull", ke::ForceShape::Radial, ke::ForceMode::Constant, uiText("Kinetica", "Притяжение")}};
    const char* tips[] = {uiText("Kinetica", "Разовый импульс выбранному телу, Н·с"), uiText("Kinetica", "Постоянная сила на выбранном теле, Н"),
                          uiText("Kinetica", "Вращающий момент выбранного тела вокруг оси +Y момента, Н·м"),
                          uiText("Kinetica", "Разовый импульс от точки телам в радиусе, Н·с"), uiText("Kinetica", "Постоянная сила к точке на тела в радиусе, Н")};
    for (int k = 0; k < 5; ++k) { // on a body, then a field round a point
        if (k == 3) menu->addSeparator();
        auto* a = menu->addAction(sceneIcon(forceIcon(kinds[k].shape, kinds[k].mode), 48), kinds[k].text);
        a->setObjectName(kinds[k].name);
        a->setToolTip(tips[k]);
        connect(a, &QAction::triggered, this, [this, shape = kinds[k].shape, mode = kinds[k].mode] { // the magnet «На грань» on: what it puts next
            if (surface_->active()) return surface_->setForce(shape, mode);
            builder_->addForce(shape, mode);
        });
    }
    menu->addSeparator(); // between two points, drawn by the magnet
    for (const bool spring : {false, true}) {
        auto* a = menu->addAction(sceneIcon(spring ? SceneIcon::Spring : SceneIcon::Rope, 48), spring ? uiText("Kinetica", "Пружина") : uiText("Kinetica", "Трос"));
        a->setObjectName(spring ? "addSpring" : "addRope");
        a->setToolTip(spring ? uiText("Kinetica", "Пружина между двумя точками: тянет их к своей длине в покое. Магнитом: от грани тела протяните к опоре или в воздух")
                             : uiText("Kinetica", "Трос между двумя точками: не пускает дальше своей длины, ближе провисает. Магнитом: от грани тела протяните к опоре или в воздух"));
        connect(a, &QAction::triggered, this, [this, spring] { surface_->setTether(spring); });
    }
    forces->setMenu(menu);
    tb->addWidget(forces);
    createButtons_.push_back(forces);
}

// One step of giving up room (see the head of the file): 0 every caption, roomy; 1 every caption,
// tight; 2 the create buttons icons only; 3 run / step / undo too; 4 icons of 32 px instead of 48.
void MainWindow::setToolbarLevel(int level) {
    const int icon = level >= 4 ? 32 : 48;
    createBar_->setIconSize(QSize(icon, icon));
    for (QToolButton* b : createButtons_) {
        if (!b) continue;
        b->setIconSize(QSize(icon, icon));
        setLook(b, level >= 1, level >= 2);
    }
    for (QToolButton* b : runButtons_) {
        if (!b) continue;
        b->setIconSize(QSize(icon, icon));
        setLook(b, level >= 1, level >= 3);
    }
}

// The first step at which the whole bar fits the window's width.
void MainWindow::fitMainToolbar() {
    if (!createBar_) return;
    const int room = width() - 8; // the bar's own frame
    for (int level = 0; level <= 4; ++level) {
        setToolbarLevel(level);
        createBar_->layout()->invalidate();
        if (createBar_->sizeHint().width() <= room) return;
    }
}

void MainWindow::resizeEvent(QResizeEvent* e) {
    QMainWindow::resizeEvent(e);
    if (e->size().width() != e->oldSize().width()) fitMainToolbar();
}
