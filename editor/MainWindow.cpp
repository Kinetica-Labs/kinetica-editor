// The main window (see MainWindow.h): the 3D view in the middle, the scene builder on the right,
// the Sequencer, the readings and plots and the API console at the bottom. This file builds the actions, the menus and the docks, and
// runs the automation of the command line (a scene, frames, a screenshot).
// Other parts of the window live in MainWindowStart.cpp (the first minute), MainWindowControls.cpp
// (keys, mouse schemes, many objects), MainWindowToolbar.cpp (the top bar) and MainWindowPlay.cpp
// (the simulation status row, K, Ctrl+K, the white-window check).
#include "MainWindow.h"
#include "Settings.h"
#include "SettingsDialog.h"
#include "KeySheet.h"
#include "CodeEditor.h"
#include "ControllerKeys.h"
#include <utility>
#include "Icons.h"

#include "RunHooks.h"
#include "PluginHost.h"
#include "EditorOps.h"
#include "UiLanguage.h"

#include "Icons.h"
#include "PlotPanel.h"
#include "SceneBuilder.h"
#include "SequencerPanel.h"
#include "Viewport.h"
#include "StereoPanel.h"
#include "SignalPanel.h"

#include "core/Probe.h"
#include "LabPanel.h"
#include "scene/Assembly.h"

#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QLabel>
#include <QPushButton>
#include <QHBoxLayout>
#include <QFrame>
#include <QMenu>
#include <QTreeWidget>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QProcess>
#include <QScrollArea>
#include <QSplitter>
#include <memory>
#include <QSettings>
#include <QDir>
#include <QStatusBar>
#include <QStyle>
#include <QTabBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>

using namespace ke;
using Snap = Frame;

MainWindow::MainWindow() {
    setWindowTitle("Kinetica Editor");
    ctrl_ = std::make_unique<SimController>();

    view_ = new Viewport(this);
    connect(view_, &Viewport::contactDemandChanged, this, &MainWindow::updateChannelRequests);
    auto* workspace = new QWidget(this);
    auto* workspaceLayout = new QVBoxLayout(workspace);
    workspaceLayout->setContentsMargins(0, 0, 0, 0); workspaceLayout->setSpacing(0);
    workspaceLayout->addWidget(view_, 1);
    setCentralWidget(workspace);
    connectViewport();
    buildActions();
    buildResultsDock();
    // The right column (scene list, inspector) runs the full height, like the panels of a 3D package.
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
    setCorner(Qt::TopRightCorner, Qt::RightDockWidgetArea);
    buildSceneBuilderDock();
    connectSceneBuilder();
    buildOperators();
    controllerKeys_ = new ControllerKeys(ops_, builder_, this);
    connect(controllerKeys_, &ControllerKeys::changed, this, &MainWindow::updateSimulationBar);
    showStartCard(); // the empty scene's card, made now: hidden until the scene is empty
    showPlayCard();  // and the opened scene's next step
    buildConsoleDock();
    buildTerminalDock();
    buildSequencerDock();
    buildPlugins();
    buildLayoutActions();
    buildLaboratory(); // before the tool shelf: its button «Лаборатория» sits at the shelf's foot
    buildMainToolbar();
    buildToolShelf();
    addLayoutButtons(); // after every dock and the shelf: the switches of the panels (MainWindowLayout.cpp)
    buildSceneMenu();
    buildEditMenu();
    buildControlsMenu();
    buildCamerasMenu();
    buildCameraPicker();
    buildPlayExtras();
    connectViewportControls();
    connectPlots();         // the plots with the Laboratory's timeline and the selected object
    setGraphsVisible(true); // a tab of the bottom panel from the start (a core research tool), the Sequencer in front
    if (auto* sequencer = findChild<QDockWidget*>("sequencerDock")) sequencer->raise();

    onModeChanged();

    timer_ = new QTimer(this);
    connect(timer_, &QTimer::timeout, this, &MainWindow::poll);
    timer_->start(15);
    poll();
}

// What the 3D view asks of the simulation: the mouse's hand (pick with the cursor ray, drag the target,
// release: ke::RobotWorld::grab), and a restart without the GPU when OpenGL 3 is missing.
void MainWindow::connectViewport() {
    connect(view_, &Viewport::openGLUnsupported, this, [this](QString renderer) {
        auto answer = QMessageBox::question(
            this, "OpenGL",
            QString(uiText("Kinetica", "Видеокарта или драйвер не поддерживает OpenGL 3.0 (%1).\n\n"
                    "Перезапустить программу в программном режиме? Всё будет рисоваться процессором "
                    "(медленнее, но работает на любом ПК).")).arg(renderer));
        if (answer != QMessageBox::Yes) return;
        QStringList args = QCoreApplication::arguments().mid(1);
        args << "--software-gl";
        QProcess::startDetached(QCoreApplication::applicationFilePath(), args);
        qApp->quit();
    });
    connect(view_, &Viewport::impulseRequested, this, [this](uint32_t id, Vector3 point, Vector3 impulse) {
        const auto vec = [](const Vector3& v) { return QJsonArray{double(v.x), double(v.y), double(v.z)}; };
        ops_->run("sim_impulse", {{"body", double(id)}, {"point", vec(point)}, {"impulse", vec(impulse)}},
                  [this](const QJsonObject& r) {
                      if (!r.value("ok").toBool()) statusBar()->showMessage(r.value("error").toString(), 4000);
                  }, "ui");
    });
    connect(view_, &Viewport::grabStarted, this, [this](int body, Vector3 p) {
        ctrl_->post([body, p](Simulation& s) {
            if (s.robot()) s.robot()->grab(*s.physics(), body, p);
        }, "grab");
    });
    connect(view_, &Viewport::grabMoved, this, [this](Vector3 t) {
        ctrl_->post([t](Simulation& s) {
            if (s.robot()) s.robot()->setGrabTarget(t);
        }, "grab");
    });
    connect(view_, &Viewport::grabReleased, this, [this] {
        ctrl_->post([](Simulation& s) {
            if (s.robot()) s.robot()->releaseGrab(*s.physics());
        }, "grab");
    });
}

MainWindow::~MainWindow() {
    timer_->stop();
    // ~QWidget hides the docks and the rest after this body: their signals must not reach a MainWindow that is gone
    // (UBSan: a member called on an object already a plain QWidget).
    for (QObject* child : findChildren<QObject*>()) child->disconnect(this);
    delete std::exchange(plugins_, nullptr); // before the operations it unhooks itself from (children go in the order made)
    ctrl_->setLockstep(nullptr); // no frame handed to the plugins' hooks any more, so their wire may go:
    runHooks_.reset();           // its thread ends here, and with it the answers that reach for the simulation
    ctrl_.reset(); // stop the simulation thread before the widgets go away
}

// ---------------------------------------------------------------------------
// Toolbar & menu
// ---------------------------------------------------------------------------
void MainWindow::buildActions() {
    buildRunActions();
    buildMenus();
}

// Пуск, Пауза, Стоп (and Шаг in the menu): shared toolbar and menu actions.
void MainWindow::buildRunActions() {
    // Edit -> play -> stop: the builder's scene is only simulated while it plays.
    playAct_ = new QAction(controlIcon(ControlIcon::Play, 48), uiText("Kinetica", "Пуск"), this);
    playAct_->setShortcut(Qt::Key_Space);
    playAct_->setToolTip(uiText("Kinetica", "Пуск (пробел): физика оживает — сцена строится из того, что нарисовано"));
    connect(playAct_, &QAction::triggered, this, &MainWindow::togglePlay);
    playAct_->setObjectName("actionPlay");
    pauseAct_ = new QAction(controlIcon(ControlIcon::Pause, 48), uiText("Kinetica", "Пауза"), this);
    pauseAct_->setObjectName("actionPause");
    pauseAct_->setShortcut(Qt::Key_Space);
    pauseAct_->setToolTip(uiText("Kinetica", "Пауза (пробел)"));
    connect(pauseAct_, &QAction::triggered, this, [this] { builder_->pause(); });
    stopAct_ = new QAction(controlIcon(ControlIcon::Stop, 48), uiText("Kinetica", "Стоп"), this);
    stopAct_->setObjectName("actionStop");
    stopAct_->setShortcut(QKeySequence("Shift+Space"));
    stopAct_->setToolTip(uiText("Kinetica", "Стоп (Shift+пробел): назад к правке — сцена такая, какой её нарисовали"));
    connect(stopAct_, &QAction::triggered, this, [this] { builder_->stop(); });

    buildRecordAction();
    stepAct_ = new QAction(controlIcon(ControlIcon::Step, 48), uiText("Kinetica", "Шаг"), this);
    stepAct_->setShortcut(Qt::Key_Period);
    stepAct_->setToolTip(uiText("Kinetica", "Один кадр (.)"));
    connect(stepAct_, &QAction::triggered, this, [this] { builder_->step(); });
}

// The menu bar: Файл (import, export, screenshot), Симуляция, Вид (filled later), Справка.
void MainWindow::buildMenus() {
    auto* importAct = new QAction(style()->standardIcon(QStyle::SP_DialogOpenButton), uiText("Kinetica", "Импорт…"), this);
    importAct->setShortcut(QKeySequence("Ctrl+I")); // Ctrl+O opens a scene (menu "Сцена")
    importAct->setToolTip(uiText("Kinetica", "Модель OBJ или STL как новый объект, робот URDF и форматы плагинов; файл можно и перетащить в вид"));
    connect(importAct, &QAction::triggered, this, &MainWindow::importModel);
    auto* exportAct = new QAction(uiText("Kinetica", "Экспорт…"), this);
    exportAct->setObjectName("actionExport");
    exportAct->setToolTip(uiText("Kinetica", "Сцена в формат другой программы: робот URDF и форматы плагинов"));
    connect(exportAct, &QAction::triggered, this, &MainWindow::exportScene);
    auto* scriptAct = new QAction(uiText("Kinetica", "Выполнить скрипт…"), this);
    scriptAct->setObjectName("actionRunScript");
    scriptAct->setToolTip(uiText("Kinetica", "Файл Python, который строит или меняет сцену: пример кодом. Всё, что он сделал, — один шаг отмены"));
    connect(scriptAct, &QAction::triggered, this, &MainWindow::runScript);
    auto* stopScriptAct = new QAction(uiText("Kinetica", "Остановить скрипт"), this);
    stopScriptAct->setObjectName("actionStopScript");
    stopScriptAct->setToolTip(uiText("Kinetica", "Прервать скрипт, который сейчас идёт: всё, что он успел сделать, отменяется"));
    stopScriptAct->setEnabled(false); // lit while a script runs (ScriptRunner::running)
    connect(stopScriptAct, &QAction::triggered, this, [this] { ops_->run("script_stop", {}, [](const QJsonObject&) {}, "ui"); });
    auto* csvAct = new QAction(uiText("Kinetica", "Экспорт всех каналов CSV…"), this);
    csvAct->setToolTip(uiText("Kinetica", "Всё, что записано за прогон, по столбцу на канал; только нарисованное — «Сохранить CSV» под графиками"));
    csvAct->setShortcut(QKeySequence("Ctrl+E"));
    connect(csvAct, &QAction::triggered, this, &MainWindow::exportCsv);

    auto* file = menuBar()->addMenu(uiText("Kinetica", "&Файл"));
    file->setObjectName("fileMenu");
    file->addAction(importAct);
    file->addAction(exportAct);
    file->addAction(scriptAct);
    file->addAction(stopScriptAct);
    file->addAction(csvAct);
    addScreenshotActions(file);
    file->addSeparator();
    // Kinetica as a tool of an AI assistant of this computer - Claude, ChatGPT and Codex: found and connected here.
    auto* assistants = file->addAction(uiText("Kinetica", "Подключить ИИ-ассистентов…"), this, &MainWindow::openAssistants);
    assistants->setObjectName("fileAssistants");
    assistants->setToolTip(uiText("Kinetica", "Claude, ChatGPT и Codex на этом компьютере: Kinetica — их инструмент, вы просите в чате ассистента"));
    file->addSeparator();
    auto* settingsAct = file->addAction(uiText("Kinetica", "Настройки…"), QKeySequence(Qt::CTRL | Qt::Key_Comma), this, [this] { SettingsDialog::open(*ops_, this); });
    settingsAct->setObjectName("actionSettings");
    file->addSeparator();
    file->addAction(uiText("Kinetica", "Выход"), QKeySequence::Quit, this, &QWidget::close);

    auto* sim = menuBar()->addMenu(uiText("Kinetica", "&Симуляция"));
    sim->setObjectName("simulationMenu");
    for (QAction* a : {playAct_, recordAct_, pauseAct_, stopAct_, stepAct_}) sim->addAction(a);
    auto* rt = sim->addAction(uiText("Kinetica", "Не быстрее реального времени"));
    rt->setCheckable(true);
    rt->setChecked(true);
    connect(rt, &QAction::toggled, this, [this](bool on) { ctrl_->setRealtimeLimit(on); });

    auto* viewMenu = menuBar()->addMenu(uiText("Kinetica", "&Вид"));
    viewMenu->setObjectName("viewMenu");
    viewMenu->addSeparator();

    auto* settings = menuBar()->addMenu(uiText("Kinetica", "Настройки"));
    settings->setObjectName("settingsMenu");
    settings->addAction(settingsAct); // the window of them all, first
    settings->addSeparator();
    auto* language = settings->addMenu(uiText("Kinetica", "Язык"));
    language->setObjectName("languageMenu");
    auto* languages = new QActionGroup(language);
    const auto addLanguage = [&](const QString& code, const QString& label) {
        auto* action = language->addAction(label);
        action->setObjectName("language_" + code);
        languages->addAction(action);
        action->setCheckable(true);
        action->setChecked(code == UiLanguage::active());
        connect(action, &QAction::triggered, this, [this, code] {
            if (code == UiLanguage::active()) return;
            QTimer::singleShot(0, this, [this, code] { changeLanguage(code); });
        });
    };
    addLanguage("ru", "Русский");
    addLanguage("en", "English");
    auto* codeEditor = settings->addAction(uiText("Kinetica", "Редактор кода…"));
    codeEditor->setObjectName("actionCodeEditor");
    connect(codeEditor, &QAction::triggered, this, [this] {
        if (configureCodeEditor(this)) builder_->refreshCodeEditorShortcuts();
    });
    auto* games = settings->addAction(uiText("Kinetica", "Папка собранных игр…"));
    games->setObjectName("gamesFolder");
    connect(games, &QAction::triggered, this, [this] { // game_build copies each game there (QSettings games/folder)
        const QString now = settingValue(*settingSpec("games/folder")).toString();
        const QString chosen = QFileDialog::getExistingDirectory(this, uiText("Kinetica", "Папка собранных игр"), now);
        if (chosen.isEmpty()) return;
        QSettings().setValue("games/folder", chosen);
        statusBar()->showMessage(QString(uiText("Kinetica", "Собранные игры кладутся в %1")).arg(chosen), 8000);
    });
    // The orange plate and the console that open while an agent or a script drives the window (showDrivenByApi): a person recording the screen turns them off.
    auto* plate = settings->addAction(uiText("Kinetica", "Плашка «Агент управляет»"));
    plate->setObjectName("agentPlate");
    plate->setCheckable(true);
    plate->setChecked(QSettings().value("ui/agentPlate", true).toBool());
    plate->setToolTip(uiText("Kinetica", "Оранжевая плашка над видом, консоль и «[АГЕНТ]» в заголовке, пока редактором управляет агент или скрипт через API. "
                                         "Выключите, если пишете экран: плашки в кадре не будет, но и предупреждения тоже"));
    connect(plate, &QAction::toggled, this, [](bool on) { QSettings().setValue("ui/agentPlate", on); });

    auto* help = menuBar()->addMenu(uiText("Kinetica", "&Справка"));
    help->setObjectName("helpMenu");
    help->addAction(uiText("Kinetica", "Управление и методы"), QKeySequence::HelpContents, this, &MainWindow::showHelp);
    QAction* keys = help->addAction(uiText("Kinetica", "Клавиши"), this, [this] { showKeySheet(this, view_->controlScheme()); });
    keys->setObjectName("actionKeys");
    keys->setShortcuts({QKeySequence(Qt::Key_Question), QKeySequence("Shift+/")}); // ? as in Figma, GitHub, Gmail
    help->addAction(uiText("Kinetica", "О программе"), this, &MainWindow::showAbout);
}

void MainWindow::buildLayoutActions() {
    graphsAct_ = new QAction(uiText("Kinetica", "Графики"), this);
    graphsAct_->setObjectName("actionGraphs");
    graphsAct_->setCheckable(true);
    graphsAct_->setShortcut(QKeySequence("F9")); // Ctrl+G is Group
    graphsAct_->setToolTip(uiText("Kinetica", "Графики внизу (F9): любая величина сцены во времени"));
    connect(graphsAct_, &QAction::toggled, this, &MainWindow::setGraphsVisible);
    collidersAct_ = new QAction(roleIcon(RoleIcon::Collider, 20), uiText("Kinetica", "Коллайдеры всех тел"), this);
    collidersAct_->setObjectName("actionColliders");
    collidersAct_->setCheckable(true);
    collidersAct_->setToolTip(uiText("Kinetica", "Чем сталкивается каждое тело — то, что видит физика: зелёный каркас поверх модели (серый — у неподвижных). "
                              "Выбранное тело показывает свой всегда"));
    connect(collidersAct_, &QAction::toggled, builder_, &SceneBuilder::setShowAllColliders);
    collidersAct_->setChecked(true); // on from the start: what the physics collides with is seen (a person asked for it)
    auto* hud = new QAction(uiText("Kinetica", "Производительность"), this);
    hud->setObjectName("actionHud");
    hud->setCheckable(true);
    hud->setChecked(view_->showHud());
    hud->setShortcut(QKeySequence(Qt::Key_F3));
    hud->setToolTip(uiText("Kinetica", "Табличка в углу вида (F3): кадров в секунду крупно, график последних кадров, время рисования и шага физики, "
                    "скорость против реального времени, кто рисует — видеокарта или процессор"));
    connect(hud, &QAction::triggered, this, [this](bool on) { ops_->run("view_hud", {{"on", on}}, [](const QJsonObject&) {}, "ui"); });
    auto* follow = new QAction(uiText("Kinetica", "Следить за выделенным"), this);
    follow->setObjectName("actionFollowSelected");
    follow->setCheckable(true);
    follow->setShortcut(QKeySequence("Shift+F"));
    follow->setToolTip(uiText("Kinetica", "Камера держит выбранное тело в центре, пока мир играет, — сейчас или с ▶; вращать и приближать её можно. "
                                          "Ещё раз, Esc, F или Home — свой вид"));
    connect(follow, &QAction::triggered, this, [this, follow](bool on) {
        if (on && !builder_->selectedId()) {
            follow->setChecked(false);
            return statusBar()->showMessage(uiText("Kinetica", "Выберите тело, за которым следить"), 4000);
        }
        ops_->run("view_follow", {{"body", on ? int(builder_->selectedId()) : 0}}, [this, follow](const QJsonObject& r) {
            follow->setChecked(view_->followWish() != 0);
            if (!r.value("ok").toBool()) statusBar()->showMessage(r.value("error").toString(), 4000);
        }, "ui");
    });
    connect(view_, &Viewport::followChanged, follow, [follow](uint32_t body) { follow->setChecked(body != 0); });
    auto* chase = new QAction(uiText("Kinetica", "Камера преследования"), this);
    chase->setObjectName("actionChaseCamera");
    chase->setCheckable(true);
    chase->setToolTip(uiText("Kinetica", "Следя за телом, камера держится позади него по курсу и плавно догоняет повороты, как в гонках; "
                                         "мышью её можно повернуть вокруг тела"));
    connect(chase, &QAction::triggered, this, [this, chase](bool on) {
        ops_->run("view_follow", {{"body", int(view_->followWish())}, {"chase", on}}, [this, chase](const QJsonObject&) { chase->setChecked(view_->chase()); }, "ui");
    });
    QMenu* viewMenu = menuBar()->findChild<QMenu*>("viewMenu");
    viewMenu->addSeparator();
    viewMenu->addAction(follow);
    viewMenu->addAction(chase);
    viewMenu->addAction(hud);
    viewMenu->addAction(collidersAct_);
    viewMenu->addAction(graphsAct_);
}

void MainWindow::setGraphsVisible(bool on) {
    settingGraphs_ = true;
    if (auto* dock = findChild<QDockWidget*>("resultsDock")) {
        const bool opening = on && !dock->isVisible();
        dock->setVisible(on);
        if (on) dock->raise(); // shares its place with the Sequencer and the console: asked for, it comes in front
        // opened, room for a curve: a third of the window at least - a 207 px panel left the plot under 100 px
        if (opening && dock->height() < height() / 3) resizeDocks({dock}, {height() / 3}, Qt::Vertical);
    }
    graphsAct_->setChecked(on);
    settingGraphs_ = false;
    updateChannelRequests(); // the scene's channels are measured while the plots are open
}

void MainWindow::togglePlay() {
    if (builder_->mode() == SceneBuilder::Mode::Playing) builder_->pause();
    else builder_->play();
}

// Edit mode and pause share the viewport's edit tools (select, gizmo); on pause they work on the
// simulation as it stands, and a drag reaches it on release.
void MainWindow::onModeChanged() {
    const bool edit = builder_->editing(), gizmo = builder_->gizmoAllowed();
    const SceneBuilder::Mode m = builder_->mode();
    view_->setEditMode(gizmo);
    if (edit) view_->clearPlayDrawings(); // Stop: the run's pictures go with it
    playAct_->setEnabled(m != SceneBuilder::Mode::Playing);
    pauseAct_->setEnabled(m == SceneBuilder::Mode::Playing);
    QAction* next = m == SceneBuilder::Mode::Playing ? pauseAct_ : playAct_;
    if (playPauseButton_ && playPauseButton_->defaultAction() != next) {
        playPauseButton_->removeAction(playPauseButton_->defaultAction());
        playPauseButton_->setDefaultAction(next);
    }
    stopAct_->setEnabled(!edit);
    syncRecord();
    syncControllers();
    updateToolShelf();
    updateSimulationBar();
}

// The right click of the edit mode, a quad menu: an object under the cursor that is
// not selected is selected first (the same click rules), then the menu opens at the cursor.
void MainWindow::showEditContextMenu(const QPointF& pos) {
    const uint32_t under = view_->pickEntity(view_->camera().screenRay(pos, view_->size()));
    if (under && !builder_->drawnSelected(under)) view_->clickSelect(pos, false);
    QMenu* menu = buildEditContextMenu();
    menu->exec(view_->mapToGlobal(pos.toPoint()));
    menu->deleteLater();
}

QMenu* MainWindow::buildEditContextMenu() {
    auto* menu = new QMenu(this);
    for (QAction* a : toolGroup_->actions()) menu->addAction(a); // the toolbar's own actions: one state
    // One switch, the shelf's «Глоб./Лок.» in words (it was a section of two with English in brackets).
    QAction* local = menu->addAction(uiText("Kinetica", "Оси объекта"), this, [this](bool on) { localAct_->setChecked(on); });
    local->setObjectName("menuLocalAxes");
    local->setCheckable(true);
    local->setChecked(localAct_->isChecked());
    local->setShortcut(Qt::Key_L);
    if (builder_->selectedId()) addObjectActions(menu);
    return menu;
}

QMenu* MainWindow::buildListContextMenu(uint32_t id) {
    const ke::SceneObject* o = builder_->object(id);
    if (!o) return nullptr;
    auto* menu = new QMenu(this);
    if (o->locked) { // not selectable: only what gives it back
        menu->addSection(builder_->objectTitle(id));
        addEyeAndLock(menu, id);
        return menu;
    }
    if (!builder_->isSelected(id)) builder_->select(id);
    addObjectActions(menu);
    auto* rename = new QAction(uiText("Kinetica", "Переименовать"), menu); // under its title, as in a file list
    rename->setShortcut(QKeySequence(Qt::Key_F2));
    connect(rename, &QAction::triggered, this, [this, id] { builder_->startRename(id); });
    menu->insertAction(menu->actions().value(1), rename);
    return menu;
}

void MainWindow::addEyeAndLock(QMenu* menu, uint32_t id) {
    const ke::SceneObject* o = builder_->object(id);
    menu->addAction(o->visible ? uiText("Kinetica", "Скрыть") : uiText("Kinetica", "Показать объект"), QKeySequence(Qt::Key_H), this, [this, id] { builder_->toggleVisible(id); });
    menu->addAction(o->locked ? uiText("Kinetica", "Разблокировать") : uiText("Kinetica", "Заблокировать"), this, [this, id] { builder_->toggleLocked(id); });
}

void MainWindow::addObjectActions(QMenu* menu) {
    const uint32_t id = builder_->selectedId();
    const ke::SceneObject* o = builder_->object(id);
    if (!o) return;
    const int n = int(builder_->selection().size());
    menu->addSection(n > 1 ? uiText("Kinetica", "Выбрано: ") + uiCount(n, UiCount::Object) : builder_->objectTitle(id));
    menu->addAction(uiText("Kinetica", "К выбранному"), QKeySequence(Qt::Key_F), this, [this] { builder_->frameSelected(); }); // «Показать» was also «unhide»
    menu->addAction(uiText("Kinetica", "Дублировать"), duplicateAct_->shortcut(), this, [this] { builder_->duplicateSelected(); });
    menu->addAction(uiText("Kinetica", "Удалить"), deleteAct_->shortcut(), this, [this] { builder_->removeSelected(); });
    addEyeAndLock(menu, id);
    addManyActions(menu);
    // The selection helpers and the components stay where they are found once: «Правка» and the inspector (a fourth way to
    // a component, «Роль ▸», did not open for a newcomer three times; the menu was twenty lines).
}

// The gizmo's tools: edit mode and pause; while the scene plays with an IK goal selected too - a handle, so
// the tool is Move if it was Select (the gizmo shows at once on a goal just made or clicked).
void MainWindow::updateToolShelf() {
    if (!toolGroup_ || !localAct_) return; // a selection before the shelf is built
    const bool gizmo = builder_->gizmoOnSelection();
    for (QAction* a : toolGroup_->actions()) a->setEnabled(gizmo);
    localAct_->setEnabled(gizmo);
    if (builder_->goalSelected() && view_->gizmo().mode() == GizmoMode::Select)
        if (auto* move = findChild<QAction*>("toolMove")) move->trigger();
}

void MainWindow::setTool(GizmoMode m) {
    static const char* tools[] = {"select", "move", "rotate", "scale"};
    if (view_->gizmo().mode() != m) // the tool shelf as code: editor.gizmo.tool = "rotate"
        builder_->sayAction("gizmo_set", QString("editor.gizmo.tool = \"%1\"").arg(tools[int(m)]), {{"tool", tools[int(m)]}});
    view_->setCreateMode(false); // a tool of the shelf ends drawing shapes, and a plugin's tool
    view_->setPluginTool({}, {});
    view_->gizmo().setMode(m);
    view_->gizmo().setHover(GizmoHandle::None);
    view_->update();
}

// The tool shelf at the left edge of the 3D view: select, move, rotate, scale, and
// whether the gizmo's axes are the world's or the object's own.
void MainWindow::buildToolShelf() {
    auto* tb = new QToolBar(uiText("Kinetica", "Инструменты"), this);
    tb->setObjectName("toolShelf");
    tb->setMovable(false);
    tb->setIconSize(QSize(28, 28));
    tb->setToolButtonStyle(Qt::ToolButtonIconOnly);
    addToolBar(Qt::LeftToolBarArea, tb);
    toolGroup_ = new QActionGroup(this);
    struct Tool { GizmoMode mode; ControlIcon icon; const char* name; const char* id; const char* key; const char* tip; };
    const Tool tools[] = {
        {GizmoMode::Select, ControlIcon::ToolSelect, uiText("Kinetica", "Выбор"), "toolSelect", "Q", uiText("Kinetica", "Выбор (Q): щелчок выбирает, ещё щелчок туда же — то, что позади")},
        {GizmoMode::Translate, ControlIcon::ToolMove, uiText("Kinetica", "Перемещение"), "toolMove", "W", uiText("Kinetica", "Перемещение (W): стрелки — по оси, квадраты — в плоскости, центр — свободно; Ctrl — шаг 0,1 м")},
        {GizmoMode::Rotate, ControlIcon::ToolRotate, uiText("Kinetica", "Вращение"), "toolRotate", "E", uiText("Kinetica", "Вращение (E): кольца — вокруг оси, внешнее — вокруг взгляда; Ctrl — шаг 15°")},
        {GizmoMode::Scale, ControlIcon::ToolScale, uiText("Kinetica", "Масштаб"), "toolScale", "R", uiText("Kinetica", "Масштаб (R): кубики — по оси, центр — целиком; Ctrl — шаг 10 %")}};
    for (const Tool& t : tools) {
        QAction* a = tb->addAction(controlIcon(t.icon, 28), t.name);
        a->setObjectName(t.id);
        a->setCheckable(true);
        a->setShortcut(QKeySequence(t.key));
        a->setToolTip(t.tip);
        a->setChecked(t.mode == GizmoMode::Translate);
        toolGroup_->addAction(a);
        const GizmoMode m = t.mode;
        connect(a, &QAction::triggered, this, [this, m] { setTool(m); });
    }
    tb->addSeparator();
    localAct_ = tb->addAction(uiText("Kinetica", "Глоб."));
    localAct_->setObjectName("toolLocal");
    localAct_->setCheckable(true);
    localAct_->setShortcut(Qt::Key_L);
    localAct_->setToolTip(uiText("Kinetica", "Оси гизмо (L): «Глоб.» — оси сцены, «Лок.» — оси самого объекта"));
    connect(localAct_, &QAction::toggled, this, [this](bool on) {
        builder_->sayAction("gizmo_set", QString("editor.gizmo.local = %1").arg(on ? "True" : "False"), {{"local", on}});
        view_->gizmo().setLocal(on);
        localAct_->setText(on ? uiText("Kinetica", "Лок.") : uiText("Kinetica", "Глоб.")); // not «Мир»: that is the inspector's tab of the world's physics
        view_->update();
    });
    // The ruler, a group of its own under a line - it measures and moves nothing: press on a point, drag to another, let
    // go - the line between them with its length, by view_measure, which the drag gives its two points; the line stays
    // until the next one or until the ruler is left.
    static const QString measure = "view_measure";
    tb->addSeparator();
    QAction* ruler = tb->addAction(controlIcon(ControlIcon::ToolRuler, 28), uiText("Kinetica", "Линейка"));
    ruler->setObjectName("toolRuler");
    ruler->setCheckable(true);
    ruler->setShortcut(QKeySequence("M"));
    ruler->setToolTip(uiText("Kinetica", "Линейка (M): нажмите на точку, тяните к другой, отпустите — линия и её длина; Esc — выход"));
    connect(ruler, &QAction::triggered, this, [this, ruler] {
        view_->setPluginTool(ruler->isChecked() ? measure : QString(), uiText("Kinetica", "Линейка"), true);
    });
    connect(view_, &Viewport::pluginToolChanged, ruler, [this, ruler](const QString& op) {
        ruler->setChecked(op == measure);
        if (op != measure && view_->hasDrawing("editor/ruler")) operators()->run(measure, {}, [](const QJsonObject&) {}, "ui");
    });
    // A goal's path by clicks (its card's «Путь: точки кликом»): the view's click tool, each click the goal's next point.
    static const QString pathOp = "assembly_path";
    connect(builder_, &SceneBuilder::pathClicksToggled, this, [this](bool on) {
        view_->setPluginTool(on ? pathOp : QString(), uiText("Kinetica", "Путь цели: щелчок — следующая точка на высоте цели"), false);
    });
    connect(view_, &Viewport::pluginToolChanged, builder_, [this](const QString& op) { builder_->setPathClicking(op == pathOp); });
    connect(view_, &Viewport::toolClicked, builder_, [this](const QString& op, ke::Vector3 point, ke::Vector3, uint32_t) {
        if (op == pathOp) builder_->addPathPoint(point);
    });
    connect(view_, &Viewport::toolDragged, this, [this](const QString& op, ke::Vector3 from, ke::Vector3, uint32_t, ke::Vector3 to, uint32_t) {
        const auto three = [](const ke::Vector3& v) { return QJsonArray{double(v.x), double(v.y), double(v.z)}; };
        if (op == measure) operators()->run(measure, {{"point", three(from)}, {"to", three(to)}}, [](const QJsonObject&) {}, "ui");
    });
    // The three eyes (view_show); the scene is untouched: the cards plugins and agents stand
    // in the frame (a film's step cards, titles, a part's glow), their labels in the scene (formulas, leaders, words over
    // the parts) marked Σ, and the editor's own marks (joints, sensors, lights, outlines, colliders; the gizmo is not one of them) marked
    // with the axes - all three off, the view is what a camera films.
    tb->addSeparator();
    enum class Eye { Cards, Labels, Marks, Signals };
    const auto eye = [](bool on, Eye kind) {
        QIcon icon = controlIcon(on ? ControlIcon::Visible : ControlIcon::Hidden, 28);
        if (kind == Eye::Cards) return icon;
        QPixmap pm = icon.pixmap(28, 28);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        if (kind == Eye::Signals) { // a sensor's fan of rays: what the robot senses
            for (const QPointF& to : {QPointF(27, 17), QPointF(28, 23), QPointF(26, 28)})
                p.setPen(QPen(QColor(120, 235, 140), 1.8)), p.drawLine(QPointF(17, 23), to);
            p.setPen(Qt::NoPen), p.setBrush(QColor(120, 235, 140));
            for (const QPointF& at : {QPointF(27, 17), QPointF(28, 23), QPointF(26, 28)}) p.drawEllipse(at, 1.6, 1.6);
        } else if (kind == Eye::Labels) {
            QFont f = p.font();
            f.setBold(true), f.setPixelSize(13);
            p.setFont(f), p.setPen(QColor(255, 214, 90));
            p.drawText(QRect(14, 13, 14, 15), Qt::AlignCenter, QString::fromUtf8("Σ"));
        } else { // the axes of a gizmo: x red, y green, z blue
            const QPointF o(18, 25);
            for (const auto& [to, colour] : {std::pair{QPointF(27, 25), QColor(235, 80, 70)}, {QPointF(18, 15), QColor(110, 205, 90)}, {QPointF(25, 19), QColor(90, 150, 240)}})
                p.setPen(QPen(colour, 2.2)), p.drawLine(o, to);
        }
        return QIcon(pm);
    };
    struct Switch { Eye kind; const char *name, *word, *label, *tip; };
    const Switch switches[] = {
        {Eye::Cards, "toolDrawings", "cards", QT_TRANSLATE_NOOP("Kinetica", "Карточки"),
         QT_TRANSLATE_NOOP("Kinetica", "Карточки поверх вида: плашки шагов, титры, свечение детали — показать или скрыть")},
        {Eye::Labels, "toolLabels", "labels", QT_TRANSLATE_NOOP("Kinetica", "Формулы и надписи"),
         QT_TRANSLATE_NOOP("Kinetica", "Формулы и надписи в сцене: выноски, формулы, подписи над деталями, линии плагинов — показать или скрыть")},
        {Eye::Marks, "toolMarks", "marks", QT_TRANSLATE_NOOP("Kinetica", "Метки редактора"),
         QT_TRANSLATE_NOOP("Kinetica", "Метки редактора: суставы и их связи, датчики, свет, камеры, обводка выбранного, каркасы коллайдеров — "
                                       "показать или скрыть (гизмо остаётся: оно для руки); все три глаза закрыты — вид как в кадре камеры")},
        {Eye::Signals, "toolSignals", "signals", QT_TRANSLATE_NOOP("Kinetica", "Сигналы датчиков"),
         QT_TRANSLATE_NOOP("Kinetica", "Что датчики чувствуют в мире: лучи и точки лидаров, луч сонара, сила касания. Выключено — не рисует ни один датчик; "
                                       "включено — рисуют те, у кого это включено в карточке. От меток не зависит")}};
    // One eye on the shelf, its three switches in its menu with their words (Blender's Overlays ▾): three near-alike eyes
    // in a column read as one icon three times, a tester could not tell them apart
    auto* seen = new QToolButton(tb);
    seen->setObjectName("toolSeen");
    seen->setPopupMode(QToolButton::InstantPopup);
    seen->setIconSize(QSize(28, 28));
    seen->setToolTip(uiText("Kinetica", "Что видно поверх вида: карточки, формулы и надписи, метки редактора, сигналы датчиков"));
    seen->setStyleSheet("QToolButton::menu-indicator { subcontrol-position: bottom right; width: 7px; }");
    auto* seenMenu = new QMenu(seen);
    seenMenu->setToolTipsVisible(true);
    seen->setMenu(seenMenu);
    tb->addWidget(seen);
    const auto seenIcon = [seen, seenMenu] { // the eye open while everything shows, shut when something is hidden
        const QList<QAction*> all = seenMenu->actions();
        seen->setIcon(controlIcon(std::all_of(all.begin(), all.end(), [](QAction* a) { return a->isChecked(); }) ? ControlIcon::Visible
                                                                                                                  : ControlIcon::Hidden, 28));
    };
    for (const Switch& sw : switches) {
        QAction* a = seenMenu->addAction(eye(true, sw.kind), uiText("Kinetica", sw.label));
        a->setObjectName(sw.name);
        a->setCheckable(true);
        a->setChecked(true);
        a->setToolTip(uiText("Kinetica", sw.tip));
        const Eye kind = sw.kind;
        const QString word = sw.word;
        connect(a, &QAction::toggled, this, [a, eye, kind, seenIcon](bool on) { a->setIcon(eye(on, kind)), seenIcon(); });
        connect(a, &QAction::triggered, this, [this, word](bool on) { operators()->run("view_show", {{word, on}}, [](const QJsonObject&) {}, "ui"); });
    }
    seenIcon();
    // What the engine sees, a group of its own under a line: «Лаборатория» (F8), the contact points (its layer, the same box as the
    // panel's) and the colliders' wireframes - where the eye finds them, not only in «Вид» (a person looked there twice)
    tb->addSeparator();
    labAct_->setIcon(panelIcon(PanelIcon::Laboratory, 28));
    tb->addAction(labAct_);
    QAction* contacts = tb->addAction(svgIcon("tools/contacts", 28), uiText("Kinetica", "Точки контакта"));
    contacts->setObjectName("toolContacts");
    contacts->setCheckable(true);
    contacts->setToolTip(uiText("Kinetica", "Точки контакта: где тела касаются, пока сцена идёт; щелчок по точке — её карточка в «Лаборатории»"));
    if (QCheckBox* box = lab_->layerBox(ke::DrawLayer::ContactPoints)) {
        contacts->setChecked(box->isChecked());
        connect(contacts, &QAction::triggered, box, &QCheckBox::setChecked);
        connect(box, &QCheckBox::toggled, contacts, &QAction::setChecked);
    }
    collidersAct_->setIcon(roleIcon(RoleIcon::Collider, 28));
    tb->addAction(collidersAct_);
    // The researcher's instrument, a group of its own: the world's angles over the view looked through a camera sensor, bent by its
    // lens - open only while looking through one (MainWindowControls.cpp)
    tb->addSeparator();
    QPixmap grid(56, 56);
    grid.fill(Qt::transparent);
    {
        QPainter p(&grid);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(QColor(205, 212, 224), 2.0));
        for (int k = 0; k < 4; ++k) { // a graticule bowed as a barrel lens bows it
            QPainterPath across, up;
            const qreal t = 10 + k * 12;
            across.moveTo(6, t), across.quadTo(28, t + (t < 28 ? -5 : 5), 50, t);
            up.moveTo(t, 6), up.quadTo(t + (t < 28 ? -5 : 5), 28, t, 50);
            p.drawPath(across), p.drawPath(up);
        }
        p.setPen(Qt::NoPen), p.setBrush(QColor(60, 66, 78)); // a camera in the corner, its glass blue
        p.drawRoundedRect(QRectF(30, 34, 24, 18), 4, 4);
        p.setBrush(QColor(205, 210, 218)), p.drawEllipse(QPointF(42, 43), 6.5, 6.5);
        p.setBrush(QColor(80, 140, 240)), p.drawEllipse(QPointF(42, 43), 4, 4);
    }
    grid.setDevicePixelRatio(2);
    QAction* lensGrid = tb->addAction(QIcon(grid), uiText("Kinetica", "Сетка линзы"));
    lensGrid->setObjectName("toolLensGrid");
    lensGrid->setCheckable(true);
    lensGrid->setToolTip(uiText("Kinetica", "Прибор вида: углы мира через каждые 10° поверх того, через что вы смотрите. У вида редактора и камеры сцены линии "
                                            "прямые, у камеры-датчика изогнуты её линзой — где в её кадре лежит «30° вправо»"));
    connect(lensGrid, &QAction::triggered, this, [this](bool on) { operators()->run("view_show", {{"lens_grid", on}}, [](const QJsonObject&) {}, "ui"); });
    setTool(GizmoMode::Translate);
}

// ---------------------------------------------------------------------------
// Scene builder ("Конструктор"): shapes with roles, saved as *.kscene
// ---------------------------------------------------------------------------
// One panel on the right with tabs: "Сцена" (the list of objects),
// "Объект" (the selected object: its card, its geometry, its components) and "Мир" (gravity, the
// solver); plugins add their panels as further tabs. Selecting an object turns to "Объект".
QScrollArea* MainWindow::scrolled(QWidget* content) {
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff); // the fields shrink, the panel never scrolls sideways
    scroll->setWidget(content);
    scroll->setMinimumWidth(340);
    return scroll;
}

void MainWindow::buildSceneBuilderDock() {
    builder_ = new SceneBuilder(ctrl_.get(), this);
    inspectorTabs_ = new QTabWidget;
    inspectorTabs_->setObjectName("inspectorTabs");
    // «Сцена»: the tree above and the selected object's card under it, a splitter between - the tree and what is picked
    // in it seen at once (Unity's Hierarchy and Inspector, Godot's Scene and Inspector); «Объект»: the card alone, the
    // whole height. One card: it moves to the tab shown.
    auto* card = scrolled(builder_->inspectorPanel());
    auto* split = new QSplitter(Qt::Vertical);
    split->setObjectName("sceneSplit");
    split->setChildrenCollapsible(false);
    split->addWidget(scrolled(builder_->sceneListPanel()));
    auto* under = new QWidget, *alone = new QWidget;
    for (QWidget* holder : {under, alone}) (new QVBoxLayout(holder))->setContentsMargins(0, 0, 0, 0);
    split->addWidget(under);
    split->setStretchFactor(0, 1), split->setStretchFactor(1, 2);
    split->setSizes({300, 600}); // the card two thirds: a tester scrolled it in its 270 px under a 400 px tree
    // Nothing selected, the card has nothing to say: the tree takes the height (a tester saw six rows over an empty card).
    // Something selected: the card two thirds again. Only when that changes - a split the person dragged stays.
    const auto fit = [split, picked = std::make_shared<int>(-1)](uint32_t id) {
        if (*picked == int(id != 0)) return;
        *picked = int(id != 0);
        QTimer::singleShot(0, split, [split, id] { // after the layout: the split's height is known
            const int total = split->height();
            split->setSizes(id ? QList<int>{total / 3, total - total / 3} : QList<int>{total - 90, 90});
        });
    };
    connect(builder_, &SceneBuilder::selectionChanged, split, fit);
    connect(builder_, &SceneBuilder::sceneFileChanged, split, [fit] { fit(0); }); // a scene opened: nothing selected in it
    // Another scene opened: the last run's plots were another robot's (a run's own stay after ■, to be studied)
    connect(builder_, &SceneBuilder::sceneFileChanged, this, [this] { if (plots_) plots_->clear(); });
    connect(builder_, &SceneBuilder::sceneFileChanged, this, [this](const QString& file) {
        sceneFresh_ = !file.isEmpty();
        showPlayCard();
    });
    connect(builder_, &SceneBuilder::selectionChanged, this, [this](uint32_t id) { if (id) sceneFresh_ = false, showPlayCard(); });
    connect(builder_, &SceneBuilder::modeChanged, this, [this] { if (!builder_->editing()) sceneFresh_ = false; showPlayCard(); });
    connect(builder_, &SceneBuilder::editSnapshot, this, &MainWindow::showStartCard);
    connect(builder_, &SceneBuilder::modeChanged, this, &MainWindow::showStartCard);
    under->layout()->addWidget(card);
    sceneTab_ = split, objectTab_ = alone, worldTab_ = scrolled(builder_->worldPanel());
    split->setProperty("tabKey", "scene"), alone->setProperty("tabKey", "object"), worldTab_->setProperty("tabKey", "world");
    inspectorTabs_->addTab(split, panelIcon(PanelIcon::Scene), uiText("Kinetica", "Сцена"));
    inspectorTabs_->addTab(alone, panelIcon(PanelIcon::Object), uiText("Kinetica", "Объект"));
    connect(inspectorTabs_, &QTabWidget::currentChanged, this, [this, under, alone, card](int tab) {
        if (QWidget* shown = inspectorTabs_->widget(tab); shown == sceneTab_ || shown == objectTab_) (shown == sceneTab_ ? under : alone)->layout()->addWidget(card);
    });
    inspectorTabs_->addTab(worldTab_, panelIcon(PanelIcon::World), uiText("Kinetica", "Мир"));
    auto* outputs = new SignalPanel(builder_);
    inspectorTabs_->addTab(outputs, panelIcon(PanelIcon::Signals), uiText("Kinetica", "Сигналы"));
    connect(outputs, &SignalPanel::requested, this, [this](const QJsonObject& args) {
        ops_->runNow("ui_show_signals", args);
    });
    // The tabs are dragged to the order the person wants (a plugin's panel first, say) and keep it the next time.
    inspectorTabs_->setMovable(true);
    connect(inspectorTabs_->tabBar(), &QTabBar::tabMoved, this, [this] {
        if (orderingTabs_) return;
        QStringList keys;
        for (int i = 0; i < inspectorTabs_->count(); ++i) keys << inspectorTabs_->widget(i)->property("tabKey").toString();
        QSettings().setValue("ui/inspectorTabs", keys);
    });
    inspectorTabs_->setTabToolTip(0, uiText("Kinetica", "Все объекты сцены"));
    inspectorTabs_->setTabToolTip(2, uiText("Kinetica", "Физика всей сцены: гравитация, шаг, контакты, суставы"));
    inspectorTabs_->setTabToolTip(1, uiText("Kinetica", "Выбранный объект: где стоит, как выглядит и что умеет"));
    inspectorTabs_->setTabToolTip(3, uiText("Kinetica", "Стереокамеры и выходы графа"));
    restoreTabOrder();
    auto* dock = new QDockWidget(uiText("Kinetica", "Инспектор"), this);
    dock->setObjectName("inspectorDock");
    dock->setWidget(inspectorTabs_);
    addDockWidget(Qt::RightDockWidgetArea, dock);
    menuBar()->findChild<QMenu*>("viewMenu")->addAction(dock->toggleViewAction());
    buildStereoDock(dock);
    outputs->setStereo(stereo_);
}

// «Стерео»: what a stereo camera of the scene sees and the depth found from it (StereoPanel.h), a tab beside the inspector, closed until asked for.
void MainWindow::buildStereoDock(QDockWidget* inspector) {
    stereo_ = new StereoPanel(view_, builder_, this);
    connect(stereo_, &StereoPanel::grayscaleRequested, this, [this](bool on) {
        ops_->runNow("sensor_watch", {{"grayscale", on}});
    });
    connect(stereo_, &StereoPanel::depthRequested, this, [this](const QString& source, const QString& engine) {
        const auto result = ops_->runNow("sensor_watch", {{"model", source}, {"engine", engine}});
        if (!result.value("ok").toBool()) {
            statusBar()->showMessage(result.value("error").toString(), 6000);
            return;
        }
        QSettings settings;
        settings.setValue("stereo/matcher", stereo_->matcherWord());
        settings.setValue("stereo/model", stereo_->modelFile());
    });
    connect(stereo_, &StereoPanel::saveRequested, this, &MainWindow::saveStereoFrame);
    auto* dock = new QDockWidget(uiText("Kinetica", "Стерео"), this);
    dock->setObjectName("stereoDock");
    dock->setWidget(stereo_);
    addDockWidget(Qt::RightDockWidgetArea, dock);
    tabifyDockWidget(inspector, dock);
    inspector->raise();
    dock->hide();
    // Not a check box: the window brings back its last layout, where the panel may already be open behind the inspector, and a toggle would then close
    // it. The entry always shows it and brings it to the front; the dock's own cross closes it.
    QAction* open = new QAction(uiText("Kinetica", "Стерео"), this);
    open->setObjectName("actionStereo");
    open->setToolTip(uiText("Kinetica", "Левый и правый глаз стереокамеры сцены и глубина, найденная по ним, тепловой картой"));
    const auto bringForward = [dock] {
        dock->show();
        QTimer::singleShot(0, dock, [dock] { dock->raise(); }); // after the layout has put it among the tabs
    };
    connect(open, &QAction::triggered, this, bringForward);
    menuBar()->findChild<QMenu*>("viewMenu")->addAction(open);
    connect(builder_, &SceneBuilder::showStereoRequested, this, bringForward); // a camera just made: what it sees is the point of making it
}

void MainWindow::connectSceneBuilder() {
    connect(builder_, &SceneBuilder::statusMessage, this, [this](const QString& text) { statusBar()->showMessage(text, 6000); });
    connect(builder_, &SceneBuilder::modeChanged, this, &MainWindow::onModeChanged);
    connect(builder_, &SceneBuilder::editSnapshot, this, [this](std::shared_ptr<const ke::Frame> s) {
        if (builder_->editing()) view_->setSnapshot(std::move(s));
    });
    connect(builder_, &SceneBuilder::highlightBodies, view_, &Viewport::setHighlightBodies);
    connect(builder_, &SceneBuilder::hoverBodies, view_, &Viewport::setHoverBodies);
    connect(builder_, &SceneBuilder::ghostBodies, view_, &Viewport::setGhostBodies);
    connect(builder_, &SceneBuilder::unpickableBodies, view_, &Viewport::setUnpickableBodies);
    connect(builder_, &SceneBuilder::gizmoTarget, view_, &Viewport::setGizmoTarget);
    connect(builder_, &SceneBuilder::frameRequested, this, [this](const ke::AABB& box) {
        view_->setFocusBox(box);
        if (!view_->lookingThrough()) view_->frameScene(); // through a camera, framing would move the camera
    });
    connect(builder_, &SceneBuilder::sceneMarkers, view_, &Viewport::setSceneMarkers);
    connect(builder_, &SceneBuilder::cameraView, view_, &Viewport::setLookThrough);
    // The collider mode says itself over the view, with its way out - a person did not know what took them back: Esc was
    // only in the status bar's line.
    auto* colliderBar = new QFrame(view_);
    colliderBar->setObjectName("colliderModeBar");
    colliderBar->setStyleSheet("#colliderModeBar { background: rgba(28, 74, 44, 235); border: 1px solid #6ee882; border-radius: 6px; }"
                               "#colliderModeBar QLabel { color: #e8ffe9; background: transparent; }"
                               "#colliderModeBar QPushButton { background: #2f7a45; color: #f0fff1; border: 1px solid #6ee882; "
                               "border-radius: 4px; font-weight: bold; padding: 3px 10px; }"
                               "#colliderModeBar QPushButton:hover { background: #3c9a58; }");
    auto* barRow = new QHBoxLayout(colliderBar);
    barRow->setContentsMargins(12, 5, 6, 5);
    auto* barText = new QLabel(colliderBar);
    auto* done = new QPushButton(uiText("Kinetica", "Готово (Esc)"), colliderBar);
    done->setObjectName("colliderModeDone");
    barRow->addWidget(barText);
    barRow->addWidget(done);
    colliderBar->hide();
    connect(done, &QPushButton::clicked, builder_, [this] { builder_->setColliderEdit(false); });
    connect(builder_, &SceneBuilder::colliderEditChanged, this, [this, colliderBar, barText](bool on) {
        colliderBar->setVisible(on);
        if (!on) return;
        barText->setText(uiText("Kinetica", "<b>Правка коллайдера</b> «") + builder_->objectTitle(builder_->selectedId()) +
                         uiText("Kinetica", "» — точки: размер, гизмо: место и поворот, модель не меняется"));
        colliderBar->adjustSize();
        colliderBar->move((view_->width() - colliderBar->width()) / 2, view_->height() - colliderBar->height() - 12); // the top: the hints
        colliderBar->raise();
    });
    connect(view_, &Viewport::shadowsLeftOut, this, &MainWindow::showShadowBudget);
    connect(view_, &Viewport::lookThroughMoved, builder_, &SceneBuilder::onViewMovedThroughCamera);
    builder_->setViewEye([this] {
        const QVector3D e = view_->camera().eye();
        return ke::Vector3(e.x(), e.y(), e.z());
    });
    connect(view_, &Viewport::imageDropped, builder_, &SceneBuilder::assignImage);
    connect(view_, &Viewport::fileDropped, this, &MainWindow::importFile); // a model or a robot dropped on the view
    view_->setOpensFile([this](const QString& file) {
        const QString lower = file.toLower();
        return lower.endsWith(".obj") || lower.endsWith(".stl") || (plugins_ && !plugins_->openerFor(file).isEmpty());
    });
    connect(view_, &Viewport::bodyClicked, builder_, &SceneBuilder::selectBody);
    connect(view_, &Viewport::goalDragged, builder_, &SceneBuilder::dragGoal);
    connect(view_, &Viewport::sensorClicked, builder_, [this](uint32_t id) { builder_->select(id); });
    connect(view_, &Viewport::entityClicked, builder_, &SceneBuilder::onEntityClicked);
    connect(view_, &Viewport::entityHovered, builder_, &SceneBuilder::onEntityHovered);
    connect(view_, &Viewport::gizmoStarted, builder_, &SceneBuilder::onGizmoStarted);
    connect(view_, &Viewport::gizmoMoved, builder_, &SceneBuilder::onGizmoMoved);
    connect(view_, &Viewport::gizmoFinished, builder_, &SceneBuilder::onGizmoFinished);
    connect(view_, &Viewport::gizmoCancelled, builder_, &SceneBuilder::onGizmoCancelled);
    connect(view_, &Viewport::cloneDragStarted, builder_, &SceneBuilder::onCloneDragStarted);
    connect(view_, &Viewport::cloneDragFinished, this, &MainWindow::showClonePopover);
    connect(view_, &Viewport::editContextMenu, this, &MainWindow::showEditContextMenu);
    if (auto* list = findChild<QTreeWidget*>("sceneList")) { // its right click: the row's object (a locked one is never selected)
        connect(list, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* row, int column) { // opens its card
            const ke::SceneObject* o = builder_->object(row->data(0, Qt::UserRole).toUInt());
            if (column == 0 && o && !o->locked) inspectorTabs_->setCurrentWidget(objectTab_);
        });
        list->setContextMenuPolicy(Qt::CustomContextMenu);
        connect(list, &QWidget::customContextMenuRequested, this, [this, list](const QPoint& at) {
            const QTreeWidgetItem* row = list->itemAt(at);
            if (QMenu* menu = row ? buildListContextMenu(row->data(0, Qt::UserRole).toUInt()) : nullptr) {
                menu->exec(list->viewport()->mapToGlobal(at));
                menu->deleteLater();
            }
        });
    }
    view_->setObjectPose([this](uint32_t id, ke::Vector3& position, ke::Quaternion& rotation) { return builder_->objectPoseNow(id, position, rotation); });
    // What the mouse ray hits: the authored shapes in edit mode, the simulated bodies on pause.
    view_->setEditPicker([this](const Ray& ray) {
        if (builder_->editing()) return builder_->pickAll(ray);
        std::vector<PickHit> hits;
        int body;
        ke::Vector3 hit;
        if (view_->pickAnyBody(ray, body, hit) && builder_->clickTarget(builder_->entityOfBody(body)))
            hits.push_back({builder_->clickTarget(builder_->entityOfBody(body)), ke::length(hit - ray.origin), hit, ""});
        return hits;
    });
    connect(builder_, &SceneBuilder::selectionChanged, this, [this](uint32_t id) {
        view_->setSelectedJoint(ke::findJoint(builder_->graph(), id) ? id : 0);
        uint32_t sensor = 0; // a sensor, or the eyes of the housing it rides on: drawn with its numbers
        for (const ke::SensorObject& s : builder_->graph().sensors)
            if (id != 0 && (s.id == id || (s.parent == id && s.kind == ke::SensorKind::Stereo && !sensor))) sensor = s.id;
        view_->setSelectedSensor(sensor);
        // selecting shows the object - unless it was picked in the scene list: the list stays, Ctrl+click adds the next row
        // («Сцена» shows the card under the tree: it stays)
        if (id != 0 && !builder_->pickingInList() && inspectorTabs_->currentWidget() != sceneTab_ &&
            inspectorTabs_->currentWidget()->property("tabKey") != "signals") inspectorTabs_->setCurrentWidget(objectTab_);
        updateToolShelf();
    });
    connect(builder_, &SceneBuilder::colliderGuides, view_, &Viewport::setColliderGuides);
    connect(builder_, &SceneBuilder::sensorSignals, view_, &Viewport::setSensorSignals);
    connect(builder_, &SceneBuilder::shapeHandles, view_, &Viewport::setShapeHandles);
    connect(view_, &Viewport::shapeHandleDragged, builder_, &SceneBuilder::onShapeHandle);
    connect(builder_, &SceneBuilder::pathLines, view_, &Viewport::setPathLines);
}

void MainWindow::buildSceneMenu() {
    auto* menu = new QMenu(uiText("Kinetica", "С&цена"), this);
    menu->addAction(uiText("Kinetica", "Новая пустая сцена"), QKeySequence::New, this, [this] {
        const size_t before = builder_->undoTaken();
        builder_->newScene();
        if (builder_->undoTaken() > before) statusBar()->showMessage(uiText("Kinetica", "Новая сцена. Прежняя не потеряна: Ctrl+Z вернёт её"), 10000);
    });
    menu->addAction(uiText("Kinetica", "Открыть…"), QKeySequence::Open, this, [this] {
        const QString path = QFileDialog::getOpenFileName(this, uiText("Kinetica", "Открыть сцену"), examplesDir(), uiText("Kinetica", "Сцена Kinetica (*.kscene)"));
        if (path.isEmpty()) return;
        QString error;
        if (!builder_->openFile(path, error)) QMessageBox::warning(this, uiText("Kinetica", "Открыть сцену"), error);
    });
    menu->addAction(uiText("Kinetica", "Сохранить…"), QKeySequence::Save, this, [this] {
        const QString path = QFileDialog::getSaveFileName(this, uiText("Kinetica", "Сохранить сцену"), scenesDir(), uiText("Kinetica", "Сцена Kinetica (*.kscene)"));
        if (path.isEmpty()) return;
        QString error;
        if (!builder_->saveFile(path, error)) return void(QMessageBox::warning(this, uiText("Kinetica", "Сохранить сцену"), error));
        statusBar()->showMessage(uiText("Kinetica", "Сохранено: ") + QDir::toNativeSeparators(path), 8000);
    });
    // New, open and save live in Файл; Сцена is what goes into the scene - a newcomer found it a copy of Файл and no
    // joint in it. The toolbar's lists and the inspector's «+ Добавить компонент» are the same actions here.
    auto* file = menuBar()->findChild<QMenu*>("fileMenu");
    const char* names[] = {"sceneNew", "sceneOpen", "sceneSave"};
    const auto sceneActions = menu->actions();
    const auto anchor = file->actions().front();
    for (int i = 0; i < 3; ++i) {
        sceneActions[i]->setObjectName(names[i]);
        menu->removeAction(sceneActions[i]);
        file->insertAction(anchor, sceneActions[i]);
    }
    auto* gallery = new QAction(uiText("Kinetica", "Примеры…"), file);
    gallery->setObjectName("actionExamples");
    gallery->setToolTip(uiText("Kinetica", "Все готовые сцены картинками: UR5e, рука-манипулятор, текстуры… Нажмите — откроется"));
    connect(gallery, &QAction::triggered, this, &MainWindow::openGallery);
    file->insertAction(anchor, gallery);
    file->insertSeparator(anchor);
    menu->addSection(uiText("Kinetica", "Добавить"));
    const std::pair<const char*, const char*> lists[] = {{"shapesButton", uiText("Kinetica", "Фигура")}, {"lightsButton", uiText("Kinetica", "Свет")},
                                                         {"camerasButton", uiText("Kinetica", "Камера")}, {"sensorsButton", uiText("Kinetica", "Приём")},
                                                         {"actionsButton", uiText("Kinetica", "Действие")}, {"compositionButton", uiText("Kinetica", "Композиция")},
                                                         {"forcesButton", uiText("Kinetica", "Сила")}};
    const std::vector<QAction*> instant = shapeAddActions();
    for (const auto& [button, title] : lists)
        if (auto* b = findChild<QToolButton*>(button); b && b->menu()) {
            QMenu* sub = menu->addMenu(b->icon(), title);
            sub->setToolTipsVisible(true);
            connect(sub, &QMenu::aboutToShow, this, [sub, b, instant] { // the same actions, as the list under the button has them now
                emit b->menu()->aboutToShow();
                sub->clear();
                sub->addActions(b->menu()->actions());
                if (b->objectName() != "shapesButton") return;
                for (size_t k = 0; k < instant.size(); ++k) // a shape from the menu: at once, not drawn (the model from a file stays)
                    sub->insertAction(sub->actions().at(int(k)), instant[k]), sub->removeAction(sub->actions().at(int(k) + 1));
            });
        }
    QMenu* component = menu->addMenu(uiText("Kinetica", "Компонент выбранного: сочленение, датчик…"));
    component->setToolTipsVisible(true);
    connect(component, &QMenu::aboutToShow, this, [this, component] {
        builder_->fillAddMenu(component);
        if (component->isEmpty()) component->addAction(uiText("Kinetica", "Сначала выберите тело (с Ctrl — второе: сочленение между ними)"))->setEnabled(false);
    });
    QMenu* viewMenu = menuBar()->findChild<QMenu*>("viewMenu");
    menuBar()->insertMenu(viewMenu->menuAction(), menu);
}

// ---------------------------------------------------------------------------
// Results dock: numbers on the left, one chart per quantity on the right
// ---------------------------------------------------------------------------
void MainWindow::buildResultsDock() {
    auto* dock = new QDockWidget(uiText("Kinetica", "Графики"), this);
    dock->setWindowIcon(panelIcon(PanelIcon::Plots)); // on its tab, beside the word
    dock->setObjectName("resultsDock");

    QWidget* plotHost = buildPlots(); // the charts and the quiet bar under them (MainWindowPlots.cpp)

    dock->setWidget(plotHost);
    addDockWidget(Qt::BottomDockWidgetArea, dock); // shown and hidden by «Графики» (F9), and by the first ▶
}

// ---------------------------------------------------------------------------
// Runtime
// ---------------------------------------------------------------------------
// Every frame the simulation published since the last look is timed by the Laboratory's profiler;
// only the newest of them is drawn (on a slow screen the simulation steps several frames per paint).
void MainWindow::poll() {
    recordFrames(ctrl_->takeReadings()); // every simulated frame into the plots
    const bool ended = ctrl_->rangeEnded(); // asked before the frames are taken: the play range's last frame is among them
    const auto frames = ctrl_->takePublished();
    if (!frames.empty()) {
        labProfile(frames);
        if (sequencer_) sequencer_->setPlayTime(double(frames.back()->time)); // the world plays the sequence: the playhead follows
        onSnapshot(frames.back());
    }
    if (ended) { // only a take's run ends by itself (SceneBuilder::runEnd)
        builder_->playRangeEnded();
        if (ops_ && ops_->recording()) ops_->closeTake(); // the world paused; the take waits for ■ Stop
    }
}

void MainWindow::onSnapshot(const std::shared_ptr<const Snap>& s) {
    if (builder_->editing()) return; // edit mode shows the authored scene (SceneBuilder::editSnapshot), not the simulation
    builder_->onSimulationSnapshot(*s);
    labSync();
    view_->setSnapshot(s);
    updatePlotObjects(*s);

    if (auto_.active && int(s->frame) >= auto_.frames && ++auto_.settle == 1) {
        ctrl_->setRunning(false);
        QTimer::singleShot(300, this, [this] {
            if (!auto_.shot.isEmpty()) (auto_.wholeWindow ? windowImage() : view_->grabFramebuffer()).save(auto_.shot);
            qApp->quit();
        });
    }
}

// The window as it is on the screen: a widget grab draws the 3D view without its painted overlay
// (the caption, the navigation cube), so the view's own frame is laid over it.
QImage MainWindow::windowImage() {
    QImage shot = grab().toImage();
    QPainter p(&shot);
    p.drawImage(QRect(view_->mapTo(this, QPoint(0, 0)), view_->size()), view_->grabFramebuffer());
    for (QWidget* c : view_->findChildren<QWidget*>(QString(), Qt::FindDirectChildrenOnly)) // camera picker and Laboratory timeline
        if (c->isVisible()) c->render(&p, c->mapTo(this, QPoint(0, 0)), QRegion(), QWidget::DrawChildren); // rounded: no square backdrop
    return shot;
}

void MainWindow::runAutomation(int frames, const QString& shot) {
    startBuilder();
    if (auto_.throughCamera) builder_->lookThroughActiveCamera();
    auto_.active = !shot.isEmpty();
    if (!auto_.active) return;
    auto_.frames = std::max(1, frames);
    auto_.shot = shot;
    updateChannelRequests();
    ctrl_->setRealtimeLimit(false);
    if (auto_.editOnly) { // the authored scene as it is: no simulation
        QTimer::singleShot(900, this, [this] {
            (auto_.wholeWindow ? windowImage() : view_->grabFramebuffer()).save(auto_.shot);
            qApp->quit();
        });
        return;
    }
    if (auto_.wholeWindow) // the whole window in play as a person sees it a moment after ▶: the plots opened by themselves
        QTimer::singleShot(0, this, [this] { // after the first layout, which puts the Sequencer's tab in front
            setGraphsVisible(true);
            if (auto* dock = findChild<QDockWidget*>("resultsDock")) resizeDocks({dock}, {210}, Qt::Vertical);
        });
    builder_->play();
}

// ---------------------------------------------------------------------------
// File operations
// ---------------------------------------------------------------------------
// «Импорт…»: a model (OBJ, STL) as a shape, or a file a plugin opens (a robot's URDF) - one dialog, the format by the file.
void MainWindow::importModel() {
    QStringList filters{uiText("Kinetica", "3D-модели (*.obj *.stl)")}, masks{"*.obj", "*.stl"};
    for (const QString& f : plugins_->formats()) filters << f, masks << f.section('(', 1).chopped(1).split(' ');
    filters.prepend(uiText("Kinetica", "Всё, что откроется (") + masks.join(' ') + ")");
    const QString path = QFileDialog::getOpenFileName(this, uiText("Kinetica", "Импорт"), examplesDir(), filters.join(";;"));
    if (!path.isEmpty()) importFile(path);
}

// «Выполнить скрипт…»: the operation script_run on a file picked (examples/scripts first); how it ended on the status bar.
void MainWindow::runScript() {
    const QString path = QFileDialog::getOpenFileName(this, uiText("Kinetica", "Выполнить скрипт"), examplesDir() + "/scripts",
                                                      uiText("Kinetica", "Скрипты Python (*.py)"));
    if (path.isEmpty()) return;
    ops_->run("script_run", {{"file", path}}, [this](const QJsonObject& r) {
        statusBar()->showMessage(r.value("ok").toBool() ? QString(uiText("Kinetica", "Скрипт «%1» выполнен")).arg(r.value("script").toString())
                                                        : r.value("error").toString(), 10000);
    }, "ui");
}

// «Экспорт…»: the scene written by a plugin's format (a robot's URDF) - one dialog, the format by the file's extension.
void MainWindow::exportScene() {
    const QStringList filters = plugins_->formats(true);
    if (filters.isEmpty()) return void(statusBar()->showMessage(uiText("Kinetica", "Нет форматов вывоза: их дают плагины (io_formats)"), 8000));
    QString chosen;
    QString path = QFileDialog::getSaveFileName(this, uiText("Kinetica", "Экспорт"), QString(), filters.join(";;"), &chosen);
    if (path.isEmpty()) return;
    if (plugins_->openerFor(path, true).isEmpty()) path += chosen.section("(*", 1).section(' ', 0, 0).remove(')'); // the filter's extension
    if (const QString op = plugins_->openerFor(path, true); !op.isEmpty()) plugins_->openFile(op, path, true);
}

void MainWindow::importFile(const QString& path) {
    if (const QString op = plugins_->openerFor(path); !op.isEmpty()) return plugins_->openFile(op, path);
    ops_->run("scene_import", {{"file", path}}, [this](const QJsonObject& r) { // the operation the button is (API = UI): one undo step, a line of the journal
        if (!r.value("ok").toBool())
            return void(QMessageBox::warning(this, uiText("Kinetica", "Модель"), uiText("Kinetica", "Не удалось загрузить модель:\n") + r.value("error").toString()));
        if (r.contains("scale")) // its size changed on the way in: said, with the way back
            statusBar()->showMessage(uiText("Kinetica", "Модель больше 50 единиц — прочитана в миллиметрах (×0,001); другой размер — поле «Размер»"), 10000);
        ops_->run("selection_set", {{"ids", QJsonArray{r.value("id")}}}, [this](const QJsonObject&) { builder_->frameSelected(); }, "ui");
    }, "ui");
}

void MainWindow::exportCsv() {
    if (plots_->empty()) {
        QMessageBox::information(this, uiText("Kinetica", "Экспорт"), uiText("Kinetica", "Нет данных: запустите расчёт."));
        return;
    }
    QString path = QFileDialog::getSaveFileName(this, uiText("Kinetica", "Экспорт графиков"), "results.csv", "CSV (*.csv)");
    if (path.isEmpty()) return;
    if (!plots_->writeCsv(path)) QMessageBox::warning(this, uiText("Kinetica", "Экспорт"), uiText("Kinetica", "Не удалось записать файл."));
    else statusBar()->showMessage(uiText("Kinetica", "Сохранено: ") + path, 4000);
}

void MainWindow::showHelp() {
    QMessageBox box(this);
    box.setWindowTitle(uiText("Kinetica", "Управление и методы"));
    box.setTextFormat(Qt::RichText);
    box.setText(
        uiText("Kinetica", "<h3>Управление</h3>"
        "Все клавиши и мышь — «Справка → Клавиши» (<b>?</b>); <b>Ctrl+K</b> — найти команду по названию.<br>"
        "В правке: <b>щелчок</b> — выбрать (ещё щелчок там же — то, что глубже: датчик, деталь внутри), "
        "<b>тяните тело</b> при инструменте «Перемещение» — едет по полу, стрелки гизмо — по оси.<br>"
        "Добавить в сцену — меню «Сцена»: фигура, свет, камера, датчик, сочленение между двумя выбранными "
        "(движется выбранное последним).<br>"
        "<b>ЛКМ</b> во время игры — рука мыши: тело тянется к курсору пружиной.<br>"
        "Рука UR5e: <b>W S A D</b> — по полу, <b>R F</b> — вверх-вниз, <b>Z X</b> — поворот, <b>пробел</b> — схват; "
        "или щёлкните предмет и нажмите «Рука — к этому предмету» справа.<br><br>"
        "<h3>Мир робота</h3>"
        "Твёрдые тела и суставы считает движок Box3D. Серво и мотор постоянного тока — код робота: момент на "
        "звенья на каждом подшаге. Обратная связь по суставам — через модели энкодеров; истинные позы и углы "
        "движка видят только графики и Лаборатория.<br><br>"
        "<h3>Свои команды — плагины</h3>"
        "«Плагины → Новый плагин…» создаёт файл plugin.py с готовой командой: она сразу становится кнопкой в "
        "«Плагины», строкой в Ctrl+K, вызовом в консоли и инструментом для ИИ-агента. Сохраните файл — плагин "
        "перезапустится. Каждое действие окна видно строкой Python в «Консоли API» — с неё и начинают свою команду. "
        "Подробно — docs/plugins.md."));
    box.exec();
}

void MainWindow::showAbout() {
    QMessageBox::about(this, uiText("Kinetica", "О программе"),
                       uiText("Kinetica", "<b>Kinetica Editor 0.1</b><br>Редактор робототехники: звенья, суставы, приводы, датчики.<br>"
                       "Физика твёрдых тел — Box3D. C++17 · Qt 6 · OpenGL 3.0"));
}
