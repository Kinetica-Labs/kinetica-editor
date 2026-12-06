// The API of the window (MainWindow.h): the operations (EditorOps) made once, the magnet on top of
// them, and the server that lets a script or an agent call them from outside.
#include "MainWindow.h"
#include "Icons.h"
#include "UiLanguage.h"

#include "ApiConsole.h"
#include "EditorOps.h"
#include "EditorServer.h"
#include "JointTool.h"
#include "MagnetController.h"
#include "EditTrace.h"
#include "NextHint.h"
#include "SurfaceMagnet.h"
#include "SceneBuilder.h"
#include "SequencerPanel.h"
#include "Viewport.h"

#include <QDockWidget>
#include <QLabel>
#include <QMenu>
#include <QApplication>
#include <QMenuBar>
#include <QStatusBar>
#include <QTimer>

void MainWindow::buildOperators() {
    ops_ = new EditorOps(builder_, view_, ctrl_.get(), this);
    builder_->setOperators(ops_);
    ops_->onRecordingChanged([this] { // ■ Stop ends a take too, and the run's end: both record buttons go out with it
        syncRecord();
        if (sequencer_) sequencer_->sync();
    });
    builder_->setCodeReporter([this](const QString& op, const QJsonObject& args) { ops_->report("ui", op, args); });
    connect(qApp, &QCoreApplication::aboutToQuit, this, [this] { ops_->endSession(); }); // a clean end: no crash offered next time
    connect(builder_, &SceneBuilder::fireForceRequested, this, [this](uint32_t id) { // a refusal goes to the status bar
        ops_->run("force_fire", {{"id", int(id)}}, [this](const QJsonObject& r) {
            if (!r.value("ok").toBool()) statusBar()->showMessage(r.value("error").toString(), 6000);
        }, "ui");
    });
    magnet_ = new MagnetController(ops_, builder_, view_, this);
    joint_ = new JointTool(ops_, builder_, view_, this);
    surface_ = new SurfaceMagnet(ops_, builder_, view_, this);
    new NextHint(ops_, builder_, view_, this); // the guess of the next step over a new shape: Tab does it
    new EditTrace(ops_, builder_, view_, this); // what an edit changed beyond what it named glows a moment, a refusal's words stay
    connect(builder_, &SceneBuilder::pickJointRequested, joint_, &JointTool::pickJoint);
    connect(magnet_, &MagnetController::started, joint_, [this] { joint_->setActive(false); }); // one of the view's three tools at a time
    connect(joint_, &JointTool::started, magnet_, [this] { magnet_->setActive(false); });
    connect(surface_, &SurfaceMagnet::started, this, [this] { magnet_->setActive(false), joint_->setActive(false); });
    connect(magnet_, &MagnetController::started, surface_, [this] { surface_->setActive(false); });
    connect(joint_, &JointTool::started, surface_, [this] { surface_->setActive(false); });
    // A phrase: with «На грань» putting a shape, «Сустав» (or a kind of its menu) is held as its word, not started; else let go.
    joint_->setHoldFor([this] { return surface_->takesWords(); });
    connect(joint_, &JointTool::heldChanged, surface_, &SurfaceMagnet::setJoint);
    connect(surface_, &SurfaceMagnet::wordsChanged, joint_, [this](bool takes) { // a force or a rope takes no joint: «Сустав» greys
        joint_->action()->setEnabled(takes || !surface_->active());
        for (const char* verb : {"joint_connect", "joint_chain"}) // verbs of their own, not words of the phrase
            if (auto* a = joint_->action()->menu()->findChild<QAction*>(verb)) a->setEnabled(!surface_->active());
        if (!takes) joint_->letGo();
    });
    const auto status = [this](const QString& text) {
        if (text.isEmpty()) statusBar()->clearMessage();
        else statusBar()->showMessage(text); // stays while the tool is on: it says what a click does here
    };
    connect(magnet_, &MagnetController::statusMessage, this, status);
    connect(joint_, &JointTool::statusMessage, this, status);
    connect(surface_, &SurfaceMagnet::statusMessage, this, status);
    // An operation that waits for the simulation answers after the window took its newest frame, so a
    // screenshot right after sim_step shows that frame, not the one before.
    ops_->setWatchers([this](int id) { return watchBodyNamed(id); }, [this](int id) { return watchJointNamed(id); });
    ops_->setRefresh([this] {
        if (auto s = ctrl_->snapshot()) onSnapshot(s);
        view_->update();
    });
}

// The API console at the bottom, a tab beside the graphs, open and in front from the start: what an agent, a
// script, the window and the user do, as Python lines, and the Python line to type in (ApiConsole.h) - the
// window is one client of the API among others, and the line says so. The View menu brings it back.
void MainWindow::buildConsoleDock() {
    auto* dock = new QDockWidget(uiText("Kinetica", "Консоль API"), this);
    dock->setWindowIcon(panelIcon(PanelIcon::Console));
    dock->setObjectName("consoleDock");
    auto* console = new ApiConsole(ops_, dock);
    console->setApiPort([this] { return apiPort(); });
    dock->setWidget(console);
    addDockWidget(Qt::BottomDockWidgetArea, dock);
    if (auto* graphs = findChild<QDockWidget*>("resultsDock")) tabifyDockWidget(graphs, dock); // a tab behind the Sequencer's
    if (auto* view = menuBar()->findChild<QMenu*>("viewMenu")) {
        QAction* show = view->addAction(uiText("Kinetica", "Консоль API"));
        show->setObjectName("actionApiConsole");
        show->setToolTip(uiText("Kinetica", "Каждое действие агента, скрипта, окна и ваше — строкой Python; строка ввода для своих вызовов"));
        connect(show, &QAction::triggered, dock, [dock] {
            dock->show();
            dock->raise();
        });
    }
}

// While requests come in, a plate over the 3D view and the window's title say that an agent or a
// script drives the editor - a hand on the mouse then fights it; 4 s after the last request it goes. The
// API console opens too, once a session: what the agent types is there, line by line. It never takes the
// person's tab or comes back after they closed it - a person scrubbing the Sequencer while an agent works
// had the console thrown over it at every call.
void MainWindow::showDrivenByApi() {
    // A recording of the bare view: no plate, no console, no changed title - the switch of «Настройки» or, for a script that launches the editor, KE_NO_AGENT_BANNER.
    const QAction* plateSwitch = findChild<QAction*>("agentPlate");
    if (qEnvironmentVariableIsSet("KE_NO_AGENT_BANNER") || (plateSwitch && !plateSwitch->isChecked())) return;
    static bool opened = false;
    if (auto* console = findChild<QDockWidget*>("consoleDock"); console && !opened) {
        opened = true;
        if (!console->isVisible()) console->show();
    }
    if (!apiBanner_) {
        apiBanner_ = new QLabel(uiText("Kinetica", "АГЕНТ управляет редактором через API — не трогайте мышь и клавиши"), view_);
        apiBanner_->setObjectName("apiBanner"); // view_screenshot's clean picture leaves it out
        apiBanner_->setAttribute(Qt::WA_TransparentForMouseEvents);
        apiBanner_->setStyleSheet("QLabel { background: rgba(255, 140, 0, 225); color: #111; font-weight: bold;"
                                  " padding: 6px 14px; border-radius: 6px; }");
        apiIdle_ = new QTimer(this);
        apiIdle_->setSingleShot(true);
        apiIdle_->setInterval(4000);
        connect(apiIdle_, &QTimer::timeout, this, [this] {
            apiBanner_->hide();
            setWindowTitle(windowTitle().remove(uiText("Kinetica", "[АГЕНТ] ")));
            if (view_) view_->setAgentDriving(false); // the gizmo back for a hand
        });
    }
    apiBanner_->adjustSize();
    apiBanner_->move((view_->width() - apiBanner_->width()) / 2, 10);
    view_->setAgentDriving(true);
    if (!apiBanner_->isVisible()) {
        apiBanner_->show();
        apiBanner_->raise();
        const char* prefix = uiText("Kinetica", "[АГЕНТ] ");
        if (!windowTitle().startsWith(prefix)) setWindowTitle(prefix + windowTitle());
    }
    apiIdle_->start();
}

quint16 MainWindow::apiPort() {
    if (!apiServer_ && !startApi(0)) return 0; // 0: any free port, on 127.0.0.1 only
    return apiServer_->port();
}

bool MainWindow::startApi(quint16 port) {
    auto* server = new EditorServer(ops_, port, this);
    if (!server->listening()) {
        delete server;
        return false;
    }
    server->setOnActivity([this] { // the plate warns a person at the computer; a window nobody watches has nobody to warn
        if (qApp->property("keInteractive").toBool()) showDrivenByApi();
    });
    apiServer_ = server;
    statusBar()->showMessage(QString(uiText("Kinetica", "API редактора: 127.0.0.1:%1")).arg(server->port()), 8000);
    return true;
}
