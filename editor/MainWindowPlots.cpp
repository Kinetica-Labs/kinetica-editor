// The plots in the window (see PlotPanel.h), and what ties them to the rest of it:
//   1. zero clicks: the plots are a tab of the bottom panel from the start, and selecting a body gives it
//      its own charts, selecting an IK goal its arm's;
//   2. what the simulation measures for them (sim/Channels.h): the scene's channels while the
//      plots or the Laboratory are open - closed, nothing is measured and nothing is paid; the
//      channels of every body the reader looks at - selected in the scene, or clicked in the
//      Laboratory - under the object's name («Куб 1/height»); and an arm's joints and goal;
//   3. the Laboratory's timeline: its frame is a line through the plots, and a click on a plot takes
//      the timeline to that moment;
//   4. «Сохранить CSV»: the lines on the charts, to a file.
#include "MainWindow.h"
#include "Icons.h"
#include "UiLanguage.h"

#include "scene/Assembly.h"
#include "scene/Kinematics.h"
#include "PlotPanel.h"
#include "SceneBuilder.h"
#include "EditorOps.h"
#include "SequencerPanel.h"
#include "Viewport.h"

#include <map>
#include <QAction>
#include <QDockWidget>
#include <QMenu>
#include <QMenuBar>
#include <QShortcut>
#include <QTimer>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QPushButton>
#include <QStatusBar>
#include <QVBoxLayout>

#include <cmath>

// Keep the independent node canvas visible when starting the simulation. Explicit F9 and plot selections still win.
static void raiseDefaultPlots(QMainWindow* window) {
    auto* graph = window->findChild<QDockWidget*>("actionGraphDock");
    if (graph && !graph->isFloating() && !graph->visibleRegion().isEmpty()) return;
    if (auto* dock = window->findChild<QDockWidget*>("resultsDock"); dock && dock->isVisible()) dock->raise();
}

// The charts, and under them a quiet bar: «Ещё величины…» and the layouts on the left, the history
// and the file on the right.
QWidget* MainWindow::buildPlots() {
    plots_ = new PlotPanel;
    auto* host = new QWidget;
    auto* col = new QVBoxLayout(host);
    col->setContentsMargins(0, 0, 0, 0);
    col->addWidget(plots_, 1);
    auto* bar = plotsBar_ = new QHBoxLayout;
    bar->setContentsMargins(0, 4, 0, 0);
    bar->addWidget(plots_->moreButton());
    bar->addSpacing(8);
    bar->addWidget(plots_->arrangementSwitch());
    bar->addSpacing(12);
    bar->addWidget(plots_->stateBar()); // what is not the plain view, and «Сбросить вид»
    bar->addStretch(1);
    auto* clear = new QPushButton(uiText("Kinetica", "Очистить"));
    clear->setToolTip(uiText("Kinetica", "Стереть записанную историю; графики остаются"));
    connect(clear, &QPushButton::clicked, plots_, &PlotPanel::clear);
    auto* csv = new QPushButton(uiText("Kinetica", "Сохранить CSV"));
    csv->setObjectName("plotSaveCsv");
    csv->setToolTip(uiText("Kinetica", "Линии с графиков в файл: время и по столбцу на линию, с именем и единицей"));
    connect(csv, &QPushButton::clicked, this, &MainWindow::saveVisibleCsv);
    bar->addWidget(clear);
    bar->addWidget(csv);
    col->addLayout(bar);
    return host;
}

void MainWindow::connectPlots() {
    connect(builder_, &SceneBuilder::selectionChanged, this, [this] { watchSelected(); });
    connect(builder_, &SceneBuilder::modeChanged, this, [this] { watchSelected(); });
    connect(plots_, &PlotPanel::saveCsvRequested, this, &MainWindow::saveVisibleCsv);
    connect(plots_, &PlotPanel::roomWanted, this, [this](int height) { // the lanes: taller, up to half the window
        auto* dock = findChild<QDockWidget*>("resultsDock");
        if (dock && dock->isVisible() && dock->height() < height) resizeDocks({dock}, {std::min(height, this->height() / 2)}, Qt::Vertical);
    });
    // Closed by the dock's ✕: «Графики» (F9) goes off with it, and nothing is measured for them.
    auto* dock = findChild<QDockWidget*>("resultsDock");
    connect(dock, &QDockWidget::visibilityChanged, this, [this, dock](bool on) {
        if (on || !dock->isHidden() || settingGraphs_ || !graphsAct_->isChecked()) return;
        setGraphsVisible(false);
    });
}

// Every simulated frame into the plots, in order - the view draws only the newest frame, the plots
// miss none. A new scene: its own charts (and no body watched from the old one); the frame count
// going back: a new run, a new history.
void MainWindow::recordFrames(const std::vector<SimController::Reading>& readings) {
    if (readings.empty() || builder_->editing()) return; // edit mode shows the authored scene, not a run
    for (const SimController::Reading& r : readings) {
        if (r.scene != plotScene_) {
            plots_->setScene(r.scene);
            if (!plotScene_.empty()) forgetWatched();
            plotScene_ = r.scene;
        } else if (r.frame < plotFrame_) {
            plots_->clear();
        }
        if (r.frame != plotFrame_ && r.frame > 0) plots_->append(r.time, r.channels, r.measurements);
        plotFrame_ = r.frame;
    }
}

// --- What the simulation measures -----------------------------------------------------------------

// The scene's channels (its energy, momentum, the deepest contact) are measured while someone looks:
// the plots or the Laboratory open. The frame's contact points - a click in the Laboratory picks one - are listed
// while the Laboratory is open or the camera requests a contact overlay.
void MainWindow::updateChannelRequests() {
    const bool lab = labAct_ && labAct_->isChecked(), on = lab || (graphsAct_ && graphsAct_->isChecked());
    const bool contacts = lab || view_->debugLayers().contacts;
    ctrl_->post([on, contacts](ke::Simulation& sim) { sim.channels.scene = on, sim.frameContacts = contacts; });
}

// The name a body's channels go under: the name of the object it is in the scene (an array's copy: the
// array's, with its id), else «тело №id». A body already watched keeps its name; a name another
// watched body has gets this body's id.
QString MainWindow::watchLabel(int object) const {
    for (const ke::ObjectRef& w : watched_)
        if (int(w.entity) == object) return QString::fromStdString(w.label);
    const uint32_t id = uint32_t(object);
    QString label = QString(uiText("Kinetica", "тело №%1")).arg(object);
    if (const ke::SceneObject* o = ke::findObject(builder_->graph(), id); o && !o->name.empty())
        label = QString::fromStdString(o->name);
    else if (const ke::SceneObject* a = ke::isArrayCopyId(id) ? ke::findObject(builder_->graph(), ke::arrayOfCopyId(id)) : nullptr)
        label = QString::fromStdString(a->name) + QString(" №%1").arg(object);
    for (const ke::ObjectRef& w : watched_)
        if (QString::fromStdString(w.label) == label) return label + QString(" №%1").arg(object);
    return label;
}

// A body's channels - its height, speed, energy, the force of its contacts - are measured from the
// next frame on. A body once watched stays watched until the scene is edited or another one loaded.
void MainWindow::watchBody(int object) {
    if (object <= 0 || builder_->editing()) return;
    for (const ke::ObjectRef& w : watched_)
        if (int(w.entity) == object) return;
    const ke::ObjectRef ref{uint32_t(object), watchLabel(object).toStdString()};
    watched_.push_back(ref);
    ctrl_->post([ref](ke::Simulation& sim) { sim.channels.objects.push_back(ref); });
}

// The API's way to watch a body or a joint without selecting it (plots_watch): the name its channels go under, empty for no such object.
QString MainWindow::watchBodyNamed(int object) {
    const uint32_t id = uint32_t(object);
    const ke::SceneGraph& g = builder_->graph();
    if (!ke::findObject(g, id) && !(ke::isArrayCopyId(id) && ke::findObject(g, ke::arrayOfCopyId(id)))) return QString();
    watchBody(object);
    return watchLabel(object);
}

QString MainWindow::watchJointNamed(int joint) {
    const ke::JointObject* j = ke::findJoint(builder_->graph(), uint32_t(joint));
    if (!j || builder_->editing()) return QString();
    const std::string label = !j->name.empty() ? j->name : uiText("Kinetica", "Шарнир ") + std::to_string(joint);
    for (const ke::JointChannelRef& w : watchedJoints_)
        if (w.joint == j->id) return QString::fromStdString(w.label);
    const ke::JointChannelRef ref{j->id, label};
    watchedJoints_.push_back(ref);
    ctrl_->post([ref](ke::Simulation& sim) { sim.channels.joints.push_back(ref); });
    return QString::fromStdString(label);
}

// The object selected in the scene: its charts in the plots («Объект: Куб 1»: height, speed), and,
// while the scene runs, its channels measured. Nothing selected: no object charts. Editing again
// forgets the watched bodies (the next run builds the bodies anew); the charts keep the last run.
void MainWindow::watchSelected() {
    if (builder_->editing()) {
        forgetWatched();
        plotsRobot_.clear(); // the next run brings the robot's plots to the front again
        plots_->showObject(QString());
    } else if (const auto s = view_->snapshot()) updatePlotObjects(*s);
}

void MainWindow::forgetWatched() {
    if (watched_.empty() && watchedJoints_.empty() && !armWatched_) return;
    watched_.clear();
    watchedJoints_.clear();
    armWatched_ = false;
    ctrl_->post([](ke::Simulation& sim) { sim.channels.objects.clear(), sim.channels.joints.clear(), sim.channels.goals.clear(); });
}

// An arm's IK goal selected while the scene runs: its arm in the plots, «Рука: Цель «Схват»» - for each joint of the
// chain its angle with its servo's target, the motors' torques together, and the goal's miss (its turn's too
// when the chain can take a turn: six freedoms or more). False: no goal selected.
bool MainWindow::watchArm() {
    const ke::SceneGraph& g = builder_->graph();
    const ke::Entity* goal = nullptr;
    for (const ke::Entity& e : g.entities)
        if (e.id == builder_->selectedId() && e.goalOf != 0) goal = &e;
    if (!builder_->selectedId()) // nothing selected: the scene's arm, if it has one - its joints are the robot's plots
        for (const ke::Entity& e : g.entities)
            if (!goal && e.goalOf != 0 && !ke::ikChain(g, e.goalOf).empty()) goal = &e;
    if (!goal || builder_->editing()) return false;
    const std::vector<ke::IkLink> chain = ke::ikChain(g, goal->goalOf);
    if (chain.empty()) return false; // a drone's or a car's goal: no arm's joints to plot, the body's own charts instead
    const char* dofs[] = {"tx", "ty", "tz", "rx", "ry", "rz"};
    ke::ChannelRequests asked;
    std::vector<PlotPanel::Chart> charts;
    std::vector<std::string> prefixes;
    PlotPanel::Chart torques{uiText("Kinetica", "Моторы руки: момент"), {}, {}, true};
    for (const ke::IkLink& l : chain) {
        const ke::JointObject* j = ke::findJoint(g, l.joint);
        const std::string label = j && !j->name.empty() ? j->name : uiText("Kinetica", "Шарнир ") + std::to_string(l.joint), id = label + "/" + dofs[l.dof];
        asked.joints.push_back({l.joint, label});
        charts.push_back({QString::fromStdString(label) + uiText("Kinetica", ": угол"), {id + " coordinate", id + " target"}, {}, true});
        torques.ids.push_back(id + " effort");
        prefixes.push_back(label + "/");
    }
    charts.push_back(torques);
    asked.goals.push_back({goal->id, goal->name});
    charts.push_back({uiText("Kinetica", "Промах схвата до цели"), {goal->name + "/miss"}, {}, true});
    if (chain.size() >= 6) charts.push_back({uiText("Kinetica", "Промах поворота"), {goal->name + "/turn miss"}, {}, true});
    prefixes.push_back(goal->name + "/");
    const QString key = "arm " + QString::number(goal->id);
    if (plots_->objectKey() != key) // a goal newly selected: the plots come to the front of their dock, as a body's do
        raiseDefaultPlots(this);
    armWatched_ = true;
    ctrl_->post([asked](ke::Simulation& sim) { sim.channels.joints = asked.joints, sim.channels.goals = asked.goals; });
    plots_->showSection(key, uiText("Kinetica", "Рука: ") + QString::fromStdString(goal->name), charts, prefixes);
    return true;
}

// --- The file -------------------------------------------------------------------------------------

void MainWindow::saveVisibleCsv() {
    if (plots_->empty()) {
        QMessageBox::information(this, uiText("Kinetica", "Сохранить CSV"), uiText("Kinetica", "Нечего сохранять: графики появятся после ▶."));
        return;
    }
    const QString path = QFileDialog::getSaveFileName(this, uiText("Kinetica", "Сохранить графики"), "plots.csv", "CSV (*.csv)");
    if (path.isEmpty()) return;
    if (!plots_->writeVisibleCsv(path)) QMessageBox::warning(this, uiText("Kinetica", "Сохранить CSV"), uiText("Kinetica", "Не удалось записать файл."));
    else statusBar()->showMessage(uiText("Kinetica", "Сохранено: ") + path, 4000);
}

// The plots' object: the one selected in the scene when the frame has it as a body of the physics engine (by the
// entity it is - stable while the scene lives, however the frame orders its bodies); else none.
// The robot of the scene, for the plots when nothing is selected (an arm's are its joints, watchArm): the body its own code
// drives, else the body most sensors ride on. 0: neither.
static uint32_t robotBody(const ke::SceneGraph& g) {
    for (const ke::Entity& e : g.entities) // the body its own code drives (a drone's frame, a car's chassis)
        if (e.rigid.dynamic() && !e.components.empty()) return e.id;
    std::map<uint32_t, int> riders; // else the body that carries most sensors
    for (const ke::SensorObject& s : g.sensors)
        if (ke::findEntity(g, s.parent)) ++riders[s.parent];
    uint32_t robot = 0;
    for (const auto& [body, count] : riders)
        if (!robot || count > riders[robot]) robot = body;
    return robot;
}

void MainWindow::updatePlotObjects(const ke::Frame& snapshot) {
    if (watchArm()) return;
    if (armWatched_) { // the goal let go: its arm's channels too
        armWatched_ = false;
        ctrl_->post([](ke::Simulation& sim) { sim.channels.joints.clear(), sim.channels.goals.clear(); });
    }
    const uint32_t picked = builder_->selectedId() ? builder_->selectedId() : robotBody(builder_->graph()); // nothing selected: the robot
    int object = -1;
    for (const ke::Frame::Body& b : snapshot.bodies)
        if (b.body >= 0 && !b.marker && b.object != 0 && b.object == picked) object = int(b.object);
    if (object > 0) watchBody(object);
    const QString label = object > 0 ? watchLabel(object) : QString();
    if (!builder_->selectedId() && object > 0 && plotsRobot_ != label) // the run begins with the robot's plots in front, not the Sequencer
        raiseDefaultPlots(this);
    plotsRobot_ = builder_->selectedId() ? QString() : label;
    plots_->showObject(label);
}

// The Sequencer, a tab of the bottom panel beside the plots and the console, and the one in front from the start - a
// timeline under the view; the API console is a tab behind it. It
// follows every change of the scene (an edit, an undo, a call of the API) and the mode; I keys the selection anywhere in
// the window (a text field keeps it).
void MainWindow::buildSequencerDock() {
    auto* dock = new QDockWidget(uiText("Kinetica", "Секвенсор"), this);
    dock->setWindowIcon(panelIcon(PanelIcon::Sequencer));
    dock->setObjectName("sequencerDock");
    sequencer_ = new SequencerPanel(ops_, builder_, dock);
    dock->setWidget(sequencer_);
    addDockWidget(Qt::BottomDockWidgetArea, dock);
    if (auto* graphs = findChild<QDockWidget*>("resultsDock")) tabifyDockWidget(graphs, dock);
    QTimer::singleShot(0, dock, [this, dock] { // after the first layout: in front, low - the view keeps the height
        dock->show();
        dock->raise();
        resizeDocks({dock}, {170}, Qt::Vertical);
    });
    connect(builder_, &SceneBuilder::editSnapshot, sequencer_, [this] { sequencer_->sync(); });
    connect(builder_, &SceneBuilder::modeChanged, sequencer_, &SequencerPanel::sync);
    connect(builder_, &SceneBuilder::selectionChanged, sequencer_, &SequencerPanel::sync);
    connect(builder_, &SceneBuilder::keysMoved, sequencer_, &SequencerPanel::sync); // a key dragged in the view: its path follows
    connect(new QShortcut(QKeySequence(Qt::Key_I), this), &QShortcut::activated, sequencer_, &SequencerPanel::keySelected);
    ops_->addListener([this](const QString&, const QString& name, const QJsonObject&, const QJsonObject&, bool) {
        if (name == "sim_record" || name == "scene_put") syncRecord(), sequencer_->sync(); // the take started or came in
        if (name == "world_set") builder_->refreshWorldPanel();
    });
    if (auto* view = menuBar()->findChild<QMenu*>("viewMenu")) {
        QAction* show = view->addAction(uiText("Kinetica", "Секвенсор"));
        show->setObjectName("actionSequencer");
        show->setToolTip(uiText("Kinetica", "Анимация объектов: секвенции, ключи, бегунок"));
        connect(show, &QAction::triggered, dock, [dock] {
            dock->show();
            dock->raise();
        });
    }
}
