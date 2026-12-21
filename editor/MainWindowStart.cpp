// The editor's first minute and its examples (see MainWindow.h): the scene it opens with, the
// bubble that leads to the first falling cube, the "Примеры" gallery, the window without panels
// that makes the gallery's pictures, and the same window full screen that plays a scene as a game (--game).
#include "MainWindow.h"
#include "UiLanguage.h"
#include "Resources.h"

#include "EditorOps.h"
#include "EditorServer.h"
#include "ExamplesGallery.h"
#include "FirstStartHint.h"
#include "SceneBuilder.h"
#include "core/Probe.h"
#include "scene/SceneActions.h"
#include "SimController.h"
#include "CameraPicker.h"
#include "ControllerKeys.h"
#include "TouchSticks.h"
#include "Icons.h"
#include "Viewport.h"

#include <QApplication>
#include <QCoreApplication>
#include <QDir>
#include <QDockWidget>
#include <QFileInfo>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QShortcut>
#include <QToolBar>
#include <QToolButton>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <functional>
#include <memory>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QSettings>
#include <QStatusBar>
#include <QTimer>
#include <QTemporaryFile>
#include <QDateTime>
#include <QToolBar>
#include <QToolButton>

using namespace ke;

namespace {
const char* kFirstMinuteDone = "hints/firstMinuteDone";
const char* kRestartPrefix = "kinetica-language-";

QStringList restartArguments(const QStringList& arguments, const QString& snapshot) {
    const QStringList replaced{"--language", "--resume-editor", "--scene", "--focus-object"};
    QStringList result;
    for (qsizetype i = 1; i < arguments.size(); ++i) {
        const QString arg = arguments.at(i);
        const QString option = arg.section('=', 0, 0);
        if (replaced.contains(option)) {
            if (arg == option) ++i;
        } else if (option != "--play" && option != "--first-start" && option != "--physics") {
            result << arg;
        }
    }
    return result << "--resume-editor" << snapshot;
}
} // namespace

QString MainWindow::examplesDir() { return resourceDir("examples"); }
QString MainWindow::scenesDir() { return resourceDir("examples") + "/scenes"; }

void MainWindow::changeLanguage(const QString& code) {
    auto* menu = findChild<QMenu*>("languageMenu");
    if (!menu || !menu->isEnabled() || !qApp->property("keInteractive").toBool()) return;
    if (auto* action = menu->findChild<QAction*>("language_" + UiLanguage::active())) action->setChecked(true);
    if (!builder_->editing() &&
        QMessageBox::question(this, uiText("Kinetica", "Язык"),
            uiText("Kinetica", "Сменить язык и остановить текущую симуляцию? Редактор откроет сцену в режиме правки."))
            != QMessageBox::Yes) return;

    menu->setEnabled(false);
    if (ops_->recording()) {
        ops_->run("sim_record", {{"on", false}}, [this, code](const QJsonObject&) {
            restartForLanguage(code);
        }, "ui");
    } else {
        builder_->stop();
        restartForLanguage(code);
    }
}

void MainWindow::restartForLanguage(const QString& code) {
    auto failed = [this](const QString& error) {
        if (auto* menu = findChild<QMenu*>("languageMenu")) menu->setEnabled(true);
        QMessageBox::warning(this, uiText("Kinetica", "Язык"), error);
    };
    QTemporaryFile snapshot(QDir::temp().filePath(QString(kRestartPrefix) + "XXXXXX.json"));
    QJsonObject saved = builder_->restartSnapshot();
    saved.insert("kinetica_restart", 1);
    saved.insert("geometry", QString::fromLatin1(saveGeometry().toBase64()));
    const QByteArray bytes = QJsonDocument(saved).toJson(QJsonDocument::Compact);
    if (!snapshot.open() || snapshot.write(bytes) != bytes.size() || !snapshot.flush())
        return failed(uiText("Kinetica", "Не удалось сохранить текущую сцену для перезапуска."));
    snapshot.close();

    const QString previous = UiLanguage::preference();
    if (!UiLanguage::setPreference(code))
        return failed(uiText("Kinetica", "Не удалось сохранить выбор языка."));
    const quint16 port = apiServer_ ? apiServer_->port() : 0;
    delete apiServer_; // the new process can immediately reuse an explicitly requested port
    apiServer_ = nullptr;
    if (!QProcess::startDetached(QCoreApplication::applicationFilePath(),
                                 restartArguments(QCoreApplication::arguments(), snapshot.fileName()))) {
        UiLanguage::setPreference(previous);
        if (port) startApi(port);
        return failed(uiText("Kinetica", "Не удалось перезапустить редактор."));
    }
    snapshot.setAutoRemove(false);
    qApp->quit();
}

bool MainWindow::resumeAfterRestart(QString& error) {
    const QFileInfo info(restartFile_);
    if (info.absolutePath() != QDir::temp().absolutePath() || info.isSymLink() ||
        !info.fileName().startsWith(kRestartPrefix) || info.suffix() != "json") {
        error = uiText("Kinetica", "Некорректный файл восстановления сцены.");
        return false;
    }
    QFile file(info.absoluteFilePath());
    if (!file.open(QIODevice::ReadOnly)) {
        error = file.errorString();
        return false;
    }
    const QJsonObject saved = QJsonDocument::fromJson(file.readAll()).object();
    file.close();
    if (saved.value("kinetica_restart").toInt() != 1 || !saved.value("scene").isString()) {
        error = uiText("Kinetica", "Некорректный файл восстановления сцены.");
        return false;
    }
    if (!builder_->restoreRestartSnapshot(saved, error)) return false;
    restoreGeometry(QByteArray::fromBase64(saved.value("geometry").toString().toLatin1()));
    file.remove();
    return true;
}

// The builder's first scene: the file given on the command line; on the very first start (or with
// --first-start) the UR5e with the first-minutes bubble; else an empty floor.
// This window's session of the journal (EditorOps.h); the session before it, when it crashed with
// changes in it, offered back by a plate - its scene as at its last line.
void MainWindow::startJournal() {
    QJsonObject before;
    const QJsonArray sessions = ops_->sessions();
    if (!sessions.isEmpty()) before = sessions.last().toObject();
    ops_->startSession();
    if (!before.value("crashed").toBool() || before.value("edits").toInt() == 0) return;
    const QString when = QDateTime::fromString(before.value("start").toString(), Qt::ISODateWithMs).toLocalTime().toString("dd.MM HH:mm");
    builder_->showBanner(QString(uiText("Kinetica", "Прошлая сессия (%1, изменений: %2) закрылась сбоем. Её сцену можно вернуть.")).arg(when).arg(before.value("edits").toInt()),
                         uiText("Kinetica", "Восстановить"), [this, session = before.value("session").toString()] {
        const QString why = ops_->restore(session, -1);
        statusBar()->showMessage(why.isEmpty() ? uiText("Kinetica", "Сцена восстановлена по журналу (Ctrl+Z вернёт прежнюю)") : uiText("Kinetica", "Не восстановлено: ") + why, 8000);
    });
}

void MainWindow::startBuilder(bool interactive) {
    QString error;
    const bool resumed = !restartFile_.isEmpty() && resumeAfterRestart(error);
    if (!error.isEmpty()) {
        QMessageBox::warning(this, uiText("Kinetica", "Не удалось восстановить сцену"),
                             error + "\n" + QDir::toNativeSeparators(restartFile_));
        error.clear();
    }
    const bool person = qApp->property("keInteractive").toBool(); // a run nobody watches meets a newcomer only when told to
    const bool firstMinute = interactive && restartFile_.isEmpty() && startScene_.isEmpty() &&
                             (forceFirstStart_ || (person && !QSettings().value(kFirstMinuteDone, false).toBool()));
    const QString scene = firstMinute ? scenesDir() + "/ur5e.kscene" : startScene_; // a robotics editor opens with a robot
    if (!resumed) {
        if (!scene.isEmpty() && !builder_->openFile(scene, error)) QMessageBox::warning(this, uiText("Kinetica", "Открыть сцену"), error);
        if (scene.isEmpty() || !error.isEmpty()) builder_->newScene();
    }
    if (firstMinute) QTimer::singleShot(0, this, [this] { // after the first layout: the robot close, the bubble at «Запись»
        for (const ke::JointObject& j : builder_->graph().joints) { // a robot's root: the group its links hang under
            const std::vector<uint32_t> chain = ke::ancestry(builder_->graph(), j.a);
            if (chain.size() < 2) continue;
            builder_->select(chain.back()); // the chain runs from the link up to its root
            builder_->frameSelected();
            builder_->select(0);
            break;
        }
        startFirstMinute();
    });
    if (interactive) QTimer::singleShot(2500, this, [this] { checkBlankView(); }); // a white window: offer the CPU
    if (interactive) startJournal();
    // No question before the first frame: the simple mouse scheme is the default, and the choice
    // (the other two schemes) is one line in the last hint and in Вид → Управление.
}

// The first minutes with the UR5e: the bubble leads through «Запись», the arm by its keys and ■, the playhead, and
// what is next. Each step waits for its operation (the window's buttons and keys are operations too: EditorOps' listener);
// anything else leaves the bubble where it is, ✕ closes it for good.
void MainWindow::startFirstMinute() {
    hint_ = new FirstStartHint(this);
    connect(hint_, &FirstStartHint::closeClicked, this, &MainWindow::finishFirstMinute);
    if (!firstMinuteHeard_) {
        firstMinuteHeard_ = true;
        ops_->addListener([this](const QString&, const QString& name, const QJsonObject& args, const QJsonObject& answer, bool query) {
            if (hint_ && !query) QTimer::singleShot(0, this, [this, name, args, answer] { onFirstMinuteOp(name, args, answer); });
        });
        connect(builder_, &SceneBuilder::modeChanged, this, [this] { // stopped with no take: nothing more to lead to
            if (hint_ && hintStep_ == 1 && builder_->editing())
                QTimer::singleShot(1500, this, [this] { if (hint_ && hintStep_ == 1) finishFirstMinute(); });
        });
    }
    hintStep_ = 0;
    showFirstMinuteStep();
}

// The bubble at the current step's button: «Запись», ■ Стоп with the keys, the Sequencer's timeline, «Приём ▾».
void MainWindow::showFirstMinuteStep() {
    if (!hint_) return;
    if (hintStep_ == 0) {
        hint_->pointAt(createBar_->widgetForAction(recordAct_),
                       uiText("Kinetica", "Это рука UR5e. Нажмите «Запись»: сцена оживёт, и всё, что сделает рука, запишется"));
    } else if (hintStep_ == 1) {
        hint_->pointAt(createBar_->widgetForAction(stopAct_),
                       QString(uiText("Kinetica", "Ведите руку клавишами: W S A D — по полу, R F — вверх-вниз, Z X — поворот, пробел — схват. "
                               "Проще: щёлкните кубик и «Рука — к этому предмету» справа, потом F, пробел, R. %1"))
                           .arg(ops_->recording() ? uiText("Kinetica", "Хватит — «Стоп»") : uiText("Kinetica", "Записать — «Запись» рядом с «Пуском»")));
    } else if (hintStep_ == 2) {
        if (auto* dock = findChild<QDockWidget*>("sequencerDock")) dock->show(), dock->raise();
        hint_->pointAt(findChild<QWidget*>("sequencerTimeline"),
                       uiText("Kinetica", "Готово, это запись. Потяните бегунок по ленте — рука повторит. «▶ в Пуске» — Пуск сыграет её как анимацию"));
    } else {
        hint_->pointAt(findChild<QToolButton*>("sensorsButton"),
                       uiText("Kinetica", "Дальше: «Приём ▾» — глаза и чувство силы руке; «Файл → Примеры…» — другие сцены. Каждое действие — строкой Python: "
                       "Вид → Консоль API"));
        QTimer::singleShot(15000, this, [this] { if (hint_ && hintStep_ == 3) finishFirstMinute(); });
    }
}

// The step's operation came: the next step. A take is a scene_put of a sequence (sim_record's ■ or ■ Стоп).
void MainWindow::onFirstMinuteOp(const QString& name, const QJsonObject& args, const QJsonObject& answer) {
    if (!hint_ || !answer.value("ok").toBool(true)) return;
    // another scene: the bubble led through the UR5e, it ends with it (a tester's new scene kept «Это рука UR5e» over nothing)
    if (name == "scene_new" || name == "scene_open") return finishFirstMinute();
    QSettings().setValue(kFirstMinuteDone, true); // the bubble never comes back after the first step
    const bool take = name == "scene_put" && args.value("block").toString().startsWith("sequence");
    if (hintStep_ == 0 && (name == "sim_record" || name == "sim_play")) hintStep_ = 1;
    else if (hintStep_ == 1 && name == "sim_record" && ops_->recording()) {} // ▶ first, «Запись» after: the same step, its words anew
    else if (hintStep_ == 1 && take) hintStep_ = 2;
    else if (hintStep_ == 2 && name == "sequence_seek") hintStep_ = 3;
    else return;
    showFirstMinuteStep();
}

void MainWindow::finishFirstMinute() {
    QSettings().setValue(kFirstMinuteDone, true);
    if (hint_) hint_->deleteLater();
    hint_ = nullptr;
}

QString MainWindow::firstMinuteText() const { return hint_ ? hint_->text() : QString(); }

// An empty scene - a floor and nothing on it - is a blank page without a first step: the card in the middle of the
// view offers the three robots in one click and the whole gallery, as a game's start screen does. It goes with the
// first thing added; a robot opens by the same scene_open a script calls.
void MainWindow::showStartCard() {
    if (!startCard_) { // made once, at the start: its buttons are in the window (the UI contract names them) shown or not
        startCard_ = new QFrame;
        startCard_->setObjectName("startCard");
        startCard_->setStyleSheet("#startCard { background: rgba(16, 20, 26, 230); border: 1px solid #4a5566; border-radius: 12px; }"
                                  "#startCard QLabel { color: #e8eef4; background: transparent; }"
                                  "#startCard QPushButton { background: #2a3240; color: #f0f4f8; border: 1px solid #4a5566; border-radius: 8px; "
                                  "padding: 10px 18px; font-size: 12pt; }"
                                  "#startCard QPushButton:hover { background: #34405a; border-color: #7aa7ff; }");
        auto* column = new QVBoxLayout(startCard_);
        column->setContentsMargins(24, 18, 24, 18);
        column->setSpacing(12);
        auto* title = new QLabel(uiText("Kinetica", "С чего начать?"));
        title->setStyleSheet("font-size: 15pt; font-weight: 600;");
        title->setAlignment(Qt::AlignCenter);
        auto* header = new QGridLayout;
        header->addWidget(title, 0, 0, Qt::AlignCenter);
        auto* dismiss = new QToolButton;
        dismiss->setObjectName("startDismiss");
        dismiss->setText(QString::fromUtf8("×"));
        dismiss->setToolTip(uiText("Kinetica", "Закрыть подсказку (Esc)"));
        dismiss->setAccessibleName(dismiss->toolTip());
        dismiss->setFixedSize(28, 28);
        dismiss->setStyleSheet("QToolButton { background: transparent; border: none; border-radius: 5px; color: #cdd6e3; font-size: 20px; }"
                               "QToolButton:hover, QToolButton:focus { background: #34405a; color: white; }");
        connect(dismiss, &QToolButton::clicked, this, &MainWindow::dismissStartCard);
        header->addWidget(dismiss, 0, 0, Qt::AlignRight);
        column->addLayout(header);
        auto* robots = new QHBoxLayout;
        const struct { const char* name; const char* word; const char* file; } kinds[] = {
            {"startArm", QT_TRANSLATE_NOOP("Kinetica", "Рука UR5e"), "ur5e.kscene"},
            {"startCar", QT_TRANSLATE_NOOP("Kinetica", "Машинка Husky"), "Husky — объезд препятствий.kscene"},
            {"startDrone", QT_TRANSLATE_NOOP("Kinetica", "Дрон X500"), "X500 — полёт за кубом.kscene"}};
        for (const auto& k : kinds) {
            auto* open = new QPushButton(uiText("Kinetica", k.word));
            open->setObjectName(k.name);
            const QString file = scenesDir() + "/" + QString::fromUtf8(k.file);
            connect(open, &QPushButton::clicked, this, [this, file] {
                operators()->run("scene_open", {{"file", file}}, [](const QJsonObject&) {}, "ui");
            });
            robots->addWidget(open);
        }
        column->addLayout(robots);
        auto* more = new QPushButton(uiText("Kinetica", "Все примеры…"));
        more->setObjectName("startGallery");
        more->setStyleSheet("background: transparent; border: none; color: #9fbfff; font-size: 11pt; padding: 2px;");
        connect(more, &QPushButton::clicked, this, &MainWindow::openGallery);
        column->addWidget(more, 0, Qt::AlignCenter);
        auto* own = new QLabel(uiText("Kinetica", "или своё: «Фигура ▾» сверху"));
        own->setStyleSheet("color: #8a96a4;");
        own->setAlignment(Qt::AlignCenter);
        column->addWidget(own);
        auto* middle = new QGridLayout(view_); // the view's only layout: it keeps the card in the middle as the view resizes
        middle->addWidget(startCard_, 0, 0, Qt::AlignCenter);
    }
    const ke::SceneGraph& g = builder_->graph();
    const bool empty = builder_->editing() && g.entities.size() <= 1 && g.joints.empty() && g.sensors.empty() && g.lights.size() <= 2;
    startCard_->setVisible(empty && !startDismissed_);
    if (empty && !startDismissed_) startCard_->raise();
}

void MainWindow::dismissStartCard() {
    startDismissed_ = true;
    sceneFresh_ = false;
    startCard_->hide();
    view_->setFocus();
}

// A scene just opened says its next step in the view, big: «▶ Пуск». A tester found only «Press Play» in grey in the
// status bar and the green ▶ among fifteen buttons. It goes at the first run or the first thing picked - the person is
// on their way; it is the same sim_play the toolbar's ▶ runs.
void MainWindow::showPlayCard() {
    if (!playCard_) { // made once: the UI contract names it, shown or not
        playCard_ = new QPushButton(QString::fromUtf8("▶  ") + uiText("Kinetica", "Пуск — оживить сцену"), view_);
        playCard_->setObjectName("playCard");
        playCard_->setCursor(Qt::PointingHandCursor);
        playCard_->setStyleSheet("#playCard { background: rgba(28, 74, 44, 235); color: #e8ffe9; border: 1px solid #6ee882; "
                                 "border-radius: 10px; padding: 10px 22px; font-size: 13pt; font-weight: 600; }"
                                 "#playCard:hover { background: rgba(44, 110, 64, 245); }");
        connect(playCard_, &QPushButton::clicked, this, [this] { operators()->run("sim_play", {}, [](const QJsonObject&) {}, "ui"); });
        playCard_->hide();
    }
    const bool show = sceneFresh_ && builder_->editing() && !(startCard_ && startCard_->isVisible());
    playCard_->setVisible(show);
    if (!show) return;
    playCard_->adjustSize();
    playCard_->move((view_->width() - playCard_->width()) / 2, view_->height() - playCard_->height() - 24);
    playCard_->raise();
}

// ---------------------------------------------------------------------------
// Примеры
// ---------------------------------------------------------------------------
void MainWindow::openGallery() {
    ExamplesGallery gallery(scenesDir(), this); // the scenes' folder: examples/ itself holds none, the gallery stood empty
    if (gallery.exec() != QDialog::Accepted || !gallery.chosen()) return;
    QString error;
    if (!builder_->openFile(gallery.chosen()->sceneFile, error)) QMessageBox::warning(this, uiText("Kinetica", "Открыть сцену"), error);
}

// The gallery with every picture made, saved as a PNG; then the program quits (--gallery-shot).
void MainWindow::runGalleryShot(const QString& file) {
    auto* gallery = new ExamplesGallery(scenesDir(), this);
    gallery->show();
    auto save = [gallery, file] {
        gallery->grab().save(file);
        qApp->quit();
    };
    if (gallery->pendingThumbnails() == 0) QTimer::singleShot(600, gallery, save);
    else connect(gallery, &ExamplesGallery::thumbnailsDone, gallery, [save] { QTimer::singleShot(600, save); });
    QTimer::singleShot(20 * 60 * 1000, gallery, save); // whatever is ready after 20 minutes
}

namespace {

// A button that keeps to the top right corner of the widget it stands on, above whatever else covers it (the sticks).
class CornerButton : public QToolButton {
public:
    explicit CornerButton(QWidget* on) : QToolButton(on) { on->installEventFilter(this), setAttribute(Qt::WA_AcceptTouchEvents); }

protected:
    bool eventFilter(QObject*, QEvent* e) override {
        if (e->type() == QEvent::Resize || e->type() == QEvent::Show) place();
        return false;
    }
    void showEvent(QShowEvent* e) override { QToolButton::showEvent(e), place(); } // its widget may never resize again
    bool event(QEvent* e) override { // a finger on a phone: its own, never the thumb sticks' under it
        if (e->type() == QEvent::TouchBegin || e->type() == QEvent::TouchUpdate) return e->accept(), true;
        if (e->type() == QEvent::TouchEnd) return e->accept(), click(), true;
        return QToolButton::event(e);
    }

private:
    void place() {
        const int side = std::max(56, std::min(parentWidget()->width(), parentWidget()->height()) / 9), gap = side / 3;
        setGeometry(parentWidget()->width() - side - gap, gap, side, side), setIconSize(QSize(side * 2 / 3, side * 2 / 3)), raise();
    }
};

} // namespace

// A scene played as a game: only the 3D view, full screen, the physics drawn over it as hints (H); on a touch screen two
// thumb sticks (TouchSticks.h) are its game controller. The view - from behind the driven body, or through each camera
// of the scene and each camera sensor in turn - is the camera button's in the corner, or C's.
// The world starts once the scene's plugins are up - one started after ▶ never hears it, and a car whose driver is a
// plugin stands - at most 15 s; then the view looks through the scene's camera, else chases what its first controller
// drives (a car's actions drive its chassis). Every step is an operation, as a button's.
void MainWindow::setGameMode() {
    game_ = true;
    hideChrome(); // not the thumbnail's off-screen switch: a phone's window flipped off and on loses its surface (black)
    view_->setOverlayVisible(false); // the editor's words over the view - the scene's name, the navigation cube - are not the game's
    for (QDockWidget* d : findChildren<QDockWidget*>()) // ▶ brings the play bar and its panels back: in a game they stay away
        connect(d, &QDockWidget::visibilityChanged, d, [d](bool on) { if (on) d->hide(); });
    for (QToolBar* t : findChildren<QToolBar*>())
        connect(t, &QToolBar::visibilityChanged, t, [t](bool on) { if (on) t->hide(); });
    // The physics as hints over the game, H on and off: the joints with their frames, the contact points with their forces,
    // the bodies' speeds and centres of mass - the laboratory's layers (LabLayers.cpp), the editor's own marks.
    using L = ke::DrawLayer;
    const uint32_t hints = 1u << uint32_t(L::ContactPoints) | 1u << uint32_t(L::ContactImpulses) | 1u << uint32_t(L::Velocities) |
                           1u << uint32_t(L::JointFrames) | 1u << uint32_t(L::CentreOfMass) | 1u << uint32_t(L::Setpoints);
    ke::Probe::setLayers(hints);
    connect(new QShortcut(QKeySequence(Qt::Key_H), this), &QShortcut::activated, this, [this, hints] {
        const bool on = ke::Probe::layers() == 0;
        ke::Probe::setLayers(on ? hints : 0u);
        view_->setMarksVisible(on);
    });
    connect(new QShortcut(QKeySequence(Qt::Key_Escape), this), &QShortcut::activated, this, &QWidget::close);
    showFullScreen();
    auto waited = std::make_shared<int>(0);
    auto start = std::make_shared<std::function<void()>>();
    *start = [this, waited, start] {
        ops_->run("plugin_list", {}, [this, waited, start](const QJsonObject& r) {
            const QJsonArray all = r.value("plugins").toArray();
            const bool starting = std::any_of(all.begin(), all.end(), [](const QJsonValue& p) { return p.toObject().value("state").toString() == "запускается"; });
            if (starting && ++*waited < 150) return void(QTimer::singleShot(100, this, *start));
            ops_->run("sim_play", {}, [this](const QJsonObject&) {
                updateSimulationBar(); // the panels' reader, as ▶ makes it
                if (controllerKeys_ && TouchSticks::touchScreen()) { // a phone: thumb sticks, a plugged-in pad shown on them
                    auto* sticks = new TouchSticks(view_);
                    controllerKeys_->usePad(sticks->pad());
                    sticks->follow([keys = controllerKeys_](const std::string& control) { return keys->pluggedValue(control); });
                }
                std::vector<int> eyes; // what the view can look through: the scene's cameras, the camera sensors
                for (const auto& c : builder_->graph().cameras) eyes.push_back(int(c.id));
                for (const auto& s : builder_->graph().sensors)
                    if (s.kind == ke::SensorKind::Camera || s.kind == ke::SensorKind::Stereo) eyes.push_back(int(s.id));
                int chased = 0;
                for (const auto& c : builder_->graph().controllers)
                    for (const auto& a : c.actions)
                        if (!chased && a.target) chased = int(a.target);
                auto turn = std::make_shared<int>(-1); // -1: from behind the driven body, else which eye
                const auto look = [this, eyes, chased, turn] {
                    if (*turn >= 0 && *turn < int(eyes.size())) return ops_->run("view_through", {{"camera", eyes[size_t(*turn)]}}, [](const QJsonObject&) {}, "ui");
                    ops_->run("view_through", {}, [this, chased](const QJsonObject&) {
                        if (chased) ops_->run("view_follow", {{"body", chased}, {"chase", true}}, [](const QJsonObject&) {}, "ui");
                    }, "ui");
                };
                const auto next = [eyes, turn, look] { *turn = *turn + 1 < int(eyes.size()) ? *turn + 1 : -1, look(); };
                if (!eyes.empty()) {
                    if (cameraPicker_) cameraPicker_->retire(); // the editor's «Смотрю через» list: the button says it
                    auto* button = new CornerButton(view_);
                    button->setObjectName("gameViewButton");
                    button->setIcon(deviceIcon(DeviceIcon::Camera, 48));
                    button->setToolTip(uiText("Kinetica", "Вид: снаружи или через камеру (C)"));
                    button->setStyleSheet("QToolButton { background: rgba(20, 22, 28, 150); border-radius: 12px; }");
                    connect(button, &QToolButton::clicked, this, next);
                    button->show();
                    connect(new QShortcut(QKeySequence(Qt::Key_C), this), &QShortcut::activated, this, next);
                }
                if (!builder_->graph().cameras.empty()) *turn = 0; // a scene with a camera of its own starts through it
                look();
            }, "ui");
        }, "ui");
    };
    QTimer::singleShot(300, this, *start); // the plugins' host scans first
}

void MainWindow::setThumbnailMode() {
    setAttribute(Qt::WA_DontShowOnScreen);
    hideChrome();
}

// The 3D view alone: no panels, bars, menu or the view's own overlay.
void MainWindow::hideChrome() {
    for (QDockWidget* d : findChildren<QDockWidget*>()) d->hide();
    for (QToolBar* t : findChildren<QToolBar*>()) t->hide();
    menuBar()->hide();
    statusBar()->hide();
    view_->setOverlayVisible(false);
}
