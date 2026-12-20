// The play mode made unmistakable, and two safety nets (see MainWindow.h):
//   - the view gets an amber frame; mode and pose saving sit below it (SimulationBar);
//   - K keeps what the simulation did (SceneBuilder::keepSimulationPoses);
//   - Ctrl+K finds any command by name (CommandSearch);
//   - the scene's panel takes the keys while it plays (ControllerKeys: W A S D, R F, Z X, Space; T gives them back),
//     its words on the simulation bar;
//   - ● Запись beside ▶ (Ctrl+R): play and record the physics (sim_record) - again, or ■ Стоп, and the take is a new
//     sequence on the Sequencer's tab (one button, the run kept as an animation);
//   - a white window: if the GPU's first frames come back all one colour, the editor offers to start
//     again with the software renderer, and remembers the choice (Вид → Рендер на процессоре).
#include "MainWindow.h"
#include "UiLanguage.h"

#include "CommandSearch.h"
#include "ControllerKeys.h"
#include "Icons.h"
#include "EditorOps.h"
#include "SimulationBar.h"
#include "SceneBuilder.h"
#include "Viewport.h"

#include <QAction>
#include <QDateTime>
#include <QLabel>
#include <QJsonObject>
#include <QDockWidget>
#include <QCoreApplication>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QStatusBar>
#include <QStyle>
#include <QToolBar>
#include <QSettings>
#include <QStatusBar>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>

void MainWindow::buildPlayExtras() {
    keepAct_ = new QAction(uiText("Kinetica", "Сохранить положения из симуляции"), this);
    keepAct_->setObjectName("keepSimulation");
    keepAct_->setShortcut(Qt::Key_K);
    keepAct_->setToolTip(uiText("Kinetica", "Положения тел сейчас останутся после ■ Стоп (выбранных, или всех) — K"));
    connect(keepAct_, &QAction::triggered, builder_, &SceneBuilder::keepSimulationPoses);
    QMenu* sim = menuBar()->findChild<QMenu*>("simulationMenu");
    if (sim) sim->addAction(keepAct_);
    else addAction(keepAct_);
    auto* hints = new QAction(uiText("Kinetica", "Подсказка клавиш поверх сцены"), this);
    hints->setObjectName("sceneKeysCard");
    hints->setCheckable(true);
    hints->setChecked(true);
    connect(hints, &QAction::toggled, view_, [this](bool on) {
        view_->setProperty("hideControlHints", !on);
        view_->update();
    });
    if (sim) sim->addAction(hints);
    connect(builder_, &SceneBuilder::sceneFileChanged, hints, [hints](const QString& file) {
        hints->setData(file);
        hints->setChecked(!QSettings().value("hints/hiddenKeysCards").toStringList().contains(file));
    });
    connect(hints, &QAction::triggered, this, [this, hints](bool on) {
        const auto file = hints->data().toString();
        if (!file.isEmpty()) {
            QSettings settings;
            auto hidden = settings.value("hints/hiddenKeysCards").toStringList();
            hidden.removeAll(file);
            if (!on) hidden.append(file);
            settings.setValue("hints/hiddenKeysCards", hidden);
        }
        showKeysCard();
    });
    simulationBar_ = new SimulationBar(centralWidget(), keepAct_);
    qobject_cast<QVBoxLayout*>(centralWidget()->layout())->addWidget(simulationBar_);

    search_ = new CommandSearch(this);
    searchAct_ = new QAction(uiText("Kinetica", "Найти команду…"), this);
    searchAct_->setObjectName("commandSearch");
    searchAct_->setShortcut(QKeySequence("Ctrl+K"));
    connect(searchAct_, &QAction::triggered, search_, &CommandSearch::open);
    QMenu* help = menuBar()->findChild<QMenu*>("helpMenu");
    if (help) help->insertAction(help->actions().value(0), searchAct_);
    else addAction(searchAct_);

    auto* cpu = new QAction(uiText("Kinetica", "Рендер на процессоре (после перезапуска)"), this);
    cpu->setObjectName("softwareRender");
    cpu->setCheckable(true);
    cpu->setChecked(QSettings().value("render/softwareGL", false).toBool());
    connect(cpu, &QAction::toggled, this, [](bool on) { QSettings().setValue("render/softwareGL", on); });
    menuBar()->findChild<QMenu*>("viewMenu")->addAction(cpu);
}

// The frame, status row and available actions follow every mode change.
void MainWindow::updateSimulationBar() {
    if (!simulationBar_) return;
    if (controllerKeys_) controllerKeys_->sync(), simulationBar_->setNote(controllerKeys_->note());
    showKeysCard();
    const SceneBuilder::Mode m = builder_->mode();
    const bool builderPlay = m != SceneBuilder::Mode::Edit;
    view_->setPlayFrame(builderPlay);
    simulationBar_->setState(m == SceneBuilder::Mode::Playing, m == SceneBuilder::Mode::Paused, builderPlay);
    if (game_) simulationBar_->hide(); // a game is its view alone
    keepAct_->setEnabled(builderPlay);
}

// A robot driven by keys stands still at ▶ until a key: without a word, that looks broken. The card says the keys
// in the middle of the view, big, as a game's first screen does, and goes at the first key; the bar keeps the line.
void MainWindow::showKeysCard() {
    if (!keysCard_) { // made once: the UI contract names it, shown or not
        keysCard_ = new QLabel(view_);
        keysCard_->setObjectName("keysCard");
        keysCard_->setAttribute(Qt::WA_TransparentForMouseEvents); // the view under it still turns and picks
        keysCard_->setStyleSheet("#keysCard { background: rgba(16, 20, 26, 225); border: 1px solid #7cff9a; border-radius: 10px; "
                                 "color: #e8eef4; padding: 14px 20px; }");
        keysCard_->hide();
    }
    if (auto* hints = findChild<QAction*>("sceneKeysCard"); hints && !hints->isChecked()) return keysCard_->hide();
    if (game_ || !controllerKeys_ || !controllerKeys_->waiting()) return keysCard_->hide(); // a game's pad is no key
    QString rows;
    for (const ControllerKeys::KeyRow& row : controllerKeys_->rows()) {
        QStringList caps; // each key a cap: light letters on a dark key
        for (const QString& k : row.keys)
            caps << "<span style='background:#3a4250; color:#ffffff; font-weight:600;'>&nbsp;" + k.toHtmlEscaped() + "&nbsp;</span>";
        rows += "<tr><td style='padding:3px 0;'>" + caps.join("&nbsp;") + "</td><td style='padding:3px 0 3px 16px; color:#c8d2dc;'>" +
                row.doing.toHtmlEscaped() + "</td></tr>";
    }
    // Two columns: the keys, then what they do - the words start in one line.
    keysCard_->setText("<div style='font-size:15pt; font-weight:600; color:#7cff9a;'>" + QString(uiText("Kinetica", "Робот ждёт ваших клавиш")) +
                       "</div><table cellspacing='0' style='margin-top:10px;'>" + rows + "</table><div style='margin-top:10px; color:#8a96a4;'>" +
                       uiText("Kinetica", "Нажмите любую — карточка уйдёт. T — клавиши окну.") + "</div>");
    keysCard_->adjustSize();
    keysCard_->move((view_->width() - keysCard_->width()) / 2, view_->height() - keysCard_->height() - 24);
    keysCard_->show();
    keysCard_->raise();
}

// A frame that is all one colour: nothing was drawn (a white window). A grid of samples is enough.
bool MainWindow::looksBlank(const QImage& frame) {
    if (frame.isNull() || frame.width() < 8 || frame.height() < 8) return true;
    const QRgb first = frame.pixel(0, 0);
    int spread = 0;
    for (int j = 0; j < 24; ++j)
        for (int i = 0; i < 24; ++i) {
            const QRgb c = frame.pixel(i * (frame.width() - 1) / 23, j * (frame.height() - 1) / 23);
            spread = std::max({spread, std::abs(qRed(c) - qRed(first)), std::abs(qGreen(c) - qGreen(first)),
                               std::abs(qBlue(c) - qBlue(first))});
        }
    return spread < 4;
}

// On the GPU only (the software renderer is the cure): if the view shows nothing, one question.
// `pretend`: the self-test's way to see the question without a broken driver.
void MainWindow::checkBlankView(bool pretend) {
    if (!pretend && (view_->softwareRenderer() || !looksBlank(view_->grabFramebuffer()))) return;
    auto* box = new QMessageBox(QMessageBox::Warning, uiText("Kinetica", "Окно пустое?"),
                                uiText("Kinetica", "Похоже, видеокарта не нарисовала сцену: окно белое или одноцветное. Так бывает, "
                                "когда драйвер занят другой программой (например, видеоредактором).\n\n"
                                "Перезапустить редактор с рендером на процессоре? Выбор запомнится "
                                "(Вид → Рендер на процессоре)."),
                                QMessageBox::NoButton, this);
    box->setObjectName("blankViewDialog");
    box->setAttribute(Qt::WA_DeleteOnClose);
    QPushButton* restart = box->addButton(uiText("Kinetica", "Перезапустить на процессоре"), QMessageBox::AcceptRole);
    box->addButton(uiText("Kinetica", "Нет, всё видно"), QMessageBox::RejectRole);
    connect(restart, &QPushButton::clicked, this, [] {
        QSettings().setValue("render/softwareGL", true);
        QStringList args = QCoreApplication::arguments().mid(1);
        args << "--software-gl";
        QProcess::startDetached(QCoreApplication::applicationFilePath(), args);
        qApp->quit();
    });
    box->open(); // not modal to the rest: the window keeps working
}

void MainWindow::buildRecordAction() {
    recordAct_ = new QAction(controlIcon(ControlIcon::Record, 48), uiText("Kinetica", "Запись"), this); // ●
    recordAct_->setObjectName("actionRecord");
    recordAct_->setCheckable(true);
    recordAct_->setShortcut(QKeySequence("Ctrl+R"));
    recordAct_->setToolTip(uiText("Kinetica", "Пуск и запись (Ctrl+R): физика идёт и пишется. Ещё раз или ■ Стоп — запись становится секвенцией "
                           "«Запись N» во вкладке «Секвенсор»: смотреть бегунком и ▶ Просмотром; «▶ в Пуске» — повторять её как анимацию"));
    connect(recordAct_, &QAction::triggered, this, [this](bool on) {
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        if (!on && now - recordSince_ < 500) return recordAct_->setChecked(true); // the second click of a double click
        if (on) recordSince_ = now;
        ops_->run("sim_record", QJsonObject{{"on", on}}, [this](const QJsonObject& r) {
            syncRecord();
            if (!r["ok"].toBool()) return statusBar()->showMessage(r["error"].toString(), 8000);
            if (!r.contains("tracks")) return;
            statusBar()->showMessage(QString(uiText("Kinetica", "Записано: тел %1, ключей %2, %3 с — во вкладке «Секвенсор»: бегунок, ▶ Просмотр; «▶ в Пуске» повторит как анимацию"))
                                         .arg(r["tracks"].toInt()).arg(r["keys"].toInt()).arg(r["length"].toDouble(), 0, 'f', 2), 12000);
            if (auto* dock = findChild<QDockWidget*>("sequencerDock")) dock->show(), dock->raise(); // the take to look at
        }, "ui");
        syncRecord();
    });
    recordBlink_ = new QTimer(this);
    recordBlink_->setInterval(500);
    connect(recordBlink_, &QTimer::timeout, this, [this] {
        static bool lit = false;
        lit = !lit;
        recordAct_->setIcon(controlIcon(lit ? ControlIcon::Recording : ControlIcon::Record, 48));
    });
}

void MainWindow::syncRecord() {
    const bool on = ops_ && ops_->recording();
    // The window's colour while the scene runs - green playing, amber paused, red recording - on the top bar, the status
    // line and a frame round the 3D view: the mode seen at a glance, as the mode errors of every editor teach; Stop takes it off.
    const SceneBuilder::Mode m = builder_->mode();
    const QString run = m == SceneBuilder::Mode::Edit ? "" : on ? "record" : m == SceneBuilder::Mode::Playing ? "play" : "pause";
    for (QWidget* bar : {static_cast<QWidget*>(createBar_), static_cast<QWidget*>(statusBar())})
        if (bar && bar->property("run").toString() != run) bar->setProperty("run", run), bar->style()->unpolish(bar), bar->style()->polish(bar);
    view_->setRunFrame(run == "play" ? QColor(88, 200, 110) : run == "pause" ? QColor(240, 190, 80) : run == "record" ? QColor(226, 72, 72) : QColor());
    if (on == recordBlink_->isActive()) return;
    recordAct_->setChecked(on);
    recordAct_->setText(on ? uiText("Kinetica", "Пишется") : uiText("Kinetica", "Запись"));
    if (on) recordBlink_->start();
    else recordBlink_->stop(), recordAct_->setIcon(controlIcon(ControlIcon::Record, 48));
}
