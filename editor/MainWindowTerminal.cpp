// The bottom panel's «Терминал» (TerminalView.h): the person's shell beside the API console, a tab behind it. It knows its
// window: KE_EDITOR_PORT is this window's API port and the Python package is on PYTHONPATH, so `import kinetica`, the
// tools' client and an agent's MCP started in it drive this editor with nothing to set up. The shell starts when the tab is
// first shown, never in a run nobody watches; Enter after it ends starts a new one. It opens where the editor was started
// from, as an IDE's terminal opens in its project; started from a menu (its folder the root) - in the open scene's folder,
// else at home.
#include "MainWindow.h"
#include "Settings.h"

#include "EditorOps.h"
#include "Icons.h"
#include "Resources.h"
#include "SceneBuilder.h"
#include "TerminalView.h"
#include "UiLanguage.h"

#include <QDir>
#include <QDockWidget>
#include <QMenu>
#include <QMenuBar>

QString MainWindow::terminalFolder() const {
    const QString here = QDir::currentPath(), scene = QString::fromStdString(builder_->graph().baseDirectory);
    if (!QDir(here).isRoot()) return here;
    return !scene.isEmpty() && QDir(scene).exists() ? scene : QDir::homePath();
}

QStringList MainWindow::terminalEnvironment() {
    const QString python = resourceDir("clients/python"), before = qEnvironmentVariable("PYTHONPATH");
    return QStringList{"KE_EDITOR_PORT=" + QString::number(apiPort()), "PYTHONPATH=" + python + (before.isEmpty() ? "" : QDir::listSeparator() + before)} +
           settingsEnvironment(); // QT_DIR, ANDROID_SDK_ROOT, JAVA_HOME, KE_CMAKE_FLAGS of the settings: build-game.sh reads them
}

void MainWindow::buildTerminalDock() {
    auto* dock = new QDockWidget(uiText("Kinetica", "Терминал"), this);
    dock->setWindowIcon(panelIcon(PanelIcon::Console));
    dock->setObjectName("terminalDock");
    auto* terminal = new TerminalView(dock);
    dock->setWidget(terminal);
    addDockWidget(Qt::BottomDockWidgetArea, dock);
    if (auto* console = findChild<QDockWidget*>("consoleDock")) tabifyDockWidget(console, dock), console->raise(); // behind the console
    const auto run = [this, terminal] {
        QString why;
        terminal->start(qEnvironmentVariable("SHELL", "/bin/sh"), {}, terminalFolder(), terminalEnvironment(), why);
    };
    connect(terminal, &TerminalView::restartAsked, this, run);
    ops_->setGameBuilder([dock, terminal, this](const QString& program, const QStringList& args, const QString& folder) { // game_build
        dock->show(), dock->raise();
        QString why;
        return terminal->start(program, args, folder, terminalEnvironment(), why) ? QString() : why;
    });
    connect(dock, &QDockWidget::visibilityChanged, terminal, [terminal, run](bool shown) {
        if (shown && !terminal->running() && terminal->exitCode() == -1) run(), terminal->setFocus();
    });
    if (auto* view = menuBar()->findChild<QMenu*>("viewMenu")) {
        QAction* show = view->addAction(uiText("Kinetica", "Терминал"));
        show->setObjectName("actionTerminal");
        show->setToolTip(uiText("Kinetica", "Оболочка этого окна: в ней Python, скрипты и агент сразу работают с этим редактором"));
        connect(show, &QAction::triggered, dock, [dock] { dock->show(), dock->raise(); });
    }
}
