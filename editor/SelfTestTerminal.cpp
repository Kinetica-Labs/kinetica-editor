// The self-test of the bottom panel's «Терминал» (TerminalView.h, MainWindowTerminal.cpp): a program's coloured output
// and its exit code on the screen, keys typed reaching a shell, and the shell knowing its window. On Windows the terminal
// is not there yet and must say so in words.
#include "SelfTestSupport.h"

#include "MainWindow.h"
#include "TerminalView.h"

#include <algorithm>
#include <QDir>
#include <QDockWidget>
#include <QElapsedTimer>
#include <QKeyEvent>
#include <QMenu>
#include <QMenuBar>
#include <QSysInfo>

using namespace selftest;

namespace {

bool waitUntil(const std::function<bool()>& done, int ms = 5000) {
    QElapsedTimer t;
    t.start();
    while (!done() && t.elapsed() < ms) pump(20);
    return done();
}

void typeInto(QWidget* to, const QString& text) {
    for (const QChar ch : text) {
        const int key = ch == '\n' ? Qt::Key_Return : 0;
        QKeyEvent press(QEvent::KeyPress, key, Qt::NoModifier, ch == '\n' ? QString("\r") : QString(ch));
        QCoreApplication::sendEvent(to, &press);
    }
}

} // namespace

int runTerminalTests(QMainWindow& w) {
    Checker c;
    auto* mw = dynamic_cast<MainWindow*>(&w);
    auto* dock = w.findChild<QDockWidget*>("terminalDock");
    auto* menuItem = w.menuBar()->findChild<QAction*>("actionTerminal");
    c.check(dock && menuItem && dock->widget() && dock->widget()->objectName() == "terminalView", "«Терминал» is a tab of the bottom panel and an item of «Вид»");

    TerminalView view;
    view.resize(640, 240);
    QString why;
    if (QSysInfo::productType() == "windows") {
        c.check(!view.start("cmd.exe", {}, {}, {}, why) && why.contains("Windows") && view.text().contains("Windows"),
                "on Windows the terminal says in words that it is not there yet");
        return c.failures;
    }
    const bool started = view.start("/bin/sh", {"-c", "printf '\\033[31mкрасный\\033[0m ok:%s\\n' \"$KE_EDITOR_PORT\"; exit 3"}, {}, {"KE_EDITOR_PORT=4711"}, why);
    waitUntil([&] { return !view.running(); });
    const QColor red = view.foregroundAt(0, 0);
    std::printf("  a program's output: «%s»; its first letter %s; exit code %d\n", qPrintable(view.text().section('\n', 0, 0)), qPrintable(red.name()), view.exitCode());
    c.check(started && view.text().startsWith("красный ok:4711") && red.red() > 150 && red.green() < 100 && view.exitCode() == 3,
            "a program on the terminal: its coloured words in their colour, its environment, its exit code");

    TerminalView shell;
    shell.resize(640, 240);
    shell.start("/bin/sh", {}, {}, {"PS1=$ "}, why);
    pump(200);
    typeInto(&shell, "echo $((6*7))\nexit\n");
    waitUntil([&] { return !shell.running(); });
    std::printf("  typed into a shell: «%s»\n", qPrintable(shell.text().replace('\n', " / ")));
    c.check(shell.text().contains("\n42\n") && shell.exitCode() == 0, "keys typed reach the shell: «echo $((6*7))» answers 42, «exit» ends it with 0");

    const QStringList env = mw ? mw->terminalEnvironment() : QStringList();
    const bool builds = std::all_of(env.begin() + std::min<qsizetype>(2, env.size()), env.end(), [](const QString& e) { // then the build paths of the settings
        return e.startsWith("QT_DIR=") || e.startsWith("ANDROID_SDK_ROOT=") || e.startsWith("JAVA_HOME=") || e.startsWith("KE_CMAKE_FLAGS=");
    });
    c.check(env.size() >= 2 && env[0].startsWith("KE_EDITOR_PORT=") && env[0].section('=', 1).toInt() > 0 && env[1].contains("clients/python") && builds,
            ("the terminal's shell knows its window: " + env.join(", ")).toStdString().c_str());
    const QString folder = mw ? mw->terminalFolder() : QString();
    c.check(folder == QDir::currentPath() || QDir::currentPath() == "/", ("the terminal opens where the editor was started from: " + folder).toStdString().c_str());
    return c.failures;
}
