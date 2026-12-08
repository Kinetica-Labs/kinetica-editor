// Open a plugin's Python source in the configured editor, with SDK imports resolved in VS Code. «Настройки → Редактор
// кода…» lists the code editors found on this computer, as Unity's «External Script Editor» does; a typed path stays.
#include "CodeEditor.h"
#include "PythonRuntime.h"
#include "UiLanguage.h"

#include <QApplication>
#include <QComboBox>
#include <QCryptographicHash>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLabel>
#include <QPainter>
#include <QPixmap>
#include <QVBoxLayout>
#include <QFileIconProvider>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QSaveFile>
#include <QSettings>
#include <QStyle>

namespace {

constexpr auto editorKey = "tools/codeEditor";

QString defaultEditor() {
#ifdef Q_OS_WIN
    const QString located = QStandardPaths::findExecutable("Code.exe");
    if (!located.isEmpty()) return located;
    for (const QString& base : {qEnvironmentVariable("LOCALAPPDATA") + "/Programs", qEnvironmentVariable("ProgramFiles")}) {
        const QString program = base + "/Microsoft VS Code/Code.exe";
        if (QFileInfo(program).isFile()) return program;
    }
    return "Code.exe";
#else
    return "code";
#endif
}

QString codeEditorProgram() {
    const QString preferred = QSettings().value(editorKey).toString();
    return preferred.isEmpty() ? defaultEditor() : preferred;
}

// How an editor is told the line to open at: VS Code and its forks take a workspace and --goto file:line.
enum class LineArg { Workspace, Colon, Plus, Kate, JetBrains };

// The code editors a person may have, in the order the list offers them; program is the executable's base name.
struct KnownEditor {
    const char* program;
    const char* name;
    const char* icon; // the freedesktop theme name
    LineArg line;
};
constexpr KnownEditor knownEditors[] = {
    {"code", "VS Code", "visual-studio-code", LineArg::Workspace},
    {"code-insiders", "VS Code Insiders", "visual-studio-code-insiders", LineArg::Workspace},
    {"codium", "VSCodium", "vscodium", LineArg::Workspace},
    {"cursor", "Cursor", "cursor", LineArg::Workspace},
    {"windsurf", "Windsurf", "windsurf", LineArg::Workspace},
    {"antigravity", "Antigravity", "antigravity", LineArg::Workspace},
    {"zed", "Zed", "zed", LineArg::Colon},
    {"zeditor", "Zed", "zed", LineArg::Colon},
    {"subl", "Sublime Text", "sublime-text", LineArg::Colon},
    {"pycharm", "PyCharm", "pycharm", LineArg::JetBrains},
    {"pycharm-community", "PyCharm Community", "pycharm-community", LineArg::JetBrains},
    {"rustrover", "RustRover", "rustrover", LineArg::JetBrains},
    {"clion", "CLion", "clion", LineArg::JetBrains},
    {"kate", "Kate", "kate", LineArg::Kate},
    {"gnome-text-editor", "GNOME Text Editor", "org.gnome.TextEditor", LineArg::Plus},
    {"gedit", "gedit", "org.gnome.gedit", LineArg::Plus},
};

const KnownEditor* knownEditor(const QString& executable) {
    const QString base = QFileInfo(executable).completeBaseName().toLower();
    for (const KnownEditor& e : knownEditors)
        if (base == e.program) return &e;
    return nullptr;
}

QString codeWorkspaceEditorName(const QString& executable) {
    const KnownEditor* e = knownEditor(executable);
    return e && e->line == LineArg::Workspace ? QString(e->name) : QString();
}

QIcon editorIcon(const QString& executable) {
    const KnownEditor* known = knownEditor(executable);
    QIcon icon = QIcon::fromTheme(known ? QString(known->icon) : QFileInfo(executable).completeBaseName());
    const QString path = QFileInfo(executable).isAbsolute() ? executable : QStandardPaths::findExecutable(executable);
    if (icon.isNull() && known && known->line == LineArg::Workspace && !path.isEmpty()) { // VS Code's own picture beside its binary
        const QDir bin(QFileInfo(QFileInfo(path).canonicalFilePath()).absolutePath());
        const QString image = bin.filePath("../resources/app/resources/linux/code.png");
        if (QFileInfo::exists(image)) icon = QIcon(image);
    }
    if (icon.isNull() && !path.isEmpty()) icon = QFileIconProvider().icon(QFileInfo(path));
    return icon.isNull() ? QApplication::style()->standardIcon(QStyle::SP_FileIcon) : icon;
}

} // namespace

// A Rust script's folder (Cargo.toml) opens with its library beside it and rust-analyzer; a Python one with the SDK and
// Pylance. A Rust script once opened at its src/ with Python's settings: no completion at all.
QString workspaceFor(const QString& plugin) {
    const bool rust = QFileInfo::exists(plugin + "/Cargo.toml");
    const QString sdk = QDir::cleanPath(rust ? pythonPackage() + "/../rust/kinetica" : pythonPackage());
    const QDir directory(QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/CodeWorkspaces");
    if (!QDir().mkpath(directory.absolutePath())) return {};
    const QString key = QString::fromLatin1(QCryptographicHash::hash((plugin + '\n' + sdk).toUtf8(), QCryptographicHash::Sha256).toHex().left(16));
    const QString path = directory.filePath(QFileInfo(plugin).fileName() + "-" + key + ".code-workspace");
    if (QFileInfo::exists(path)) return path; // a person can customize their workspace in VS Code

    const QJsonObject workspace = rust ? QJsonObject{
        {"folders", QJsonArray{QJsonObject{{"path", plugin}}, QJsonObject{{"name", "Kinetica Rust library"}, {"path", sdk}}}},
        {"extensions", QJsonObject{{"recommendations", QJsonArray{"rust-lang.rust-analyzer"}}}},
    } : QJsonObject{
        {"folders", QJsonArray{QJsonObject{{"path", plugin}}, QJsonObject{{"name", "Kinetica Python SDK"}, {"path", sdk}}}},
        {"settings", QJsonObject{{"python.analysis.extraPaths", QJsonArray{sdk}}, {"python.defaultInterpreterPath", pythonInterpreter()}}},
        {"extensions", QJsonObject{{"recommendations", QJsonArray{"ms-python.python", "ms-python.vscode-pylance"}}}},
    };
    QSaveFile file(path);
    const QByteArray json = QJsonDocument(workspace).toJson();
    return file.open(QIODevice::WriteOnly) && file.write(json) == json.size() && file.commit() ? path : QString();
}

QStringList installedCodeEditors() {
    QStringList found;
    for (const KnownEditor& e : knownEditors) {
        const QString path = QStandardPaths::findExecutable(e.program);
        if (!path.isEmpty() && !found.contains(path)) found << path;
    }
    const QString fallback = defaultEditor(); // on Windows VS Code lives off PATH
    if (QFileInfo(fallback).isAbsolute() && QFileInfo(fallback).isFile() && !found.contains(fallback)) found.prepend(fallback);
    return found;
}

bool configureCodeEditor(QWidget* parent) {
    QSettings settings;
    QDialog dialog(parent);
    dialog.setWindowTitle(uiText("Kinetica", "Редактор кода"));
    auto* layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel(uiText("Kinetica", "Найденные на компьютере — или имя, путь к программе. Пустое поле — VS Code."), &dialog));
    auto* choice = new QComboBox(&dialog);
    choice->setObjectName("codeEditorChoice");
    choice->setEditable(true);
    choice->setMinimumWidth(420);
    for (const QString& path : installedCodeEditors()) {
        const KnownEditor* known = knownEditor(path);
        choice->addItem(editorIcon(path), known ? QString("%1 — %2").arg(known->name, path) : path, path);
    }
    const QString current = settings.value(editorKey).toString();
    const int at = choice->findData(current);
    if (at >= 0) choice->setCurrentIndex(at);
    else choice->setEditText(current);
    layout->addWidget(choice);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    if (dialog.exec() != QDialog::Accepted) return false;
    // A listed row stores its path; a typed text is the person's own name or path.
    const QString typed = choice->currentText().trimmed();
    const QString editor = choice->currentIndex() >= 0 && choice->itemText(choice->currentIndex()) == typed ? choice->currentData().toString() : typed;
    if (editor.isEmpty()) settings.remove(editorKey);
    else settings.setValue(editorKey, editor);
    return true;
}

CodeEditorShortcut codeEditorShortcut() {
    const QString program = codeEditorProgram();
    const KnownEditor* known = knownEditor(program);
    return {known ? QString(known->name) : QFileInfo(program).completeBaseName(), editorIcon(program)};
}

QIcon sourceFileIcon(const QIcon& file, const QIcon& editor) {
    QIcon out;
    for (const int size : {22, 44}) {
        QPixmap pm(size, size);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        file.paint(&p, QRect(0, 0, size * 4 / 5, size));
        const int b = size * 3 / 5; // the mark: three fifths of the icon, at the lower right, on a dark ground so it reads on the file
        const QRect mark(size - b, size - b, b, b);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(30, 33, 40, 230));
        p.drawRoundedRect(mark, b / 4.0, b / 4.0);
        editor.paint(&p, mark.adjusted(1, 1, -1, -1));
        out.addPixmap(pm);
    }
    return out;
}

QString openCodeSource(const QString& path, int line) {
    const QFileInfo source(path);
    if (!source.isFile()) return QString(uiText("Kinetica", "Файл исходного кода не найден: %1")).arg(path);

    // A run nobody watches (a self-test, an agent's bench) opens nothing on the person's desktop: its click on a component
    // once put a test's temporary plugin in the person's VS Code.
    if (!qApp->property("keInteractive").toBool()) return QString(uiText("Kinetica", "Запуск без человека: «%1» не открыт")).arg(source.fileName());
    const QString executable = codeEditorProgram();
    const QString file = source.absoluteFilePath();
    const KnownEditor* known = knownEditor(executable);
    const QString at = QString::number(line > 0 ? line : 1);
    QStringList args{file};
    if (known && known->line == LineArg::Colon) args = {file + ':' + at};
    if (known && known->line == LineArg::Plus) args = {file, '+' + at};
    if (known && known->line == LineArg::Kate) args = {"--line", at, file};
    if (known && known->line == LineArg::JetBrains) args = {"--line", at, file};
    if (known && known->line == LineArg::Workspace) {
        // The host loads plugin.py (or a Rust script's Cargo.toml) at the root; its source can be a module below it (src/).
        QDir plugin = source.absoluteDir();
        while (!plugin.exists("plugin.py") && !plugin.exists("Cargo.toml") && !plugin.isRoot()) plugin.cdUp();
        const QString workspace = workspaceFor(plugin.isRoot() ? source.absolutePath() : plugin.absolutePath());
        if (workspace.isEmpty()) return uiText("Kinetica", "Не удалось создать рабочую область VS Code.");
        args = {workspace, "--goto", line > 0 ? file + ':' + QString::number(line) : file};
    }
    if (QProcess::startDetached(executable, args, source.absolutePath())) return {};
    return QString(uiText("Kinetica", "Не удалось запустить редактор кода «%1». Проверьте «Настройки → Редактор кода».")).arg(executable);
}
