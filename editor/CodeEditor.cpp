// Open a plugin's Python source in the configured editor, with SDK imports resolved in VS Code.
#include "CodeEditor.h"
#include "PythonRuntime.h"
#include "UiLanguage.h"

#include <QApplication>
#include <QCryptographicHash>
#include <QFileIconProvider>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLineEdit>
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

QString codeWorkspaceEditorName(const QString& executable) {
    const QString name = QFileInfo(executable).completeBaseName().toLower();
    if (name == "code") return "VS Code";
    if (name == "code-insiders" || name == "code - insiders") return "VS Code Insiders";
    if (name == "codium" || name == "vscodium") return "VSCodium";
    return {};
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

bool configureCodeEditor(QWidget* parent) {
    QSettings settings;
    bool accepted = false;
    const QString editor = QInputDialog::getText(parent, uiText("Kinetica", "Редактор кода"),
        uiText("Kinetica", "Имя или путь к программе. Пустое поле — VS Code."),
        QLineEdit::Normal, settings.value(editorKey).toString(), &accepted).trimmed();
    if (!accepted) return false;
    if (editor.isEmpty()) settings.remove(editorKey);
    else settings.setValue(editorKey, editor);
    return true;
}

CodeEditorShortcut codeEditorShortcut() {
    const QString program = codeEditorProgram();
    const QString name = codeWorkspaceEditorName(program);
    const QString base = QFileInfo(program).completeBaseName();
    const QString executable = QFileInfo(program).isAbsolute() ? program : QStandardPaths::findExecutable(program);
    QIcon icon;
    if (!name.isEmpty()) {
        const QString theme = name == "VSCodium" ? "vscodium"
                            : name == "VS Code Insiders" ? "visual-studio-code-insiders" : "visual-studio-code";
        icon = QIcon::fromTheme(theme);
#ifdef Q_OS_LINUX
        if (icon.isNull() && !executable.isEmpty()) {
            const QDir bin(QFileInfo(QFileInfo(executable).canonicalFilePath()).absolutePath());
            const QString image = bin.filePath("../resources/app/resources/linux/code.png");
            if (QFileInfo::exists(image)) icon = QIcon(image);
        }
#endif
    } else {
        icon = QIcon::fromTheme(base);
    }
    if (icon.isNull() && !executable.isEmpty()) icon = QFileIconProvider().icon(QFileInfo(executable));
    if (icon.isNull()) icon = QApplication::style()->standardIcon(QStyle::SP_FileIcon);
    return {name.isEmpty() ? base : name, icon};
}

QString openCodeSource(const QString& path, int line) {
    const QFileInfo source(path);
    if (!source.isFile()) return QString(uiText("Kinetica", "Файл исходного кода не найден: %1")).arg(path);

    // A run nobody watches (a self-test, an agent's bench) opens nothing on the person's desktop: its click on a component
    // once put a test's temporary plugin in the person's VS Code.
    if (!qApp->property("keInteractive").toBool()) return QString(uiText("Kinetica", "Запуск без человека: «%1» не открыт")).arg(source.fileName());
    const QString executable = codeEditorProgram();
    const QString file = source.absoluteFilePath();
    QStringList args{file};
    if (!codeWorkspaceEditorName(executable).isEmpty()) {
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
