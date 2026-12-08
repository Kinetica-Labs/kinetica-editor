// The editor for a script's source attached to a scene component (Python or Rust): VS Code or the program the person set.
#pragma once

#include <QIcon>
#include <QString>
#include <QStringList>

class QWidget;

struct CodeEditorShortcut {
    QString label;
    QIcon icon;
};

// The known code editors found on this computer (VS Code and its forks, Zed, Sublime, JetBrains, Kate, GNOME's), as paths.
QStringList installedCodeEditors();
// «Настройки → Редактор кода…»: the found ones as a list with icons; a typed name or path is kept as typed.
bool configureCodeEditor(QWidget* parent);
CodeEditorShortcut codeEditorShortcut();
// A source file's one icon, as Finder and Explorer draw it: the file with its editor's mark in the corner (not two icons in a row).
QIcon sourceFileIcon(const QIcon& file, const QIcon& editor);
QString openCodeSource(const QString& path, int line = 0);
// The VS Code workspace a script's folder opens in (made once, then the person's): with the Python SDK and Pylance, or for
// a Rust script (Cargo.toml) with the kinetica library and rust-analyzer. Empty: it could not be written.
QString workspaceFor(const QString& plugin);
