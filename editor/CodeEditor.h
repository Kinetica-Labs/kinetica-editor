// The editor for a script's source attached to a scene component (Python or Rust): VS Code or the program the person set.
#pragma once

#include <QIcon>
#include <QString>

class QWidget;

struct CodeEditorShortcut {
    QString label;
    QIcon icon;
};

bool configureCodeEditor(QWidget* parent);
CodeEditorShortcut codeEditorShortcut();
QString openCodeSource(const QString& path, int line = 0);
// The VS Code workspace a script's folder opens in (made once, then the person's): with the Python SDK and Pylance, or for
// a Rust script (Cargo.toml) with the kinetica library and rust-analyzer. Empty: it could not be written.
QString workspaceFor(const QString& plugin);
