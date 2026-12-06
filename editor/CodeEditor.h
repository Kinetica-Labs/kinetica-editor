// The editor for Python source attached to a scene component.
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
