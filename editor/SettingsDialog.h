#pragma once
// The settings window: the sections of the settings table (Settings.h) on the left, a section's settings on the right, as
// Blender's Preferences and VS Code's Settings have them. Each change is settings_set - the operation an agent calls - and a
// folder says whether it is there. One window at a time; the gear, «Файл → Настройки…» and Ctrl+, open it.
#include <QDialog>

class EditorOps;

class SettingsDialog : public QDialog {
public:
    SettingsDialog(EditorOps& ops, QWidget* parent);
    static void open(EditorOps& ops, QWidget* parent); // shows the one window, made the first time

private:
    QWidget* page(const QString& section);
    EditorOps& ops_;
};
