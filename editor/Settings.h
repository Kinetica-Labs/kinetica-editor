#pragma once
// The editor's own settings - of this computer, kept by QSettings, not of a scene: one table, by section. The settings window
// (SettingsDialog.cpp) draws it, settings_get and settings_set (EditorOpsSettings.cpp) read and write it, and the build
// paths among them go to the «Терминал» and to packaging/build-game.sh as the environment variables the script reads.
#include <QString>
#include <QStringList>
#include <QVariant>

#include <vector>

struct SettingSpec {
    enum class Kind { Bool, Choice, Folder, Text, Int };
    const char* key;     // QSettings key
    const char* section; // the window's section (Russian; uiText at the window)
    const char* label;
    Kind kind;
    QVariant fallback;   // when never set; a folder's may name the home ("~")
    QStringList choices; // Choice
    int least = 0, most = 0; // Int
    const char* env = "";    // the variable it is given as to the terminal and the game build, "" none
    const char* help = "";
    bool restart = false;    // applies at the next start
    bool made = false;       // a folder the editor makes when it writes there: not looked for, no «found» mark
};

const std::vector<SettingSpec>& settingSpecs();
const SettingSpec* settingSpec(const QString& key);
QVariant settingValue(const SettingSpec& s);              // as set, or its fallback
QString settingProblem(const SettingSpec& s, const QVariant& v); // what is wrong with a value (empty: nothing)
bool settingFound(const SettingSpec& s);                  // a folder that is there (others: true)
QStringList settingsEnvironment();                        // NAME=value of each setting with an env, set or found
