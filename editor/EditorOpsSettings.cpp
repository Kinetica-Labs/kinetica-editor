// The editor's settings as operations (Settings.h is the table): settings_get reads them, settings_set writes one - the
// settings window calls the same, so an agent or a script sets up the build paths as a person does.
#include "EditorOps.h"
#include "Settings.h"

#include <QJsonArray>
#include <QSettings>

namespace {

QJsonObject settingJson(const SettingSpec& s) {
    static const char* kinds[] = {"bool", "choice", "folder", "text", "int"};
    QJsonObject o{{"key", s.key}, {"section", s.section}, {"label", s.label}, {"kind", kinds[int(s.kind)]},
                  {"value", QJsonValue::fromVariant(settingValue(s))}, {"help", s.help}};
    if (!s.choices.isEmpty()) o.insert("choices", QJsonArray::fromStringList(s.choices));
    if (s.kind == SettingSpec::Kind::Int) o.insert("least", s.least), o.insert("most", s.most);
    if (s.kind == SettingSpec::Kind::Folder && !s.made) o.insert("found", settingFound(s)); // a folder made on writing is not looked for
    if (*s.env) o.insert("env", s.env);
    if (s.restart) o.insert("restart", true);
    return o;
}

} // namespace

void EditorOps::addSettingsOps() {
    addSync("settings_get", "The editor's own settings, of this computer (not of a scene): the language, the drawing, the render's "
                            "folder and rays, the code editor, the game build's folders - Qt, Android SDK, JDK - and CMake flags. Each: key, "
                            "section, label, kind (bool, choice, folder, text, int), value, help; a folder whether it is found; env - the "
                            "variable the terminal and the game build get it as; restart - applies at the next start. key: only that one",
            "{key?: str}", [](const QJsonObject& a) {
        if (a.contains("key")) {
            const SettingSpec* s = settingSpec(a.value("key").toString());
            if (!s) return error("no setting '" + a.value("key").toString() + "' (settings_get lists them)");
            return ok(settingJson(*s));
        }
        QJsonArray all;
        for (const SettingSpec& s : settingSpecs()) all.append(settingJson(s));
        return ok({{"settings", all}});
    });
    addSync("settings_set", "One of the editor's settings (settings_get lists them) set to value - checked by its kind: a bool, one of "
                            "its choices, a whole number in its range, a folder or text as a string (an empty folder: its default). "
                            "Kept on this computer at once; answers the setting as settings_get gives it",
            "{key: str, value: any}", [](const QJsonObject& a) {
        const SettingSpec* s = settingSpec(a.value("key").toString());
        if (!s) return error("no setting '" + a.value("key").toString() + "' (settings_get lists them)");
        const QVariant v = a.value("value").toVariant();
        if (const QString why = settingProblem(*s, v); !why.isEmpty()) return error(QString(s->key) + ": " + why);
        QSettings settings;
        if (s->kind == SettingSpec::Kind::Folder && v.toString().isEmpty()) settings.remove(s->key);
        else settings.setValue(s->key, s->kind == SettingSpec::Kind::Int ? QVariant(v.toInt()) : v);
        settings.sync();
        return ok(settingJson(*s));
    });
}
