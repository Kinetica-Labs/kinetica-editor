// The editor's settings table (Settings.h): each setting's key, section, words, kind and fallback, as the window keeps them.
// The fallbacks are those the code read before the table: a setting is moved here, never its meaning changed.
#include "Settings.h"

#include <QDir>
#include <QFileInfo>
#include <QSettings>
#include <QStandardPaths>

namespace {

QString home(const QString& path) { return path.startsWith("~") ? QDir::homePath() + path.mid(1) : path; }

// The first JDK 17 in the home folder, as build-game.sh looks for it (~/jdk-17*).
QString jdk() {
    const QStringList found = QDir::home().entryList({"jdk-17*"}, QDir::Dirs, QDir::Name);
    return found.isEmpty() ? QString() : QDir::home().filePath(found.first());
}

} // namespace

const std::vector<SettingSpec>& settingSpecs() {
    using K = SettingSpec::Kind;
    static const std::vector<SettingSpec> all = {
        {"ui/language", "Интерфейс", "Язык", K::Choice, "ru", {"ru", "en"}, 0, 0, "", "Русский или English; окно откроется заново на нём", true},
        {"ui/agentPlate", "Интерфейс", "Плашка «Агент управляет»", K::Bool, true, {}, 0, 0, "",
         "Оранжевая плашка над видом, пока редактором управляет агент или скрипт через API"},
        {"render/softwareGL", "Вид", "Рисовать без видеокарты (программный OpenGL)", K::Bool, false, {}, 0, 0, "",
         "Когда драйвер видеокарты не работает: медленнее, но окно открывается всегда", true},
        {"render/folder", "Рендер", "Папка кадров анимации", K::Folder, "", {}, 0, 0, "", "Куда «Рендер ▾ → Анимация» пишет кадры", false, true},
        {"traced/width", "Рендер", "Ширина снимка «точно», пикселей", K::Int, 1920, {}, 64, 7680, "", "Снимок лучами: «Рендер ▾ → Снимок «точно»»"},
        {"traced/rays", "Рендер", "Лучей на пиксель", K::Int, 32, {}, 1, 4096, "", "Больше - чище, но дольше"},
        {"tools/codeEditor", "Редактор кода", "Программа для кода", K::Text, "", {}, 0, 0, "",
         "Имя или путь программы, в которой открываются скрипты и плагины; пусто - VS Code"},
        {"games/folder", "Сборка игр", "Папка собранных игр", K::Folder, "~/Kinetica/games/builds", {}, 0, 0, "", "Куда game_build кладёт готовые игры", false, true},
        {"build/qtDir", "Сборка игр", "Qt 6", K::Folder, "~/Qt/6.7.3", {}, 0, 0, "QT_DIR",
         "Папка версии Qt: внутри gcc_64 (Linux) и android_arm64_v8a (Android)"},
        {"build/androidSdk", "Сборка игр", "Android SDK (с NDK)", K::Folder, "~/ANDROID/SDK", {}, 0, 0, "ANDROID_SDK_ROOT", "Для игр под Android"},
        {"build/jdk", "Сборка игр", "JDK 17", K::Folder, "", {}, 0, 0, "JAVA_HOME", "Для игр под Android; пусто - первая ~/jdk-17*"},
        {"build/cmakeFlags", "Сборка игр", "Флаги CMake", K::Text, "", {}, 0, 0, "KE_CMAKE_FLAGS",
         "Добавляются к сборке игры: например -DKE_DOUBLE=ON"},
    };
    return all;
}

const SettingSpec* settingSpec(const QString& key) {
    for (const SettingSpec& s : settingSpecs())
        if (key == s.key) return &s;
    return nullptr;
}

QVariant settingValue(const SettingSpec& s) {
    const QVariant v = QSettings().value(s.key);
    if (v.isValid() && !(s.kind == SettingSpec::Kind::Folder && v.toString().isEmpty())) return s.kind == SettingSpec::Kind::Folder ? QVariant(home(v.toString())) : v;
    if (s.kind == SettingSpec::Kind::Folder) {
        if (QString(s.key) == "build/jdk") return jdk();
        if (QString(s.key) == "render/folder") return QStandardPaths::writableLocation(QStandardPaths::MoviesLocation) + "/kinetica-frames";
        return home(s.fallback.toString());
    }
    return s.fallback;
}

QString settingProblem(const SettingSpec& s, const QVariant& v) {
    switch (s.kind) {
    case SettingSpec::Kind::Bool:
        return v.typeId() == QMetaType::Bool ? QString() : QString("ожидалось да или нет (true, false)");
    case SettingSpec::Kind::Choice:
        return s.choices.contains(v.toString()) ? QString() : "одно из: " + s.choices.join(", ");
    case SettingSpec::Kind::Int: {
        bool ok = false;
        const int n = v.toInt(&ok);
        return ok && n >= s.least && n <= s.most ? QString() : QString("целое от %1 до %2").arg(s.least).arg(s.most);
    }
    case SettingSpec::Kind::Folder:
    case SettingSpec::Kind::Text:
        return v.typeId() == QMetaType::QString ? QString() : QString("ожидалась строка");
    }
    return {};
}

bool settingFound(const SettingSpec& s) {
    return s.kind != SettingSpec::Kind::Folder || s.made || QFileInfo(settingValue(s).toString()).isDir();
}

QStringList settingsEnvironment() {
    QStringList out;
    for (const SettingSpec& s : settingSpecs()) {
        const QString value = settingValue(s).toString();
        if (*s.env && !value.isEmpty() && (s.kind != SettingSpec::Kind::Folder || settingFound(s))) out << QString(s.env) + "=" + value;
    }
    return out;
}
