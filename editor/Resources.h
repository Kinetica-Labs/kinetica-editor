#pragma once
// Where the program's own folders are (examples, data, python, plugins): next to the program when installed - in a
// macOS bundle in its Resources, beside the MacOS folder the program is in -, unpacked from the package itself (a phone's
// APK carries them as assets:/kinetica, read only by Qt: unpackShipped copies them where any file call reads them), else
// the source tree the build came from (KE_SOURCE_DIR, set by CMakeLists.txt). One rule for all of them.
#include <QCoreApplication>
#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QFileInfo>
#include <QStandardPaths>
#include <QString>

inline QString shippedDir() { return QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/shipped"; }

// The package's own folders and its game scene (game.kscene) into shippedDir(), anew at every start: a newer package's
// files replace the older's. Nothing to do where the package carries none (a desktop's program).
inline void unpackShipped(const QString& from = QStringLiteral("assets:/kinetica")) {
    if (!QDir(from).exists()) return;
    QDir(shippedDir()).removeRecursively();
    for (QDirIterator it(from, QDir::Files, QDirIterator::Subdirectories); it.hasNext();) {
        const QString file = it.next(), to = shippedDir() + file.mid(from.size());
        QDir().mkpath(QFileInfo(to).path());
        QFile::copy(file, to);
    }
}

inline QString resourceDir(const QString& name) {
    const QString exe = QCoreApplication::applicationDirPath();
    for (const QString& dir : {exe + "/" + name, exe + "/../Resources/" + name, shippedDir() + "/" + name})
        if (QDir(dir).exists()) return QDir::cleanPath(dir);
    return QStringLiteral(KE_SOURCE_DIR) + "/" + name;
}
