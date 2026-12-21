// The journal of the editor's operations (EditorOps.h): one JSON line per call that changed something -
// when, which session, who (the window or the API), the operation, the arguments it really used and how
// it went - appended to <app data>/ops-journal.jsonl and never rewritten. The queries (lists, blocks, the
// preview under the mouse, a pixel of a point) leave no line: they change nothing and come at every mouse
// move. Snapshots of the scene among the lines make it a way back (EditorJournalRestore.cpp): the core's
// edits are replayed from them; after anything else that changes the scene a snapshot is written, so a
// restore never has to replay what its arguments cannot say (a file's content, how long a scene played).
#include "EditorOps.h"

#include "SceneBuilder.h"
#include "api/Scene.h"
#include "scene/SceneOps.h"

#include "ke/Config.h"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QLockFile>
#include <QStandardPaths>

#include <algorithm>
#include <set>

namespace {

const std::set<QString>& queries() {
    static const std::set<QString> q = {"journal_lines", "scene_list", "scene_get", "assembly_snap", "assembly_suggest", "assembly_presets",
                                        "assembly_preview", "view_project", "ui_actions", "ui_pointer", "view_screenshot", "journal_sessions",
                                        "assistant_list", "view_get_layout", "graph_get"};
    return q;
}

constexpr size_t kRecent = 500;

} // namespace

// The window's own state and time: no change of the scene (selection_set, gizmo_set, view_look, ui_trigger,
// play, pause, a step - the scene played is not the scene authored; a stop is: it ends a play).
bool EditorOps::windowOnly(const QString& name) {
    for (const char* prefix : {"selection_", "gizmo_", "view_", "graph_", "ui_", "ops_", "journal_", "runtime_"})
        if (name.startsWith(prefix)) return true;
    if (wiring(name)) return true;
    return name == "sim_play" || name == "sim_record" || name == "controller_input" || name == "robot_command" || name == "sim_pause" || name == "sim_step" || name == "sim_impulse" || name == "force_fire" || name == "scene_save" || name == "session_start" ||
           name == "session_end" || name == "sequence_frame" || name == "sensor_watch";
}

QString EditorOps::kind(const QString& name) const {
    if (pluginOps_.count(name)) return "action";
    if (const ke::HostOp* host = ke::hostOp(name.toStdString())) return QString::fromStdString(host->kind);
    if (const ke::WorldOp* world = ke::worldOp(name.toStdString())) return QString::fromStdString(world->kind);
    if (name == "view_draw" || name == "console_note" || name == "console_type" || (name.startsWith("ui_") && name != "ui_actions")) return "window"; // no journal line, yet not a look
    if (isQuery(name)) return "query";
    const ke::SceneOp* core = ke::findSceneOp(name.toStdString());
    if (core && core->edit) return "edit";
    if (name.startsWith("journal_") || name.startsWith("runtime_")) return "action";
    return windowOnly(name) || name.startsWith("sim_") ? "window" : "action";
}

bool EditorOps::isQuery(const QString& name) {
    const ke::SceneOp* core = ke::findSceneOp(name.toStdString());
    const std::string word = name.toStdString();
    const ke::HostOp* host = ke::hostOp(word);
    const ke::WorldOp* world = ke::worldOp(word);
    return (host && host->kind == "query") || (world && world->kind == "query") || name == "runtime_status" || name == "view_draw" || name == "plugin_wait" || name == "plugin_reply" || name == "plugin_list" || name == "plugin_panel_set" || queries().count(name) > 0 ||
           (core && core->query) || name.endsWith("_get"); // a plugin's waiting and answering, a picture over the view: no scene change
}

QString EditorOps::journalFile() {
    if (journalFile_.isEmpty()) {
        journalFile_ = qEnvironmentVariable("KE_JOURNAL");
        if (journalFile_.isEmpty()) {
            const QString dir = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
            QDir().mkpath(dir);
            journalFile_ = dir + "/ops-journal.jsonl";
        }
    }
    return journalFile_;
}

// A line of this session: when, the session, the rest as given; the last lines kept for journal_lines (a
// snapshot's scene left out there: it is the file's).
void EditorOps::writeLine(QJsonObject line, bool keep) {
    line.insert("t", QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs));
    if (!session_.isEmpty()) line.insert("s", session_);
    QFile f(journalFile());
    if (f.open(QIODevice::Append | QIODevice::Text)) f.write(QJsonDocument(line).toJson(QJsonDocument::Compact) + "\n");
    if (!keep) line["args"] = QJsonObject{{"why", line["args"].toObject()["why"]}};
    recent_.push_back(line);
    if (recent_.size() > kRecent) recent_.pop_front();
}

void EditorOps::journal(const QString& source, const QString& name, const QJsonObject& args, const QJsonObject& answer) {
    if (isQuery(name) || wiring(name) || replaying_) return; // a plugin's wiring is no one's action - and carries its token
    QJsonObject line{{"src", source}, {"op", name}, {"args", args}, {"ok", answer.value("ok").toBool()}};
    if (answer.contains("error")) line.insert("error", answer.value("error"));
    writeLine(line);
    if (session_.isEmpty()) return; // no session (a test's own window): lines only
    if (name == "sim_play" || (name == "sim_step" && answer.value("ok").toBool())) playing_ = true;
    if (name == "sim_stop") playing_ = false;
    if (!answer.value("ok").toBool() || playing_ || windowOnly(name)) return;
    const ke::SceneOp* core = ke::findSceneOp(name.toStdString());
    if (core && core->edit && ++editsSinceSnapshot_ < snapshotEvery_) return; // replayed from the snapshot before
    snapshot(core && core->edit ? "every" : name);
}

// The scene as it is, when it is the authored one (edit mode): a checkpoint of the session.
QString EditorOps::snapshotSha(const QJsonObject& a) {
    const QByteArray whole = (a.value("scene").toString() + '\n' + a.value("base").toString()).toUtf8();
    return QString::fromLatin1(QCryptographicHash::hash(whole, QCryptographicHash::Sha1).toHex());
}

// A whole scene - about 240 KB a robot - at the session's start, every snapshotEvery_ edits, and after an undo, a stop, an
// open... Half of them were the scene of the snapshot before, bit for bit (a stop gives the scene back as before ▶): 420 MB
// of a 1.2 GB journal said nothing new. The same scene again (its scene and folder - its print) is a line naming the print
// and its own next id (an add undone leaves the scene but not the next id: the edits replayed after must make the ids they
// made); the restore takes that snapshot's scene, checks its print, and gives the ids from the line - a wrong scene is
// refused, never rebuilt. A session's first snapshot is always whole.
void EditorOps::snapshot(const QString& why) {
    if (session_.isEmpty() || !builder_->editing()) return;
    QJsonObject args{{"why", why}, {"scene", builder_->snapshotText()}, {"base", QString::fromStdString(builder_->graph().baseDirectory)},
                     {"next_id", double(builder_->nextIdToGive())}};
    const QString sha = snapshotSha(args);
    if (sha == lastSnapshotSha_) {
        writeLine({{"src", "journal"}, {"op", "journal_same"}, {"ok", true}, {"args", QJsonObject{{"why", why}, {"sha", sha}, {"next_id", args.value("next_id")}}}}, false);
    } else {
        args.insert("sha", sha);
        writeLine({{"src", "journal"}, {"op", "journal_snapshot"}, {"ok", true}, {"args", args}}, false);
        lastSnapshotSha_ = sha;
    }
    editsSinceSnapshot_ = 0;
}

void EditorOps::startSession() {
    if (!session_.isEmpty()) endSession();
    session_ = QDateTime::currentDateTimeUtc().toString("yyyyMMdd'T'HHmmsszzz") + "-" + QString::number(QCoreApplication::applicationPid());
    const QString dir = QFileInfo(journalFile()).absolutePath() + "/sessions";
    QDir().mkpath(dir);
    lock_ = std::make_shared<QLockFile>(dir + "/" + session_ + ".lock");
    lock_->setStaleLockTime(0); // held while the window lives; only a dead owner frees it
    lock_->tryLock(0);
    playing_ = false;
    lastSnapshotSha_.clear(); // a session's first snapshot is whole
    // The program that writes the session: every line of it is its (by "s"), so an old journal is read knowing whose words it holds.
    const QString version = QString("%1.%2.%3").arg(KE_VERSION_MAJOR).arg(KE_VERSION_MINOR).arg(KE_VERSION_PATCH);
    writeLine({{"src", "journal"}, {"op", "session_start"}, {"ok", true},
               {"args", QJsonObject{{"pid", double(QCoreApplication::applicationPid())}, {"version", version}}}});
    snapshot("start");
}

void EditorOps::endSession() {
    if (session_.isEmpty()) return;
    writeLine({{"src", "journal"}, {"op", "session_end"}, {"ok", true}, {"args", QJsonObject{}}});
    lock_.reset(); // unlocked and removed
    session_.clear();
}

void EditorOps::addJournalOps() {
    // file: another journal to read - a film's (examples/films/<name>.jsonl when the path is relative), not the window's.
    const auto journal = [this](const QJsonObject& a, QString& path) { return !(path = journalAt(a.value("file").toString())).isEmpty(); };
    const auto noJournal = [](const QJsonObject& a) { return error("no journal " + a.value("file").toString() + " (a film's: examples/films/)"); };
    addSync("journal_lines", "The journal's last lines: every change made from the window or the API (where the file is). With session: "
                             "all of that session's lines, numbered as journal_restore counts them (a snapshot's scene left out); file: "
                             "another journal - a film's, examples/films/<name>.jsonl", "{last?: int, session?: str, file?: str}",
            [this, journal, noJournal](const QJsonObject& a) {
        QString path;
        if (!journal(a, path)) return noJournal(a);
        QJsonArray lines;
        if (a.contains("session")) {
            for (QJsonObject l : sessionLines(a.value("session").toString(), path)) {
                if (l.value("op").toString() == "journal_snapshot") l["args"] = QJsonObject{{"why", l.value("args").toObject().value("why")}};
                lines.append(l);
            }
            if (lines.isEmpty()) return error("no session '" + a.value("session").toString() + "' in " + path + " (journal_sessions lists them)");
            return ok({{"lines", lines}, {"file", path}, {"session", a.value("session")}});
        }
        if (a.contains("file")) return error("file: give the session to read (journal_sessions with the same file lists them)");
        const int last = std::clamp(a.value("last").toInt(20), 1, int(kRecent));
        for (size_t k = recent_.size() > size_t(last) ? recent_.size() - size_t(last) : 0; k < recent_.size(); ++k) lines.append(recent_[k]);
        return ok({{"lines", lines}, {"file", journalFile()}, {"session", session_}});
    });
    addSync("journal_sessions", "Every session of the journal: id, start, end, lines, edits, crashed (it did not end and no window holds it); "
                                "file: another journal - a film's", "{file?: str}", [this, journal, noJournal](const QJsonObject& a) {
        QString path;
        if (!journal(a, path)) return noJournal(a);
        return ok({{"sessions", sessions(a.contains("file") ? path : QString())}, {"current", session_}});
    });
    addSync("journal_restore", "The scene of a session after one of its lines (none: its last) - its last snapshot before, the core edits "
                               "after it replayed; one undo step. file: the session of another journal - a film's",
            "{session: str, line?: int, file?: str}", [this, journal, noJournal](const QJsonObject& a) {
        QString path;
        if (!journal(a, path)) return noJournal(a);
        const QString why = restore(a.value("session").toString(), a.value("line").toInt(-1), a.contains("file") ? path : QString());
        return why.isEmpty() ? ok() : error(why);
    });
}
