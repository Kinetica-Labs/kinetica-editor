// File-backed Python node. Signature discovery is independent of execution permission.
#pragma once
#include <QJsonObject>
#include <QJsonArray>
#include <QStringList>
#include <memory>

namespace graphui {
struct CodeSpec {
    QString file;
    QStringList channels, returns;
    QJsonObject roles; // Optional Annotated metadata, keyed by in.<name> or out.<name>.
    bool paths = false;  // Optional, bounded world-space preview, separate from control outputs.
    // Session state only. Never grant execution rights from a scene or its saved draft.
    QString path, source, error;
    QJsonArray layers;
    bool weightTest = false;
    QString weightMode = "trained";
    bool enabled = false;
    int line = 1;
};

QString codeDirectory(const QString& scene);
bool codeFileName(const QString& file);
QString codeTemplate();
QJsonObject inspectCode(const QString& source);
QJsonObject parseAssembly(const QString& source);

// The simulation and GUI use separate interpreters. One worker per active node,
// always on its own Qt event thread, even if its owner moves between threads.
class CodeWorker {
public:
    explicit CodeWorker(const CodeSpec& spec);
    ~CodeWorker();
    QJsonObject evaluate(const QJsonArray& inputs, qint64 ns);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
