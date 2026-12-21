// Inspect Python signatures without imports and execute trusted functions outside the GUI.
#include "NodeCode.h"
#include "PythonRuntime.h"
#include <QJsonDocument>
#include <QJsonArray>
#include <QProcess>
#include <QThread>
#include <QElapsedTimer>

namespace graphui {

QString codeDirectory(const QString& scene) {
    return scene.isEmpty() ? QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/graph-code"
                           : QFileInfo(scene).absoluteFilePath() + ".graph";
}

bool codeFileName(const QString& file) {
    static const QRegularExpression pattern(R"(^[A-Za-z_][a-zA-Z_0-9]{0,79}\.py\z)");
    return pattern.match(file).hasMatch();
}

QString codeTemplate() {
    return QStringLiteral("# Inputs and output are in radians. Save to update the node.\n"
                          "Angle = float\n\n\n"
                          "def compute(left: Angle, right: Angle) -> Angle:\n"
                          "    return (left + right) / 2\n");
}

static QJsonObject exchangePacket(QProcess& process, const QJsonObject& packet, int timeout) {
    if (process.state() == QProcess::NotRunning) {
        if (packet.contains("inputs")) return {{"error","Python worker stopped"}};
        process.setStandardErrorFile(QProcess::nullDevice());
        process.start(pythonInterpreter(), {"-I","-u",pythonPackage() + "/kinetica/node_worker.py"});
        if (!process.waitForStarted(1500)) return {{"error",process.errorString()}};
    }
    QElapsedTimer elapsed;
    elapsed.start();
    process.write(QJsonDocument(packet).toJson(QJsonDocument::Compact) + '\n');
    const int limit = packet.contains("assembly") ? 24 * 1024 * 1024 : 65536;
    while (!process.canReadLine()) {
        const int left = timeout - int(elapsed.elapsed());
        if (left <= 0 || !process.waitForReadyRead(left) || process.bytesAvailable() > limit) {
            process.kill();
            process.waitForFinished(200);
            return {{"error",uiText("Kinetica","Python не ответил вовремя")}};
        }
    }
    const auto result = QJsonDocument::fromJson(process.readLine()).object();
    return result.isEmpty() ? QJsonObject{{"error","Python protocol"}} : result;
}

static QJsonObject inspect(const QJsonObject& packet) {
    QProcess process;
    const auto reply = exchangePacket(process, packet, 1500);
    process.closeWriteChannel();
    if (!process.waitForFinished(200)) process.kill();
    return reply;
}

QJsonObject inspectCode(const QString& source) {
    return inspect({{"inspect",source}});
}

QJsonObject parseAssembly(const QString& source) {
    return inspect({{"assembly",source}});
}

struct CodeWorker::Impl {
    QThread thread;
    QJsonArray weights;
    QString weightId;
    QProcess* process = new QProcess;
    QString error;
    QJsonObject call(const QJsonObject& msg, int timeout) {
        if (!error.isEmpty()) return {{"error",error}};
        QJsonObject result;
        QMetaObject::invokeMethod(process, [&] { result = exchangePacket(*process,msg,timeout); },
                                  Qt::BlockingQueuedConnection);
        error = result["error"].toString();
        return result;
    }
};

CodeWorker::CodeWorker(const CodeSpec& spec) : impl_(std::make_unique<Impl>()) {
    auto& worker = *impl_;
    worker.process->moveToThread(&worker.thread);
    QObject::connect(&worker.thread,&QThread::finished,worker.process,&QObject::deleteLater);
    worker.thread.start();
    QJsonObject packet{{"source",spec.source},{"path",spec.path},{"weight_mode",spec.weightMode}};
    const auto library = QCoreApplication::applicationDirPath() + "/" + QStringLiteral(KE_C_LIBRARY_NAME);
    if (QFileInfo(library).isFile()) packet.insert("library",library);
    const auto init = worker.call(packet,1500);
    worker.weights = init["weights"].toArray();
    worker.weightId = init["weight_id"].toString();
}

CodeWorker::~CodeWorker() {
    auto* process = impl_->process;
    QMetaObject::invokeMethod(process,[process] {
        if (process->state() != QProcess::NotRunning) {
            process->kill();
            process->waitForFinished(250);
        }
    }, Qt::BlockingQueuedConnection);
    impl_->thread.quit();
    impl_->thread.wait();
}

QJsonObject CodeWorker::evaluate(const QJsonArray& inputs, qint64 ns) {
    auto reply = impl_->call({{"inputs",inputs},{"ns",ns}}, 100);
    if (reply["network"].isObject()) {
        auto frame = reply["network"].toObject();
        if (!impl_->weights.isEmpty()) frame.insert("weights",impl_->weights);
        if (!impl_->weightId.isEmpty()) frame.insert("weight_id",impl_->weightId);
        reply.insert("network",frame);
    }
    return reply;
}

} // namespace graphui
