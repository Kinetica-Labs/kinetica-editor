// Graph samples and routes. History belongs to PlotPanel, never to the graph document.
#pragma once

#include "NodeGraph.h"
#include "sim/GraphRuntime.h"
#include <mutex>

class Gamepad;
namespace ke { struct Frame; class PhysicsWorld; }

namespace graphui {

class Preview : public ke::GraphRuntime {
public:
    Preview();
    Preview(const Preview&) = delete;
    Preview& operator=(const Preview&) = delete;
    void sync(const Document& doc, bool keepMeasurements = false);
    // Only for a source or permission change with an identical serialized graph.
    bool reloadCode(int id, const CodeSpec& spec);
    void syncAlgorithms(const Document& doc);
    void syncTraces(const Document& doc);
    void setGamepad(const Gamepad* pad);
    const QString& gamepadName() const { return padName_; }
    ke::ChannelValue value(int id, const QString& key) const { return GraphRuntime::value(id,key.toStdString()); }
    QJsonObject snapshot(const Document& doc) const;
    QJsonObject wireSample(const Document& doc, const Wire& wire) const;
    QString pinLevels(int id) const {
        const auto it = pins_.find(id);
        if (it == pins_.end()) return QStringLiteral("—");
        const auto& pin = it->second;
        return QStringLiteral("A%1 B%2 Z%3").arg(int(pin.a)).arg(int(pin.b)).arg(int(pin.z));
    }
    QString codeError(int id) const { return QString::fromStdString(get(codeErrors_,id)); }
    QJsonObject paths(int id) const { return paths_.value(id); }
    QJsonObject networkFrame(int id) const { return networks_.value(id); }
    void copySamples(Preview& other, const QSet<int>& visible);
    QJsonValue sampled(int id, const QString& key) const;
private:
    struct Host {
        CodeSpec spec;
        std::shared_ptr<CodeWorker> worker;
        std::vector<int> inputObjects;
    };
    std::map<int,Host> hosts_;
    QString padName_;
    QMap<int,QJsonObject> networks_, paths_;
    ke::Value evaluate(int id, const ke::Value& inputs, int64_t ns);
};

// The simulation thread owns the running estimator. The UI copies just its latest results.
struct Playback {
    Preview graph;
    std::mutex mutex;
};

} // namespace graphui
