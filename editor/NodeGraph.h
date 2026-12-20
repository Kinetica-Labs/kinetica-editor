// The standalone graph document. Connections refer to ports by index, so renaming a port preserves its wires.
#pragma once
#include "NodeCode.h"
#include "scene/GraphPlan.h"

#include <QJsonObject>
#include <QMap>
#include <QPoint>
#include <QSet>
#include <QStringList>
#include <array>
#include <cstdint>

namespace ke { struct SceneGraph; struct JointObject; struct SensorObject; }

namespace graphui {

struct SignalType {
    QString type, unit;
};
const QStringList& gamepadChannels();
SignalType signalType(const QString& name);
using ke::velocityHinge;
using ke::rotaryEncoder;

// A scalar waveform lifted to one typed port. Frequencies are Hz, angles are degrees.
struct Generator {
    QString signal = "value", wave = "sine", axis = "y";
    double frequency = 1, amplitude = 1, bias = 0, phase = 0, delay = 0;

    QJsonObject json() const;
    QString configure(const QJsonObject& changes);
    double at(double seconds) const;
};

struct AngularGain {
    double gain = 2, limit = 1.5; // inverse seconds, rad/s
    double derivative = 0, gainB = 0, derivativeB = 0, smoothing = .3;
    QString configure(const QJsonObject& changes);
};

struct Node {
    int id = 0;
    QString name;
    QPoint pos;
    QStringList inputs, outputs;
    QMap<QString, QString> properties;
    QString type = "node";
    int object = 0; // ID within the associated scene, or 0 for an unbound preview
    // Disabling a port frees its wires. Its own slot and all other indices stay fixed.
    QStringList hidden{};
    Generator generator{};
    QStringList missing{}; // reserved slots for components removed after binding
    AngularGain angularGain{};
    CodeSpec code{};
    QString algorithm = "kalman";
    QString rayMode = "live"; // Lidar display only, never changes scan samples.
    bool depthPreview = false; // Reuse the stereo panel's depth image on the card.
    QList<int> members{};
    bool collapsed = false;
    bool pinned = false;
    bool spatial() const {
        return (type == "code" && code.paths) || givesPosition() || type == "sensorFusion" || isSensor() ||
               type == "joint" || type == "groundFilter" || (type == "generator" && generator.signal == "position");
    }
    double pivotHeight = .30, tolerance = .03;
    QString configureGround(const QJsonObject& a);
    QString channel(bool output, int index) const {
        if (type == "code" && output && !code.returns.isEmpty()) return code.returns.value(index);
        if (type == "code" && !output) return code.channels.value(index);
        return (output ? outputs : inputs).value(index);
    }
    QString portRole(bool output, int index) const {
        if (type != "code") return {};
        return code.roles.value(output ? "out." + outputs.value(index) : "in." + inputs.value(index)).toString();
    }

    bool computes() const { return type == "sensorFusion" || type == "groundFilter" || type == "counter" || type == "code" || type == "headingError" || type == "angularGain" ||
                                   type == "tiltX" || type == "meanAngle" || type == "feedback"; }
    bool depends() const { return computes() || type == "scope"; }
    bool configurablePorts() const { return type == "gamepad" || takesObject(); }
    bool fieldRows() const { return type == "gamepad" || (hasFields() && object); }
    bool isSensor() const {
        return type == "imu" || type == "lidar" || type == "gnss" || type == "encoder" || type == "stereo";
    }
    bool acceptsSensor(const ke::SensorObject& sensor) const;
    bool takesObject() const { return isSensor() || hasFields(); }
    bool hasFields() const { return givesPosition() || type == "gnss" || type == "joint" || type == "encoder"; }
    bool writesObject() const { return type == "cube" || type == "joint"; }
    bool givesPosition() const { return type == "cube" || type == "body"; }
    static QString portKey(bool output, int index) {
        return QString(output ? "out" : "in") + QString::number(index);
    }
    bool shows(bool output, int index) const { return hidden.isEmpty() || !hidden.contains(portKey(output, index)); }
    bool available(bool output, int index) const { return missing.isEmpty() || !missing.contains(portKey(output, index)); }
    // An exact key wins. A different key is safe only for one unambiguous compatible port.
    int matchPort(bool output, const QString& key) const;

    // Built-in types own the entire port list. Free-form nodes keep editable ports.
    bool setType(const QString& kind);
};

struct Wire {
    int from, out, to, in;
    std::array<double, 3> offset{}; // world metres, position links only
};

// Mounts reference graph node IDs. Scene ownership is independent of selection and signal flow.
struct Mount {
    int parent, child;
};
struct Focus {
    uint32_t body = 0, joint = 0;
    QList<int> related;
    QList<Mount> mounts;
};
using Endpoint = QPair<int, int>; // node ID, port index on the opposite side of a drag

struct Document {
    QMap<int, Node> nodes;
    QList<Wire> wires;

    QJsonObject json() const;
    QList<QJsonObject> commands() const;
    bool load(const QJsonObject& data, int* readingNode = nullptr);
    QString apply(const QJsonObject& args, int& selection);
    QSet<int> descendants(QSet<int> roots) const;
    bool connected(int id, bool output, int index) const;
    Focus focus(const ke::SceneGraph& scene, int id) const;
    bool canMount(const ke::SceneGraph& scene, int child, int parent) const;
    QSet<Endpoint> candidates(int id, bool output, int index) const;
    QMap<int, Node> connectedView() const;
    bool refresh(const ke::SceneGraph& scene);
    // Dependencies are between properties, not entire nodes. Empty on a combinational cycle.
    // Resolve a chain of passive scopes to its real source without adding a clock step.
    Wire origin(Wire wire) const;
    QString outputChannel(int id, int out) const;
    QList<Wire> routes(QStringList* cycle = nullptr) const;
    // Typed calculations run once per frame, producers before consumers.
    QList<int> computeOrder(QStringList* cycle = nullptr) const;
    QString updateCode(int id, const QJsonObject& signature);

private:
    bool accepts(const Wire& wire) const;
};

} // namespace graphui
