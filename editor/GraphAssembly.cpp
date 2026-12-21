// Convert the saved graph to one editable Python call and validate its inverse on a detached document.
#include "GraphAssembly.h"
#include "ApiConsole.h"
#include "UiLanguage.h"

namespace graphui {

QString assemblySource(const Document& doc, AssemblyFocus* focus) {
    if (focus) {
        focus->lines.clear();
        focus->snippet.clear();
    }
    const auto data = doc.json();
    QStringList lines{"ed.graph_compile(document={", "    \"nodes\": ["};
    for (const auto& value : data["nodes"].toArray()) {
        auto card = value.toObject();
        const auto& node = *doc.nodes.constFind(card["id"].toInt());
        // Built-in ports are derived from the type. Keep the slots allocated by scene bindings.
        if (node.type != "node" && !node.givesPosition() && node.type != "code") {
            card.remove("inputs");
            card.remove("outputs");
        }
        if (!node.object) card.remove("object");
        if (node.properties.isEmpty()) card.remove("properties");
        if (!node.configurablePorts()) card.remove("hidden");
        QStringList fields;
        for (const auto key : {"id","type","name","x","y","object","file"})
            if (card.contains(key)) fields << QString("\"%1\": ").arg(key) + ApiConsole::pythonLiteral(card.take(key));
        for (auto it = card.begin(); it != card.end(); ++it)
            fields << ApiConsole::pythonLiteral(it.key()) + ": " + ApiConsole::pythonLiteral(it.value());
        if (focus && node.id == focus->id) {
            focus->lines << int(lines.size());
            focus->snippet = "node = {\n    " + fields.join(",\n    ") + "\n}\n\nwires = [\n";
        }
        lines << "        {" + fields.join(", ") + "},";
    }
    lines << "    ]," << "    \"wires\": [";
    for (const auto& value : data["wires"].toArray()) {
        auto wire = value.toObject();
        const auto& src = *doc.nodes.constFind(wire["from"].toInt());
        const auto& dst = *doc.nodes.constFind(wire["to"].toInt());
        wire["out"] = src.outputs.at(wire["out"].toInt());
        // The probe's input label is localized, its index is stable.
        if (dst.type != "scope") wire["in"] = dst.inputs.at(wire["in"].toInt());
        const auto literal = ApiConsole::pythonLiteral(wire);
        if (focus && (src.id == focus->id || dst.id == focus->id)) {
            focus->lines << int(lines.size());
            focus->snippet += "    " + literal + ",\n";
        }
        lines << "        " + literal + ",";
    }
    lines << "    ]" << "}, apply=True)";
    if (focus && !focus->snippet.isEmpty()) focus->snippet += "]\n";
    return lines.join('\n') + '\n';
}

// The saved format also reads older drafts. For a new assembly, reject ignored fields
// and coercions, including a supplied signature that no longer matches its Python file.
static QString mismatch(const QJsonObject& input, const QJsonObject& actual) {
    for (auto it = input.begin(); it != input.end(); ++it) {
        const auto key = it.key();
        if (key == "generator" && it->isObject() && actual[key].isObject()) {
            const auto bad = mismatch(it->toObject(), actual[key].toObject());
            if (!bad.isEmpty()) return key + "." + bad;
        } else if (it.value() != actual[key]) {
            if ((key == "pinned" || key == "paths") && it.value() == QJsonValue(false) && !actual.contains(key)) continue;
            return key.isEmpty() ? "\"\"" : key;
        }
    }
    return {};
}

QString assemble(const QJsonObject& input, Document& result, const ke::SceneGraph& scene,
                 const std::function<QString(Document&, int)>& resolve) {
    if (input.size() != 2 || !input["nodes"].isArray() || !input["wires"].isArray())
        return uiText("Kinetica","Нужны два списка nodes и wires.");
    const auto nodeError = [](int id, const QString& detail) {
        return QString(uiText("Kinetica","Узел #%1 · %2")).arg(id).arg(detail);
    };
    QMap<int,QJsonObject> requested;
    for (const auto& entry : input["nodes"].toArray()) {
        const auto card = entry.toObject();
        const int id = card["id"].toInt();
        if (id <= 0 || requested.contains(id)) return nodeError(id,"id");
        if (card["name"].toString().trimmed().isEmpty()) return nodeError(id,"name");
        for (const auto key : {"x","y"}) {
            const auto v = card.value(key).toDouble();
            if (v < -1000000 || v > 1000000) return nodeError(id,key);
        }
        requested.insert(id,card);
    }
    QJsonArray nodes;
    for (auto card : std::as_const(requested)) {
        Node defaults;
        if (!defaults.setType(card["type"].toString("node"))) return nodeError(card["id"].toInt(),"type");
        // Code ports are resolved from the file before any wire is attached.
        if (defaults.type == "code") {
            card["inputs"] = QJsonArray{};
            card["outputs"] = QJsonArray{"value"};
            card["channels"] = QJsonArray{};
            card.remove("returns");
        }
        if (defaults.givesPosition() || defaults.type == "imu" || defaults.type == "encoder") {
            if (!card.contains("inputs")) card["inputs"] = QJsonArray::fromStringList(defaults.inputs);
            if (!card.contains("outputs")) card["outputs"] = QJsonArray::fromStringList(defaults.outputs);
        }
        if (!card.contains("hidden")) card["hidden"] = QJsonArray::fromStringList(defaults.hidden);
        if (defaults.type == "group" && !card.contains("collapsed")) card["collapsed"] = defaults.collapsed;
        if (defaults.type == "sensorFusion" && !card.contains("algorithm")) card["algorithm"] = defaults.algorithm;
        nodes.append(card);
    }
    Document draft;
    int id = 0;
    if (!draft.load({{"nodes",nodes},{"wires",QJsonArray{}}}, &id))
        return nodeError(id,uiText("Kinetica","Проверьте параметры и состав группы."));
    for (int key : draft.nodes.keys()) {
        const auto failure = resolve(draft,key);
        if (!failure.isEmpty()) return nodeError(key,failure);
        const auto& n = *draft.nodes.constFind(key);
        if (n.type == "node") {
            for (const auto& ports : {n.inputs,n.outputs}) {
                QSet<QString> used;
                for (const auto& name : ports) {
                    if (name.trimmed().isEmpty() || used.contains(name)) return nodeError(key,"inputs / outputs");
                    used.insert(name);
                }
            }
        }
    }
    const auto normalized = draft.json();
    for (const auto& entry : normalized["nodes"].toArray()) {
        const auto node = entry.toObject();
        const int key = node["id"].toInt();
        const auto bad = mismatch(requested.value(key),node);
        if (!bad.isEmpty()) return nodeError(key,bad);
    }
    draft.refresh(scene);
    int line = 0, ignored = 0;
    for (const auto& entry : input["wires"].toArray()) {
        auto wire = entry.toObject();
        const QString prefix = QString(uiText("Kinetica","Провод %1 · ")).arg(++line);
        for (const auto& key : wire.keys())
            if (key != "from" && key != "to" && key != "out" && key != "in" && key != "offset") return prefix + key;
        for (bool out : {true,false}) {
            const auto end = out ? "from" : "to";
            const auto port = out ? "out" : "in";
            const auto n = draft.nodes.constFind(wire.value(end).toInt());
            if (n == draft.nodes.cend()) return prefix + end;
            const auto& labels = out ? n->outputs : n->inputs;
            const auto v = wire.value(port);
            const int index = v.isString() ? labels.indexOf(v.toString()) : v.toInt(v.isUndefined() ? 0 : -1);
            if (index < 0 || index >= labels.size())
                return prefix + nodeError(n->id, QString(port) + " " + ApiConsole::pythonLiteral(v) +
                                          " [" + labels.join(", ") + "]");
            // Wiring opts into a port hidden by the palette (e.g. encoder.angle).
            // An explicit hide in the submitted document still contradicts a wire.
            // Document::apply checks availability and reveals the connected port.
            if (!n->shows(out,index) && requested.value(n->id).contains("hidden"))
                return prefix + nodeError(n->id, QString(port) + " " + ApiConsole::pythonLiteral(v) +
                                          " · hidden[" + Node::portKey(out,index) + "]");
            wire[port] = index;
        }
        wire["action"] = "connect";
        const auto error = draft.apply(wire,ignored);
        if (!error.isEmpty()) return prefix + error;
        if (draft.wires.size() != line) return prefix + uiText("Kinetica","Повторное соединение.");
    }
    result = std::move(draft);
    return {};
}

} // namespace graphui
