// Resolve graph operations for a standalone scene. Only a host callback can supply Code outputs.
#include "api/GraphSession.h"
#include "core/Json.h"
#include "scene/GraphSignal.h"
#include "sim/Simulation.h"
#include <stdexcept>

namespace ke {

GraphSession::GraphSession() {
    document_.set("nodes",Value::list());
    document_.set("wires",Value::list());
}

void GraphSession::setEvaluator(GraphRuntime::Evaluate fn) {
    enabled_ = bool(fn);
    graph_.setEvaluator(std::move(fn));
}

void GraphSession::reset() {
    graph_ = GraphRuntime{};
    enabled_ = false;
    graph_.sync(plan_);
}

void GraphSession::clear() {
    const auto revision = revision_ + 1;
    *this = GraphSession();
    revision_ = revision;
}

bool GraphSession::compile(const Value& args, const SceneGraph& scene, bool running, Value& answer, std::string& error) {
    if (args.has("source")) {
        error = "kinetica-core: supply document, or use scene.editor.graph_compile(source=...) in the SDK";
        return false;
    }
    if (args.has("revision") && args["revision"].text() != std::to_string(revision_)) {
        error = "graph: stale revision";
        return false;
    }
    const bool apply = args["apply"].truth();
    if (apply && (running || !args.has("document"))) {
        error = "graph: apply requires document and Edit mode (sim_stop)";
        return false;
    }
    const auto& document = args.has("document") ? args["document"] : document_;
    bool changed = false;
    if (args.has("document")) {
        GraphPlan next;
        try {
            next = GraphPlan::compile(document,&scene);
        } catch (const std::invalid_argument& e) {
            error = e.what();
            return false;
        }
        if (apply && toJson(document) != toJson(document_)) {
            GraphRuntime runtime;
            runtime.sync(next);
            document_ = document;
            plan_ = std::move(next);
            graph_ = std::move(runtime);
            enabled_ = false;
            ++revision_;
            changed = true;
        }
    }
    answer.set("revision",std::to_string(revision_));
    answer.set("applied",changed);
    answer.set("document",document);
    return true;
}

bool GraphSession::validateBindings(const SceneGraph& scene, std::string& error) const {
    if (plan_.nodes.empty()) return true;
    try {
        GraphPlan::compile(document_,&scene);
        return true;
    } catch (const std::invalid_argument& e) {
        error = e.what();
        return false;
    }
}

bool GraphSession::ready(std::string& error) const {
    if (!enabled_) for (const auto& [id,n] : plan_.nodes) if (n.type == "code") {
        error = "graph: Code #" + std::to_string(id) + " disabled. Bind a host callback or explicitly trust the code in Scene.load_graph";
        return false;
    }
    if (!graph_.errors().empty()) {
        const auto& [id,message] = *graph_.errors().begin();
        error = "graph: Code #" + std::to_string(id) + ": " + message;
        return false;
    }
    return true;
}

bool GraphSession::step(Simulation& sim, std::string& error) {
    if (plan_.nodes.empty()) return true;
    graph_.step(*sim.robot(),*sim.physics());
    return ready(error);
}

Value GraphSession::snapshot() const {
    Value nodes = Value::list(), wires = Value::list();
    for (auto v : document_["nodes"].items()) {
        const auto& node = plan_.nodes.at(v["id"].integer());
        Value values = Value::map(), ports = Value::list();
        for (bool out : {false,true}) {
            const auto& names = out ? node.outputs : node.inputs;
            for (int i = 0; i < int(names.size()); ++i) {
                auto type = graphSignal(node.channel(out,i));
                Value port;
                port.set("name",names[i]);
                port.set("index",i);
                port.set("side",out ? "out" : "in");
                port.set("visible",node.shows(out,i));
                port.set("available",node.available(out,i));
                port.set("type",type.type);
                port.set("unit",type.unit);
                if (auto role = node.role(out,i); !role.empty()) port.set("role",role);
                ports.push(std::move(port));
                if (out) {
                    auto x = graph_.sampled(node.id,names[i]);
                    if (!x.isNull()) values.set(names[i],std::move(x));
                }
            }
        }
        if (node.type == "code") v.set("enabled",enabled_);
        if (const auto it = graph_.errors().find(node.id); it != graph_.errors().end()) v.set("error",it->second);
        if (auto* reading = graph_.reading(node.id)) v.set("sample_ns",reading->sampleNs);
        if (auto* scan = graph_.scan(node.id)) v.set("sample_ns",scan->sampleNs);
        v.set("values",std::move(values));
        v.set("ports",std::move(ports));
        nodes.push(std::move(v));
    }
    size_t i = 0;
    for (auto link : document_["wires"].items()) {
        const auto& w = plan_.wires.at(i++);
        link.set("state","waiting");
        link.set("enabled",true);
        link.set("to_port",plan_.nodes.at(w.to).inputs[w.in]);
        const auto& original = plan_.nodes.at(link["from"].integer());
        const auto& port = link["out"];
        link.set("from_port",port.type() == Value::Type::Text ? port.text() : original.outputs.at(port.integer()));
        if (w.from) {
            const auto& src = plan_.nodes.at(w.from);
            const auto type = graphSignal(src.channel(true,w.out));
            link.set("type",type.type);
            link.set("unit",type.unit);
            if (const auto role = src.role(true,w.out); !role.empty()) link.set("role",role);
            if (src.type == "code" && !enabled_) link.set("state","disabled");
            else if (graph_.errors().count(w.from)) {
                link.set("state","error");
                link.set("error",graph_.errors().at(w.from));
            } else if (auto x = graph_.sampled(w.from,src.outputs[w.out]); !x.isNull()) {
                link.set("state","sampled");
                link.set("value",std::move(x));
                if (auto* reading = graph_.reading(w.from)) link.set("sample_ns",reading->sampleNs);
                if (auto* scan = graph_.scan(w.from)) link.set("sample_ns",scan->sampleNs);
            }
        }
        wires.push(std::move(link));
    }
    auto result = Value::map();
    result.set("nodes",std::move(nodes));
    result.set("wires",std::move(wires));
    return result;
}
} // namespace ke
