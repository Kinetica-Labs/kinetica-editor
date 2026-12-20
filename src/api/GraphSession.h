// A windowless host's signal program. Loading data never grants permission to run source code.
#pragma once
#include "sim/GraphRuntime.h"

namespace ke {
class Simulation;
class GraphSession {
public:
    GraphSession();
    bool compile(const Value& args, const SceneGraph& scene, bool running, Value& answer, std::string& error);
    Value snapshot() const;
    void reset();
    void clear();
    bool validateBindings(const SceneGraph& scene, std::string& error) const;
    bool ready(std::string& error) const;
    bool step(Simulation& sim, std::string& error);
    void setEvaluator(GraphRuntime::Evaluate fn);

private:
    GraphPlan plan_;
    Value document_;
    GraphRuntime graph_;
    uint64_t revision_ = 0;
    bool enabled_ = false;
};
} // namespace ke
