// Scheduling of signal producers and property writes. No editor types or simulation state.
#pragma once

#include <vector>

namespace ke {

struct GraphDependency {
    int from, to;
};

// Only the supplied vertices participate in this tick. Edges to external sources or sinks
// do not delay evaluation. A cycle rejects the entire schedule, even its acyclic prefix.
// If requested, cycle receives a closed directed path on failure and is empty on success.
std::vector<int> graphOrder(const std::vector<int>& vertices, const std::vector<GraphDependency>& edges,
                            std::vector<int>* cycle = nullptr);

} // namespace ke
