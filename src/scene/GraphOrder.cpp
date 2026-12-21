// Deterministic Kahn traversal shared by node evaluation and scene-property propagation.
#include "scene/GraphOrder.h"

#include <algorithm>
#include <map>

namespace ke {

std::vector<int> graphOrder(const std::vector<int>& vertices, const std::vector<GraphDependency>& edges,
                            std::vector<int>* cycle) {
    struct Vertex {
        std::size_t pending = 0;
        std::vector<int> next;
    };
    std::map<int, Vertex> graph;
    for (int id : vertices) graph.try_emplace(id);
    for (const auto& edge : edges) {
        const auto source = graph.find(edge.from), target = graph.find(edge.to);
        if (source == graph.end() || target == graph.end()) continue;
        source->second.next.push_back(edge.to);
        ++target->second.pending;
    }
    std::vector<int> order;
    order.reserve(graph.size());
    for (const auto& [id, vertex] : graph)
        if (!vertex.pending) order.push_back(id);
    for (std::size_t i = 0; i < order.size(); ++i) {
        // Preserve the editor's tie-break: roots by ID, siblings in reverse wire insertion order.
        const auto& next = graph.at(order[i]).next;
        for (auto it = next.rbegin(); it != next.rend(); ++it)
            if (!--graph.at(*it).pending) order.push_back(*it);
    }
    if (cycle) cycle->clear();
    if (order.size() == graph.size()) return order;
    if (cycle) {
        // Every remaining vertex has a remaining predecessor. Follow one per vertex
        // to get past any blocked consumers, then reverse the loop into signal order.
        std::map<int, int> prev;
        for (const auto& [id, vertex] : graph)
            if (vertex.pending)
                for (int to : vertex.next) prev.try_emplace(to, id);
        int start = prev.begin()->first;
        for (std::size_t i = 0; i < prev.size(); ++i) start = prev.at(start);
        cycle->push_back(start);
        for (int v = prev.at(start); v != start; v = prev.at(v)) cycle->push_back(v);
        cycle->push_back(start);
        std::reverse(cycle->begin(), cycle->end());
    }
    return {};
}

} // namespace ke
