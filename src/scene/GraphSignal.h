// Signal contracts shared by graph clients. Connections and scheduling belong to the graph document.
#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace ke {

struct GraphSignal {
    std::string type, unit;

    // Old ports without an explicit role are checked for type and unit only.
    bool matches(const GraphSignal& input, std::string_view outputRole = {}, std::string_view inputRole = {}) const {
        return !type.empty() && type == input.type && unit == input.unit &&
               (outputRole.empty() || inputRole.empty() || outputRole == inputRole);
    }
};

GraphSignal graphSignal(const std::string& channel);
const std::vector<std::string>& gamepadSignals();

} // namespace ke
