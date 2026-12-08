#pragma once
// What a person most likely does next after a shape (scene_suggest): a guess of the next few seconds that the window
// shows over the new shape (NextHint: Tab does it) and an agent reads as ready calls. The rules and their order come from
// the edit journal and are counted on it (tools/suggest_eval.py). The body - a shape that does not move yet is made one
// (scene_role rigid): on the journal of 2026-12 half of the shapes a person made became bodies within five actions, a
// third at once. Then the next shape: the step - the last two alike shapes a step apart, the next the same step on; the
// mirror - the shape reflected through the two planes of the body it stands on that hold the body's up (its own x and
// z, and both): a table's four legs from one, a car's four wheels from one. A place already taken is left out, and so
// is one in the air: every guess stands on or against a body (half its own size away).
#include "core/Value.h"
#include "scene/SceneGraph.h"

#include <string>
#include <vector>

namespace ke {

struct Suggestion {
    std::string op;  // the operation: scene_role, scene_add
    Value args;      // its arguments, ready
    std::string why; // the rule: "body", "step", "mirror x", "mirror z", "mirror xz"
    // How often the rule's guess, shown first, was the step made: measured by tools/suggest_eval.py on the edit journal of
    // 2026-12-02 - body 0.29 of a person's 94 steps after a shape, step 0.09 of the agents' and plugins', the mirrors none
    // yet. A guess says it beside its words; measured again, the numbers here follow.
    Real share = 0;
};

// After the shape `after` (0: the newest shape; a model from a file: no next shape), at most `count`, the likeliest first.
std::vector<Suggestion> suggestNext(const SceneGraph& g, uint32_t after, int count);

} // namespace ke
