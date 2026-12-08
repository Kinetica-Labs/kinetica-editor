#pragma once
// What Play would do in its first seconds (sim_preview): the scene as authored, a few of the core's edits made on a copy
// of it first (the calls a guess offers - scene_role, scene_add), a world of its own built from the copy and stepped as
// Play steps it, and the path each body asked about takes, sampled 20 times a second. The authored scene and a running
// world are not touched: a forecast - drawn by the window's next-step hint (editor/NextHint.h) and read by an agent
// before it decides. A world of many bodies costs as much to build as Play's.
#include "core/Value.h"
#include "scene/SceneGraph.h"

#include <string>

namespace ke {

// args: ops [{op, args}] - the core's edits, made in order on the copy; ids - the bodies whose paths are answered (none:
// every body that moves more than a millimetre); time - seconds of Play, above 0 up to 5 (1). Answer: paths {"<id>":
// [[x, y, z], ...]} - the body's place from time 0 every 1/20 s -, time. False: what was wrong, in `error`.
bool previewPlay(const SceneGraph& g, const Value& args, Value& answer, std::string& error);

} // namespace ke
