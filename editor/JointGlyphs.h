#pragma once
// How a joint is drawn - one picture wherever it is seen: while it is made («Сустав», the magnets), in the edit view and in
// play. The shape says what the joint lets its links do, freedom by freedom of its frame b (the kinematic diagram's way): a
// turn is a ring about its axis - an arc between its limits, with end ticks - and an arrowhead the way it counts positive (a
// single turn shows its axis too); a travel is a double arrow along it - a span between its limits, with end bars - and a
// spring's zigzag beside it when driven; nothing free, a weld, is a small cube. So a hinge is a ring, a slider an arrow, a
// cylinder both, a ball three rings, a universal two crossed rings, a planar two arrows and a ring, a shock an arrow with
// its spring. The range between a freedom's limits is filled faintly, a needle shows where the freedom is now (on a joint of
// one or two freedoms; on every one when selected), a small wedge where a servo sends it. The colour says its state, not
// its kind: one colour, a freedom at its limit red - the whole joint when the engine does not hold it -, a servo's target blue. The selected joint says more: its frame's axes,
// a drive's arrowhead. Line pairs in the world, x y z 0 per point (fills: triangles), for Viewport::drawThick.
#include "sim/Simulation.h"

#include <QJsonObject>

#include <vector>

struct JointGlyphLines {
    std::vector<float> shape;           // the joint's colour
    std::vector<float> limit;           // a freedom at its limit, and the solver's gap between the two frames: red
    std::vector<float> axis[3];         // detailed: frame b's x, y, z
    std::vector<float> target;          // where a servo sends a freedom
    std::vector<float> fill, limitFill; // triangles: the range between a freedom's limits, faint; at its limit red
};
// The glyph of one joint; `size` is its ring's radius [m]; `detailed` adds what the selected joint says more.
void appendJointGlyph(JointGlyphLines& out, const ke::JointVis& j, float size, bool detailed = false);
// A box's twelve edges: the magnet's ghost of the shape about to be put.
void appendBoxEdges(std::vector<float>& lines, const ke::Vector3& centre, const ke::Quaternion& rotation, const ke::Vector3& size);

// A joint's drawing data as JSON for the API (assembly_preview) and back: the kind's word, anchors,
// axis, the angle's zero, size, the main freedom's limits, both frames and every freedom.
QJsonObject jointVisJson(const ke::JointVis& v, const char* kindWord);
ke::JointVis jointVisFromJson(const QJsonObject& j);
