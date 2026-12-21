#pragma once
// The physics engine's settings, saved with a scene (SceneGraph.h, the scene file's physics line) and
// applied when its world is built (PhysicsWorld.h): which of the engines built in, and its knobs. The defaults hold a robot and a pile alike
// (docs/box3d-backend.md): an arm of six links sags 2 mm, a tower of ten cubes 0.4 mm, a pyramid of 406
// cubes stands within 1 mm. Box3D holds a joint no stiffer than a quarter of the substep's rate, so the
// joints' hertz rise with the substeps.
#include "math/Real.h"
#include "math/Vector3.h"

#include <cmath>

#include <string>
#include <vector>

namespace ke {

// The world an engine holds. Beyond it Box3D aborts inside its step, where nothing can catch it (its B3_HUGE: 1e5 m from
// the origin; a shape of 1e9 m, a stiffness of 3e38, a gravity of 1e20 - measured by tools/op_algebra.py --poison huge):
// the core keeps it before it calls (src/sim/RobotWorld.cpp) and its operations refuse what is beyond, in words.
struct WorldLimits {
    static constexpr Real reach = 1e5_r;   // m from the origin: a body's place, a joint's anchors
    static constexpr Real largest = 1e4_r; // m: a shape's size, the world's
    static constexpr Real drive = 1e12_r;  // a drive's stiffness and damping (N/m, N m/rad and theirs per m/s, rad/s)
    static constexpr Real speed = 1e4_r;   // m/s, rad/s: a body's speed, a motor's target
    static constexpr Real gravity = 1e4_r; // m/s^2: a thousand g
};
inline bool within(Real x, Real most) { return std::isfinite(x) && std::fabs(x) <= most; }
inline bool within(const Vector3& v, Real most) { return within(v.x, most) && within(v.y, most) && within(v.z, most); }

struct PhysicsSettings {
    std::string engine;            // one of physicsEngines(); empty - the scene names none: the first, Box3D
    int substeps = 32;             // per step of 1/60 s
    Real contactHertz = 240, contactDamping = 10;
    Real jointHertz = 480, jointDamping = 2;
    bool sleeping = true;          // bodies at rest stop being simulated until something touches them
    bool continuous = true;        // fast bodies do not pass through static ones
    Real linearDamping = 0, angularDamping = 0; // every body's, 1/s
    bool gpu = false;              // on the graphics card, where the engine can (physicsGpuEngines()); else the processor
    std::string solver;            // Kinetica CPU step: empty = soft, box_step, exact, mass. gpu selects mass.
};

// The physics engines built in, by the word a scene names one with; the first is the default (plugins/physics/Engines.cpp).
const std::vector<std::string>& physicsEngines();
// Those of them this build can run on the graphics card (the physics line's key gpu); the rest ignore the key.
const std::vector<std::string>& physicsGpuEngines();

} // namespace ke
