#pragma once
// Bodies for a test's scene, shared by the files of the running world's tests (SimTests.cpp, SensorSimTests.cpp,
// ForceTests.cpp, ColliderTests.cpp), and the scene operations' answer as a test asks for it (AssemblyTests.cpp too).
#include "TestRunner.h"
#include "scene/SceneGraph.h"
#include "scene/SceneOps.h"
#include "sim/Simulation.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

namespace ke {

// The answer of the scene operation `op` on g; empty when it refuses (the reason in error).
inline Value opAnswer(SceneGraph& g, const char* op, const Value& a, std::string& error) {
    Value r = Value::map();
    if (!findSceneOp(op)->edit(g, a, r, error)) r = Value::map();
    return r;
}

// [x, y, z] as an operation's argument.
inline Value vec3(Real x, Real y, Real z) {
    Value v = Value::list();
    v.push(x), v.push(y), v.push(z);
    return v;
}

// A box of `size` at `at`: a rigid body with its collider, fixed or moving.
inline Entity solid(uint32_t id, const char* name, const Vector3& size, const Vector3& at, bool fixed) {
    Entity e;
    e.id = id, e.name = name, e.size = size, e.position = at;
    e.rigid.enabled = e.collider.enabled = true;
    e.rigid.fixed = fixed;
    return e;
}

// The arm of armOnPost (body of entity 2): its turn about z from the world's x [rad].
inline Real armAngle(const Simulation& s) {
    const BodyState a = s.physics()->state(s.robot()->bodyOf(2));
    const Vector3 along = a.rotation.rotate(Vector3(1, 0, 0));
    return std::atan2(along.y, along.x);
}

// A fixed post and a horizontal arm 0.4 m long on a hinge about z at the post's top, the arm's centre
// 0.2 m out along +x: its turn about z is the joint's coordinate (frames with x on the world's z).
inline SceneGraph armOnPost(const JointDrive& drive) {
    SceneGraph g;
    g.world.physics.sleeping = false;
    g.entities.push_back(solid(1, "Стойка", {0.1_r, 1, 0.1_r}, {0, 0.5_r, 0}, true));
    g.entities.push_back(solid(2, "Рука", {0.4_r, 0.04_r, 0.04_r}, {0.2_r, 1.05_r, 0}, false));
    JointObject j;
    j.id = 3, j.name = "Плечо", j.a = 2, j.b = 1;
    j.anchorA = {-0.2_r, 0, 0}, j.anchorB = {0, 0.55_r, 0};
    j.frameA = j.frameB = {0, -90, 0}; // x onto the world's z
    j.dof[DofRx].motion = JointMotion::Free;
    j.dof[DofRx].drive = drive;
    g.joints.push_back(j);
    return g;
}

// The UR5e of examples/ (meshes, eight joints, a gripper), its models found from the scene's own folder.
inline SceneGraph ur5e() {
    std::ifstream file(std::string(KE_EXAMPLES) + "/scenes/ur5e.kscene");
    std::stringstream text;
    text << file.rdbuf();
    SceneGraph g;
    std::string error;
    CHECK(g.load(text.str(), error), "examples/scenes/ur5e.kscene loads: %s", error.c_str());
    g.baseDirectory = std::string(KE_EXAMPLES) + "/scenes"; // the scene's own folder: its models are ../models
    return g;
}

} // namespace ke
