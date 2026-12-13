// Assembling mechanisms in the scene graph: the six-freedom joints survive the scene file to the bit,
// a shape put against any of the six faces of a turned box touches it exactly, the core edits of the
// API undo each other, posing a joint turns its chain, inverse kinematics answers the closed forms, an
// IK goal's path is walked as asked. The joints as the physics engine runs them are tested with it.
#include "TestBodies.h"
#include "TestRunner.h"

#include "scene/Assembly.h"
#include "scene/CameraHousing.h"
#include "scene/Describe.h"
#include "scene/Kinematics.h"
#include "scene/SceneEdits.h"
#include "scene/SceneGraph.h"
#include "scene/SceneOps.h"
#include "scene/SensorSpec.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>

using namespace ke;

namespace {

Entity block(const char* name, const Vector3& size, const Vector3& position, bool fixed) {
    Entity e;
    e.name = name;
    e.size = size;
    e.position = position;
    e.rigid.enabled = true;
    e.rigid.fixed = fixed;
    e.rigid.density = 1000;
    e.collider.enabled = true;
    return e;
}

} // namespace

void testSceneJointsRoundTrip() {
    SceneGraph g;
    g.entities.push_back(block("A", Vector3(0.2_r), {0, 1, 0}, true));
    g.entities.back().id = 1;
    g.entities.push_back(block("B", Vector3(0.2_r), {0.2_r, 1, 0}, false));
    g.entities.back().id = 2;
    const char* kinds[] = {"hinge", "slider", "cylinder", "ball", "weld"};
    for (const char* k : kinds) {
        addJoint(g, JointType::Hinge, 2, 1, {0.1_r, 1.03_r, 0.01_r}, {0, 0.3_r, 1});
        setJointKind(g.joints.back(), std::string(k));
    }
    JointFreedom& rx = g.joints[0].dof[DofRx];
    rx.motion = JointMotion::Limited, rx.lower = -1.25_r, rx.upper = 0.7_r;
    rx.drive.enabled = true, rx.drive.targetVelocity = 2.5_r, rx.drive.maxForce = 12;
    JointFreedom& tx = g.joints[1].dof[DofTx];
    tx.motion = JointMotion::Limited, tx.lower = -0.05_r, tx.upper = 0.05_r;
    tx.drive.enabled = true, tx.drive.stiffness = 3000, tx.drive.damping = 80;
    JointDrive& dc = g.joints[2].dof[DofRx].drive;
    dc.enabled = true, dc.voltage = 12, dc.resistance = 1.5_r, dc.constant = 0.05_r;
    g.joints[3].collide = true;
    g.joints[4].b = 0;
    g.joints[4].name = "Сварка \"к миру\"";
    addTether(g, false, 2, {0.2_r, 1.1_r, 0}, 1, {0, 1.1_r, 0}, 0.5_r);        // a rope, longer than the gap: slack
    addTether(g, true, 2, {0.2_r, 0.9_r, 0}, 0, {0.2_r, 0.4_r, 0}, 0.3_r, 200, 5); // a spring to the world
    const std::string text = g.save();
    SceneGraph back;
    std::string error;
    const bool loaded = back.load(text, error);
    std::printf("  %zu joints in %zu bytes; save -> load -> save %s; kinds back:", back.joints.size(), text.size(),
                loaded && back.save() == text ? "the same" : "DIFFERENT");
    for (const JointObject& j : back.joints) std::printf(" %s", jointKindWord(j));
    std::printf("\n");
    CHECK(loaded, "a scene with joints does not load: %s", error.c_str());
    CHECK(back.save() == text, "save -> load -> save changed the joints:\n%s\n---\n%s", text.c_str(), back.save().c_str());
    CHECK(back.joints.size() == 7 && back.joints[0].dof[DofRx].motion == JointMotion::Limited && back.joints[0].dof[DofRx].drive.enabled &&
          back.joints[1].dof[DofTx].drive.stiffness == 3000 && back.joints[2].dof[DofRx].drive.constant == 0.05_r && back.joints[3].collide,
          "the joints' freedoms did not come back");
    CHECK(std::string(jointKindWord(back.joints[2])) == "cylinder" && jointKind(back.joints[0]) == JointType::Hinge, "the kinds changed");
    CHECK(std::string(jointKindWord(back.joints[5])) == "rope" && back.joints[5].distance.upper == 0.5_r && back.joints[5].collide &&
          std::string(jointKindWord(back.joints[6])) == "spring" && back.joints[6].distance.drive.stiffness == 200 &&
          back.joints[6].distance.drive.target == 0.3_r && mainFreedom(back.joints[5]) < 0,
          "a rope and a spring did not come back as a rope 0.5 m and a spring 200 N/m at 0.3 m");
}

// Every face of a box turned 30 degrees about y and 20 about x: the face found from a point on it is
// that face, the new shape's centre is half its own edge out along the normal from the face's
// centre, and the two boxes touch without a gap or an overlap.
void testSnapToFace() {
    SceneGraph g;
    Entity t = block("Цель", {0.4_r, 0.2_r, 0.3_r}, {1, 2, 3}, true);
    t.id = 5;
    t.rotationDeg = {20, 30, 0};
    g.entities.push_back(t);
    const Vector3 size(0.1_r, 0.16_r, 0.12_r);
    const Quaternion q = entityRotation(t);
    Real worst = 0;
    int wrongFace = 0;
    for (int f = 0; f < 6; ++f) {
        const int a = f / 2;
        const Real sign = f % 2 == 0 ? 1.0_r : -1.0_r;
        Vector3 local(0.0_r);
        local[a] = sign * 0.5_r * t.size[a];
        local[(a + 1) % 3] = 0.3_r * 0.5_r * t.size[(a + 1) % 3]; // off the centre, still on the face
        const FaceSnap s = snapToFace(g, 5, t.position + q.rotate(local), size);
        wrongFace += !s.found || int(s.face) != f;
        Vector3 n(0.0_r);
        n[a] = sign;
        Vector3 centre(0.0_r);
        centre[a] = sign * 0.5_r * t.size[a];
        const Real gap = dot(s.position - t.position, q.rotate(n)) - 0.5_r * (t.size[a] + size[a]);
        worst = std::max({worst, std::fabs(gap), length(s.anchor - (t.position + q.rotate(centre))), length(s.normal - q.rotate(n)),
                          std::fabs(dot(s.across[0], s.normal)) + std::fabs(dot(s.across[1], s.normal))});
    }
    std::printf("  six faces of a turned box: %d found wrong, worst gap / anchor / normal error %.2g m\n", wrongFace, double(worst));
    CHECK(wrongFace == 0, "%d faces were found wrong", wrongFace);
    CHECK(worst < 1e-5_r, "the snapped shape is off the face by %g", double(worst));
    CHECK(!snapToFace(g, 99, Vector3(0.0_r), size).found, "a missing target was found");
}

// put / get / set / remove: a new object gets an id; a field set reads back - a freedom's drive by
// its two-word line "drive rx"; the old blocks put back give the old graph to the bit (the inverse of
// an edit); removing an entity takes its joints and leaves its child where it was in the world.
void testSceneEditsCore() {
    SceneGraph g;
    std::string error;
    const uint32_t base = putObject(g, "entity \"Основание\"\n  shape box size 0.2 0.2 0.2 position 0 1 0 rotation 0 45 0 color 1 1 1\nend\n", error);
    const Attached arm = attachToFace(g, base, BoxFace::PlusY, g.entities[0], JointType::Hinge, 0);
    Entity child;
    child.name = "Датчик";
    child.parent = arm.entity;
    child.position = {0, 0.2_r, 0};
    child.id = nextId(g);
    g.entities.push_back(child);
    const std::string before = g.save(), armBlock = getObject(g, arm.entity), jointBlock = getObject(g, arm.joint);
    const uint32_t same = setField(g, arm.entity, "rigid", "density", {"800"}, error);
    const uint32_t named = setField(g, arm.entity, "entity", "", {"Плечо 1"}, error);
    const uint32_t driven = setField(g, arm.joint, "drive rx", "velocity", {"2"}, error);
    const JointDrive& d = g.joints[0].dof[DofRx].drive;
    const bool edited = g.entities[1].rigid.density == 800 && g.entities[1].name == "Плечо 1" && d.enabled && d.targetVelocity == 2;
    putObject(g, armBlock, error);
    putObject(g, jointBlock, error);
    const bool undone = g.save() == before;
    Vector3 p0, p1;
    Quaternion q0, q1;
    worldPose(g, g.entities[2], p0, q0);
    removeObject(g, arm.entity);
    worldPose(g, g.entities[1], p1, q1);
    std::printf("  put -> id %u, attach -> entity %u + joint %u; set (a freedom's drive too): %s; undo by the old blocks: %s; "
                "removed: %zu joints left, the child moved %.2g m\n", base, arm.entity, arm.joint, edited ? "ok" : "WRONG",
                undone ? "the same" : "DIFFERENT", g.joints.size(), double(length(p1 - p0)));
    CHECK(base == 1 && arm.entity == 2 && arm.joint == 3, "ids %u %u %u (expected 1 2 3)", base, arm.entity, arm.joint);
    CHECK(same == arm.entity && named == arm.entity && driven == arm.joint && edited, "setField did not set: %s", error.c_str());
    CHECK(undone, "putting the old blocks back did not undo the edit:\n%s\n---\n%s", before.c_str(), g.save().c_str());
    CHECK(g.joints.empty() && g.entities.size() == 2 && g.entities[1].parent == 0, "removing the arm left its joint or its child's parent");
    CHECK(length(p1 - p0) < 1e-5_r, "the child of the removed entity moved by %g m", double(length(p1 - p0)));
    CHECK(putObject(g, "entity \"x\"\nend\nentity \"y\"\nend\n", error) == 0, "two blocks went in as one object");
}

// Posing a joint in the graph (the joint as the editor's gizmo): a two-link arm on a fixed post, the
// shoulder turned to 0.6 rad carries the elbow link with it; the elbow's own angle stays 0; a limit of
// 0.4 holds the pose at 0.4; a slider poses along its axis.
void testPoseJoint() {
    SceneGraph g;
    Entity post = block("Стойка", Vector3(0.2_r), {0, 1, 0}, true);
    post.id = 1;
    g.entities.push_back(post);
    const Attached upper = attachToFace(g, 1, BoxFace::PlusY, block("Плечо", {0.1_r, 0.3_r, 0.1_r}, Vector3(0.0_r), false), JointType::Hinge, 0);
    const Attached lower = attachToFace(g, upper.entity, BoxFace::PlusY, block("Локоть", {0.1_r, 0.3_r, 0.1_r}, Vector3(0.0_r), false),
                                        JointType::Hinge, 0);
    const Vector3 tipBefore = g.entities[2].position;
    const Real reached = poseJoint(g, upper.joint, DofRx, 0.6_r);
    const Real shoulder = jointPosition(g, *findJoint(g, upper.joint)), elbow = jointPosition(g, *findJoint(g, lower.joint));
    const Real moved = length(g.entities[2].position - tipBefore);
    for (JointObject& j : g.joints)
        if (j.id == upper.joint) j.dof[DofRx].motion = JointMotion::Limited, j.dof[DofRx].lower = -0.4_r, j.dof[DofRx].upper = 0.4_r;
    const Real clamped = poseJoint(g, upper.joint, DofRx, 1.0_r);
    std::printf("  pose the shoulder to 0.6 rad: reached %.6f, reads %.6f, the elbow %.2g, the forearm moved %.3f m; limited to 0.4: %.6f\n",
                double(reached), double(shoulder), double(elbow), double(moved), double(clamped));
    CHECK(std::fabs(reached - 0.6_r) < 1e-4_r && std::fabs(shoulder - 0.6_r) < 1e-4_r, "the shoulder's pose %f", double(shoulder));
    CHECK(std::fabs(elbow) < 1e-4_r && moved > 0.1_r, "the forearm did not go with the shoulder (elbow %f, moved %f)", double(elbow), double(moved));
    CHECK(std::fabs(clamped - 0.4_r) < 1e-4_r, "the limit did not hold the pose (%f)", double(clamped));
}

// The world through the edits core: its "world" and "solver" lines out (both, always) and back in -
// zero gravity and no damping set as text, as an agent sets them; a text with an object in it is
// refused. A joint still called by its kind's label takes the new kind's label with the kind.
void testWorldAndKindEdits() {
    SceneGraph g, other;
    std::string error;
    std::string text = getWorld(g);
    const bool both = text.find("world ") == 0 && text.find("\nphysics ") != std::string::npos;
    text.replace(text.find("gravity 0 -9.81 0"), 17, "gravity 0 0 0");
    text.replace(text.find("joint_hertz 480"), 15, "joint_hertz 120");
    const bool put = putWorld(other, text, error);
    const bool refused = !putWorld(other, "entity \"Куб\"\n  object id 3\nend\n", error);
    g.entities.push_back(block("Основание", Vector3(0.2_r), Vector3(0.0_r), true));
    g.entities.back().id = 1;
    const Attached link = attachToFace(g, 1, BoxFace::PlusX, block("Звено", Vector3(0.2_r), Vector3(0.0_r), false), JointType::Hinge, 2);
    JointObject& j = g.joints[0];
    const std::string hinge = j.name;
    setJointKind(j, std::string("slider"));
    const std::string slider = j.name;
    j.name = "Мой шарнир";
    setJointKind(j, std::string("ball"));
    std::printf("  world: both lines out: %s; put back: gravity (%g, %g, %g), joints at %g Hz; an object refused: %s; joint %u: \"%s\" -> \"%s\", "
                "a name of its own kept: \"%s\"\n", both ? "yes" : "no", double(other.world.gravity.x), double(other.world.gravity.y),
                double(other.world.gravity.z), double(other.world.physics.jointHertz), refused ? "yes" : "no", link.joint, hinge.c_str(),
                slider.c_str(), j.name.c_str());
    CHECK(both && put && length(other.world.gravity) == 0 && other.world.physics.jointHertz == 120 && refused, "the world's edits: %s", error.c_str());
    // A new joint is its kind's word and the first free number (not its id: "Шарнир 59" in a scene of two bodies), and keeps
    // the number when its kind changes.
    CHECK(hinge == "Шарнир 1" && slider == "Призматическое 1" && j.name == "Мой шарнир", "the kind's label: %s, %s, %s", hinge.c_str(),
          slider.c_str(), j.name.c_str());
    // A sequence is an object as the rest: the difference of two scenes names it (what undo answers with), one object
    // removed takes it.
    const SceneGraph before = g;
    SequenceObject take;
    take.id = nextId(g), take.name = "Дубль";
    g.sequences.push_back(take);
    const std::vector<GraphEdit> made = diffEdits(before, g), gone = diffEdits(g, before);
    CHECK(made.size() == 1 && made[0].kind == GraphEdit::Kind::Put && made[0].text.find("Дубль") != std::string::npos && gone.size() == 1 &&
          gone[0].kind == GraphEdit::Kind::Remove && gone[0].id == take.id, "a sequence made or gone is not in the difference of the scenes");
    CHECK(removeObject(g, take.id) && g.sequences.empty() && g.save() == before.save(), "removeObject says done and leaves the sequence");
}

// A stereo camera with its housing (CameraHousing.h). Free, a box housing at (0, 1, 0) looking at (1, 0, 0): its +x
// along the line to the point, its +y level (no vertical part), fixed; the stereo sensor its child 1 mm before the
// box's front (half depth 15 mm). A model housing - a box 40 x 200 x 50 mm whose centre is 10 mm before its origin -
// sits at its longest side, its collider its own box (not a cube of that side), and the eyes at hi.x - centre.x + 1 mm
// = 21 mm. On a moving box's +x face the housing's
// back meets the face and a weld holds it; on a fixed box it is fixed, no weld. An unreadable model puts nothing.
void testStereoCameraBare() {
    SceneGraph g;
    CameraHousing bare;
    bare.housed = false;
    const PlacedCamera free = addStereoCamera(g, bare, {0, 1, 0}, {1, 1, 0});
    CHECK(free.housing == 0 && free.sensor != 0 && g.entities.empty() && g.sensors.size() == 1 && g.sensors[0].parent == 0, "a bare camera is a sensor alone, no entity, in the world");
    Vector3 p;
    Quaternion q;
    worldPose(g, g.sensors[0], p, q);
    CHECK(length(p - Vector3(0, 1, 0)) < 1e-5_r && length(q.rotate(Vector3(1, 0, 0)) - Vector3(1, 0, 0)) < 1e-5_r, "it stands where it was put, its +x toward the point");
    Entity target = block("Тело", Vector3(1.0_r), {3, 0, 0}, false);
    const uint32_t body = target.id = 100;
    g.entities.push_back(target);
    const PlacedCamera on = mountStereoCamera(g, bare, body, snapToFace(g, body, BoxFace::PlusX, Vector3(0.0_r)));
    const SensorObject& s = g.sensors.back();
    worldPose(g, s, p, q);
    CHECK(on.housing == 0 && on.joint == 0 && s.parent == body && g.entities.size() == 1 && length(p - Vector3(3.501_r, 0, 0)) < 1e-4_r && length(q.rotate(Vector3(1, 0, 0)) - Vector3(1, 0, 0)) < 1e-4_r,
          "on a face it is the child of the body, no housing, looking out of the face");
}

void testStereoCameraHousing() {
    SceneGraph g;
    CameraHousing box;
    box.baseline = 0.12_r;
    const PlacedCamera c = addStereoCamera(g, box, {0, 1, 0}, {1, 0, 0});
    const Entity& h = g.entities.back();
    const SensorObject& s = g.sensors.back();
    const Quaternion q = objectRotation(h);
    const Vector3 look = normalize(Vector3(1, -1, 0));
    CHECK(c.housing == h.id && c.sensor == s.id && s.parent == h.id && c.joint == 0 && h.rigid.fixed, "the camera: housing, sensor, no weld");
    CHECK(length(q.rotate(Vector3(1, 0, 0)) - look) < 1e-5_r && std::fabs(double(q.rotate(Vector3(0, 1, 0)).y)) < 1e-6,
          "it looks at the point, its baseline level");
    CHECK(std::fabs(double(s.position.x) - 0.016) < 1e-6 && s.baseline == 0.12_r && s.kind == SensorKind::Stereo, "eyes %.6f m before the centre",
          double(s.position.x));
    const std::string obj = (std::filesystem::temp_directory_path() / "rf-camera-housing-test.obj").string();
    std::FILE* f = std::fopen(obj.c_str(), "w");
    for (int k = 0; k < 8; ++k)
        std::fprintf(f, "v %g %g %g\n", k & 1 ? 0.03 : -0.01, k & 2 ? 0.1 : -0.1, k & 4 ? 0.025 : -0.025);
    std::fputs("f 1 3 4 2\nf 5 6 8 7\nf 1 2 6 5\nf 3 7 8 4\nf 1 5 7 3\nf 2 4 8 6\n", f);
    std::fclose(f);
    CameraHousing model;
    model.model = obj;
    addStereoCamera(g, model, {0, 1, 0}, {0, 1, -1});
    const ColliderRole& hull = g.entities.back().collider;
    CHECK(std::fabs(double(g.entities.back().size.x) - 0.2) < 1e-6 && std::fabs(double(g.sensors.back().position.x) - 0.021) < 1e-6 &&
              !hull.fitToGeometry && length(hull.size - Vector3(0.04_r, 0.2_r, 0.05_r)) < 1e-6_r,
          "a model: size %.4f m, eyes %.6f m, its collider the model's own box %.3f x %.3f x %.3f", double(g.entities.back().size.x),
          double(g.sensors.back().position.x), double(hull.size.x), double(hull.size.y), double(hull.size.z));
    Entity moving = block("Тележка", Vector3(0.4_r), {0, 0.5_r, 0}, false), wall = block("Стена", Vector3(0.4_r), {2, 0.5_r, 0}, true);
    moving.id = 100, wall.id = 101;
    g.entities.push_back(moving), g.entities.push_back(wall);
    const PlacedCamera on = mountStereoCamera(g, box, 100, snapToFace(g, 100, BoxFace::PlusX, Vector3(0.0_r)));
    const Entity& carried = g.entities.back();
    CHECK(on.joint != 0 && !carried.rigid.fixed && length(carried.position - Vector3(0.2_r + 0.015_r, 0.5_r, 0)) < 1e-6_r,
          "on a moving box: welded, its back on the face (%.4f)", double(carried.position.x));
    const PlacedCamera fixedOn = mountStereoCamera(g, box, 101, snapToFace(g, 101, BoxFace::PlusX, Vector3(0.0_r)));
    CHECK(fixedOn.joint == 0 && g.entities.back().rigid.fixed, "on a fixed box: fixed, no weld");
    const size_t before = g.entities.size();
    model.model = obj + ".missing";
    CHECK(!addStereoCamera(g, model, {0, 1, 0}, {1, 1, 0}).problem.empty() && g.entities.size() == before, "an unreadable model puts nothing");
    std::remove(obj.c_str());
}

// The scene in words (Describe.h): a wheel module reads as what it is - its wheel under its shock
// absorber under the chassis, the axle's direction in the chassis's frame, the motor's driver and duty,
// the encoder on the named axle, the sonar looking forward.
void testDescribeScene() {
    SceneGraph g;
    Entity chassis = block("Шасси", Vector3(0.6_r, 0.15_r, 0.35_r), Vector3(0, 0.25_r, 0), false);
    chassis.id = 1, chassis.rigid.density = 300;
    g.entities.push_back(chassis);
    addWheelModule(g, 1, Side::FrontLeft);
    attachSensor(g, 1, snapToFace(g, 1, BoxFace::PlusX, Vector3(0.0_r)), SensorKind::Sonar);
    const std::string text = describeScene(g);
    std::printf("%s", text.c_str());
    const size_t chassisAt = text.find("«Шасси»"), shockAt = text.find("«Амортизатор спереди слева»"), wheelAt = text.find("- «Колесо спереди слева»");
    CHECK(chassisAt < shockAt && shockAt < wheelAt && wheelAt != std::string::npos, "the tree: chassis, its shock absorber, its wheel");
    CHECK(text.find("ползун, ось вверх") != std::string::npos && text.find("шарнир, ось влево") != std::string::npos &&
              text.find("драйвер «Драйвер спереди слева» ШИМ 0") != std::string::npos,
          "the strut slides up, the axle points left, its driver stands at duty 0");
    CHECK(text.find("на сочленении «Ось спереди слева»") != std::string::npos && text.find("смотрит вперёд") != std::string::npos,
          "the encoder on the named axle, the sonar looking forward");
}

// assembly_drive: a servo put on a hinge's turn by its fields; a later call with the target only keeps the
// stiffness (fields merge); a velocity motor and a DC motor by their kinds, a DC motor without its constant
// refused. The trap an agent fell into - scene_set writing "target" over the stiffness's place, a line with
// "target" twice - is refused now instead of read with the stiffness lost. The scene in words says "серво".
// assembly_attach by name - what the MCP server's instructions tell an agent to build with: the new link stands
// against the face, the joint at the face's centre is of the kind asked for, and the answer says which way it turns.
void testAssemblyAttachOp() {
    SceneGraph g;
    std::string error;
    const auto list = [](Real x, Real y, Real z) {
        Value v = Value::list();
        return v.push(double(x)), v.push(double(y)), v.push(double(z)), v;
    };
    Value add = Value::map(), base = Value::map();
    add.set("shape", "box"), add.set("role", "rigid"), add.set("fixed", true), add.set("size", list(0.5_r, 0.5_r, 0.5_r)), add.set("position", list(0, 0.25_r, 0));
    findSceneOp("scene_add")->edit(g, add, base, error);
    const int target = base["id"].integer();
    const SceneOp* attach = findSceneOp("assembly_attach");
    Value args = Value::map(), made = Value::map();
    args.set("target", target), args.set("face", "+y"), args.set("joint", "hinge"), args.set("axis", 0), args.set("size", list(0.2_r, 0.6_r, 0.2_r)), args.set("name", "Плечо");
    CHECK(attach->edit(g, args, made, error), "assembly_attach: %s", error.c_str());
    const Entity* link = static_cast<const Entity*>(findObject(g, uint32_t(made["id"].integer())));
    const JointObject* joint = findJoint(g, uint32_t(made["joint"].integer()));
    CHECK(link && joint && made["entity"].integer() == made["id"].integer(), "the answer names the new link and its joint");
    if (!link || !joint) return;
    Vector3 at, axis;
    jointWorldFrame(g, *joint, at, axis);
    const std::vector<Value>& said = made["axis"].items();
    std::printf("  attached «%s» at y %.3f, the joint at (%.3f, %.3f, %.3f) about (%.2f, %.2f, %.2f)\n", link->name.c_str(), double(link->position.y),
                double(at.x), double(at.y), double(at.z), double(axis.x), double(axis.y), double(axis.z));
    CHECK(link->name == "Плечо" && std::abs(link->position.y - 0.8_r) < 1e-5_r && link->rigid.enabled && !link->rigid.fixed,
          "the link is named, a free body, and stands on the face: its centre half its height above it");
    CHECK(joint->a == link->id && joint->b == uint32_t(target) && length(at - Vector3(0, 0.5_r, 0)) < 1e-5_r, "the joint holds the link to the target at the face's centre");
    CHECK(said.size() == 3 && std::abs(length(axis) - 1) < 1e-5_r && std::abs(axis.y) < 1e-5_r && std::abs(Real(said[0].number()) - axis.x) < 1e-6_r &&
          std::abs(Real(said[2].number()) - axis.z) < 1e-6_r, "the answer's axis is the hinge's in the world - across the face");
    CHECK(getObject(g, joint->id).find("free rx") != std::string::npos, "a hinge: one free turn");
    Value weld = Value::map(), welded = Value::map();
    weld.set("target", target), weld.set("face", "+x"), weld.set("joint", "weld");
    CHECK(attach->edit(g, weld, welded, error) && getObject(g, uint32_t(welded["joint"].integer())).find("free") == std::string::npos,
          "joint weld: no freedom left");
    // A link hung on a kinematic body is a body its joint moves, not one more kinematic one.
    Value moving = Value::map(), carrier = Value::map(), on = Value::map(), hung = Value::map();
    moving.set("shape", "box"), moving.set("role", "rigid"), moving.set("kinematic", true), moving.set("position", list(2, 0.5_r, 0));
    findSceneOp("scene_add")->edit(g, moving, carrier, error);
    on.set("target", carrier["id"].integer()), on.set("face", "+y"), on.set("joint", "hinge");
    const bool attached = attach->edit(g, on, hung, error);
    const Entity* arm = findEntity(g, uint32_t(hung["id"].integer()));
    CHECK(attached && arm && arm->rigid.dynamic() && findEntity(g, uint32_t(carrier["id"].integer()))->rigid.kinematic,
          "a link attached to a kinematic body is not a dynamic one - its joint cannot move it: %s", error.c_str());
    // The target's own kilograms and its being a zone are the target's: a link of any size is a plain body (linkFrom).
    Entity* weighed = const_cast<Entity*>(findEntity(g, uint32_t(target)));
    weighed->rigid.mass = 10, weighed->rigid.centerGiven = true, weighed->rigid.centerOfMass = {0.2_r, 0, 0}, weighed->collider.trigger = true;
    Value small = Value::map(), same = Value::map(), little = Value::map(), twin = Value::map();
    small.set("target", target), small.set("face", "-x"), small.set("joint", "hinge"), small.set("size", list(0.1_r, 0.1_r, 0.1_r));
    same.set("target", target), same.set("face", "-z"), same.set("joint", "hinge");
    const bool both = attach->edit(g, small, little, error) && attach->edit(g, same, twin, error);
    const Entity* tiny = findEntity(g, uint32_t(little["id"].integer()));
    const Entity* copy = findEntity(g, uint32_t(twin["id"].integer()));
    CHECK(both && tiny && copy && tiny->rigid.mass == 0 && !tiny->rigid.centerGiven && !tiny->collider.trigger && copy->rigid.mass == 0 &&
          !copy->rigid.centerGiven && !copy->collider.trigger, "a link takes none of its target's mass or zone, whatever its size: %s", error.c_str());
    weighed->rigid.mass = 0, weighed->rigid.centerGiven = false, weighed->collider.trigger = false;
    const size_t entities = g.entities.size(), joints = g.joints.size();
    Value wrong = Value::map(), none = Value::map();
    wrong.set("target", target), wrong.set("face", "up");
    const bool face = attach->edit(g, wrong, none, error);
    wrong.set("face", "+z"), wrong.set("joint", "spring");
    CHECK(!face && !attach->edit(g, wrong, none, error) && g.entities.size() == entities && g.joints.size() == joints,
          "a face or a joint kind that is not one is refused, nothing added");
}

void testAssemblyDrive() {
    SceneGraph g;
    Entity base, arm;
    base.id = 1, arm.id = 2;
    base.rigid.enabled = arm.rigid.enabled = true;
    base.rigid.fixed = true;
    g.entities = {base, arm};
    JointObject hinge;
    hinge.id = 3, hinge.name = "Плечо", hinge.a = 2, hinge.b = 1;
    hinge.dof[DofRx].motion = JointMotion::Free;
    g.joints.push_back(hinge);
    const SceneOp* drive = findSceneOp("assembly_drive");
    auto call = [&](std::initializer_list<std::pair<const char*, Value>> fields, std::string& error) {
        Value args = Value::map(), answer;
        args.set("joint", 3);
        for (const auto& f : fields) args.set(f.first, f.second);
        return drive && drive->edit(g, args, answer, error);
    };
    std::string error;
    const bool servo = call({{"stiffness", 2000.0}, {"damping", 50.0}, {"target", 0.5}}, error);
    const bool moved = call({{"target", 1.0}}, error);
    const JointDrive& d = g.joints[0].dof[DofRx].drive;
    CHECK(servo && moved && d.enabled && d.stiffness == 2000 && d.damping == 50 && d.target == 1 && d.constant == 0,
          "assembly_drive does not put a servo and keep its stiffness when only the target changes: %s", error.c_str());
    CHECK(describeScene(g).find("серво к 1 рад") != std::string::npos, "the scene in words does not call the servo a servo");
    CHECK(call({{"kind", "velocity"}, {"velocity", 3.0}}, error) && d.stiffness == 0 && d.targetVelocity == 3, "a velocity motor: %s", error.c_str());
    CHECK(!call({{"kind", "dcmotor"}, {"constant", 0.0}}, error) && error.find("constant") != std::string::npos, "a DC motor without its constant passes");
    CHECK(call({{"kind", "dcmotor"}, {"voltage", 12.0}, {"resistance", 2.0}, {"constant", 0.05}}, error) && d.constant == 0.05_r, "a DC motor: %s", error.c_str());
    call({{"kind", "servo"}, {"stiffness", 2000.0}}, error);
    const uint32_t trap = setField(g, 3, "drive", "rx", {"target", "-1"}, error);
    std::printf("  the agent's call scene_set {drive rx: target -1}: %s\n", trap ? "taken" : error.c_str());
    CHECK(trap == 0 && g.joints[0].dof[DofRx].drive.stiffness == 2000, "a drive line with 'target' twice is read and the stiffness lost");
}

// Inverse kinematics (Kinematics.h) against the closed form. A planar arm of two hinges about z - links 0.4 and
// 0.3 m - reaches (0.5, 0.3): its elbow angle is the law of cosines' acos((x^2 + y^2 - l1^2 - l2^2) / 2 l1 l2) (one
// branch or the other). Three hinges reach a point and a turn about z in the plane (x, y, phi) - the planar
// 3R's full pose. A point out of reach gives the arm stretched toward it, not reached, and says so.
static SceneGraph planarArm(int links) {
    SceneGraph g;
    Entity base;
    base.id = 1, base.rigid.enabled = base.rigid.fixed = true;
    g.entities.push_back(base);
    const Real length[] = {0.4_r, 0.3_r, 0.2_r};
    Real x = 0;
    for (int k = 0; k < links; ++k) {
        Entity link;
        link.id = uint32_t(2 + k), link.rigid.enabled = true;
        link.position = {x + length[k], 0, 0}; // each link's frame at its far end: the next joint, or the effector
        g.entities.push_back(link);
        JointObject j;
        j.id = uint32_t(10 + k), j.a = link.id, j.b = uint32_t(1 + k);
        j.anchorA = {-length[k], 0, 0}, j.anchorB = {0, 0, 0};
        j.frameA = j.frameB = {0, -90, 0};                     // the frames' x along the world z: a turn about z
        j.dof[DofRx].motion = JointMotion::Free;
        g.joints.push_back(j);
        x += length[k];
    }
    if (links > 0) g.joints[0].anchorB = {0, 0, 0};
    for (int k = 1; k < links; ++k) g.joints[size_t(k)].anchorB = {0, 0, 0};
    return g;
}

void testInverseKinematics() {
    SceneGraph two = planarArm(2);
    const IkResult r2 = solveIk(two, 3, {0.5_r, 0.3_r, 0}, nullptr, 1e-5_r);
    const double c = (0.25 + 0.09 - 0.16 - 0.09) / (2 * 0.4 * 0.3), elbow = std::acos(c);
    std::printf("  2R: reached %d in %d rounds, error %.2e m; elbow %.6f rad, law of cosines +-%.6f\n", int(r2.reached), r2.iterations,
                double(r2.positionError), double(r2.links.size() == 2 ? r2.links[1].coordinate : 0), elbow);
    CHECK(r2.reached && r2.links.size() == 2 && std::fabs(std::fabs(double(r2.links[1].coordinate)) - elbow) < 1e-4,
          "the planar 2R does not reach the point with the law of cosines' elbow: %g", double(r2.links.size() == 2 ? r2.links[1].coordinate : 0));
    // The method's record: the residual per round falls to the tolerance; the manipulability of a planar 2R's
    // point Jacobian is |det J| = l1 l2 |sin theta2| (Yoshikawa 1985) - zero stretched out, the singularity.
    const double w = 0.4 * 0.3 * std::sin(elbow);
    std::printf("  2R residual by round:");
    for (Real e : r2.residual) std::printf(" %.2e", double(e));
    std::printf("\n  2R manipulability %.6f (l1 l2 sin theta2 = %.6f)\n", double(r2.manipulability), w);
    CHECK(r2.residual.size() == size_t(r2.iterations + 1) && r2.residual.front() > 0.1_r && r2.residual.back() < 1e-5_r,
          "the residual record does not run from the start's error down to the tolerance");
    CHECK(std::fabs(double(r2.manipulability) - w) < 1e-4, "the 2R's manipulability %g is not l1 l2 sin theta2 = %g", double(r2.manipulability), w);
    SceneGraph three = planarArm(3);
    const Quaternion turn = Quaternion::fromAxisAngle({0, 0, 1}, 0.7_r);
    const IkResult r3 = solveIk(three, 4, {0.45_r, 0.35_r, 0}, &turn);
    std::printf("  3R: point and turn about z reached %d in %d rounds: %.2e m, %.2e rad\n", int(r3.reached), r3.iterations, double(r3.positionError),
                double(r3.angleError));
    CHECK(r3.reached, "the planar 3R does not reach a point with a turn: %g m, %g rad", double(r3.positionError), double(r3.angleError));
    SceneGraph far = planarArm(2);
    const IkResult rf = solveIk(far, 3, {1.5_r, 0, 0}, nullptr, 1e-5_r);
    CHECK(!rf.reached && std::fabs(double(rf.positionError) - 0.8) < 1e-3, "a point out of reach: %g m left (the arm 0.7 m long, 1.5 m away)",
          double(rf.positionError));
}

// An IK goal through the operations, as an agent and the window's gizmo use it: assembly_goal puts a cube at the
// planar 2R's tip; scene_move takes it to (0.5, 0.3) - the servos' targets become the law of cosines' elbow and the
// arm posed at those targets has its tip there. The goal line survives save -> load -> save to the bit.
void testIkGoal() {
    SceneGraph g = planarArm(2);
    for (JointObject& j : g.joints) {
        JointDrive& d = j.dof[DofRx].drive;
        d.enabled = true, d.stiffness = 500, d.damping = 20;
    }
    auto call = [&](const char* op, std::initializer_list<std::pair<const char*, Value>> fields, Value& answer, std::string& error) {
        Value args = Value::map();
        for (const auto& f : fields) args.set(f.first, f.second);
        const SceneOp* o = findSceneOp(op);
        return o && o->edit(g, args, answer, error);
    };
    Value answer = Value::map(), ids = Value::list(), by = Value::list();
    std::string error;
    CHECK(call("assembly_goal", {{"effector", 3}}, answer, error), "assembly_goal on the 2R's tip: %s", error.c_str());
    const uint32_t goal = uint32_t(answer["id"].number());
    { // a moving body with no joints (a drone) takes a goal its controller leads it to; a fixed one, none
        SceneGraph free = g;
        Entity drone;
        drone.id = nextId(free), drone.name = "Рама", drone.rigid.enabled = true, drone.position = {1, 1, 0};
        free.entities.push_back(drone);
        Entity post = drone;
        post.id = nextId(free), post.rigid.fixed = true;
        free.entities.push_back(post);
        const uint32_t made = addGoal(free, drone.id), refused = addGoal(free, post.id);
        const Entity* cube = findEntity(free, made);
        CHECK(made && cube && cube->goalOf == drone.id && length(cube->position - drone.position) < 1e-6_r && refused == 0,
              "a moving body with no joints takes a goal at its place, a fixed one none: made %u, refused %u", made, refused);
    }
    SceneGraph back, again; // the links' implicit Auto colliders are written out on the first load: the second round is the bit test
    const bool loaded = back.load(g.save(), error) && again.load(back.save(), error);
    const uint32_t kept = loaded && back.entities.size() == g.entities.size() ? back.entities.back().goalOf : 0;
    CHECK(loaded && kept == 3 && again.save() == back.save(), "a scene with a goal does not come back from its text to the bit: %s", error.c_str());
    ids.push(goal), by.push(-0.2), by.push(0.3), by.push(0.0);
    CHECK(call("scene_move", {{"ids", ids}, {"by", by}}, answer, error), "scene_move of the goal: %s", error.c_str());
    const double elbow = std::acos((0.25 + 0.09 - 0.16 - 0.09) / (2 * 0.4 * 0.3));
    SceneGraph posed = g;
    for (const JointObject& j : g.joints) poseJoint(posed, j.id, DofRx, j.dof[DofRx].drive.target);
    Vector3 tip;
    Quaternion q;
    worldPose(posed, *findObject(posed, 3), tip, q);
    std::printf("  the goal moved to (0.5, 0.3): elbow target %.6f rad (law of cosines +-%.6f), the posed tip %.2e m off\n",
                double(g.joints[1].dof[DofRx].drive.target), elbow, double(length(tip - Vector3(0.5_r, 0.3_r, 0))));
    CHECK(goal != 0 && std::fabs(std::fabs(double(g.joints[1].dof[DofRx].drive.target)) - elbow) < 1e-3 && length(tip - Vector3(0.5_r, 0.3_r, 0)) < 1e-3_r,
          "moving the goal does not give the servos the coordinates that put the tip on it");
    // The servos told the other elbow (its sign flipped): a goal nudged 1 cm keeps that branch - the solve starts from
    // where the servos are sent, not from the links' authored poses, so a dragged arm does not jump between branches.
    const Real e1 = g.joints[1].dof[DofRx].drive.target;
    g.joints[1].dof[DofRx].drive.target = -e1;
    by = Value::list(), by.push(0.01), by.push(0.0), by.push(0.0);
    call("scene_move", {{"ids", ids}, {"by", by}}, answer, error);
    const Real e2 = g.joints[1].dof[DofRx].drive.target;
    std::printf("  the servos sent to the other elbow (%.4f rad), the goal nudged 1 cm: the elbow's target %.4f rad\n", double(-e1), double(e2));
    CHECK(e2 * e1 < 0 && std::fabs(e2 + e1) < 0.1_r, "a goal nudged makes the arm jump to the other elbow: %g after %g", double(e2), double(-e1));
}

// An agent's question before it moves (assembly_can_reach) and a gripper's two fingers in one command (assembly_drive
// with joints). The planar 2R asked for (0.5, 0.3): reached, the elbow the law of cosines' to 1e-3 rad (the solve stops
// at its tolerance; one branch or the other), the
// manipulability l1 l2 |sin theta2|, the scene's text unchanged to the bit; asked for 1.5 m away: not reached, 0.8 m
// left. Two joints' servo targets set by one call: both changed, by one edit.
void testCanReachAndDrives() {
    SceneGraph g = planarArm(2);
    for (JointObject& j : g.joints) {
        JointDrive& d = j.dof[DofRx].drive;
        d.enabled = true, d.stiffness = 500, d.damping = 20;
    }
    const std::string before = g.save();
    Value args = Value::map(), at = Value::list(), answer = Value::map(), far = Value::map();
    at.push(0.5), at.push(0.3), at.push(0.0);
    args.set("effector", 3), args.set("position", at);
    std::string error;
    const SceneOp* ask = findSceneOp("assembly_can_reach");
    const bool asked = ask && ask->query && ask->query(g, args, answer, error);
    const double elbow = std::acos((0.25 + 0.09 - 0.16 - 0.09) / (2 * 0.4 * 0.3));
    const double coordinate = asked && answer["joints"].items().size() == 2 ? answer["joints"].items()[1]["coordinate"].number() : 0;
    std::printf("  can reach (0.5, 0.3): %s, elbow %.6f rad (law of cosines +-%.6f), manipulability %.6f (l1 l2 sin = %.6f)\n",
                answer["reached"].truth(false) ? "yes" : "no", coordinate, elbow, answer["manipulability"].number(), 0.12 * std::sin(elbow));
    CHECK(asked && answer["reached"].truth(false) && std::fabs(std::fabs(coordinate) - elbow) < 1e-3 && // the solver stops at its tolerance
              std::fabs(answer["manipulability"].number() - 0.12 * std::sin(elbow)) < 1e-4 && g.save() == before,
          "assembly_can_reach does not answer the closed form, or it changed the scene: %s", error.c_str());
    at = Value::list(), at.push(1.5), at.push(0.0), at.push(0.0), args.set("position", at);
    CHECK(ask && ask->query(g, args, far, error) && !far["reached"].truth(true) && std::fabs(far["position_error"].number() - 0.8) < 1e-3,
          "a point 1.5 m away answered as reachable, or not 0.8 m short: %g", far["position_error"].number());
    Value drive = Value::map(), joints = Value::list(), done = Value::map();
    joints.push(10), joints.push(11), drive.set("joints", joints), drive.set("target", 0.3);
    const SceneOp* op = findSceneOp("assembly_drive");
    const bool both = op && op->edit(g, drive, done, error);
    CHECK(both && g.joints[0].dof[DofRx].drive.target == 0.3_r && g.joints[1].dof[DofRx].drive.target == 0.3_r && done["joints"].items().size() == 2,
          "assembly_drive with two joints did not set both targets in one edit: %s", error.c_str());
}

// A camera's flight (Entity::pathSmooth): from the origin through (1, 0, 0), (1, 1, 0), (0, 1, 1), turning on every
// axis on the way - yaw 90, then (45, 90, 30), then (90, 0, 90) degrees. Walked in steps of 1 mm at 1 m/s: it passes
// within 1 mm of each point, turned as that point says; the speed holds (every step's chord within 1 % of 1 mm); its
// heading turns smoothly (no step turns it more than 3 degrees - the polyline turns 90 at a corner); its spin, the turn
// of a step as a vector, does not jump at the points as slerp's does (its axis swings there).
// A way re-planned on the walk (assembly_path's start): the new path begins where it is told - where the goal is now -
// not at the last path's end; the next one without a start goes on from this one's end; a start not of three numbers
// is refused.
void testGoalPathStart() {
    SceneGraph g = planarArm(2);
    const uint32_t goal = addGoal(g, 3);
    const auto point = [](double x, double y, double z) {
        Value p = Value::list();
        p.push(x), p.push(y), p.push(z);
        return p;
    };
    const auto walk = [&](Value points, const Value* start, std::string& error) {
        Value args = Value::map(), answer = Value::map();
        args.set("goal", goal), args.set("points", points), args.set("speed", 0.1);
        if (start) args.set("start", *start), args.set("start_turn", point(0, 30, 0));
        return findSceneOp("assembly_path")->edit(g, args, answer, error);
    };
    std::string error;
    Value first = Value::list(), second = Value::list(), third = Value::list();
    first.push(point(0.5, 1.3, 0)), second.push(point(0.3, 1.4, 0)), third.push(point(0.2, 1.4, 0));
    const Value here = point(0.45, 1.32, 0);
    Value shortStart = Value::list();
    shortStart.push(0.4), shortStart.push(1.3);
    const bool ok1 = walk(first, nullptr, error), ok2 = walk(second, &here, error);
    const Entity* e = nullptr;
    for (const Entity& x : g.entities) e = x.id == goal ? &x : e;
    const Vector3 began = pathPoint(*e, 0), turned = e->rotationDeg;
    const bool ok3 = walk(third, nullptr, error);
    const Vector3 next = pathPoint(*e, 0);
    std::string refused;
    const bool rejected = !walk(third, &shortStart, refused);
    std::printf("  re-planned from (%.2f, %.2f), turned %.0f degrees; the next path from (%.2f, %.2f); a start of two numbers: %s\n", double(began.x),
                double(began.y), double(turned.y), double(next.x), double(next.y), refused.c_str());
    CHECK(ok1 && ok2 && ok3 && length(began - Vector3(0.45_r, 1.32_r, 0)) < 1e-6_r && std::fabs(turned.y - 30) < 1e-6_r &&
              length(next - Vector3(0.3_r, 1.4_r, 0)) < 1e-6_r && rejected,
          "a path's start is off: from (%g %g), the next from (%g %g), %s", double(began.x), double(began.y), double(next.x), double(next.y), error.c_str());
}

// A goal facing its way (assembly_path's face_travel): a looped square from the goal's place - 1 m along +x, then 1 m
// along -z, then back - turns its front (+x) along the way at each point, from the points either side: 45 degrees at the
// first corner, 135 at the second, -45 at the start (the loop's last leg and the first); the turn at each corner sends +x
// that way; given with turns, it is refused.
void testGoalPathFaceTravel() {
    SceneGraph g = planarArm(2);
    const uint32_t goal = addGoal(g, 3);
    Entity* e = nullptr;
    for (Entity& x : g.entities) e = x.id == goal ? &x : e;
    const Vector3 o = e->position;
    Value points = Value::list();
    for (const Vector3& d : {Vector3(1, 0, 0), Vector3(1, 0, -1), Vector3(0, 0, -1)}) {
        Value p = Value::list();
        p.push(double(o.x + d.x)), p.push(double(o.y + d.y)), p.push(double(o.z + d.z));
        points.push(p);
    }
    Value args = Value::map(), answer = Value::map();
    args.set("goal", goal), args.set("points", points), args.set("loop", true), args.set("face_travel", true);
    std::string error;
    const bool ok = findSceneOp("assembly_path")->edit(g, args, answer, error);
    for (Entity& x : g.entities) e = x.id == goal ? &x : e;
    const auto front = [](const Vector3& deg) { return Quaternion::fromAxisAngle({0, 1, 0}, deg.y * kPi / 180).rotate({1, 0, 0}); };
    const bool along = e->pathTurns.size() == 3 && length(front(e->pathTurns[0]) - normalize(Vector3(1, 0, -1))) < 1e-5_r &&
                       length(front(e->pathTurns[1]) - normalize(Vector3(-1, 0, -1))) < 1e-5_r;
    args.set("turns", Value::list());
    Value one = Value::list();
    one.push(0.0), one.push(0.0), one.push(0.0);
    Value turns = Value::list();
    for (int k = 0; k < 3; ++k) turns.push(one);
    args.set("turns", turns);
    std::string refused;
    const bool rejected = !findSceneOp("assembly_path")->edit(g, args, answer, refused);
    std::printf("  headings: start %.1f, corners %.1f, %.1f, %.1f degrees; with turns: %s\n", double(e->rotationDeg.y),
                double(e->pathTurns.empty() ? 0 : e->pathTurns[0].y), double(e->pathTurns.size() > 1 ? e->pathTurns[1].y : 0),
                double(e->pathTurns.size() > 2 ? e->pathTurns[2].y : 0), refused.c_str());
    CHECK(ok && along && std::fabs(e->rotationDeg.y + 45) < 1e-4_r && std::fabs(e->pathTurns[0].y - 45) < 1e-4_r &&
              std::fabs(e->pathTurns[1].y - 135) < 1e-4_r && rejected,
          "a goal facing its way is off: %s", error.c_str());
}

// A turn on the spot walked as length (Entity::pathTurnLength): a quarter turn at 0.1 m a radian, 0.1 m/s, takes
// pi/2 s and is half way round at half that time; the path's file keeps the weight, save - load - save to the bit.
void testGoalPathTurnLength() {
    Entity goal;
    goal.id = 2, goal.goalOf = 1, goal.path = {{0, 0, 0}}, goal.pathTurns = {{0, 90, 0}}, goal.pathSpeed = 0.1_r, goal.pathTurnLength = 0.1_r;
    Vector3 p;
    Quaternion q;
    bool done = false;
    pathPose(goal, kPi / 4, p, q, &done);
    const Quaternion half = Quaternion::fromAxisAngle({0, 1, 0}, kPi / 4);
    const Real off = 1 - std::fabs(dot(q, half)), total = pathLength(goal);
    SceneGraph g, back, again;
    g.entities.push_back(goal);
    std::string why;
    const bool kept = back.load(g.save(), why) && again.load(back.save(), why) && again.save() == back.save() && back.entities[0].pathTurnLength == goal.pathTurnLength;
    std::printf("  a quarter turn on the spot at 0.1 m a radian: %.4f m long (pi/20 = %.4f), at pi/4 s 1 - |q . q45| = %.1e, done %d; the weight in the file %s\n",
                double(total), double(kPi / 20), double(off), int(done), kept ? "kept" : "lost");
    CHECK(std::fabs(total - kPi / 20) < 1e-5_r && off < 1e-6_r && !done && kept, "a turn walked as length is off: %g, %s", double(total), why.c_str());
}

void testSmoothPath() {
    static constexpr double kPiArm = 3.14159265358979323846;
    Entity goal;
    goal.goalOf = 1, goal.pathSpeed = 1, goal.path = {{1, 0, 0}, {1, 1, 0}, {0, 1, 1}}, goal.pathTurns = {{0, 90, 0}, {45, 90, 30}, {90, 0, 90}};
    auto walk = [&goal](bool smooth, double& corner, double& speedOff, double& rateJump, double& near, double& turnOff) {
        goal.pathSmooth = smooth;
        const Real ds = 0.001_r, total = pathLength(goal);
        corner = speedOff = rateJump = turnOff = 0, near = 1e9;
        std::vector<double> nearest(goal.path.size(), 1e9);
        std::vector<Quaternion> at(goal.path.size());
        Vector3 p0, p1, p2;
        Quaternion q0, q1, q2;
        pathPose(goal, 0, p0, q0), pathPose(goal, ds, p1, q1);
        for (Real s = 2 * ds; s < total; s += ds) {
            pathPose(goal, s, p2, q2);
            const Vector3 a = p1 - p0, b = p2 - p1;
            corner = std::max(corner, std::acos(std::min(1.0, double(dot(a, b) / (length(a) * length(b))))) * 180 / kPiArm);
            speedOff = std::max(speedOff, std::fabs(double(length(b)) / double(ds) - 1));
            auto spin = [](const Quaternion& from, const Quaternion& to) { // the step's turn as a vector, axis times angle
                Quaternion d = (to * from.conjugate()).normalized();
                if (d.w < 0) d = Quaternion{-d.w, -d.x, -d.y, -d.z};
                return Vector3(d.x, d.y, d.z) * 2.0_r;
            };
            rateJump = std::max(rateJump, double(length(spin(q1, q2) - spin(q0, q1))) * 180 / kPiArm);
            for (size_t k = 0; k < goal.path.size(); ++k)
                if (double(length(p2 - goal.path[k])) < nearest[k]) nearest[k] = double(length(p2 - goal.path[k])), at[k] = q2;
            p0 = p1, p1 = p2, q0 = q1, q1 = q2;
        }
        near = *std::max_element(nearest.begin(), nearest.end());
        for (size_t k = 0; k < goal.path.size(); ++k) {
            SceneObject o;
            o.rotationDeg = goal.pathTurns[k];
            turnOff = std::max(turnOff, 2 * std::acos(std::min(1.0, std::fabs(double(dot(at[k], objectRotation(o)))))) * 180 / kPiArm);
        }
    };
    double c1, v1, j1, n1, t1, c0, v0, j0, n0, t0;
    walk(true, c1, v1, j1, n1, t1);
    walk(false, c0, v0, j0, n0, t0);
    std::printf("  flight (spline + SQUAD), %.3f m: heading turns at most %.2f deg a step (polyline %.1f), speed off %.2f %%, spin jumps %.3f deg "
                "(slerp %.3f), points passed within %.2f mm, turned as they say within %.2f deg\n",
                double((goal.pathSmooth = true, pathLength(goal))), c1, c0, 100 * v1, j1, j0, 1000 * n1, t1);
    CHECK(c1 < 3 && c0 > 80 && v1 < 0.01 && n1 < 1e-3 && t1 < 0.5, "the flight is not smooth, steady and through its points turned as they say");
    CHECK(j1 < 0.5 * j0, "SQUAD's spin jumps as much as slerp's at the points: %g against %g", j1, j0);

    // A selection refresh previews the same flight as the simulation, including the closing segment.
    goal.pathSmooth = true;
    goal.pathSpeed = .115_r;
    for (bool loop : {false, true}) {
        goal.pathLoop = loop;
        const auto preview = sampleSpline(goal, 64);
        CHECK(preview.size() == 65, "spline preview omitted an endpoint");
        const Real duration = pathLength(goal) / goal.pathSpeed;
        for (size_t i = 0; i < preview.size(); ++i) {
            Vector3 p;
            Quaternion q;
            pathPose(goal, duration * Real(i) / 64, p, q);
            CHECK(length(p - preview[i].position) < 1e-4_r && std::fabs(dot(q, preview[i].turn)) > .99999_r,
                  "preview differs from playback at sample %d (loop %d)", int(i), int(loop));
        }
    }
    goal.path.assign(3, goal.position);
    const auto still = sampleSpline(goal, 8);
    CHECK(still.size() == 9 && std::all_of(still.begin(), still.end(), [&](const auto& p) {
        return length(p.position - goal.position) < 1e-6_r;
    }), "coincident spline control points must stay put");
    CHECK(sampleSpline(goal, 0).empty(), "zero preview intervals should emit no points");
}

// A sensor's datasheet is data: a table's row (quoted cells with commas, an empty cell left at the field's value, an
// unknown column and a bad number reported, a later table's row of a model over the earlier's); the model's numbers
// into a sensor, a number typed over them noticed; every number back from the scene file to the bit, an old file's
// sensor with no datasheet at the fields' values; the program's own tables read with no problem, each number in its
// field's range; sensor_spec and assembly_sensor by a model's name, an unknown name and a number out of range refused.
void testSensorDatasheet() {
    SensorCatalog c;
    std::string problems = c.read(SensorKind::Imu, "model,rate_hz,bandwidth_hz,colour,source\n# a note\nTest-IMU,200,,red,\"a sheet, rev. 2\"\nBad,x1,5,,\n",
                                  "imu.csv");
    problems += c.read(SensorKind::Imu, "model,rate_hz\nBad,400\n", "mine/imu.csv");
    const SensorModel* t = c.find(SensorKind::Imu, "Test-IMU");
    const SensorModel* bad = c.find(SensorKind::Imu, "Bad");
    std::printf("  a table: %zu models, problems:\n%s", c.models(SensorKind::Imu).size(), problems.c_str());
    CHECK(t && t->source == "a sheet, rev. 2" && t->values.size() == 1 && t->values.at("rate_hz") == 200, "a row's cells: quotes, an empty cell");
    CHECK(problems.find("colour") != std::string::npos && problems.find("x1") != std::string::npos, "an unknown column and a bad number are told");
    CHECK(bad && bad->values.at("rate_hz") == 400 && c.models(SensorKind::Imu).size() == 2, "a later table's row of a model replaces the earlier's");
    SensorObject s;
    s.kind = SensorKind::Imu;
    applyModel(s, *t);
    const ImuSpec spec = imuSpec(s);
    CHECK(s.model == "Test-IMU" && spec.rateHz == 200 && spec.bandwidthHz == 260 && specMatches(s, *t), "the model's numbers, the rest at the fields'");
    s.spec["gyro_noise_dps_rthz"] = 0.002_r;
    CHECK(!specMatches(s, *t) && imuSpec(s).gyroNoiseDps == double(0.002_r), "a number typed over the model's is the sensor's");

    SceneGraph g;
    Entity box;
    box.id = 1, box.name = "Box";
    g.entities.push_back(box);
    const uint32_t id = attachSensor(g, 1, snapToFace(g, 1, BoxFace::PlusY, Vector3(0.0_r)), SensorKind::Imu);
    SensorObject& placed = g.sensors.back();
    placed.model = s.model, placed.spec = s.spec;
    SceneGraph back;
    std::string error;
    const std::string text = g.save();
    CHECK(back.load(text, error) && back.save() == text && back.sensors.size() == 1 && back.sensors[0].spec == placed.spec && back.sensors[0].model == "Test-IMU",
          "the datasheet back from the file to the bit: %s", error.c_str());
    std::string old = text;
    for (const char* line : {"  model ", "  spec "}) {
        const size_t at = old.find(line);
        old.erase(at, old.find('\n', at) - at + 1);
    }
    CHECK(back.load(old, error) && back.sensors[0].spec.empty() && imuSpec(back.sensors[0]).rateHz == ImuSpec().rateHz, "an old file's IMU: the fields' values");

    problems = sensorCatalog().load({std::string(KE_DATA) + "/sensors"});
    int models = 0, outside = 0;
    for (SensorKind k : kTableKinds)
        for (const SensorModel* m : sensorCatalog().models(k)) {
            ++models;
            for (const Field& f : specFields(k))
                if (m->values.count(f.key) && !(m->values.at(f.key) >= f.min && m->values.at(f.key) <= f.max)) ++outside;
        }
    std::printf("  the program's tables: %zu files, %d models, %d numbers out of range; problems: %s\n", sensorCatalog().files().size(), models, outside,
                problems.empty() ? "none" : problems.c_str());
    CHECK(problems.empty() && sensorCatalog().files().size() == std::size(kTableKinds) && models >= 4 && outside == 0, "the program's tables read clean");

    const std::string first = sensorCatalog().models(SensorKind::Imu).front()->name;
    Value args = Value::map(), answer = Value::map(), spec2 = Value::map();
    args.set("sensor", int(id)), args.set("model", first), spec2.set("rate_hz", 100.0), args.set("spec", spec2);
    const bool set = findSceneOp("sensor_spec")->edit(g, args, answer, error);
    CHECK(set && g.sensors.back().model == first && specValue(g.sensors.back(), "rate_hz") == 100 && !answer["datasheet"]["as_model"].truth(true),
          "sensor_spec: the model's numbers, 100 Hz over them: %s", error.c_str());
    args.set("model", "No-Such-IMU");
    CHECK(!findSceneOp("sensor_spec")->edit(g, args, answer, error) && error.find(first) != std::string::npos, "an unknown model is refused, the table's named: %s", error.c_str());
    Value far = Value::map(), big = Value::map();
    far.set("sensor", int(id)), big.set("bits", 99.0), far.set("spec", big);
    CHECK(!findSceneOp("sensor_spec")->edit(g, far, answer, error) && error.find("bits") != std::string::npos, "a number out of its field's range: %s", error.c_str());
    Value put = Value::map();
    put.set("target", 1), put.set("kind", "sonar"), put.set("face", "+x"), put.set("model", sensorCatalog().models(SensorKind::Sonar).front()->name);
    CHECK(findSceneOp("assembly_sensor")->edit(g, put, answer, error) && g.sensors.back().model == sensorCatalog().models(SensorKind::Sonar).front()->name,
          "assembly_sensor by a model's name: %s", error.c_str());
}

// A joint makes geometry bodies: the base of a new mechanism fixed (a pendulum's beam), a part added to one free (a wheel
// on a car's hub: fixed, the car would hang on it); shocks made one by one get names of their own.
void testAssemblyJointFixesOnlyANewBase() {
    SceneGraph g;
    std::string error;
    const auto run = [&g, &error](const char* op, const Value& a) { return opAnswer(g, op, a, error); };
    const auto shape = [&](Real x, Real y, Real z, Real side, const char* role) {
        Value s = Value::map();
        s.set("shape", "box"), s.set("position", vec3(x, y, z)), s.set("size", vec3(side, side, side));
        if (role) s.set("role", role);
        return uint32_t(run("scene_add", s)["id"].integer());
    };
    const auto join = [&](uint32_t a, uint32_t b, const char* type) {
        Value j = Value::map();
        j.set("a", int(a)), j.set("b", int(b)), j.set("type", type);
        return uint32_t(run("assembly_joint", j)["id"].integer());
    };
    const uint32_t beam = shape(0, 1.5_r, 0, 0.1_r, nullptr), bob = shape(0, 1.4_r, 0, 0.1_r, nullptr);
    join(bob, beam, "hinge");
    CHECK(findEntity(g, beam)->rigid.fixed && !findEntity(g, bob)->rigid.fixed, "a new mechanism: its base (b) fixed, its link free");
    const uint32_t body = shape(0, 0.1_r, 0, 0.2_r, "rigid"), hubs[2] = {shape(0.05_r, 0.1_r, 0.15_r, 0.1_r, nullptr), shape(-0.05_r, 0.1_r, -0.15_r, 0.1_r, nullptr)};
    const uint32_t shocks[2] = {join(hubs[0], body, "shock"), join(hubs[1], body, "shock")};
    const uint32_t wheel = shape(0.05_r, 0.1_r, 0.25_r, 0.1_r, nullptr);
    join(hubs[0], wheel, "hinge");
    CHECK(findEntity(g, wheel)->rigid.enabled && !findEntity(g, wheel)->rigid.fixed, "a wheel added to a car's hub: a body, free");
    CHECK(findJoint(g, shocks[0])->name == "Амортизатор 1" && findJoint(g, shocks[1])->name == "Амортизатор 2", "shocks named apart: %s, %s",
          findJoint(g, shocks[0])->name.c_str(), findJoint(g, shocks[1])->name.c_str());
}

// assembly_connect: the touching pairs of the shapes given, each joined where they meet - what hangs on what: the part
// already in a mechanism holds (a wheel on its hub that rides a shock, not the hub on the wheel); a pair joined already is
// left, all of them joined is refused; a chain joins in order, its first part the fixed base.
void testAssemblyConnectTouchingAndChain() {
    SceneGraph g;
    std::string error;
    const auto run = [&g, &error](const char* op, const Value& a) { return opAnswer(g, op, a, error); };
    const auto box = [&](Real x, Real y, Real z, Real sx, Real sy, Real sz) {
        Value s = Value::map();
        s.set("shape", "box"), s.set("position", vec3(x, y, z)), s.set("size", vec3(sx, sy, sz));
        return run("scene_add", s)["id"].integer();
    };
    const auto connect = [&](std::initializer_list<int64_t> list, const char* type, const char* pattern) {
        Value a = Value::map(), ids = Value::list();
        for (int64_t id : list) ids.push(id);
        a.set("ids", ids);
        if (type) a.set("type", type);
        if (pattern) a.set("pattern", pattern);
        error.clear();
        return run("assembly_connect", a)["joints"];
    };
    const int64_t body = box(0, 0.3_r, 0, 1, 0.1_r, 0.5_r), hub = box(0.35_r, 0.2_r, 0.22_r, 0.06_r, 0.1_r, 0.06_r);
    const int64_t wheel = box(0.35_r, 0.15_r, 0.28_r, 0.3_r, 0.3_r, 0.06_r), far = box(2, 0.15_r, 0, 0.1_r, 0.1_r, 0.1_r);
    CHECK(connect({hub, body, far}, "shock", nullptr).size() == 1, "the hub touches the chassis, the far box nothing: one shock (%s)", error.c_str());
    const Value axle = connect({wheel, hub}, nullptr, nullptr);
    const JointObject* j = axle.size() == 1 ? findJoint(g, uint32_t(axle.at(0).integer())) : nullptr;
    CHECK(j && j->a == uint32_t(wheel) && j->b == uint32_t(hub), "the wheel hangs on the hub that rides the shock, though it is the bigger");
    CHECK(connect({wheel, hub}, nullptr, nullptr).size() == 0 && error == "the shapes are joined already", "joined already: refused (%s)", error.c_str());
    CHECK(connect({far, body}, nullptr, nullptr).size() == 0 && error.find("touch") != std::string::npos, "nothing touches: refused (%s)", error.c_str());
    const int64_t links[3] = {box(-2, 0.5_r, 0, 0.1_r, 0.2_r, 0.1_r), box(-2, 0.75_r, 0, 0.1_r, 0.2_r, 0.1_r), box(-2, 1, 0, 0.1_r, 0.2_r, 0.1_r)};
    const Value chain = connect({links[0], links[1], links[2]}, nullptr, "chain");
    CHECK(chain.size() == 2 && findJoint(g, uint32_t(chain.at(1).integer()))->b == uint32_t(links[1]), "a chain: each on the one before, apart or not");
    CHECK(findEntity(g, uint32_t(links[0]))->rigid.fixed && !findEntity(g, uint32_t(links[2]))->rigid.fixed, "the chain's first part its fixed base");
}

// The axes a joint takes with none given (jointAxes): the place from the geometry, the order from the mechanism - a hub slides
// along the weight, a wheel turns on its own axis, the knuckle between them about the upright (never coaxial with the wheel's
// hinge), a shoulder on its turntable across it; the answer lists all three, the one taken first.
void testAssemblyJointAxesByTheMechanism() {
    SceneGraph g;
    std::string error;
    const auto run = [&g, &error](const char* op, const Value& a) { return opAnswer(g, op, a, error); };
    const auto add = [&](const char* shape, Real x, Real y, Real z, Real sx, Real sy, Real sz, Real turnX = 0) {
        Value s = Value::map();
        s.set("shape", shape), s.set("position", vec3(x, y, z)), s.set("size", vec3(sx, sy, sz)), s.set("rotation", vec3(turnX, 0, 0));
        return run("scene_add", s)["id"].integer();
    };
    const auto join = [&](int64_t a, int64_t b, const char* type) {
        Value j = Value::map();
        j.set("a", a), j.set("b", b), j.set("type", type);
        return run("assembly_joint", j);
    };
    const auto along = [](const Value& axis, int d) { return axis.size() == 3 && std::fabs(axis.at(size_t(d)).number()) > 0.99; };
    const int64_t body = add("box", 0, 0.3_r, 0, 1, 0.1_r, 0.5_r), hub = add("box", 0.35_r, 0.3_r, 0.28_r, 0.06_r, 0.06_r, 0.06_r);
    const int64_t knuckle = add("box", 0.35_r, 0.3_r, 0.33_r, 0.04_r, 0.04_r, 0.04_r);
    const int64_t wheel = add("cylinder", 0.35_r, 0.3_r, 0.38_r, 0.2_r, 0.06_r, 0.2_r, 90);
    const Value shock = join(hub, body, "slider");
    CHECK(along(shock["axis"], 1) && shock["axes"].size() == 3, "the hub on the chassis' side slides along the weight, of three axes (%s)", error.c_str());
    CHECK(along(join(wheel, knuckle, "hinge")["axis"], 2), "the wheel turns on its own axis");
    const Value steer = join(knuckle, hub, "hinge");
    CHECK(along(steer["axis"], 1) && along(steer["axes"].at(2), 2), "the knuckle beside the wheel turns about the upright, the wheel's axis last");
    const int64_t base = add("box", -2, 0.05_r, 0, 0.3_r, 0.1_r, 0.3_r), turntable = add("box", -2, 0.15_r, 0, 0.2_r, 0.1_r, 0.2_r);
    const int64_t arm = add("box", -2, 0.4_r, 0, 0.06_r, 0.4_r, 0.06_r);
    CHECK(along(join(turntable, base, "hinge")["axis"], 1), "the turntable on its base about the upright");
    CHECK(along(join(arm, turntable, "hinge")["axis"], 2), "the shoulder on the turntable across it: about z, not the turntable's own axis");
}
