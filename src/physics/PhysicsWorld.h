#pragma once
// The boundary to the physics engine: everything a robot asks of rigid-body physics, in the core's own
// types - bodies made of convex shapes with a given or computed mass, the joints every engine has, a
// velocity motor, forces, rays and contacts. The rest of the core and the editor see only this. Each engine is a
// plugin (plugins/physics/<engine>, the only place that includes it) and a row of the table plugins/physics/Engines.cpp;
// a scene names its engine in its physics line, a scene that names none runs on the first. The tests
// (tests/PhysicsTests.cpp) run on every engine of the table and say whether it holds (docs/contracts/physics.md). What a
// robot does beyond it - a servo's spring, a DC motor's torque, an encoder's count - is the robot's own code (src/sim),
// the same over any engine.
//
// Bodies and joints are handles: small integers, stable while the object lives, never reused within a
// world. Poses are the body's frame (its origin, not its centre of mass); forces and torques apply
// over the next step.
#include "math/Math.h"
#include "scene/PhysicsSettings.h"
#include "scene/JointModel.h"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ke {

// A convex part of a body, in the body's frame. Capsule: two half-spheres of `radius` at +-halfHeight
// along the shape's y and the cylinder between; Hull: the convex hull of the points (the engine may
// thin them to its own limit of vertices).
struct ShapeDesc {
    enum class Kind { Box, Sphere, Capsule, Hull, Mesh }; // a mesh: triangles, hollows kept - on a static body only
    Kind kind = Kind::Box;
    Vector3 halfExtents{0.5_r};
    Real radius = 0.5_r, halfHeight = 0;
    std::vector<Vector3> points;                       // a hull's points; a mesh's vertices, the body's frame
    std::vector<std::array<uint32_t, 3>> triangles;    // a mesh's, counter-clockwise seen from outside
    Vector3 position{0.0_r};
    Quaternion rotation;
    Real friction = 0.5_r, restitution = 0;
    bool trigger = false; // a zone: it touches nothing; triggered() tells the bodies whose shapes are inside it
    bool cylinder = false; // Hull from a Y cylinder: radius and halfHeight retain the analytic source for native solvers
};

// How far a shape reaches from its own centre, m: half its size, at the most.
inline Real shapeHalfSize(const ShapeDesc& s) {
    switch (s.kind) {
    case ShapeDesc::Kind::Box: return maxComp(s.halfExtents);
    case ShapeDesc::Kind::Sphere: return s.radius;
    case ShapeDesc::Kind::Capsule: return s.radius + s.halfHeight;
    default: {
        Real most = 0;
        for (const Vector3& p : s.points) most = std::max({most, std::fabs(p.x), std::fabs(p.y), std::fabs(p.z)});
        return most;
    }
    }
}

// A body: static (the floor, a table), kinematic (moved by hand) or dynamic. Its mass is the shapes'
// volume times `density`, or given, each part by itself: the mass (without a given inertia the shapes' own is
// scaled with it), the centre of mass in the body's frame, the inertia tensor about it in the body's axes.
struct BodyDesc {
    enum class Type { Static, Kinematic, Dynamic };
    Type type = Type::Dynamic;
    Vector3 position{0.0_r};
    Quaternion rotation;
    Vector3 velocity{0.0_r}, angularVelocity{0.0_r}; // of the centre of mass; world
    Real density = 1000;                              // kg/m^3
    bool massGiven = false, centreGiven = false, inertiaGiven = false;
    Real mass = 0;                                    // kg
    Vector3 centre{0.0_r};                            // the centre of mass, the body's frame
    Matrix3x3 inertia = Matrix3x3::identity();        // about the centre of mass, the body's axes, kg m^2
    Real linearDamping = 0, angularDamping = 0;       // 1/s
    Real gravityScale = 1;                            // how much of the world's gravity takes it: 0 - it floats
    // Who it does not touch, by marks (bits): bodies a and b have no contact when a.ignores has a bit of b.marks, or
    // b.ignores a bit of a.marks. Both zero: it touches everything, as before.
    uint64_t marks = 0, ignores = 0;
    bool contacts = true;                             // false: shapes supply inertia only, invisible to contacts, zones and rays
    int group = 0;                                    // > 0: the bodies of one group never touch each other (one robot's links)
};

// What a picture of the world needs of a body - where it is, whether it sleeps and moves - and no more: an engine may answer it
// far cheaper than a whole BodyState (a snapshot of a hundred thousand bodies reads one a frame).
struct BodyPose {
    Vector3 position{0.0_r};      // the body's frame
    Quaternion rotation;
    bool awake = true, movable = false; // movable: dynamic (it has a mass)
};

struct BodyState {
    Vector3 position{0.0_r};      // the body's frame
    Quaternion rotation;
    Vector3 centre{0.0_r};        // the centre of mass, world
    Vector3 velocity{0.0_r}, angularVelocity{0.0_r}; // of the centre of mass; world
    Real mass = 0;                // 0: static or kinematic
    Matrix3x3 inertia = Matrix3x3::zero(); // about the centre of mass, world axes [kg m^2]; zero: static or kinematic
    bool awake = true;
};

// A joint between body a and body b (-1: the world), by its frames on them - their origins and turns
// in each body's frame (the world's for -1), as JointModel.h has them: the coordinates are frame a
// relative to frame b. Hinge: a turn about the frames' x; Slider: a travel along x; Ball: three turns;
// Fixed: none; Distance: all six free, frame a's origin at most `upper` [m] from frame b's when limited (a rope, slack
// nearer), else nothing holds it (a spring is our code's force). Limits: Hinge [rad], Slider [m]; Ball: a cone of `upper`
// radians about x. A velocity
// motor the engine holds on a Hinge or a Slider: `motorSpeed` with at most `maxMotorForce` (N m or N).
struct JointDesc {
    JointType type = JointType::Hinge;
    int a = -1, b = -1;
    Vector3 anchorA{0.0_r}, anchorB{0.0_r};
    Quaternion frameA, frameB;
    bool limited = false;        // Generic: a stop on any of its axes, including a secondary one
    Real lower = 0, upper = 0;
    bool motor = false;
    Real motorSpeed = 0, maxMotorForce = 0;
    bool collide = false;         // the two bodies collide with each other
    uint8_t free = 0;             // Generic: its free freedoms, bit d for JointDof d (tx ty tz rx ry rz) along the frames' axes
};

// The mouse's hand: a soft spring of `hertz` and `dampingRatio` from `point` (world, on
// dynamic body `body`) to a target that starts there, solved together with the contacts, pulling with at most
// `maxForce` N; the body's turn is braked with at most `maxTorque` N m. It is a joint: moveHand leads its
// target, removeJoint lets go, reaction() is its pull on the body.
struct HandDesc {
    int body = -1;
    Vector3 point{0.0_r};
    Real hertz = 7.5_r, dampingRatio = 1, maxForce = 0, maxTorque = 0;
};

struct BodyHit {
    int body = -1;
    Real distance = 0;
    Vector3 point{0.0_r}, normal{0.0_r};
};

// A force sampled at the end of a step cannot recover an impact earlier in that step.
struct ContactPoint {
    int a = -1, b = -1;
    Vector3 point{0.0_r}, normal{0.0_r};
    Real depth = 0, normalImpulse = 0;
    bool impulseKnown = true; // integral over the whole step, N s
    std::optional<Real> endNormalForce = std::nullopt; // N, including a measured zero

    std::optional<Real> normalForce(Real dt) const {
        if (endNormalForce) return endNormalForce;
        if (impulseKnown && dt > 0) return normalImpulse / dt;
        return std::nullopt;
    }
};

class PhysicsWorld {
public:
    virtual ~PhysicsWorld() = default;
    virtual std::string engine() const = 0; // "Box3D 0.2.0"
    virtual int workerCount() const { return 0; } // CPU pool size including the caller, 0 if not reported

    // A body of convex shapes (none: a body of no collision). -1 and `error` when it cannot be made.
    virtual int addBody(const BodyDesc& body, const std::vector<ShapeDesc>& shapes, std::string& error) = 0;
    virtual void removeBody(int body) = 0; // its joints go with it
    virtual bool alive(int body) const = 0;
    virtual BodyState state(int body) const = 0;
    virtual BodyPose pose(int body) const { // the engine may override with a cheaper read
        const BodyState s = state(body);
        return {s.position, s.rotation, s.awake, s.mass > 0};
    }
    virtual void setVelocity(int body, const Vector3& velocity, const Vector3& angularVelocity) = 0;
    virtual void setPose(int body, const Vector3& position, const Quaternion& rotation) = 0;
    virtual void wake(int body) = 0;
    // A dynamic body lighter or heavier on its way - a rocket's propellant burnt: its inertia scaled with the mass, its
    // centre of mass and its velocity kept (what leaves takes its own momentum: the thrust is a force of its own).
    virtual void setMass(int body, Real mass) = 0;
    virtual void applyForce(int body, const Vector3& force, const Vector3& point) = 0; // world, at a world point
    virtual void applyTorque(int body, const Vector3& torque) = 0;
    virtual void applyImpulse(int body, const Vector3& impulse, const Vector3& point) = 0;
    virtual void applyAngularImpulse(int body, const Vector3& impulse) = 0; // world, N m s: at once
    // A kinematic body led to this pose (its frame) over the next dt seconds: the engine gives it the velocities that
    // take it there, so it pushes what it meets (an animated conveyor, a door, an obstacle).
    virtual void moveKinematic(int body, const Vector3& position, const Quaternion& rotation, Real dt) = 0;

    virtual int addJoint(const JointDesc& joint, std::string& error) = 0;
    virtual void removeJoint(int joint) = 0;
    virtual bool jointAlive(int joint) const = 0;
    virtual void setMotor(int joint, bool on, Real speed, Real maxForce) = 0;
    virtual Real motorForce(int joint) const = 0; // what the motor put out over the last step, N m or N
    // What the joint passes to body a over the last step, world, at frame a's origin: N and N m.
    virtual void reaction(int joint, Vector3& force, Vector3& torque) const = 0;
    // A sensor must distinguish an unavailable reaction from a measured zero. Override when the
    // engine can omit the last step's load on a live joint. Existing adapters report every live joint.
    virtual bool tryReaction(int joint, Vector3& force, Vector3& torque) const {
        if (!jointAlive(joint)) {
            force = torque = Vector3(0.0_r);
            return false;
        }
        reaction(joint, force, torque);
        return true;
    }
    virtual int addHand(const HandDesc& hand, std::string& error) = 0;
    virtual void moveHand(int joint, const Vector3& target, Real dt) = 0; // the target walks there over the next dt seconds

    // The nearest body a ray from `from` to `to` meets, but `ignore` and the bodies it does not touch (a collider's
    // ignores: a sensor sees what its body would bump into - a car not the other cars); false: none.
    virtual bool castRay(const Vector3& from, const Vector3& to, BodyHit& hit, int ignore = -1) const = 0;
    virtual std::vector<ContactPoint> contacts() const = 0;
    // The zones after the last step: (the body of a trigger shape, a body with a shape inside it), each pair once.
    virtual std::vector<std::pair<int, int>> triggered() const = 0;
    virtual std::vector<ContactPoint> contactsOf(int body) const = 0; // one body's, at the cost of its own contacts only

    virtual void setGravity(const Vector3& gravity) = 0;
    // One step of dt seconds in `substeps` substeps (the settings' when 0).
    virtual void step(Real dt, int substeps = 0) = 0;
};

// A world of the engine the settings name (physicsEngines(); empty - the first). `threads`: how many threads step it -
// 0 the machine's (physicsThreads). The bits of a world do not depend on them: an engine that ran otherwise on another
// machine could not be reproduced there (docs/constitution.md, article 3; tested on every engine).
std::unique_ptr<PhysicsWorld> makePhysicsWorld(const PhysicsSettings& settings, const Vector3& gravity, int threads = 0);
// The machine's: KE_PHYSICS_THREADS when set, else one a physical core - half the hardware threads, as hyper-threads
// add little to a solver - at most 8.
int physicsThreads();

} // namespace ke
