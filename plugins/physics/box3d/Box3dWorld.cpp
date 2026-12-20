// The physics plugin on Box3D (extern/box3d) for the contract src/physics/PhysicsWorld.h
// (docs/contracts/physics.md) - the only file of the repository that includes Box3D. Box3D's conventions
// met here: its revolute joint turns about its frames' z and its spherical cone opens about frame A's z,
// where ours turn about x (a quarter turn about y in between);
// its joint's body A is our b, the one the coordinates are measured from, and its body B our a, so the
// angles keep their sign and the joint's force on B is the force on our a. A static body of no shapes
// stands for the world in a joint to it. The mouse's hand is a motor joint from a kinematic body, as Box3D's
// samples hold a body.

#include "spatial/HullPoints.h"
#include "physics/PhysicsWorld.h"

#include <cstdio>
#include <box3d/box3d.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <stdexcept>

namespace ke {

namespace {

b3Vec3 b3v(const Vector3& v) { return {float(v.x), float(v.y), float(v.z)}; }
Vector3 kev(b3Vec3 v) { return {Real(v.x), Real(v.y), Real(v.z)}; }
b3Quat b3q(const Quaternion& q) { return {{float(q.x), float(q.y), float(q.z)}, float(q.w)}; }
Quaternion keq(b3Quat q) { return {Real(q.s), Real(q.v.x), Real(q.v.y), Real(q.v.z)}; }
b3Transform b3t(const Vector3& p, const Quaternion& q) { return {b3v(p), b3q(q)}; }

// Box3D builds a hull of at most B3_MAX_HULL_VERTICES vertices (and bounded faces and edges): the points as given
// when they make one, else their extremes along fewer and fewer directions (HullPoints.h) until the hull fits.
b3HullData* boundedHull(const std::vector<Vector3>& all) {
    const auto make = [](const std::vector<Vector3>& points) -> b3HullData* {
        std::vector<b3Vec3> v;
        for (const Vector3& p : points) v.push_back(b3v(p));
        return v.size() >= 4 ? b3CreateHull(v.data(), int(v.size()), B3_MAX_HULL_VERTICES) : nullptr;
    };
    if (all.size() <= 256)
        if (b3HullData* hull = make(all)) return hull;
    for (int n : {kHullDirections, 80, 48, 26})
        if (int(all.size()) > n)
            if (b3HullData* hull = make(extremePoints(all, n))) return hull;
    return nullptr;
}

// Our frames turn about x, Box3D's about z: the frame turned so that its z lies along our x.
const Quaternion kZonX = Quaternion::fromAxisAngle({0, 1, 0}, 0.5_r * kPi);
const Real kMostAngle = 0.99_r * kPi; // Box3D's limit on a revolute's or a twist's angle

void* handle(int index) { return reinterpret_cast<void*>(intptr_t(index) + 1); }
int indexOf(void* user) { return int(reinterpret_cast<intptr_t>(user)) - 1; }

struct RayContext {
    int ignore = -1;
    const std::vector<uint64_t>* marks = nullptr; // the bodies' marks and ignores (by index): a ray from `ignore` passes
    const std::vector<uint64_t>* ignores = nullptr; // through what that body does not touch
    b3ShapeId shape = b3_nullShapeId;
    b3Vec3 point{}, normal{};
    float fraction = 1;
};

float closestNotIgnored(b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, uint64_t, int, int, void* context) {
    auto* c = static_cast<RayContext*>(context);
    const int body = indexOf(b3Body_GetUserData(b3Shape_GetBody(shape)));
    if (c->ignore >= 0 && body == c->ignore) return -1; // skip this shape
    if (c->ignore >= 0 && body >= 0 && c->marks && size_t(std::max(body, c->ignore)) < c->marks->size()) {
        const size_t a = size_t(c->ignore), b = size_t(body);
        if (((*c->ignores)[a] & (*c->marks)[b]) || ((*c->ignores)[b] & (*c->marks)[a])) return -1; // a body it does not touch
    }
    c->shape = shape, c->point = point, c->normal = normal, c->fraction = fraction;
    return fraction; // clip the ray here: only nearer hits follow
}

// Box3D prints its log and failed asserts to stdout by default; kinetica-core's stdout is the wire.
void logToStderr(const char* message) { std::fprintf(stderr, "Box3D: %s\n", message); }
int assertToStderr(const char* condition, const char* fileName, int lineNumber) {
    std::fprintf(stderr, "BOX3D ASSERTION: %s, %s, line %d\n", condition, fileName, lineNumber);
    return 1;
}

// Box3D scans a process-wide slot table on create. Only allocation/release needs this lock.
std::mutex worldSlots;
int liveWorlds = 0;

class Box3dWorld final : public PhysicsWorld {
public:
    Box3dWorld(const PhysicsSettings& s, const Vector3& gravity, int threads) : settings_(s) {
        static const bool diverted = (b3SetLogFcn(logToStderr), b3SetAssertFcn(assertToStderr), true);
        (void)diverted;
        b3WorldDef def = b3DefaultWorldDef();
        def.gravity = b3v(gravity);
        def.contactHertz = float(s.contactHertz);
        def.contactDampingRatio = float(s.contactDamping);
        def.enableSleep = s.sleeping;
        def.enableContinuous = s.continuous;
        def.maximumLinearSpeed = 10000; // m/s: past orbit (7.8 km/s) - its own 400 m/s would cap a rocket
        def.workerCount = uint32_t(std::max(threads, 1)); // Box3D's own scheduler; the same bits on any count (tested)
        {
            std::lock_guard<std::mutex> lock(worldSlots);
            if (liveWorlds >= B3_MAX_WORLDS) throw std::runtime_error("Box3D: world limit reached");
            world_ = b3CreateWorld(&def);
            if (!world_.index1) throw std::runtime_error("Box3D: cannot allocate world");
            ++liveWorlds;
        }
        b3World_SetCustomFilterCallback(world_, &Box3dWorld::mayTouch, this);
        b3BodyDef ground = b3DefaultBodyDef();
        ground_ = b3CreateBody(world_, &ground);
    }
    ~Box3dWorld() override {
        std::lock_guard<std::mutex> lock(worldSlots);
        b3DestroyWorld(world_);
        --liveWorlds;
        for (b3MeshData* m : meshes_) b3DestroyMesh(m); // a mesh shape reads its data as long as it lives
    }

    std::string engine() const override {
        const b3Version v = b3GetVersion();
        return "Box3D " + std::to_string(v.major) + "." + std::to_string(v.minor) + "." + std::to_string(v.revision);
    }

    int addBody(const BodyDesc& body, const std::vector<ShapeDesc>& shapes, std::string& error) override {
        const int index = int(bodies_.size());
        b3BodyDef d = b3DefaultBodyDef();
        d.type = body.type == BodyDesc::Type::Static ? b3_staticBody : body.type == BodyDesc::Type::Kinematic ? b3_kinematicBody : b3_dynamicBody;
        d.position = b3v(body.position);
        d.rotation = b3q(body.rotation.normalized());
        d.linearVelocity = b3v(body.velocity);
        d.angularVelocity = b3v(body.angularVelocity);
        d.linearDamping = float(body.linearDamping);
        d.angularDamping = float(body.angularDamping);
        d.gravityScale = float(body.gravityScale);
        d.userData = handle(index);
        const b3BodyId id = b3CreateBody(world_, &d);
        const size_t zones = triggers_.size();
        for (const ShapeDesc& s : shapes)
            if (!addShape(id, index, body, s, error)) {
                b3DestroyBody(id);
                triggers_.resize(zones);
                return -1;
            }
        if ((body.massGiven || body.centreGiven || body.inertiaGiven) && body.type == BodyDesc::Type::Dynamic) {
            if (body.massGiven && !(body.mass > 0)) return b3DestroyBody(id), error = "the mass is not positive", -1;
            b3MassData m = b3Body_GetMassData(id); // the shapes' own at the density: what is not given stays theirs
            if (body.massGiven) {
                const float scale = m.mass > 0 ? float(body.mass) / m.mass : 1.0f; // the same shape, heavier or lighter
                if (!body.inertiaGiven) m.inertia = {b3MulSV(scale, m.inertia.cx), b3MulSV(scale, m.inertia.cy), b3MulSV(scale, m.inertia.cz)};
                m.mass = float(body.mass);
            }
            if (body.centreGiven) m.center = b3v(body.centre);
            if (body.inertiaGiven) m.inertia = {b3v(body.inertia.col(0)), b3v(body.inertia.col(1)), b3v(body.inertia.col(2))};
            b3Body_SetMassData(id, m);
        }
        bodies_.push_back(id);
        marks_.push_back(body.marks), ignores_.push_back(body.ignores);
        return index;
    }

    void removeBody(int body) override {
        if (!alive(body)) return;
        b3DestroyBody(bodies_[size_t(body)]);
        bodies_[size_t(body)] = b3_nullBodyId;
        dropHands();
    }
    bool alive(int body) const override {
        return body >= 0 && size_t(body) < bodies_.size() && b3Body_IsValid(bodies_[size_t(body)]);
    }

    BodyState state(int body) const override {
        BodyState s;
        if (!alive(body)) return s;
        const b3BodyId id = bodies_[size_t(body)];
        s.position = kev(b3Body_GetPosition(id));
        s.rotation = keq(b3Body_GetRotation(id));
        s.centre = kev(b3Body_GetWorldCenter(id));
        s.velocity = kev(b3Body_GetLinearVelocity(id));
        s.angularVelocity = kev(b3Body_GetAngularVelocity(id));
        s.mass = b3Body_GetType(id) == b3_dynamicBody ? Real(b3Body_GetMass(id)) : 0;
        if (s.mass > 0) { // the engine keeps it about the centre in the body's axes: turned into the world's
            const b3Matrix3 I = b3Body_GetLocalRotationalInertia(id);
            const b3Vec3 col[3] = {I.cx, I.cy, I.cz};
            Matrix3x3 local = Matrix3x3::zero();
            for (int c = 0; c < 3; ++c) local.m[0][c] = Real(col[c].x), local.m[1][c] = Real(col[c].y), local.m[2][c] = Real(col[c].z);
            const Matrix3x3 R = s.rotation.toMatrix3x3();
            s.inertia = R * local * R.transposed();
        }
        s.awake = b3Body_IsAwake(id);
        return s;
    }

    BodyPose pose(int body) const override { // the picture's need alone: no velocity, mass or inertia matrix
        BodyPose p;
        if (!alive(body)) return p;
        const b3BodyId id = bodies_[size_t(body)];
        p.position = kev(b3Body_GetPosition(id)), p.rotation = keq(b3Body_GetRotation(id));
        p.awake = b3Body_IsAwake(id), p.movable = b3Body_GetType(id) == b3_dynamicBody;
        return p;
    }

    void setVelocity(int body, const Vector3& v, const Vector3& w) override {
        if (!alive(body)) return;
        b3Body_SetLinearVelocity(bodies_[size_t(body)], b3v(v));
        b3Body_SetAngularVelocity(bodies_[size_t(body)], b3v(w));
    }
    void setPose(int body, const Vector3& p, const Quaternion& q) override {
        if (alive(body)) b3Body_SetTransform(bodies_[size_t(body)], b3v(p), b3q(q.normalized()));
    }
    void wake(int body) override {
        if (alive(body)) b3Body_SetAwake(bodies_[size_t(body)], true);
    }
    void setMass(int body, Real mass) override {
        if (!alive(body) || !(mass > 0) || b3Body_GetType(bodies_[size_t(body)]) != b3_dynamicBody) return;
        b3MassData m = b3Body_GetMassData(bodies_[size_t(body)]);
        if (!(m.mass > 0)) return;
        const float k = float(mass) / m.mass;
        m.mass = float(mass);
        m.inertia.cx = b3MulSV(k, m.inertia.cx), m.inertia.cy = b3MulSV(k, m.inertia.cy), m.inertia.cz = b3MulSV(k, m.inertia.cz);
        b3Body_SetMassData(bodies_[size_t(body)], m);
    }
    void applyForce(int body, const Vector3& f, const Vector3& p) override {
        if (alive(body)) b3Body_ApplyForce(bodies_[size_t(body)], b3v(f), b3v(p), true);
    }
    void applyTorque(int body, const Vector3& t) override {
        if (alive(body)) b3Body_ApplyTorque(bodies_[size_t(body)], b3v(t), true);
    }
    void applyImpulse(int body, const Vector3& j, const Vector3& p) override {
        if (alive(body)) b3Body_ApplyLinearImpulse(bodies_[size_t(body)], b3v(j), b3v(p), true);
    }
    void applyAngularImpulse(int body, const Vector3& j) override {
        if (alive(body)) b3Body_ApplyAngularImpulse(bodies_[size_t(body)], b3v(j), true);
    }

    int addJoint(const JointDesc& j, std::string& error) override {
        if (!alive(j.a)) return error = "the joint's link a has no body", -1;
        if (j.b >= 0 && !alive(j.b)) return error = "the joint's link b has no body", -1;
        if (j.a == j.b) return error = "the joint holds a body to itself", -1;
        const b3BodyId A = j.b >= 0 ? bodies_[size_t(j.b)] : ground_, B = bodies_[size_t(j.a)];
        const bool turned = j.type == JointType::Hinge || j.type == JointType::Ball || j.type == JointType::Generic; // our x: Box3D's z
        auto fill = [&](b3JointDef& b) {
            b.bodyIdA = A, b.bodyIdB = B;
            b.localFrameA = b3t(j.anchorB, turned ? j.frameB * kZonX : j.frameB);
            b.localFrameB = b3t(j.anchorA, turned ? j.frameA * kZonX : j.frameA);
            b.constraintHertz = float(settings_.jointHertz);
            b.constraintDampingRatio = float(settings_.jointDamping);
            b.collideConnected = j.collide;
            b.userData = handle(int(joints_.size()));
        };
        b3JointId id = b3_nullJointId;
        switch (j.type) {
        case JointType::Hinge: {
            b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
            fill(d.base);
            d.enableLimit = j.limited;
            d.lowerAngle = float(std::clamp(j.lower, -kMostAngle, kMostAngle));
            d.upperAngle = float(std::clamp(j.upper, -kMostAngle, kMostAngle));
            d.enableMotor = j.motor, d.motorSpeed = float(j.motorSpeed), d.maxMotorTorque = float(j.maxMotorForce);
            id = b3CreateRevoluteJoint(world_, &d);
            break;
        }
        case JointType::Slider: {
            b3PrismaticJointDef d = b3DefaultPrismaticJointDef();
            fill(d.base);
            d.enableLimit = j.limited, d.lowerTranslation = float(j.lower), d.upperTranslation = float(j.upper);
            d.enableMotor = j.motor, d.motorSpeed = float(j.motorSpeed), d.maxMotorForce = float(j.maxMotorForce);
            id = b3CreatePrismaticJoint(world_, &d);
            break;
        }
        case JointType::Ball: {
            b3SphericalJointDef d = b3DefaultSphericalJointDef();
            fill(d.base);
            d.enableConeLimit = j.limited, d.coneAngle = float(std::clamp(j.upper, 0.0_r, kPi));
            id = b3CreateSphericalJoint(world_, &d);
            break;
        }
        case JointType::Fixed: {
            b3WeldJointDef d = b3DefaultWeldJointDef();
            fill(d.base);
            id = b3CreateWeldJoint(world_, &d);
            break;
        }
        case JointType::Distance: { // soft (no spring of its own: hertz 0): only the limit holds - a rope's length
            b3DistanceJointDef d = b3DefaultDistanceJointDef();
            fill(d.base);
            d.enableSpring = true, d.hertz = 0, d.dampingRatio = 0;
            d.enableLimit = j.limited, d.minLength = 0, d.maxLength = j.limited ? float(j.upper) : B3_HUGE;
            d.length = j.limited ? float(j.upper) : 1.0f;
            id = b3CreateDistanceJoint(world_, &d);
            break;
        }
        case JointType::Generic: { // the mixes Box3D holds: a universal - a ball that does not twist -, a cylinder's and a planar's by locks
            constexpr uint8_t tx = 1 << DofTx, ty = 1 << DofTy, tz = 1 << DofTz, rx = 1 << DofRx, ry = 1 << DofRy, rz = 1 << DofRz;
            if (j.free == (ry | rz)) {
                b3SphericalJointDef d = b3DefaultSphericalJointDef();
                fill(d.base);
                d.enableTwistLimit = true, d.lowerTwistAngle = d.upperTwistAngle = 0;
                id = b3CreateSphericalJoint(world_, &d);
            } else if (j.free == (tx | rx) || j.free == (ty | tz | rx)) { // turned about Box3D's z; along it (ours x) or in its plane
                b3MotionLockJointDef d = b3DefaultMotionLockJointDef();
                fill(d.base);
                const bool along = j.free == (tx | rx);
                d.lockLinearX = d.lockLinearY = along, d.lockLinearZ = !along, d.lockAngularXY = true;
                id = b3CreateMotionLockJoint(world_, &d);
            } else
                return error = "Box3D has no joint with this mix of free turns and travels", -1;
            break;
        }
        default: return error = "Box3D has no joint with this mix of free turns and travels", -1;
        }
        joints_.push_back({id, j.type});
        return int(joints_.size()) - 1;
    }

    void removeJoint(int joint) override {
        if (!jointAlive(joint)) return;
        const Joint& j = joints_[size_t(joint)];
        if (B3_IS_NON_NULL(j.hand) && b3Body_IsValid(j.held)) b3Body_EnableSleep(j.held, true);
        b3DestroyJoint(j.id, true);
        joints_[size_t(joint)].id = b3_nullJointId;
        dropHands();
    }

    // As Box3D's samples hold a body: a kinematic body of no shapes at the target, moved there over each step,
    // and a motor joint's linear spring from it to the held point; its velocity motor at zero turn brakes the
    // body's spin, as a hand's friction. The held body may not sleep: held still, it would count its time to sleep,
    // and let go - woken only if asleep - it would fall asleep in the air at the next step.
    int addHand(const HandDesc& h, std::string& error) override {
        if (!alive(h.body) || b3Body_GetType(bodies_[size_t(h.body)]) != b3_dynamicBody) return error = "only a moving body can be held", -1;
        const b3BodyId held = bodies_[size_t(h.body)];
        b3BodyDef m = b3DefaultBodyDef();
        m.type = b3_kinematicBody;
        m.position = b3v(h.point);
        m.enableSleep = false;
        const b3BodyId mouse = b3CreateBody(world_, &m);
        b3MotorJointDef d = b3DefaultMotorJointDef();
        d.base.bodyIdA = mouse;
        d.base.bodyIdB = held;
        d.base.localFrameB.p = b3Body_GetLocalPoint(held, b3v(h.point));
        d.linearHertz = float(h.hertz);
        d.linearDampingRatio = float(h.dampingRatio);
        d.maxSpringForce = float(h.maxForce);
        d.maxVelocityTorque = float(h.maxTorque);
        joints_.push_back({b3CreateMotorJoint(world_, &d), JointType::Fixed, mouse, held});
        b3Body_EnableSleep(held, false);
        return int(joints_.size()) - 1;
    }
    void moveKinematic(int body, const Vector3& position, const Quaternion& rotation, Real dt) override {
        if (!alive(body) || !(dt > 0)) return;
        const b3BodyId id = bodies_[size_t(body)];
        if (b3Body_GetType(id) == b3_kinematicBody) b3Body_SetTargetTransform(id, {b3v(position), b3q(rotation)}, float(dt), true);
    }

    void moveHand(int joint, const Vector3& target, Real dt) override {
        if (!jointAlive(joint) || B3_IS_NULL(joints_[size_t(joint)].hand) || !(dt > 0)) return;
        b3Body_SetTargetTransform(joints_[size_t(joint)].hand, {b3v(target), b3Quat_identity}, float(dt), true);
    }
    bool jointAlive(int joint) const override {
        return joint >= 0 && size_t(joint) < joints_.size() && b3Joint_IsValid(joints_[size_t(joint)].id);
    }

    void setMotor(int joint, bool on, Real speed, Real maxForce) override {
        if (!jointAlive(joint)) return;
        const Joint& j = joints_[size_t(joint)];
        // A motor asked anew wakes its bodies (Box3D's setters do not): a car asleep on the floor drives off at the
        // first command. The same command each frame does not, or a robot holding still would never sleep.
        const bool asked = j.type == JointType::Hinge
            ? b3RevoluteJoint_IsMotorEnabled(j.id) != on || b3RevoluteJoint_GetMotorSpeed(j.id) != float(speed)
            : j.type == JointType::Slider && (b3PrismaticJoint_IsMotorEnabled(j.id) != on || b3PrismaticJoint_GetMotorSpeed(j.id) != float(speed));
        if (asked) b3Joint_WakeBodies(j.id);
        if (j.type == JointType::Hinge) {
            b3RevoluteJoint_EnableMotor(j.id, on);
            b3RevoluteJoint_SetMotorSpeed(j.id, float(speed));
            b3RevoluteJoint_SetMaxMotorTorque(j.id, float(maxForce));
        } else if (j.type == JointType::Slider) {
            b3PrismaticJoint_EnableMotor(j.id, on);
            b3PrismaticJoint_SetMotorSpeed(j.id, float(speed));
            b3PrismaticJoint_SetMaxMotorForce(j.id, float(maxForce));
        }
    }
    Real motorForce(int joint) const override {
        if (!jointAlive(joint)) return 0;
        const Joint& j = joints_[size_t(joint)];
        return j.type == JointType::Hinge ? Real(b3RevoluteJoint_GetMotorTorque(j.id))
             : j.type == JointType::Slider ? Real(b3PrismaticJoint_GetMotorForce(j.id)) : 0;
    }
    void reaction(int joint, Vector3& force, Vector3& torque) const override {
        force = torque = Vector3(0.0_r);
        if (!jointAlive(joint)) return;
        force = kev(b3Joint_GetConstraintForce(joints_[size_t(joint)].id));
        torque = kev(b3Joint_GetConstraintTorque(joints_[size_t(joint)].id));
    }

    bool castRay(const Vector3& from, const Vector3& to, BodyHit& hit, int ignore) const override {
        RayContext c;
        c.ignore = ignore, c.marks = &marks_, c.ignores = &ignores_;
        b3World_CastRay(world_, b3v(from), b3v(to - from), b3DefaultQueryFilter(), closestNotIgnored, &c);
        if (B3_IS_NULL(c.shape)) return false;
        hit.body = indexOf(b3Body_GetUserData(b3Shape_GetBody(c.shape)));
        hit.distance = Real(c.fraction) * length(to - from);
        hit.point = kev(c.point);
        hit.normal = kev(c.normal);
        return true;
    }

    std::vector<std::pair<int, int>> triggered() const override {
        std::vector<std::pair<int, int>> out;
        std::vector<b3ShapeId> inside;
        for (const auto& [body, shape] : triggers_) {
            if (!b3Shape_IsValid(shape)) continue; // its body was removed
            inside.resize(size_t(std::max(b3Shape_GetSensorCapacity(shape), 0)));
            const int n = inside.empty() ? 0 : b3Shape_GetSensorData(shape, inside.data(), int(inside.size()));
            for (int k = 0; k < n; ++k) {
                if (!b3Shape_IsValid(inside[size_t(k)])) continue;
                const std::pair<int, int> pair{body, indexOf(b3Shape_GetUserData(inside[size_t(k)]))};
                if (pair.second >= 0 && pair.second != body && std::find(out.begin(), out.end(), pair) == out.end()) out.push_back(pair);
            }
        }
        return out;
    }

    std::vector<ContactPoint> contacts() const override {
        std::vector<ContactPoint> out;
        std::vector<b3ContactData> data;
        for (size_t i = 0; i < bodies_.size(); ++i) bodyContacts(bodies_[i], false, data, out);
        return out;
    }

    std::vector<ContactPoint> contactsOf(int body) const override {
        std::vector<ContactPoint> out;
        std::vector<b3ContactData> data;
        if (body >= 0 && size_t(body) < bodies_.size()) bodyContacts(bodies_[size_t(body)], true, data, out);
        return out;
    }

    // The touching points of a body's contacts. Listing the world, a pair of two moving bodies comes from its body a
    // only; asked for one body, all of its own.
    void bodyContacts(b3BodyId id, bool all, std::vector<b3ContactData>& data, std::vector<ContactPoint>& out) const {
        if (!b3Body_IsValid(id) || (!all && b3Body_GetType(id) == b3_staticBody)) return;
        data.resize(size_t(b3Body_GetContactCapacity(id)));
        const int n = data.empty() ? 0 : b3Body_GetContactData(id, data.data(), int(data.size()));
        for (int k = 0; k < n; ++k) {
            const b3BodyId a = b3Shape_GetBody(data[size_t(k)].shapeIdA), b = b3Shape_GetBody(data[size_t(k)].shapeIdB);
            const bool mine = B3_ID_EQUALS(a, id);
            const b3BodyId other = mine ? b : a;
            if (!all && !mine && b3Body_GetType(other) != b3_staticBody) continue;
            const Vector3 centreA = kev(b3Body_GetWorldCenter(a));
            for (int m = 0; m < data[size_t(k)].manifoldCount; ++m) {
                const b3Manifold& manifold = data[size_t(k)].manifolds[m];
                for (int p = 0; p < manifold.pointCount; ++p) {
                    const b3ManifoldPoint& q = manifold.points[p];
                    if (q.separation > 0 && q.totalNormalImpulse <= 0) continue; // speculative, not touching
                    out.push_back({indexOf(b3Body_GetUserData(a)), indexOf(b3Body_GetUserData(b)), centreA + kev(q.anchorA),
                                   kev(manifold.normal), Real(-q.separation), Real(q.totalNormalImpulse)});
                }
            }
        }
    }

    void setGravity(const Vector3& g) override { b3World_SetGravity(world_, b3v(g)); }
    void step(Real dt, int substeps) override {
        b3World_Step(world_, float(dt), substeps > 0 ? substeps : settings_.substeps);
    }

private:
    bool addShape(b3BodyId id, int index, const BodyDesc& body, const ShapeDesc& s, std::string& error) {
        b3ShapeDef d = b3DefaultShapeDef();
        d.density = float(body.density);
        d.baseMaterial.friction = float(s.friction);
        d.baseMaterial.restitution = float(s.restitution);
        if (!body.contacts) d.filter.categoryBits = d.filter.maskBits = 0;
        d.filter.groupIndex = -body.group; // Box3D: a negative group never collides with itself
        d.userData = handle(index);        // the body's index, for mayTouch and triggered
        d.enableCustomFiltering = body.marks != 0 || body.ignores != 0; // asked about only the pairs that have a rule
        d.isSensor = s.trigger;
        d.enableSensorEvents = true; // a zone's own, and what may be inside one
        b3ShapeId shape = b3_nullShapeId;
        switch (s.kind) {
        case ShapeDesc::Kind::Box: {
            const b3BoxHull box = b3MakeTransformedBoxHull(float(s.halfExtents.x), float(s.halfExtents.y), float(s.halfExtents.z),
                                                           b3t(s.position, s.rotation));
            shape = b3CreateHullShape(id, &d, &box.base);
            break;
        }
        case ShapeDesc::Kind::Sphere: {
            const b3Sphere sphere{b3v(s.position), float(s.radius)};
            shape = b3CreateSphereShape(id, &d, &sphere);
            break;
        }
        case ShapeDesc::Kind::Capsule: {
            const Vector3 half = s.rotation.rotate(Vector3(0, s.halfHeight, 0));
            const b3Capsule capsule{b3v(s.position - half), b3v(s.position + half), float(s.radius)};
            shape = b3CreateCapsuleShape(id, &d, &capsule);
            break;
        }
        case ShapeDesc::Kind::Hull: {
            b3HullData* hull = boundedHull(s.points);
            if (!hull) return error = "the points make no solid hull", false;
            shape = b3CreateTransformedHullShape(id, &d, hull, b3t(s.position, s.rotation), b3Vec3{1, 1, 1});
            b3DestroyHull(hull);
            break;
        }
        case ShapeDesc::Kind::Mesh: { // the triangles as they are, hollows kept: a static body's (Box3D's mesh shape)
            if (b3Body_GetType(id) != b3_staticBody) return error = "a mesh collider is a static body's", false;
            std::vector<b3Vec3> vertices;
            for (const Vector3& p : s.points) vertices.push_back(b3v(s.position + s.rotation.rotate(p)));
            std::vector<int32_t> indices;
            for (const auto& t : s.triangles)
                for (uint32_t i : t) indices.push_back(int32_t(i));
            if (vertices.size() < 3 || indices.empty()) return error = "the mesh has no triangles", false;
            b3MeshDef m{};
            m.vertices = vertices.data(), m.indices = indices.data();
            m.vertexCount = int(vertices.size()), m.triangleCount = int(indices.size() / 3);
            m.weldVertices = true, m.weldTolerance = 0.001f; // a model's split vertices joined: its edges shared, no seams to snag on
            m.identifyEdges = true;
            b3MeshData* data = b3CreateMesh(&m, nullptr, 0);
            if (!data) return error = "the triangles make no mesh", false;
            meshes_.push_back(data);
            shape = b3CreateMeshShape(id, &d, data, b3Vec3{1, 1, 1});
            break;
        }
        }
        if (s.trigger) triggers_.push_back({index, shape});
        return true;
    }

    // Box3D asks before two shapes begin to touch, from its worker threads: read only, and only what no step changes.
    static bool mayTouch(b3ShapeId a, b3ShapeId b, void* context) {
        const Box3dWorld* w = static_cast<const Box3dWorld*>(context);
        const int i = indexOf(b3Shape_GetUserData(a)), j = indexOf(b3Shape_GetUserData(b));
        if (i < 0 || j < 0 || size_t(i) >= w->marks_.size() || size_t(j) >= w->marks_.size()) return true;
        return (w->ignores_[size_t(i)] & w->marks_[size_t(j)]) == 0 && (w->ignores_[size_t(j)] & w->marks_[size_t(i)]) == 0;
    }

    struct Joint {
        b3JointId id;
        JointType type;
        b3BodyId hand = b3_nullBodyId;    // a mouse's hand: the kinematic body that carries its target,
        b3BodyId held = b3_nullBodyId;    // and the body it holds
    };
    // A hand whose joint is gone (let go, or its body removed - Box3D takes the body's joints with it) takes its
    // kinematic body along.
    void dropHands() {
        for (Joint& j : joints_)
            if (B3_IS_NON_NULL(j.hand) && !b3Joint_IsValid(j.id)) b3DestroyBody(j.hand), j.hand = b3_nullBodyId;
    }
    PhysicsSettings settings_;
    b3WorldId world_;
    b3BodyId ground_;
    std::vector<b3BodyId> bodies_;
    std::vector<uint64_t> marks_, ignores_;            // by the body's index, as its BodyDesc gave them
    std::vector<std::pair<int, b3ShapeId>> triggers_; // the zones: the body's index and its trigger shape
    std::vector<Joint> joints_;
    std::vector<b3MeshData*> meshes_; // the mesh shapes' data, freed with the world
};

} // namespace

std::unique_ptr<PhysicsWorld> makeBox3dWorld(const PhysicsSettings& settings, const Vector3& gravity, int threads) {
    return std::make_unique<Box3dWorld>(settings, gravity, threads);
}

} // namespace ke
