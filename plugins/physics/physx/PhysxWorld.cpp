// The physics plugin on NVIDIA PhysX 5 (extern/physx, BSD-3) for the contract src/physics/PhysicsWorld.h
// (docs/contracts/physics.md) - the only file of the repository that includes PhysX. Its conventions met here: a
// revolute joint turns about its frames' x, as ours do; a joint's actor 0 is our b (the coordinates are measured from it)
// and actor 1 our a; a slider's motor is a D6 joint's drive (PhysX's prismatic joint has none); the mouse's hand is a D6
// joint from the world's frame at the target to the body; forces last the whole step, so they are put again every substep;
// marks and ignores travel in the shapes' filter data (63 bits of ignores: the last bit says "a group asks"), and a pair of
// one group is killed by the filter callback. The scene runs on the CPU; the physics line's gpu 1 puts rigid dynamics and broad
// phase on the CUDA device when the GPU libraries are found (then the bits are no longer reproducible: the contract says so).

#include "physics/PhysicsWorld.h"

#include <PxPhysicsAPI.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <set>

namespace ke {

namespace {

using namespace physx;

PxVec3 px(const Vector3& v) { return {float(v.x), float(v.y), float(v.z)}; }
PxQuat px(const Quaternion& q) { return {float(q.x), float(q.y), float(q.z), float(q.w)}; }
Vector3 ke3(const PxVec3& v) { return {Real(v.x), Real(v.y), Real(v.z)}; }
Vector3 px_to_ke(const PxVec3& v) { return ke3(v); }
Quaternion ke4(const PxQuat& q) { return {Real(q.w), Real(q.x), Real(q.y), Real(q.z)}; }

constexpr uint32_t kGroupAsks = 0x80000000u; // word3's top bit: some group rule may apply to this shape

uint64_t marksOf(const PxFilterData& d) { return uint64_t(d.word0) | uint64_t(d.word1) << 32; }
uint64_t ignoresOf(const PxFilterData& d) { return uint64_t(d.word2) | uint64_t(d.word3 & ~kGroupAsks) << 32; }

struct Foundation { // one per process: PhysX wants a single foundation and physics
    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errors;
    PxFoundation* foundation = nullptr;
    PxPhysics* physics = nullptr;
    Foundation() {
        foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errors);
        physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    }
};
Foundation& base() { static Foundation f; return f; }

PxFilterFlags shader(PxFilterObjectAttributes a0, PxFilterData d0, PxFilterObjectAttributes a1, PxFilterData d1, PxPairFlags& flags, const void*, PxU32) {
    if (PxFilterObjectIsTrigger(a0) || PxFilterObjectIsTrigger(a1)) { flags = PxPairFlag::eTRIGGER_DEFAULT; return PxFilterFlag::eDEFAULT; }
    if ((ignoresOf(d0) & marksOf(d1)) || (ignoresOf(d1) & marksOf(d0))) return PxFilterFlag::eKILL;
    flags = PxPairFlag::eCONTACT_DEFAULT;
    if (!std::getenv("KE_PHYSX_NO_REPORTS")) flags |= PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS;
    return ((d0.word3 | d1.word3) & kGroupAsks) ? PxFilterFlag::eCALLBACK : PxFilterFlag::eDEFAULT;
}

class PhysxWorld final : public PhysicsWorld, PxSimulationEventCallback, PxSimulationFilterCallback {
public:
    PhysxWorld(const PhysicsSettings& settings, const Vector3& gravity, int threads) : settings_(settings) {
        PxPhysics& physics = *base().physics;
        PxSceneDesc desc(physics.getTolerancesScale());
        desc.gravity = px(gravity);
        dispatcher_ = PxDefaultCpuDispatcherCreate(threads > 1 ? PxU32(threads) : 0);
        desc.cpuDispatcher = dispatcher_;
        desc.filterShader = shader;
        desc.filterCallback = this;
        desc.simulationEventCallback = this;
        desc.solverType = PxSolverType::eTGS;
        desc.flags |= PxSceneFlag::eENABLE_PCM | PxSceneFlag::eENABLE_ENHANCED_DETERMINISM | PxSceneFlag::eENABLE_STABILIZATION;
        desc.kineKineFilteringMode = desc.staticKineFilteringMode = PxPairFilteringMode::eKEEP; // a kinematic body touches what it meets, as Box3D's does
        if (settings.gpu) { // «На видеокарте» (the physics line's gpu); without a card or its driver the scene stays on the CPU
            PxCudaContextManagerDesc cuda;
            cudaManager_ = PxCreateCudaContextManager(*base().foundation, cuda);
            if (cudaManager_ && cudaManager_->contextIsValid()) {
                desc.cudaContextManager = cudaManager_;
                desc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
                desc.broadPhaseType = PxBroadPhaseType::eGPU;
                // The card's buffers are fixed at the scene's start and overflow into errors: room for KE_PHYSX_GPU_BODIES bodies
                // (200 000 unless told), about 10 contact patches and 40 contacts a body: a pile of cubes needs ~9 patches each - the rest of the 6 GB stays free.
                const char* given = std::getenv("KE_PHYSX_GPU_BODIES");
                const PxU32 bodies = given && std::atoi(given) > 0 ? PxU32(std::atoi(given)) : 200000u;
                PxGpuDynamicsMemoryConfig& card = desc.gpuDynamicsConfig;
                card.tempBufferCapacity = PxU64(bodies) * 256, card.heapCapacity = bodies * 256, card.collisionStackSize = bodies * 256;
                card.maxRigidContactCount = bodies * 40, card.maxRigidPatchCount = bodies * 10;
                card.foundLostPairsCapacity = bodies * 16, card.foundLostAggregatePairsCapacity = bodies * 2, card.totalAggregatePairsCapacity = bodies * 2;
                gpu_ = true;
            }
        }
        scene_ = physics.createScene(desc);
    }
    ~PhysxWorld() override {
        for (size_t j = 0; j < joints_.size(); ++j) removeJoint(int(j));
        if (scene_) scene_->release();
        if (dispatcher_) dispatcher_->release();
        if (cudaManager_) cudaManager_->release();
    }

    std::string engine() const override {
        return "PhysX " + std::to_string(PX_PHYSICS_VERSION_MAJOR) + "." + std::to_string(PX_PHYSICS_VERSION_MINOR) + "." + std::to_string(PX_PHYSICS_VERSION_BUGFIX) + (gpu_ ? " (GPU)" : "");
    }

    int addBody(const BodyDesc& body, const std::vector<ShapeDesc>& shapes, std::string& error) override {
        if (body.ignores >> 63) { error = "PhysX keeps 63 bits of ignores"; return -1; }
        PxPhysics& physics = *base().physics;
        const PxTransform pose(px(body.position), px(body.rotation));
        PxRigidActor* actor = body.type == BodyDesc::Type::Static ? static_cast<PxRigidActor*>(physics.createRigidStatic(pose)) : physics.createRigidDynamic(pose);
        PxRigidDynamic* dynamic = actor->is<PxRigidDynamic>();
        if (dynamic && body.type == BodyDesc::Type::Kinematic) dynamic->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
        PxFilterData filter;
        filter.word0 = uint32_t(body.marks), filter.word1 = uint32_t(body.marks >> 32), filter.word2 = uint32_t(body.ignores);
        filter.word3 = uint32_t(body.ignores >> 32) | (body.group > 0 ? kGroupAsks : 0);
        for (const ShapeDesc& s : shapes) {
            PxShape* shape = makeShape(s, error);
            if (!shape) { actor->release(); return -1; }
            shape->setSimulationFilterData(filter);
            shape->setQueryFilterData(filter);
            actor->attachShape(*shape);
            shape->release();
        }
        if (dynamic) {
            massOf(*dynamic, body);
            dynamic->setLinearDamping(float(body.linearDamping + settings_.linearDamping));
            dynamic->setAngularDamping(float(body.angularDamping + settings_.angularDamping));
            if (body.type == BodyDesc::Type::Dynamic) {
                dynamic->setLinearVelocity(px(body.velocity)), dynamic->setAngularVelocity(px(body.angularVelocity));
                if (!settings_.sleeping) dynamic->setSleepThreshold(0);
                if (body.gravityScale == 0) actor->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
                else if (body.gravityScale != 1) scaled_.insert(int(bodies_.size()));
            }
        }
        actor->userData = reinterpret_cast<void*>(uintptr_t(bodies_.size()) + 1);
        scene_->addActor(*actor);
        bodies_.push_back({actor, body.type, body.gravityScale, body.group, body.marks, body.ignores});
        return int(bodies_.size()) - 1;
    }
    void removeBody(int b) override {
        if (!alive(b)) return;
        for (size_t j = 0; j < joints_.size(); ++j)
            if (joints_[j].live && (joints_[j].a == b || joints_[j].b == b)) removeJoint(int(j));
        scene_->removeActor(*bodies_[b].actor);
        bodies_[b].actor->release();
        bodies_[b].actor = nullptr;
        scaled_.erase(b), pending_.erase(b);
    }
    bool alive(int b) const override { return b >= 0 && b < int(bodies_.size()) && bodies_[b].actor; }

    BodyState state(int b) const override {
        BodyState s;
        if (!alive(b)) return s;
        const PxRigidActor* actor = bodies_[b].actor;
        const PxTransform pose = actor->getGlobalPose();
        s.position = ke3(pose.p), s.rotation = ke4(pose.q);
        const PxRigidBody* body = actor->is<PxRigidBody>();
        if (!body) { s.centre = s.position; return s; }
        const PxTransform local = body->getCMassLocalPose();
        s.centre = ke3(pose.transform(local.p));
        s.velocity = ke3(body->getLinearVelocity()), s.angularVelocity = ke3(body->getAngularVelocity());
        const PxRigidDynamic* dynamic = actor->is<PxRigidDynamic>();
        s.awake = !dynamic->isSleeping();
        if (bodies_[b].type != BodyDesc::Type::Dynamic) return s;
        s.mass = Real(body->getMass());
        const PxMat33 axes(pose.q * local.q);
        const PxVec3 principal = body->getMassSpaceInertiaTensor();
        const PxMat33 world = axes * PxMat33::createDiagonal(principal) * axes.getTranspose();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) s.inertia.m[i][j] = Real(world[j][i]); // PxMat33 is column-major
        return s;
    }
    BodyPose pose(int b) const override {
        BodyPose p;
        if (!alive(b)) return p;
        const PxRigidActor* actor = bodies_[b].actor;
        const PxTransform t = actor->getGlobalPose();
        p.position = ke3(t.p), p.rotation = ke4(t.q);
        p.movable = bodies_[b].type == BodyDesc::Type::Dynamic;
        if (const PxRigidDynamic* d = actor->is<PxRigidDynamic>()) p.awake = !d->isSleeping();
        return p;
    }
    void setVelocity(int b, const Vector3& v, const Vector3& w) override {
        if (PxRigidDynamic* d = dynamicOf(b); d && bodies_[b].type == BodyDesc::Type::Dynamic) d->setLinearVelocity(px(v)), d->setAngularVelocity(px(w));
    }
    void setPose(int b, const Vector3& position, const Quaternion& rotation) override {
        if (!alive(b)) return;
        bodies_[b].actor->setGlobalPose(PxTransform(px(position), px(rotation).getNormalized()));
    }
    void wake(int b) override { if (PxRigidDynamic* d = dynamicOf(b)) d->wakeUp(); }
    void setMass(int b, Real mass) override { // the inertia scaled with the mass, the centre of mass kept
        PxRigidDynamic* d = dynamicOf(b);
        if (!d || bodies_[b].type != BodyDesc::Type::Dynamic || !(mass > 0) || !(d->getMass() > 0)) return;
        d->setMassSpaceInertiaTensor(d->getMassSpaceInertiaTensor() * (float(mass) / d->getMass()));
        d->setMass(float(mass));
    }
    void applyForce(int b, const Vector3& force, const Vector3& point) override {
        if (!dynamicBody(b)) return;
        const BodyState s = state(b);
        addLoad(b, force, cross(point - s.centre, force));
    }
    void applyTorque(int b, const Vector3& torque) override { if (dynamicBody(b)) addLoad(b, {0, 0, 0}, torque); }
    void applyImpulse(int b, const Vector3& impulse, const Vector3& point) override {
        if (!dynamicBody(b)) return;
        const BodyState s = state(b);
        setVelocity(b, s.velocity + impulse / s.mass, s.angularVelocity + s.inertia.inverse() * cross(point - s.centre, impulse));
        wake(b);
    }
    void applyAngularImpulse(int b, const Vector3& impulse) override {
        if (!dynamicBody(b)) return;
        const BodyState s = state(b);
        setVelocity(b, s.velocity, s.angularVelocity + s.inertia.inverse() * impulse);
        wake(b);
    }
    void moveKinematic(int b, const Vector3& position, const Quaternion& rotation, Real) override {
        if (PxRigidDynamic* d = dynamicOf(b); d && bodies_[b].type == BodyDesc::Type::Kinematic) d->setKinematicTarget(PxTransform(px(position), px(rotation).getNormalized()));
    }

    int addJoint(const JointDesc& j, std::string& error) override {
        if ((j.a >= 0 && !alive(j.a)) || (j.b >= 0 && !alive(j.b)) || (j.a < 0 && j.b < 0)) { error = "a joint needs a live body"; return -1; }
        PxRigidActor* a0 = j.b >= 0 ? bodies_[j.b].actor : nullptr; // actor 0 is our b: the coordinates are frame a relative to frame b
        PxRigidActor* a1 = j.a >= 0 ? bodies_[j.a].actor : nullptr;
        const PxTransform f0(px(j.anchorB), px(j.frameB)), f1(px(j.anchorA), px(j.frameA));
        PxPhysics& physics = *base().physics;
        PxJoint* joint = nullptr;
        const float lower = float(j.lower), upper = float(j.upper);
        switch (j.type) {
            case JointType::Hinge: {
                PxRevoluteJoint* h = PxRevoluteJointCreate(physics, a0, f0, a1, f1);
                if (j.limited) h->setLimit(PxJointAngularLimitPair(lower, upper)), h->setRevoluteJointFlag(PxRevoluteJointFlag::eLIMIT_ENABLED, true);
                if (j.motor) h->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED, true), h->setDriveVelocity(float(j.motorSpeed)), h->setDriveForceLimit(float(j.maxMotorForce));
                h->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_FREESPIN, true);
                joint = h;
                break;
            }
            case JointType::Slider: {
                PxD6Joint* s = PxD6JointCreate(physics, a0, f0, a1, f1);
                for (PxD6Axis::Enum axis : {PxD6Axis::eY, PxD6Axis::eZ, PxD6Axis::eTWIST, PxD6Axis::eSWING1, PxD6Axis::eSWING2}) s->setMotion(axis, PxD6Motion::eLOCKED);
                if (j.limited) s->setMotion(PxD6Axis::eX, PxD6Motion::eLIMITED), s->setLinearLimit(PxD6Axis::eX, PxJointLinearLimitPair(lower, upper, PxSpring(0, 0)));
                else s->setMotion(PxD6Axis::eX, PxD6Motion::eFREE);
                if (j.motor) setSliderMotor(*s, true, j.motorSpeed, j.maxMotorForce);
                joint = s;
                break;
            }
            case JointType::Ball: {
                PxSphericalJoint* s = PxSphericalJointCreate(physics, a0, f0, a1, f1);
                if (j.limited) s->setLimitCone(PxJointLimitCone(upper, upper)), s->setSphericalJointFlag(PxSphericalJointFlag::eLIMIT_ENABLED, true);
                joint = s;
                break;
            }
            default: joint = PxFixedJointCreate(physics, a0, f0, a1, f1);
        }
        joint->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, j.collide);
        joints_.push_back({joint, j.type, j.a, j.b, true});
        return int(joints_.size()) - 1;
    }
    void removeJoint(int j) override {
        if (!jointAlive(j)) return;
        if (joints_[j].joint) joints_[j].joint->release();
        delete joints_[j].hand;
        joints_[j] = {nullptr, JointType::Fixed, -1, -1, false};
    }
    bool jointAlive(int j) const override { return j >= 0 && j < int(joints_.size()) && joints_[j].live; }
    void setMotor(int j, bool on, Real speed, Real maxForce) override {
        if (!jointAlive(j)) return;
        PxJoint* joint = joints_[j].joint;
        if (joints_[j].type == JointType::Hinge) {
            PxRevoluteJoint* h = static_cast<PxRevoluteJoint*>(joint);
            h->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED, on);
            h->setDriveVelocity(float(speed)), h->setDriveForceLimit(float(maxForce));
        } else if (joints_[j].type == JointType::Slider) {
            setSliderMotor(*static_cast<PxD6Joint*>(joint), on, speed, maxForce);
        }
        if (on) for (int b : {joints_[j].a, joints_[j].b}) wake(b);
    }
    Real motorForce(int j) const override {
        (void)j;
        return 0; // PhysX does not tell the drive's share of the constraint force; the contract's law says so
    }
    void reaction(int j, Vector3& force, Vector3& torque) const override {
        force = torque = {0, 0, 0};
        if (!jointAlive(j)) return;
        if (const Hand* h = joints_[j].hand) return force = h->force, torque = h->torque, void();
        PxVec3 f, t;
        joints_[j].joint->getConstraint()->getForce(f, t);
        force = -ke3(f), torque = -ke3(t); // PhysX gives what the joint does to actor 0 (our b); the contract asks the pull on a
    }
    int addHand(const HandDesc& h, std::string& error) override {
        if (!dynamicBody(h.body)) { error = "the hand holds a dynamic body"; return -1; }
        const BodyState s = state(h.body);
        wake(h.body);
        joints_.push_back({nullptr, JointType::Fixed, -1, h.body, true, new Hand{h, s.rotation.conjugate().rotate(h.point - s.position), h.point}});
        return int(joints_.size()) - 1;
    }
    void moveHand(int j, const Vector3& target, Real) override {
        if (jointAlive(j) && joints_[j].hand) joints_[j].hand->target = target, wake(joints_[j].b);
    }

    bool castRay(const Vector3& from, const Vector3& to, BodyHit& hit, int ignore) const override {
        const Vector3 d = to - from;
        const Real length = ke::length(d);
        if (length <= 0) return false;
        struct Filter : PxQueryFilterCallback {
            const PhysxWorld* w; int ignore;
            PxQueryHitType::Enum preFilter(const PxFilterData&, const PxShape* shape, const PxRigidActor* actor, PxHitFlags&) override {
                if (shape->getFlags() & PxShapeFlag::eTRIGGER_SHAPE) return PxQueryHitType::eNONE;
                const int b = w->indexOf(actor);
                if (b == ignore) return PxQueryHitType::eNONE;
                if (ignore >= 0 && b >= 0 && ((w->bodies_[ignore].ignores & w->bodies_[b].marks) || (w->bodies_[b].ignores & w->bodies_[ignore].marks))) return PxQueryHitType::eNONE;
                return PxQueryHitType::eBLOCK;
            }
            PxQueryHitType::Enum postFilter(const PxFilterData&, const PxQueryHit&, const PxShape*, const PxRigidActor*) override { return PxQueryHitType::eBLOCK; }
        } filter;
        filter.w = this, filter.ignore = alive(ignore) ? ignore : -1;
        PxRaycastBuffer result;
        const PxQueryFilterData data(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER);
        if (!scene_->raycast(px(from), px(d / length), float(length), result, PxHitFlag::eDEFAULT, data, &filter) || !result.hasBlock) return false;
        hit.body = indexOf(result.block.actor), hit.distance = Real(result.block.distance);
        hit.point = ke3(result.block.position), hit.normal = ke3(result.block.normal);
        return hit.body >= 0;
    }
    std::vector<ContactPoint> contacts() const override { return contacts_; }
    std::vector<ContactPoint> contactsOf(int b) const override {
        std::vector<ContactPoint> out;
        for (const ContactPoint& c : contacts_) if (c.a == b || c.b == b) out.push_back(c);
        return out;
    }
    std::vector<std::pair<int, int>> triggered() const override { return {inside_.begin(), inside_.end()}; }

    void setGravity(const Vector3& gravity) override { scene_->setGravity(px(gravity)); }
    void step(Real dt, int substeps) override {
        const int n = std::max(1, substeps > 0 ? substeps : settings_.substeps);
        const float h = float(dt) / float(n);
        substeps_ = n; // the contacts' impulses are those of the last substep: the step's are n times them
        for (int i = 0; i < n; ++i) {
            contacts_.clear();
            const auto t0 = std::chrono::steady_clock::now();
            loads(h);
            scene_->simulate(h);
            const auto t1 = std::chrono::steady_clock::now();
            scene_->fetchResults(true);
            const auto t2 = std::chrono::steady_clock::now();
            if (profile_) {
                simulateMs_ += std::chrono::duration<double, std::milli>(t1 - t0).count(), fetchMs_ += std::chrono::duration<double, std::milli>(t2 - t1).count();
                if (++steps_ % 30 == 0) if (std::FILE* f = std::fopen(std::getenv("KE_PHYSX_PROFILE"), "a")) std::fprintf(f, "physx: simulate() %.1f ms, fetchResults() %.1f ms a substep (mean of 30)\n", simulateMs_ / 30, fetchMs_ / 30), std::fclose(f), simulateMs_ = fetchMs_ = 0;
            }
        }
        pending_.clear();
    }

private:
    struct Body { PxRigidActor* actor; BodyDesc::Type type; Real gravityScale; int group; uint64_t marks, ignores; };
    struct Hand { HandDesc desc; Vector3 local, target, force{0.0_r}, torque{0.0_r}; }; // the mouse's spring, put on the body every substep
    struct Joint { PxJoint* joint; JointType type; int a, b; bool live; Hand* hand = nullptr; };

    int indexOf(const PxActor* actor) const { return actor && actor->userData ? int(reinterpret_cast<uintptr_t>(actor->userData)) - 1 : -1; }
    PxRigidDynamic* dynamicOf(int b) const { return alive(b) ? bodies_[b].actor->is<PxRigidDynamic>() : nullptr; }
    bool dynamicBody(int b) const { return alive(b) && bodies_[b].type == BodyDesc::Type::Dynamic; }
    void addLoad(int b, const Vector3& force, const Vector3& torque) {
        auto& p = pending_.try_emplace(b, PxVec3(0.0f), PxVec3(0.0f)).first->second; // PxVec3() leaves its members unset
        p.first += px(force), p.second += px(torque);
    }
    // What a substep takes on top of the solver: the pushes of the step, and the share of gravity a scaled body does not feel.
    void loads(float dt) {
        for (Joint& j : joints_) {
            if (!j.live || !j.hand || !dynamicBody(j.b)) continue;
            Hand& h = *j.hand;
            const BodyState st = state(j.b);
            const Vector3 arm = st.rotation.rotate(h.local) + st.position - st.centre, point = st.centre + arm;
            const Vector3 v = st.velocity + cross(st.angularVelocity, arm);
            // The spring and its damper solved implicitly over the substep dt (stable at any step: a = (g - w^2 x - (w^2 dt + c) v) / D, with
            // x the point's offset from the target, c = 2 zeta w, D = 1 + c dt + w^2 dt^2); the force the hand puts out is m (a - g), so a body
            // at rest hangs at g / w^2 under the target as the explicit spring had it, and a long step does not shoot it away.
            const Real w = Real(2 * 3.14159265358979) * h.desc.hertz, c = 2 * h.desc.dampingRatio * w, D = 1 + c * dt + w * w * dt * dt;
            const Vector3 g = px_to_ke(scene_->getGravity()) * bodies_[j.b].gravityScale;
            Vector3 force = ((h.target - point) * (w * w) - v * (w * w * dt + c) - g * (c * dt + w * w * dt * dt)) * (st.mass / D);
            if (const Real n = ke::length(force); n > h.desc.maxForce) force = force * (h.desc.maxForce / n);
            Vector3 torque = cross(arm, force) - st.inertia * st.angularVelocity * (c / (1 + c * dt));
            if (const Real n = ke::length(torque - cross(arm, force)); n > h.desc.maxTorque) torque = cross(arm, force) + (torque - cross(arm, force)) * (h.desc.maxTorque / n);
            h.force = force, h.torque = torque;
            PxRigidDynamic* d = dynamicOf(j.b);
            d->addForce(px(force), PxForceMode::eFORCE), d->addTorque(px(torque), PxForceMode::eFORCE);
        }
        for (auto& [b, p] : pending_)
            if (PxRigidDynamic* d = dynamicOf(b)) d->addForce(p.first, PxForceMode::eFORCE), d->addTorque(p.second, PxForceMode::eFORCE);
        for (int b : scaled_)
            if (PxRigidDynamic* d = dynamicOf(b)) d->addForce(-(1 - float(bodies_[b].gravityScale)) * d->getMass() * scene_->getGravity(), PxForceMode::eFORCE);
    }
    static void setSliderMotor(PxD6Joint& s, bool on, Real speed, Real maxForce) {
        s.setDrive(PxD6Drive::eX, on ? PxD6JointDrive(0, 1.0e6f, float(maxForce), false) : PxD6JointDrive());
        s.setDriveVelocity(PxVec3(on ? float(speed) : 0.0f, 0, 0), PxVec3(0));
    }
    PxShape* makeShape(const ShapeDesc& s, std::string& error) {
        PxPhysics& physics = *base().physics;
        PxMaterial*& material = materials_[{float(s.friction), float(s.restitution)}];
        if (!material) material = physics.createMaterial(float(s.friction), float(s.friction), float(s.restitution));
        PxTransform local(px(s.position), px(s.rotation));
        PxShape* shape = nullptr;
        switch (s.kind) {
            case ShapeDesc::Kind::Box: shape = physics.createShape(PxBoxGeometry(px(s.halfExtents)), *material, true); break;
            case ShapeDesc::Kind::Sphere: shape = physics.createShape(PxSphereGeometry(float(s.radius)), *material, true); break;
            case ShapeDesc::Kind::Capsule: // ours stands along y, PhysX's along x
                shape = physics.createShape(PxCapsuleGeometry(float(s.radius), float(s.halfHeight)), *material, true);
                local.q = local.q * PxQuat(PxHalfPi, PxVec3(0, 0, 1));
                break;
            case ShapeDesc::Kind::Hull: {
                std::vector<PxVec3> points;
                for (const Vector3& p : s.points) points.push_back(px(p));
                PxConvexMeshDesc d;
                d.points.count = PxU32(points.size()), d.points.stride = sizeof(PxVec3), d.points.data = points.data();
                d.flags = PxConvexFlag::eCOMPUTE_CONVEX;
                d.vertexLimit = 255;
                PxConvexMesh* mesh = PxCreateConvexMesh(PxCookingParams(physics.getTolerancesScale()), d, physics.getPhysicsInsertionCallback());
                if (!mesh) { error = "PhysX could not cook a convex hull"; return nullptr; }
                shape = physics.createShape(PxConvexMeshGeometry(mesh), *material, true);
                mesh->release();
                break;
            }
            case ShapeDesc::Kind::Mesh: {
                std::vector<PxVec3> points;
                for (const Vector3& p : s.points) points.push_back(px(p));
                PxTriangleMeshDesc d;
                d.points.count = PxU32(points.size()), d.points.stride = sizeof(PxVec3), d.points.data = points.data();
                d.triangles.count = PxU32(s.triangles.size()), d.triangles.stride = 3 * sizeof(uint32_t), d.triangles.data = s.triangles.data();
                PxTriangleMesh* mesh = PxCreateTriangleMesh(PxCookingParams(physics.getTolerancesScale()), d, physics.getPhysicsInsertionCallback());
                if (!mesh) { error = "PhysX could not cook a triangle mesh"; return nullptr; }
                shape = physics.createShape(PxTriangleMeshGeometry(mesh), *material, true);
                mesh->release();
                break;
            }
        }
        shape->setLocalPose(local);
        if (s.trigger) shape->setFlag(PxShapeFlag::eSIMULATION_SHAPE, false), shape->setFlag(PxShapeFlag::eTRIGGER_SHAPE, true);
        return shape;
    }
    static void massOf(PxRigidBody& body, const BodyDesc& d) {
        if (d.type != BodyDesc::Type::Dynamic) return;
        if (d.massGiven) PxRigidBodyExt::setMassAndUpdateInertia(body, float(d.mass));
        else PxRigidBodyExt::updateMassAndInertia(body, float(d.density));
        if (d.centreGiven) body.setCMassLocalPose(PxTransform(px(d.centre)));
        if (d.inertiaGiven) {
            PxMat33 inertia;
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) inertia[j][i] = float(d.inertia.m[i][j]);
            PxQuat frame;
            const PxVec3 principal = PxDiagonalize(inertia, frame);
            body.setCMassLocalPose(PxTransform(d.centreGiven ? px(d.centre) : body.getCMassLocalPose().p, frame));
            body.setMassSpaceInertiaTensor(principal);
            if (d.massGiven) body.setMass(float(d.mass));
        }
    }

    // The events: contacts (with points) of the last substep, and the zones' occupants.
    void onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 count) override {
        const int a = indexOf(header.actors[0]), b = indexOf(header.actors[1]);
        PxContactPairPoint points[64];
        for (PxU32 i = 0; i < count; ++i) {
            const PxU32 n = pairs[i].extractContacts(points, 64);
            for (PxU32 k = 0; k < n; ++k) {
                const PxContactPairPoint& p = points[k];
                contacts_.push_back({a, b, ke3(p.position), ke3(p.normal), Real(-p.separation), Real(p.impulse.magnitude()) * Real(substeps_)});
            }
        }
    }
    void onTrigger(PxTriggerPair* pairs, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            if (pairs[i].flags & (PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER | PxTriggerPairFlag::eREMOVED_SHAPE_OTHER)) continue;
            const std::pair<int, int> pair{indexOf(pairs[i].triggerActor), indexOf(pairs[i].otherActor)};
            if (pairs[i].status == PxPairFlag::eNOTIFY_TOUCH_FOUND) inside_.insert(pair);
            else inside_.erase(pair);
        }
    }
    void onConstraintBreak(PxConstraintInfo*, PxU32) override {}
    void onWake(PxActor**, PxU32) override {}
    void onSleep(PxActor**, PxU32) override {}
    void onAdvance(const PxRigidBody* const*, const PxTransform*, const PxU32) override {}

    // A pair of one group never touches: the filter shader asks here for the shapes that carry a group.
    PxFilterFlags pairFound(PxU64, PxFilterObjectAttributes, PxFilterData, const PxActor* a0, const PxShape*, PxFilterObjectAttributes, PxFilterData,
                            const PxActor* a1, const PxShape*, PxPairFlags& flags) override {
        const int i = indexOf(a0), j = indexOf(a1);
        flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS;
        if (i >= 0 && j >= 0 && bodies_[i].group > 0 && bodies_[i].group == bodies_[j].group) return PxFilterFlag::eKILL;
        return PxFilterFlag::eDEFAULT;
    }
    void pairLost(PxU64, PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData, bool) override {}
    bool statusChange(PxU64&, PxPairFlags&, PxFilterFlags&) override { return false; }

    PhysicsSettings settings_;
    PxScene* scene_ = nullptr;
    PxDefaultCpuDispatcher* dispatcher_ = nullptr;
    PxCudaContextManager* cudaManager_ = nullptr;
    bool gpu_ = false;
    std::vector<Body> bodies_;
    std::vector<Joint> joints_;
    std::set<int> scaled_;                                    // bodies a part of gravity does not take
    std::map<int, std::pair<PxVec3, PxVec3>> pending_;        // the step's pushes by body: force, torque about the centre
    std::map<std::pair<float, float>, PxMaterial*> materials_; // by friction and restitution
    std::vector<ContactPoint> contacts_;
    int substeps_ = 1;
    bool profile_ = std::getenv("KE_PHYSX_PROFILE") != nullptr; // prints where a substep goes: simulate() and fetchResults()
    double simulateMs_ = 0, fetchMs_ = 0;
    int steps_ = 0;
    std::set<std::pair<int, int>> inside_;
};

} // namespace

std::unique_ptr<PhysicsWorld> makePhysxWorld(const PhysicsSettings& settings, const Vector3& gravity, int threads) {
    return std::make_unique<PhysxWorld>(settings, gravity, threads);
}

} // namespace ke
