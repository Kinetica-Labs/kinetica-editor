// The physics plugin on MuJoCo (a C library, built only when KE_MUJOCO_DIR names its folder) for the contract
// src/physics/PhysicsWorld.h (docs/contracts/physics.md) - the only file of the repository that includes MuJoCo.
// MuJoCo compiles an immutable model, so the world keeps its bodies as records and compiles them into one model at the
// first step after a body came or went (the poses and velocities carry over); between the steps a body is read and
// written in the generalized coordinates of its free joint. Stage 1: static and dynamic bodies of boxes, spheres and
// capsules, forces, rays and contacts. What it cannot hold yet - joints, the hand, kinematic bodies, hulls and meshes,
// zones, marks and groups - is refused where the body or joint is made, with the reason; docs/physics-manifest.md.

#include "physics/PhysicsWorld.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace ke {

namespace {

constexpr Real kPi = 3.14159265358979323846_r;

Vector3 vec3(const mjtNum* v) { return {Real(v[0]), Real(v[1]), Real(v[2])}; }
Quaternion quatOf(const mjtNum* q) { return {Real(q[0]), Real(q[1]), Real(q[2]), Real(q[3])}; }
void put(mjtNum* out, const Vector3& v) { out[0] = v.x, out[1] = v.y, out[2] = v.z; }

Real volume(const ShapeDesc& s) {
    switch (s.kind) {
        case ShapeDesc::Kind::Box: return 8 * s.halfExtents.x * s.halfExtents.y * s.halfExtents.z;
        case ShapeDesc::Kind::Sphere: return 4 * kPi / 3 * s.radius * s.radius * s.radius;
        default: return kPi * s.radius * s.radius * (4 * s.radius / 3 + 2 * s.halfHeight); // a capsule
    }
}

class MujocoWorld final : public PhysicsWorld {
public:
    MujocoWorld(const PhysicsSettings& settings, const Vector3& gravity) : settings_(settings), gravity_(gravity) {}
    ~MujocoWorld() override { release(); }

    std::string engine() const override { return std::string("MuJoCo ") + mj_versionString(); }

    int addBody(const BodyDesc& body, const std::vector<ShapeDesc>& shapes, std::string& error) override {
        if (body.type == BodyDesc::Type::Kinematic) return refuse(error, "a kinematic body");
        if (body.marks || body.ignores || body.group) return refuse(error, "marks, ignores and groups");
        for (const ShapeDesc& s : shapes) {
            if (s.trigger) return refuse(error, "a zone");
            if (s.kind == ShapeDesc::Kind::Hull || s.kind == ShapeDesc::Kind::Mesh) return refuse(error, "a hull or a mesh");
        }
        syncRecords(); // the compiled bodies' state goes to their records before the model is dropped
        bodies_.push_back({body, shapes, true, -1});
        dirty_ = true;
        return int(bodies_.size()) - 1;
    }
    void removeBody(int b) override {
        if (!alive(b)) return;
        syncRecords();
        bodies_[b].alive = false;
        dirty_ = true;
    }
    bool alive(int b) const override { return b >= 0 && b < int(bodies_.size()) && bodies_[b].alive; }

    BodyState state(int b) const override {
        BodyState s;
        if (!alive(b)) return s;
        const Record& r = bodies_[b];
        if (dirty_ || r.id < 0) { // not compiled yet: the record is the truth
            s.position = r.desc.position, s.rotation = r.desc.rotation, s.centre = r.desc.position + r.desc.rotation.rotate(r.desc.centre);
            s.velocity = r.desc.velocity, s.angularVelocity = r.desc.angularVelocity;
            return s;
        }
        refresh();
        s.position = vec3(data_->xpos + 3 * r.id), s.rotation = quatOf(data_->xquat + 4 * r.id), s.centre = vec3(data_->xipos + 3 * r.id);
        if (r.desc.type != BodyDesc::Type::Dynamic) return s;
        // the free joint's own velocities are fresh after a step (the frames' are refreshed): the origin's, then the turn in the body's axes
        const mjtNum* qv = data_->qvel + model_->jnt_dofadr[model_->body_jntadr[r.id]];
        s.angularVelocity = s.rotation.rotate(vec3(qv + 3)), s.velocity = vec3(qv) + cross(s.angularVelocity, s.centre - s.position);
        s.mass = Real(model_->body_mass[r.id]);
        Matrix3x3 axes; // the inertial frame's axes, from ximat's rows (row-major 3x3)
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) axes.m[i][j] = Real(data_->ximat[9 * r.id + 3 * i + j]);
        const Vector3 principal = vec3(model_->body_inertia + 3 * r.id);
        s.inertia = axes * Matrix3x3::diag(principal) * axes.transposed();
        return s;
    }
    void setVelocity(int b, const Vector3& v, const Vector3& w) override {
        if (!alive(b)) return;
        Record& r = bodies_[b];
        if (dirty_ || r.id < 0 || r.desc.type != BodyDesc::Type::Dynamic) { r.desc.velocity = v, r.desc.angularVelocity = w; return; }
        refresh();
        writeVelocity(r, v, w);
    }
    void setMass(int b, Real mass) override { // the inertia scaled with the mass, the centre of mass kept
        if (!alive(b) || !(mass > 0)) return;
        Record& r = bodies_[b];
        if (r.desc.type != BodyDesc::Type::Dynamic) return;
        r.desc.mass = mass, r.desc.massGiven = true;
        if (dirty_ || r.id < 0 || !(model_->body_mass[r.id] > 0)) return;
        const double k = double(mass) / model_->body_mass[r.id];
        model_->body_mass[r.id] = double(mass);
        for (int i = 0; i < 3; ++i) model_->body_inertia[3 * r.id + i] *= k;
    }
    void setPose(int b, const Vector3& position, const Quaternion& rotation) override {
        if (!alive(b)) return;
        Record& r = bodies_[b];
        r.desc.position = position, r.desc.rotation = rotation;
        if (dirty_ || r.id < 0 || r.desc.type != BodyDesc::Type::Dynamic) { dirty_ = dirty_ || r.id < 0 || r.desc.type != BodyDesc::Type::Dynamic; return; }
        mjtNum* q = data_->qpos + model_->jnt_qposadr[model_->body_jntadr[r.id]];
        put(q, position), q[3] = rotation.w, q[4] = rotation.x, q[5] = rotation.y, q[6] = rotation.z;
        stale_ = true;
    }
    void wake(int) override {}
    void applyForce(int b, const Vector3& force, const Vector3& point) override {
        if (!dynamicNow(b)) return;
        if (dirty_ || bodies_[b].id < 0) compile();
        refresh();
        const Vector3 torque = cross(point - vec3(data_->xipos + 3 * bodies_[b].id), force);
        addLoad(b, force, torque);
    }
    void applyTorque(int b, const Vector3& torque) override { if (dynamicNow(b)) addLoad(b, {0, 0, 0}, torque); }
    void applyImpulse(int b, const Vector3& impulse, const Vector3& point) override {
        if (!dynamicNow(b)) return;
        const BodyState s = state(b);
        const Vector3 v = s.velocity + impulse / s.mass, w = s.angularVelocity + s.inertia.inverse() * cross(point - s.centre, impulse);
        setVelocity(b, v, w);
    }
    void applyAngularImpulse(int b, const Vector3& impulse) override {
        if (!dynamicNow(b)) return;
        const BodyState s = state(b);
        setVelocity(b, s.velocity, s.angularVelocity + s.inertia.inverse() * impulse);
    }
    void moveKinematic(int, const Vector3&, const Quaternion&, Real) override {}

    int addJoint(const JointDesc&, std::string& error) override { return refuse(error, "a joint"); }
    void removeJoint(int) override {}
    bool jointAlive(int) const override { return false; }
    void setMotor(int, bool, Real, Real) override {}
    Real motorForce(int) const override { return 0; }
    void reaction(int, Vector3& force, Vector3& torque) const override { force = torque = {0, 0, 0}; }
    int addHand(const HandDesc&, std::string& error) override { return refuse(error, "the mouse's hand"); }
    void moveHand(int, const Vector3&, Real) override {}

    bool castRay(const Vector3& from, const Vector3& to, BodyHit& hit, int ignore) const override {
        if (dirty_) compile();
        refresh();
        const Vector3 d = to - from;
        const Real length = ke::length(d);
        if (length <= 0) return false;
        const mjtNum pnt[3] = {from.x, from.y, from.z}, vec[3] = {d.x / length, d.y / length, d.z / length};
        int geom = -1;
        mjtNum normal[3];
        const int exclude = alive(ignore) ? bodies_[ignore].id : -1;
        const mjtNum t = mj_ray(model_, data_, pnt, vec, nullptr, 1, exclude, &geom, normal);
        if (geom < 0 || t < 0 || t > length) return false;
        hit.body = recordOf(model_->geom_bodyid[geom]), hit.distance = Real(t);
        hit.point = from + Vector3{Real(vec[0]), Real(vec[1]), Real(vec[2])} * Real(t), hit.normal = vec3(normal);
        return hit.body >= 0;
    }
    std::vector<ContactPoint> contacts() const override { return contactsWhere(-1); }
    std::vector<ContactPoint> contactsOf(int b) const override { return alive(b) ? contactsWhere(b) : std::vector<ContactPoint>{}; }
    std::vector<std::pair<int, int>> triggered() const override { return {}; }

    void setGravity(const Vector3& gravity) override {
        gravity_ = gravity;
        if (model_) put(model_->opt.gravity, gravity);
    }
    void step(Real dt, int substeps) override {
        if (dirty_ || !model_) compile();
        const int n = std::max(1, substeps > 0 ? substeps : settings_.substeps);
        model_->opt.timestep = dt / n, stepDt_ = dt;
        for (int i = 0; i < n; ++i) {
            loadsForStep();
            mj_step(model_, data_);
        }
        std::fill(pending_.begin(), pending_.end(), 0.0);
        stale_ = true;
    }

private:
    struct Record { BodyDesc desc; std::vector<ShapeDesc> shapes; bool alive; int id; }; // id: the compiled body, -1 before

    static int refuse(std::string& error, const char* what) {
        error = std::string("MuJoCo (stage 1) does not hold yet: ") + what;
        return -1;
    }
    bool dynamicNow(int b) const { return alive(b) && bodies_[b].desc.type == BodyDesc::Type::Dynamic; }
    int recordOf(int id) const { return id > 0 && id < int(byId_.size()) ? byId_[id] : -1; }
    void release() {
        if (data_) mj_deleteData(data_);
        if (model_) mj_deleteModel(model_);
        data_ = nullptr, model_ = nullptr;
    }
    void refresh() const { if (stale_ && model_) mj_kinematics(model_, data_), stale_ = false; } // the frames from the coordinates
    void addLoad(int b, const Vector3& force, const Vector3& torque) {
        if (dirty_ || bodies_[b].id < 0) compile();
        double* p = pending_.data() + 6 * bodies_[b].id;
        p[0] += force.x, p[1] += force.y, p[2] += force.z, p[3] += torque.x, p[4] += torque.y, p[5] += torque.z;
    }
    // The free joint's velocity: the linear one of the frame's origin in the world axes, the turn in the body's own axes.
    void writeVelocity(const Record& r, const Vector3& v, const Vector3& w) {
        mjtNum* qv = data_->qvel + model_->jnt_dofadr[model_->body_jntadr[r.id]];
        const Vector3 arm = vec3(data_->xipos + 3 * r.id) - vec3(data_->xpos + 3 * r.id);
        put(qv, v - cross(w, arm));
        const Vector3 local = quatOf(data_->xquat + 4 * r.id).conjugate().rotate(w);
        put(qv + 3, local);
    }
    // The compiled state back into the records, before a rebuild loses it.
    void syncRecords() {
        if (!model_ || dirty_) return;
        for (Record& r : bodies_) {
            if (!r.alive || r.id < 0 || r.desc.type != BodyDesc::Type::Dynamic) continue;
            const BodyState s = state(int(&r - bodies_.data()));
            r.desc.position = s.position, r.desc.rotation = s.rotation, r.desc.velocity = s.velocity, r.desc.angularVelocity = s.angularVelocity;
        }
    }
    // What the body's own settings add to a substep: the pushes waiting, a gravity's share it does not take, damping.
    void loadsForStep() {
        std::memcpy(data_->xfrc_applied, pending_.data(), sizeof(double) * pending_.size());
        for (const Record& r : bodies_) {
            const BodyDesc& d = r.desc;
            if (!r.alive || r.id < 0 || d.type != BodyDesc::Type::Dynamic) continue;
            const Real lin = d.linearDamping + settings_.linearDamping, ang = d.angularDamping + settings_.angularDamping;
            if (d.gravityScale == 1 && lin == 0 && ang == 0) continue;
            const BodyState s = state(int(&r - bodies_.data()));
            Vector3 force = gravity_ * (-(1 - d.gravityScale) * s.mass) - s.velocity * (lin * s.mass);
            const Vector3 torque = s.inertia * s.angularVelocity * (-ang);
            double* p = data_->xfrc_applied + 6 * r.id;
            p[0] += force.x, p[1] += force.y, p[2] += force.z, p[3] += torque.x, p[4] += torque.y, p[5] += torque.z;
        }
    }
    std::vector<ContactPoint> contactsWhere(int only) const {
        std::vector<ContactPoint> out;
        if (!model_ || dirty_) return out;
        for (int i = 0; i < data_->ncon; ++i) {
            const mjContact& c = data_->contact[i];
            const int a = recordOf(model_->geom_bodyid[c.geom[0]]), b = recordOf(model_->geom_bodyid[c.geom[1]]);
            if (c.exclude || (only >= 0 && a != only && b != only)) continue;
            mjtNum f[6] = {};
            mj_contactForce(model_, data_, i, f);
            out.push_back({a, b, vec3(c.pos), vec3(c.frame), Real(-c.dist), Real(f[0] * stepDt_)}); // the step's impulse: the last substep's force over the step
        }
        return out;
    }

    void compile() const { const_cast<MujocoWorld*>(this)->build(); }
    void build() {
        syncRecords();
        mjSpec* spec = mj_makeSpec();
        spec->option.timestep = 1.0 / 60 / std::max(1, settings_.substeps);
        put(spec->option.gravity, gravity_);
        byId_.assign(1, -1);
        for (size_t i = 0; i < bodies_.size(); ++i) {
            Record& r = bodies_[i];
            r.id = -1;
            if (!r.alive) continue;
            mjsBody* body = mjs_addBody(mjs_findBody(spec, "world"), nullptr);
            put(body->pos, r.desc.position);
            body->quat[0] = r.desc.rotation.w, body->quat[1] = r.desc.rotation.x, body->quat[2] = r.desc.rotation.y, body->quat[3] = r.desc.rotation.z;
            Real total = 0;
            for (const ShapeDesc& s : r.shapes) total += volume(s);
            const Real density = r.desc.massGiven && total > 0 ? r.desc.mass / total : r.desc.density;
            for (const ShapeDesc& s : r.shapes) addGeom(body, s, density);
            if (r.desc.type == BodyDesc::Type::Dynamic) {
                mjs_addFreeJoint(body);
                if (r.desc.centreGiven || r.desc.inertiaGiven) giveInertial(body, r);
            }
            r.id = int(byId_.size());
            byId_.push_back(int(i));
        }
        release();
        model_ = mj_compile(spec, nullptr);
        if (!model_) { const std::string why = mjs_getError(spec); mj_deleteSpec(spec); throw std::runtime_error("MuJoCo: " + why); }
        mj_deleteSpec(spec);
        pending_.assign(6 * model_->nbody, 0.0);
        data_ = mj_makeData(model_);
        mj_forward(model_, data_);
        for (Record& r : bodies_) // the bodies' velocities, once their frames are known
            if (r.alive && r.desc.type == BodyDesc::Type::Dynamic && (length2(r.desc.velocity) > 0 || length2(r.desc.angularVelocity) > 0))
                writeVelocity(r, r.desc.velocity, r.desc.angularVelocity);
        dirty_ = false, stale_ = true;
    }
    static void addGeom(mjsBody* body, const ShapeDesc& s, Real density) {
        mjsGeom* g = mjs_addGeom(body, nullptr);
        put(g->pos, s.position);
        Quaternion q = s.rotation;
        g->friction[0] = s.friction;
        g->density = density;
        switch (s.kind) {
            case ShapeDesc::Kind::Box: g->type = mjGEOM_BOX, put(g->size, s.halfExtents); break;
            case ShapeDesc::Kind::Sphere: g->type = mjGEOM_SPHERE, g->size[0] = s.radius; break;
            default: // a capsule: ours stands along y, MuJoCo's along z
                g->type = mjGEOM_CAPSULE, g->size[0] = s.radius, g->size[1] = s.halfHeight;
                q = q * Quaternion::fromAxisAngle({1, 0, 0}, -kPi / 2);
        }
        g->quat[0] = q.w, g->quat[1] = q.x, g->quat[2] = q.y, g->quat[3] = q.z;
    }
    static void giveInertial(mjsBody* body, const Record& r) {
        body->explicitinertial = 1;
        body->mass = r.desc.mass;
        put(body->ipos, r.desc.centre);
        const Matrix3x3& I = r.desc.inertia;
        const double full[6] = {I.m[0][0], I.m[1][1], I.m[2][2], I.m[0][1], I.m[0][2], I.m[1][2]};
        std::memcpy(body->fullinertia, full, sizeof full);
    }

    PhysicsSettings settings_;
    Vector3 gravity_;
    std::vector<Record> bodies_;
    std::vector<int> byId_;           // the compiled body (index) -> its record; index 0 is the world
    std::vector<double> pending_;     // the pushes waiting for the next step, per compiled body: force, torque
    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;
    Real stepDt_ = 1.0_r / 60;
    bool dirty_ = true;
    mutable bool stale_ = false;      // a pose was written: the frames are not computed from it yet
};

} // namespace

std::unique_ptr<PhysicsWorld> makeMujocoWorld(const PhysicsSettings& settings, const Vector3& gravity, int) {
    return std::make_unique<MujocoWorld>(settings, gravity);
}

} // namespace ke
