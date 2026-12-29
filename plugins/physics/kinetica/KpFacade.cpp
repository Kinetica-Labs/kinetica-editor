// The facade over kinetica-physics (KpFacade.h): the only file of Kinetica that includes the engine. A body of ours is
// one engine body: its shapes become pieces placed in our body's frame and are joined into a compound, whose own frame -
// the centre of mass and the principal axes - is kept as `frame`, the engine body's pose in ours. A pose goes in and out
// through it. Given mass properties re-place the compound's parts about the frame they make. A joint's engine body a is
// our b and its b our a: the engine counts its hinge's angle and its drive's speed as its b relative to its a, our
// coordinate is frame a relative to frame b. The world in a joint is a still body of no shape at the origin, as is a
// mouse's hand's target. Window and robot worlds use Realtime unless the scene explicitly selects Exact.
#include "KpFacade.h"

#ifdef KE_KP_STEP_METHOD
#include <kphysics.hpp>
#else
#include <physics.h>
#include <body/CompoundBodyBuilder.h>
#include <body/PrincipalAxes.h>
#include <collision/PairFinder.h>
#include <math/WorkerPool.h>
#endif

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#ifdef KE_KP_GPU
#include "CubeBodies.h"
#include <condition_variable>
#include <future>
#include <thread>
#endif

namespace kpf {

namespace {

// kp has one pool per process. Resizing it stops workers, so only the first
// live world may choose its size. Hold this guard until all solvers are gone.
class PoolLease {
    inline static std::mutex mutex_;
    inline static int users_ = 0;
public:
    explicit PoolLease(int threads) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!users_) {
#ifdef KE_KP_GPU
            // The host driver's first use can resize the pool from KP_THREADS.
            // Initialize it before applying the editor setting, never mid-step.
            kp::gpu::CudaDriver::host();
#endif
            auto& pool = kp::WorkerPool::shared();
            const int count = std::clamp(threads, 1, 64);
            if (pool.threads() != count) pool.resize(count);
        }
        ++users_;
    }
    ~PoolLease() {
        std::lock_guard<std::mutex> lock(mutex_);
        --users_;
    }
    PoolLease(const PoolLease&) = delete;
    PoolLease& operator=(const PoolLease&) = delete;
};

#ifndef KE_KP_STEP_METHOD
// Legacy SoftStep needs a divisor of the requested substep count.
constexpr int contactUpdatesFor(int substeps) {
    for (int n = 4; n > 1; --n)
        if (substeps % n == 0) return n;
    return 1;
}

static_assert([] {
    for (int n = 1; n <= 64; ++n) {
        const int updates = contactUpdatesFor(n);
        if (updates < 1 || updates > 4 || n / updates * updates != n) return false;
    }
    return contactUpdatesFor(8) == 4 && contactUpdatesFor(6) == 3;
}(), "SoftStep must preserve every allowed substep count");
#endif

kp::Vector3 kv(const Vec& v) { return {v.x, v.y, v.z}; }
Vec fv(const kp::Vector3& v) { return {v.x, v.y, v.z}; }
kp::Quaternion kq(const Turn& q) { return kp::Quaternion{q.w, q.x, q.y, q.z}.unit(); }
Turn fq(const kp::Quaternion& q) { return {q.w, q.x, q.y, q.z}; }
kp::Vector3 times(double k, const kp::Vector3& v) { return {k * v.x, k * v.y, k * v.z}; }

// The mass solver supports point impulses, but no tether. Use the effective
// mass at the picked point, as in kinetica-physics/gpu/probe/CubeScenes.h.
// The editor supplies its own spring parameters and limits, in N and N m.
struct MousePull {
    Hand hand;
    kp::Vector3 local, target, force{}, torque{};

    static kp::Vector3 limited(kp::Vector3 value, double bound) {
        const double n = value.length();
        if (!(bound > 0) || !std::isfinite(n)) return {};
        return n > bound ? times(bound / n, value) : value;
    }

    void apply(kp::Body& body, double dt) {
        force = torque = {};
        if (!(dt > 0 && body.mass.inverseMass > 0 && hand.hertz > 0)) return;
        const auto q = body.orientation;
        const auto r = q.rotate(local), point = body.position + r;
        // Brake the free spin separately. The torque of a pull about the
        // centre of mass follows from the lever and is not a brake torque.
        const auto brake = limited(times(-1, body.angularMomentum), hand.maxTorque * dt);
        body.angularMomentum = body.angularMomentum + brake;
        const auto speed = body.linearVelocity() + body.angularVelocity().cross(r);
        const auto column = [&](kp::Vector3 e) {
            const auto spin = body.mass.inverseInertia.scaled(q.rotateInverse(r.cross(e)));
            return times(body.mass.inverseMass, e) + q.rotate(spin).cross(r);
        };
        const auto k = kp::Matrix3x3::fromColumns(column({1, 0, 0}), column({0, 1, 0}), column({0, 0, 1}));
        const double omega = 2 * 3.141592653589793 * hand.hertz;
        const double a = 2 * hand.dampingRatio + dt * omega, b = dt * omega * a;
        const auto error = speed + times(omega / a, point - target);
        const auto impulse = limited(times(-b / (1 + b), k.inverse() * error), hand.maxForce * dt);
        kp::applyImpulse(body, impulse, point);
        force = times(1 / dt, impulse);
        torque = times(1 / dt, brake);
    }
};

void velocity(kp::Body& b, const kp::Vector3& v, const kp::Vector3& spin) {
    const kp::MassProperties& m = b.mass;
    const kp::Vector3 moments{m.inverseInertia.x > 0 ? 1 / m.inverseInertia.x : 0, m.inverseInertia.y > 0 ? 1 / m.inverseInertia.y : 0,
                              m.inverseInertia.z > 0 ? 1 / m.inverseInertia.z : 0};
    b.linearMomentum = times(m.inverseMass > 0 ? 1 / m.inverseMass : 0, v);
    b.angularMomentum = b.orientation.rotate(moments.scaled(b.orientation.rotateInverse(spin)));
}

#ifdef KE_KP_GPU
// Keep the CUDA context on a dedicated thread for its entire lifetime, independent
// of other worlds and stereo inference. The client waits for each step to finish.
class MassWorker {
    using Solver = std::unique_ptr<kp::gpu::CubeSystem>;
    using Request = std::packaged_task<void(Solver&)>;
    std::mutex mutex_;
    std::condition_variable ready_;
    bool stop_ = false;
    Request next_;
    std::thread worker_;

    void loop() {
        Solver solver;
        for (;;) {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [this] { return stop_ || next_.valid(); });
            if (stop_) return;
            Request request = std::move(next_);
            lock.unlock();
            request(solver);
        }
    }

public:
    MassWorker() : worker_([this] { loop(); }) {}
    ~MassWorker() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        ready_.notify_one();
        worker_.join();
    }
    template<class F> void run(F step) {
        Request request(std::move(step));
        auto done = request.get_future();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            next_ = std::move(request);
        }
        ready_.notify_one();
        done.get();
    }
};
#endif

// The turn that takes `from` to `to`, as a rotation vector (axis times angle): what a kinematic body spins with.
kp::Vector3 turnBetween(const kp::Quaternion& from, const kp::Quaternion& to) {
    kp::Quaternion d = to * from.conjugate();
    if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z}; // the shorter way round
    const kp::Vector3 axis{d.x, d.y, d.z};
    const double s = axis.length();
    return s < 1e-12 ? kp::Vector3{} : times(2 * std::atan2(s, d.w) / s, axis);
}

// One shape as an engine body standing where it stands in our body's frame: the pieces a compound is made of.
bool piece(const Shape& s, double density, kp::Body& out, std::string& error) {
    switch (s.kind) {
    case Shape::Kind::Box: out = kp::Body::box(kv(s.half), density); break;
    case Shape::Kind::Sphere: out = kp::Body::sphere(s.radius, density); break;
    case Shape::Kind::Capsule: out = kp::Body::capsule(s.halfHeight, s.radius, density); break;
    case Shape::Kind::Cylinder: out = kp::Body::cylinder(s.halfHeight, s.radius, density); break;
    case Shape::Kind::Hull: {
        std::vector<kp::Vector3> points;
        for (const Vec& p : s.points) points.push_back(kv(p));
        if (points.size() < 4) return error = "the points make no solid hull", false;
        out = kp::Body::hull(points, density); // its pose: the hull's centre of mass and principal axes in the points' axes
        break;
    }
    case Shape::Kind::Mesh: { // a static floor of triangles; it comes placed already
        if (density != 0) return error = "a mesh collider is a static body's", false;
        kp::TriangleMesh mesh;
        const kp::Transform at{kv(s.position), kq(s.rotation)};
        for (const Vec& p : s.points) mesh.vertices.push_back(at.point(kv(p)));
        for (const auto& t : s.triangles) mesh.triangles.push_back({int(t[0]), int(t[1]), int(t[2])});
        if (mesh.vertices.size() < 3 || mesh.triangles.empty()) return error = "the mesh has no triangles", false;
        out = kp::CompoundBodyBuilder::ground(mesh);
        out.friction = s.friction, out.restitution = s.restitution;
        return true;
    }
    }
    const kp::Quaternion turn = kq(s.rotation);
    out.position = kv(s.position) + turn.rotate(out.position);
    out.orientation = turn * out.orientation;
    out.friction = s.friction, out.restitution = s.restitution;
    return true;
}

// A compound's parts placed about another frame of the same body (a given centre of mass or principal axes): each part
// where it stood, the bounding sphere about the new centre. The parts' tree, an index for many parts, is let go.
void reframe(kp::Body& body, const kp::Transform& to) {
    const kp::Transform from{body.position, body.orientation};
    auto parts = std::make_shared<std::vector<kp::Body::Part>>();
    double radius = 0;
    for (const kp::Body::Part& p : *body.parts) {
        const kp::Transform placed{from.point(p.placement.position), from.orientation * p.placement.orientation};
        parts->push_back({p.shape, to.relative(placed)});
        radius = std::max(radius, parts->back().placement.position.length() + p.shape->boundingRadius());
    }
    body.parts = std::move(parts);
    body.partTree = nullptr;
    body.shape = std::make_shared<kp::Sphere>(radius);
    body.position = to.position, body.orientation = to.orientation;
}

} // namespace

struct World::Inside {
    explicit Inside(int threads) : pool(threads) {}
    PoolLease pool;
    kp::World world;
    kp::BodyId ground{};       // the world in a joint: a still body of no shape at the origin
    std::vector<int> owner;    // ours by the engine's index; -1: the ground, a hand's target
    struct Entry {
        kp::BodyId id;
        kp::Transform frame; // the engine body's pose in our body's frame
        Body::Kind kind;
        double gravityScale = 1;
        bool alive = true;
        // A body of no shape goes as it is led by the facade, not by the engine: the engine reads the shape of every body
        // it moves (World::quiet) and has none to read. Its velocity and spin, world.
        kp::Vector3 led, ledSpin;
        bool poseChanged = false, velocityChanged = false, asleep = false;
    };
    std::vector<Entry> bodies; // ours, by our index
    struct Link {
        static constexpr size_t pull = size_t(-1); // facade handle only, no engine joint
        size_t index;              // in the engine's joints
        int a, b;                  // ours, -1 the world
        bool alive = true;
        kp::BodyId target{-1};     // a hand's: the still body it pulls towards
    };
    std::vector<Link> joints;
    std::map<int, MousePull> pulls;
    std::string engine = "kinetica-physics";
    bool rebuild = true;
#ifdef KE_KP_GPU
    std::unique_ptr<MassWorker> worker;
    kp::gpu::CubeSystem::Settings mass;
    void massStep(double dt);
#endif
    int substeps = 4;
    double lastStep = 0; // zero until the first step on the current geometry

    // Our frame's pose from the engine body's, and back.
    kp::Transform ours(const Entry& e) const {
        const kp::Body& b = world.body(e.id);
        const kp::Quaternion turn = b.orientation * e.frame.orientation.conjugate();
        return {b.position - turn.rotate(e.frame.position), turn};
    }
    static kp::Transform engines(const Entry& e, const kp::Vector3& position, const kp::Quaternion& turn) {
        return {position + turn.rotate(e.frame.position), turn * e.frame.orientation};
    }
    kp::BodyId engineBody(int ours) const { return ours >= 0 ? bodies[size_t(ours)].id : ground; }
    // A pose in our body's frame (the world's for -1) in the engine body's axes.
    kp::Transform inEngine(int ours, const kp::Transform& t) const { return ours >= 0 ? bodies[size_t(ours)].frame.relative(t) : t; }
    int ours(int engine) const { return engine >= 0 && size_t(engine) < owner.size() ? owner[size_t(engine)] : -1; }
    // A still body of no shape: the ground, a hand's target. The engine's index has no body of ours.
    kp::BodyId still(const kp::Vector3& at) {
        kp::Body b;
        b.position = at;
        const kp::BodyId id = world.addBody(b);
        owner.resize(size_t(id) + 1, -1);
        return id;
    }
    // A body of no mass led at a velocity and spin: by the engine when it has a shape, else by the facade's step.
    void lead(int i, const kp::Vector3& velocity, const kp::Vector3& spin) {
        Entry& e = bodies[size_t(i)];
        kp::Body& b = world.body(e.id);
        if (b.shape) b.drivenVelocity = velocity, b.drivenSpin = spin;
        else e.led = velocity, e.ledSpin = spin;
        e.velocityChanged = true;
    }
    bool moving(int i) const { return i >= 0 && size_t(i) < bodies.size() && bodies[size_t(i)].alive && bodies[size_t(i)].kind == Body::Kind::Dynamic; }
    // A sleeping body is massless while it sleeps: woken first, it takes what is put on it.
    kp::Body& woken(int i) {
        world.wake(bodies[size_t(i)].id);
        return world.body(bodies[size_t(i)].id);
    }
};

World::World(const Settings& s, const Vec& gravity) : in_(std::make_unique<Inside>(s.threads)) {
    in_->world.gravity = kv(gravity);
#ifdef KE_KP_STEP_METHOD
    const bool exact = s.solver == "exact";
    in_->world.method = exact ? kp::StepMethod::Exact : kp::StepMethod::Realtime;
    in_->world.settings.jointHertz = s.jointHertz;
    in_->world.settings.jointDamping = s.jointDamping;
    in_->engine += exact ? " (CPU: ExactStep)" : " (CPU: Realtime)";
#else
    in_->world.realtime = s.solver != "exact";
    in_->world.box3d = s.solver == "box_step";
    if (in_->world.box3d) in_->engine += " (CPU: BoxStep)";
    if (!in_->world.realtime) in_->engine += " (CPU: ExactStep)";
    in_->world.soft.contactHertz = s.contactHertz;
    in_->world.soft.contactDamping = s.contactDamping;
    in_->world.soft.jointHertz = s.jointHertz;
    in_->world.soft.jointDamping = s.jointDamping;
#endif
    in_->world.sleeping = s.sleeping;
    in_->substeps = s.substeps;
    in_->ground = in_->still({});
    if (s.gpu || s.solver == "mass") {
#ifdef KE_KP_STEP_METHOD
        in_->engine += " (mass solver unavailable)";
#elif defined(KE_KP_GPU)
        auto& m = in_->mass;
        m.onProcessor = !s.gpu;
        m.contactHertz = float(s.contactHertz);
        m.staticHertz = 2.f * m.contactHertz;
        m.dampingRatio = float(s.contactDamping);
        m.jointHertz = float(s.jointHertz);
        m.jointDampingRatio = float(s.jointDamping);
        m.sleepSpeed = s.sleeping ? .01f : 0.f;
        in_->worker = std::make_unique<MassWorker>();
        in_->engine += " (pending)";
#else
        in_->engine += " (CPU: built without CUDA)";
#endif
    }
}
World::~World() = default;

std::string World::engine() const { return in_->engine; }
int World::workerCount() const { return kp::WorkerPool::shared().threads(); }
#ifdef KE_KP_STEP_METHOD
World::StepInfo World::stepInfo() const {
    const auto& world = in_->world;
    return {world.report().segments, world.settings.jointHertz, world.settings.jointDamping};
}
#endif

bool World::massMode() const {
#ifdef KE_KP_GPU
    return bool(in_->worker);
#else
    return false;
#endif
}

bool World::gpuAvailable() {
#ifdef KE_KP_GPU
    try {
        const auto& driver = kp::gpu::CudaDriver::shared();
        kp::gpu::DeviceHandle device{};
        return &driver != &kp::gpu::CudaDriver::host() && driver.deviceGet(&device, 0) == 0;
    } catch (const std::exception&) {
        return false;
    }
#else
    return false;
#endif
}

int World::addBody(const Body& d, const std::vector<Shape>& shapes, std::string& error) {
    const bool dynamic = d.kind == Body::Kind::Dynamic;
    const double density = dynamic ? d.density : 0; // a body of no mass stands, or goes as it is led
    std::vector<kp::Body> pieces;
    for (const Shape& s : shapes) {
        kp::Body p;
        if (!piece(s, s.kind == Shape::Kind::Mesh ? 0 : density, p, error)) return -1;
        pieces.push_back(std::move(p));
    }
    kp::Body body = kp::CompoundBodyBuilder::compound(pieces);
    if (dynamic && (d.massGiven || d.centreGiven || d.inertiaGiven)) {
        if (d.massGiven && !(d.mass > 0)) return error = "the mass is not positive", -1;
        kp::MassProperties& m = body.mass;
        if (d.massGiven) { // the same shapes, heavier or lighter: their inertia scales with the mass unless it is given
            const double was = m.inverseMass > 0 ? 1 / m.inverseMass : d.mass;
            if (!d.inertiaGiven) m.inverseInertia = times(was / d.mass, m.inverseInertia);
            m.inverseMass = 1 / d.mass;
        }
        kp::Transform frame{body.position, body.orientation};
        if (d.centreGiven) frame.position = kv(d.centre);
        if (d.inertiaGiven) {
            double tensor[3][3];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) tensor[r][c] = d.inertia[size_t(r)][size_t(c)];
            const kp::PrincipalAxes axes = kp::PrincipalAxes::of(tensor);
            if (!(axes.moments.x > 0 && axes.moments.y > 0 && axes.moments.z > 0)) return error = "the inertia is not positive", -1;
            frame.orientation = axes.orientation;
            m.inverseInertia = {1 / axes.moments.x, 1 / axes.moments.y, 1 / axes.moments.z};
        }
        if (body.parts) reframe(body, frame);
        else body.position = frame.position, body.orientation = frame.orientation;
    }
    Inside::Entry e{kp::BodyId(0), {body.position, body.orientation}, d.kind, d.gravityScale, true};
    const kp::Transform at = Inside::engines(e, kv(d.position), kq(d.rotation));
    body.position = at.position, body.orientation = at.orientation;
    body.linearDamping = d.linearDamping, body.angularDamping = d.angularDamping;
    body.filter = {d.marks, d.ignores, d.group}; // the engine's filter, its words
    e.id = in_->world.addBody(body);
    in_->rebuild = true;
    in_->bodies.push_back(e);
    in_->lastStep = 0;
    const int index = int(in_->bodies.size()) - 1;
    in_->owner.resize(size_t(e.id) + 1, -1);
    in_->owner[size_t(e.id)] = index;
    setVelocity(index, d.velocity, d.spin);
    return index;
}

void World::removeBody(int i) {
    if (!alive(i)) return;
    Inside::Entry& e = in_->bodies[size_t(i)];
    kp::Body& b = in_->world.body(e.id);
    b = kp::Body{}; // shapeless and massless: it touches nothing and nothing moves it
    in_->lastStep = 0;
    e.alive = false;
    in_->rebuild = true;
    for (size_t j = 0; j < in_->joints.size(); ++j) // its joints go with it
        if (in_->joints[j].alive && (in_->joints[j].a == i || in_->joints[j].b == i)) removeJoint(int(j));
}

namespace {
// What drives a hinge's or a slider's one freedom: its limits, and a velocity motor holding `speed` with at most
// `maxForce`.
void drive(kp::SingleFreedomJoint& f, const Joint& j) {
    if (j.limited) f.lower = j.lower, f.upper = j.upper;
    f.holdSpeed = j.motor, f.driveSpeed = j.speed, f.driveStrength = j.maxForce;
}
} // namespace

int World::addJoint(const Joint& j, std::string& error) {
    if (!alive(j.a)) return error = "the joint's link a has no body", -1;
    if (j.b >= 0 && !alive(j.b)) return error = "the joint's link b has no body", -1;
    if (j.a == j.b) return error = "the joint holds a body to itself", -1;
#ifndef KE_KP_STEP_METHOD
    if (j.kind == Joint::Kind::Ball && j.limited) return error = "kinetica-physics has no cone limit for a ball joint", -1;
#endif
    kp::World& w = in_->world;
    const kp::BodyId A = in_->engineBody(j.b), B = in_->engineBody(j.a); // its a is our b, its b our a
    const kp::Transform onA = in_->inEngine(j.b, {kv(j.anchorB), kq(j.frameB)}), onB = in_->inEngine(j.a, {kv(j.anchorA), kq(j.frameA)});
    const kp::Body& b = w.body(B);
    const kp::Vector3 anchor = b.pose().point(onB.position), axis = (b.orientation * onB.orientation).rotate({1, 0, 0});
    kp::Joint* made = nullptr;
    switch (j.kind) {
    case Joint::Kind::Hinge: made = &w.addJoint<kp::HingeJoint>(A, B, anchor, axis); break;
    case Joint::Kind::Slider: made = &w.addJoint<kp::SliderJoint>(A, B, anchor, axis); break;
#ifdef KE_KP_STEP_METHOD
    case Joint::Kind::Cylinder: made = &w.addJoint<kp::CylindricalJoint>(A, B, anchor, axis); break;
    case Joint::Kind::Cardan: {
        const auto cross = (b.orientation * onB.orientation).rotate({0, 1, 0});
        made = &w.addJoint<kp::CardanJoint>(A, B, anchor, axis, cross);
        break;
    }
#else
    case Joint::Kind::Cylinder:
    case Joint::Kind::Cardan: return error = "joint unavailable on this kinetica-physics revision", -1;
#endif
    case Joint::Kind::Ball: {
        auto& ball = w.addJoint<kp::BallAndSocketJoint>(A, B, anchor);
#ifdef KE_KP_STEP_METHOD
        if (j.limited) ball.coneHalfAngle = std::clamp(j.upper, 0., double(kp::kPi));
#endif
        made = &ball;
        break;
    }
    case Joint::Kind::Fixed: made = &w.addJoint<kp::FixedJoint>(A, B, anchor); break;
    }
    // Its frames as ours give them, not as the bodies stand now: two parts joined apart come together.
    made->anchorA = onA.position, made->frameA = onA.orientation, made->anchorB = onB.position, made->frameB = onB.orientation;
    if (auto* f = dynamic_cast<kp::SingleFreedomJoint*>(made)) drive(*f, j);
    w.wake(A), w.wake(B);
    in_->rebuild = true;
    in_->joints.push_back({w.joints().size() - 1, j.a, j.b});
    return int(in_->joints.size()) - 1;
}

// The engine keeps every joint: a removed one is set between the ground and itself - two still bodies, which a joint
// holds nothing of -, and its drive and spring are let go.
void World::removeJoint(int i) {
    if (!jointAlive(i)) return;
    Inside::Link& l = in_->joints[size_t(i)];
    if (l.index == Inside::Link::pull) {
        in_->pulls.erase(i);
        l.alive = false;
        return;
    }
    kp::Joint& joint = in_->world.joint<kp::Joint>(l.index);
    const int a = joint.a, b = joint.b;
    if (auto* f = dynamic_cast<kp::SingleFreedomJoint*>(&joint)) f->holdSpeed = false, f->driveForce = 0;
    if (auto* t = dynamic_cast<kp::TetherJoint*>(&joint)) t->stiffness = t->damping = 0;
    joint.a = joint.b = int(in_->ground);
    in_->world.wake(kp::BodyId(a)), in_->world.wake(kp::BodyId(b));
    l.alive = false;
    in_->rebuild = true;
}
bool World::jointAlive(int i) const { return i >= 0 && size_t(i) < in_->joints.size() && in_->joints[size_t(i)].alive; }

void World::setMotor(int i, bool on, double speed, double maxForce) {
    if (!jointAlive(i) || in_->joints[size_t(i)].index == Inside::Link::pull) return;
    kp::Joint& joint = in_->world.joint<kp::Joint>(in_->joints[size_t(i)].index);
    if (auto* f = dynamic_cast<kp::SingleFreedomJoint*>(&joint)) {
        f->holdSpeed = on, f->driveSpeed = speed, f->driveStrength = maxForce;
        in_->world.wake(kp::BodyId(joint.a)), in_->world.wake(kp::BodyId(joint.b));
    }
}

// Keep the topology of a live CubeSystem unchanged across grab and release.
int World::addHand(const Hand& h, std::string& error) {
    if (!in_->moving(h.body)) return error = "only a moving body can be held", -1;
    const kp::BodyId held = in_->bodies[size_t(h.body)].id;
    in_->world.wake(held);
    if (massMode()) {
        const int handle = int(in_->joints.size());
        const auto local = in_->world.body(held).pose().localPoint(kv(h.point));
        in_->joints.push_back({Inside::Link::pull, -1, h.body});
        in_->pulls.emplace(handle, MousePull{h, local, kv(h.point)});
        return handle;
    }
    const double m = 1 / in_->world.body(held).mass.inverseMass, w = 2 * 3.141592653589793 * h.hertz;
    const kp::BodyId target = in_->still(kv(h.point));
    auto& tether = in_->world.addJoint<kp::TetherJoint>(target, held, kv(h.point), kv(h.point), m * w * w, 2 * h.dampingRatio * m * w);
#ifdef KE_KP_TETHER_LIMIT
    tether.maxForce = h.maxForce;
#else
    (void)tether;
#endif
    in_->rebuild = true;
    in_->joints.push_back({in_->world.joints().size() - 1, -1, h.body, true, target});
    return int(in_->joints.size()) - 1;
}
void World::moveHand(int i, const Vec& to, double dt) {
    if (!jointAlive(i) || !(dt > 0)) return;
    if (auto it = in_->pulls.find(i); it != in_->pulls.end()) {
        it->second.target = kv(to);
        return;
    }
    if (int(in_->joints[size_t(i)].target) < 0) return;
    in_->world.body(in_->joints[size_t(i)].target).position = kv(to); // the target, of no shape, is set where it is led
}
bool World::tryReaction(int i, Vec& force, Vec& torque) const {
    force = torque = {};
    if (!jointAlive(i)) return false;
    if (const auto it = in_->pulls.find(i); it != in_->pulls.end()) {
        force = fv(it->second.force);
        torque = fv(it->second.torque);
        return true;
    }
#ifdef KE_KP_JOINT_REACTION
    const size_t index = in_->joints[size_t(i)].index;
    const auto load = kp::reaction(in_->world, index);
    if (!load.known || !(load.duration > 0)) return false;
    // The engine reports the impulse on its a (our b) about its centre of mass.
    // Reverse the wrench and transport it to the anchor on its b (our a).
    const auto& joint = in_->world.joints()[index];
    const auto anchor = in_->world.body(kp::BodyId(joint.b)).pose().point(joint.anchorB);
    force = fv(times(-1 / load.duration, load.impulse));
    torque = fv(times(-1 / load.duration, load.angularImpulse + (load.point - anchor).cross(load.impulse)));
    return true;
#else
    return false;
#endif
}
bool World::alive(int i) const { return i >= 0 && size_t(i) < in_->bodies.size() && in_->bodies[size_t(i)].alive; }

State World::state(int i) const {
    State s;
    if (!alive(i)) return s;
    const Inside::Entry& e = in_->bodies[size_t(i)];
    const kp::Body& b = in_->world.body(e.id);
    const kp::Transform frame = in_->ours(e);
    s.position = fv(frame.position), s.rotation = fq(frame.orientation);
    s.centre = fv(b.position);
    s.awake = !e.asleep && !in_->world.asleep(e.id);
    if (e.kind != Body::Kind::Dynamic) {
        s.velocity = fv(b.shape ? b.drivenVelocity : e.led), s.spin = fv(b.shape ? b.drivenSpin : e.ledSpin);
        return s;
    }
    const kp::MassProperties& m = in_->world.mass(e.id); // a sleeping body's, as it will be awake
    s.velocity = fv(times(m.inverseMass, b.linearMomentum));
    s.spin = fv(b.orientation.rotate(m.inverseInertia.scaled(b.orientation.rotateInverse(b.angularMomentum))));
    s.mass = m.inverseMass > 0 ? 1 / m.inverseMass : 0;
    const kp::Vector3 moments{m.inverseInertia.x > 0 ? 1 / m.inverseInertia.x : 0, m.inverseInertia.y > 0 ? 1 / m.inverseInertia.y : 0,
                              m.inverseInertia.z > 0 ? 1 / m.inverseInertia.z : 0};
    for (int c = 0; c < 3; ++c) { // R diag(I) R^T, a column a world axis
        const kp::Vector3 axis{c == 0 ? 1.0 : 0.0, c == 1 ? 1.0 : 0.0, c == 2 ? 1.0 : 0.0};
        const kp::Vector3 col = b.orientation.rotate(moments.scaled(b.orientation.rotateInverse(axis)));
        s.inertia[0][size_t(c)] = col.x, s.inertia[1][size_t(c)] = col.y, s.inertia[2][size_t(c)] = col.z;
    }
    return s;
}

void World::setVelocity(int i, const Vec& v, const Vec& w) {
    if (!alive(i)) return;
    const Inside::Entry& e = in_->bodies[size_t(i)];
    if (e.kind != Body::Kind::Dynamic) {
        in_->lead(i, kv(v), kv(w));
        return;
    }
    velocity(in_->woken(i), kv(v), kv(w));
    in_->bodies[size_t(i)].velocityChanged = true;
}

// The momenta scaled with the mass: the velocity and the spin stay.
void World::setMass(int i, double mass) {
    if (!in_->moving(i) || !(mass > 0)) return;
    kp::Body& b = in_->woken(i);
    kp::MassProperties& m = b.mass;
    const double k = mass * m.inverseMass; // the new mass over the old
    if (!(k > 0)) return;
    m.inverseMass = 1 / mass;
    in_->rebuild = true;
    m.inverseInertia = times(1 / k, m.inverseInertia);
    b.linearMomentum = times(k, b.linearMomentum);
    b.angularMomentum = times(k, b.angularMomentum);
}

void World::setPose(int i, const Vec& p, const Turn& q) {
    if (!alive(i)) return;
    const Inside::Entry& e = in_->bodies[size_t(i)];
    if (e.kind == Body::Kind::Dynamic) in_->world.wake(e.id);
    const kp::Transform at = Inside::engines(e, kv(p), kq(q));
    kp::Body& b = in_->world.body(e.id);
    b.position = at.position, b.orientation = at.orientation;
    in_->lastStep = 0;
    in_->bodies[size_t(i)].poseChanged = true;
}

void World::wake(int i) {
    if (alive(i)) {
        in_->world.wake(in_->bodies[size_t(i)].id);
        in_->bodies[size_t(i)].velocityChanged = true;
    }
}
void World::applyForce(int i, const Vec& f, const Vec& p) {
    if (in_->moving(i)) kp::applyForce(in_->woken(i), kv(f), kv(p));
}
void World::applyTorque(int i, const Vec& t) {
    if (in_->moving(i)) kp::applyTorque(in_->woken(i), kv(t));
}
void World::applyImpulse(int i, const Vec& j, const Vec& p) {
    if (in_->moving(i)) {
        kp::applyImpulse(in_->woken(i), kv(j), kv(p));
        in_->bodies[size_t(i)].velocityChanged = true;
    }
}
void World::applyAngularImpulse(int i, const Vec& j) {
    if (!in_->moving(i)) return;
    kp::Body& b = in_->woken(i);
    b.angularMomentum = b.angularMomentum + kv(j);
    in_->bodies[size_t(i)].velocityChanged = true;
}

void World::moveKinematic(int i, const Vec& p, const Turn& q, double dt) {
    if (!alive(i) || !(dt > 0) || in_->bodies[size_t(i)].kind != Body::Kind::Kinematic) return;
    const Inside::Entry& e = in_->bodies[size_t(i)];
    const kp::Transform to = Inside::engines(e, kv(p), kq(q));
    const kp::Body& b = in_->world.body(e.id);
    in_->lead(i, times(1 / dt, to.position - b.position), times(1 / dt, turnBetween(b.orientation, to.orientation)));
}

bool World::castRay(const Vec& from, const Vec& to, Hit& hit, int ignore) const {
    const kp::Vector3 start = kv(from), way = kv(to) - kv(from);
    const double reach = way.length();
    if (!(reach > 0)) return false;
    const kp::Body* skipped = alive(ignore) ? &in_->world.body(in_->bodies[size_t(ignore)].id) : nullptr;
    const kp::RayHit h = kp::castRay(in_->world.bodies(), kp::Ray{start, times(1 / reach, way), reach}, skipped);
    if (!h || in_->ours(h.body) < 0) return false;
    hit.body = in_->ours(h.body), hit.distance = h.distance, hit.point = fv(h.point), hit.normal = fv(h.normal);
    return true;
}

// A segment can end in an impact and the bodies can already be apart by the
// end of the frame. Only current touching parts may publish a contact.
std::vector<Contact> World::contacts(int body) const {
    std::vector<Contact> out;
    const kp::World& w = in_->world;
#ifdef KE_KP_POINT_FORCES
    using Parts = std::array<int, 4>;
    const auto parts = [](int a, int b, int pa, int pb) {
        return a <= b ? Parts{a, b, pa, pb} : Parts{b, a, pb, pa};
    };
    std::map<Parts, const kp::ContactPair*> loaded;
    kp::ContactForces forces;
    if (in_->lastStep > 0) {
        for (const auto& f : kp::contactForces(w)) {
            forces[{int(f.a), int(f.b), f.point, f.partA, f.partB}].normal = f.normalForce;
            loaded.emplace(parts(int(f.a), int(f.b), f.partA, f.partB), nullptr);
        }
        forces.order();
        // Only the solver manifold has matching point IDs. Never join those
        // IDs to an independently generated PairFinder manifold.
        if (!loaded.empty()) {
            for (const auto& solved : kp::StepObserver::contactPairs(w)) {
                auto it = loaded.find(parts(solved.a, solved.b, solved.partA, solved.partB));
                if (it != loaded.end()) it->second = &solved;
            }
        }
    }
    // Exact removes sleeping masses. Restore them on a copy so the geometry
    // query still sees contacts against static supports without waking anyone.
    std::vector<kp::Body> awake;
    if (w.method == kp::StepMethod::Exact && w.report().asleep) {
        awake = w.bodies();
        for (size_t i = 0; i < awake.size(); ++i) awake[i].mass = w.mass(kp::BodyId(i));
    }
    const auto& bodies = awake.empty() ? w.bodies() : awake;
#elif !defined(KE_KP_STEP_METHOD)
    const kp::ContactForces& forces = kp::StepObserver::cachedContactForces(w);
#endif
#ifndef KE_KP_POINT_FORCES
    const auto& bodies = w.bodies();
#endif
    for (const auto& current : kp::PairFinder(bodies, w.gravity).pairs(0, w.joints())) {
        if (!current.inContact()) continue;
#ifdef KE_KP_POINT_FORCES
        const bool known = in_->lastStep > 0 && (w.method != kp::StepMethod::Exact ||
            (!w.asleep(kp::BodyId(current.a)) && !w.asleep(kp::BodyId(current.b))));
        const auto it = loaded.find(parts(current.a, current.b, current.partA, current.partB));
        const auto* solved = known && it != loaded.end() ? it->second : nullptr;
        const auto& pair = solved ? *solved : current;
#else
        const auto& pair = current;
#endif
        const int a = in_->ours(pair.a), b = in_->ours(pair.b);
        if (a < 0 || b < 0 || (body >= 0 && a != body && b != body)) continue;
        for (int k = 0; k < pair.manifold.count; ++k) {
            const kp::ContactPoint& p = pair.manifold.points[size_t(k)];
            if (p.separation > kp::kContactDistance) continue; // a point that will touch next, not one that does
            Contact point{a, b, fv(times(0.5, p.onA + p.onB)), fv(pair.manifold.normal), -p.separation};
#ifdef KE_KP_STEP_METHOD
            point.impulseKnown = false;
#ifdef KE_KP_POINT_FORCES
            if (known) point.endNormalForce = 0.0;
            if (solved) {
                const auto* f = forces.find({pair.a, pair.b, p.id, pair.partA, pair.partB});
                if (f != forces.end()) point.endNormalForce = f->second.normal;
            }
#endif
#else
            const auto* f = forces.find({pair.a, pair.b, p.id, pair.partA, pair.partB});
            if (f != forces.end()) point.impulse = f->second.normal * in_->lastStep;
#endif
            out.push_back(point);
        }
    }
    return out;
}

void World::setGravity(const Vec& g) {
    in_->world.gravity = kv(g);
    in_->rebuild = true;
}

#ifdef KE_KP_GPU
void World::Inside::massStep(double dt) {
    worker->run([&](std::unique_ptr<kp::gpu::CubeSystem>& solver) {
        if (rebuild || !solver || mass.substeps != world.soft.substeps) {
            solver.reset();
            mass.substeps = world.soft.substeps;
            mass.gravity[0] = float(world.gravity.x);
            mass.gravity[1] = float(world.gravity.y);
            mass.gravity[2] = float(world.gravity.z);
            std::vector<int> led;
            for (const Entry& e : bodies)
                if (e.alive && e.kind == Body::Kind::Kinematic && world.body(e.id).shape) led.push_back(int(e.id));
            solver = std::make_unique<kp::gpu::CubeSystem>(world.bodies(), mass, world.joints(), led);
            const bool host = mass.onProcessor || &kp::gpu::CudaDriver::shared() == &kp::gpu::CudaDriver::host();
            engine = host ? "kinetica-physics (mass CPU)" : "kinetica-physics (GPU: " + solver->deviceName() + ")";
            rebuild = false;
        }
        auto& moving = solver->bodies();
        for (const Entry& e : bodies) {
            if (!e.alive) continue;
            const kp::Body& b = world.body(e.id);
            if (e.poseChanged) moving.setPose(int(e.id), b.position, b.orientation);
            if (e.velocityChanged && (!b.isStatic() || (e.kind == Body::Kind::Kinematic && b.shape)))
                moving.setVelocity(int(e.id), b.linearVelocity(), b.angularVelocity());
            if (kp::isForced(b)) moving.applyForce(int(e.id), {b.force, b.torque});
        }
        for (const Link& j : joints) {
            if (!j.alive || j.index == Link::pull) continue;
            if (const auto* motor = world.joints()[j.index].singleFreedom())
                solver->setDrive(int(j.index), motor->holdSpeed, float(motor->driveSpeed), float(motor->driveStrength));
        }
        solver->step(float(dt));
        // Publish only a completed device step. Sensors, ray casts and the renderer
        // all consume this same centre-of-mass state. No second World::step.
        const auto& states = moving.states();
        for (Entry& e : bodies) {
            if (!e.alive) continue;
            e.poseChanged = e.velocityChanged = false;
            kp::Body& b = world.body(e.id);
            if (e.kind == Body::Kind::Static || (e.kind == Body::Kind::Kinematic && !b.shape)) continue;
            const auto& s = states[size_t(e.id)];
            b.position = {s.position[0], s.position[1], s.position[2]};
            b.orientation = kp::Quaternion{s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]}.unit();
            if (e.kind == Body::Kind::Dynamic) {
                velocity(b, {s.velocity[0], s.velocity[1], s.velocity[2]}, {s.spin[0], s.spin[1], s.spin[2]});
                b.force = b.torque = {};
                e.asleep = s.asleep;
            }
        }
    });
}
#endif

void World::step(double dt, int substeps) {
    // Change the published body's momentum exactly once. The existing upload
    // of velocity edits wakes the device island. A device failure can continue
    // from this same state on the CPU without injecting a second impulse.
    for (auto& pair : in_->pulls) {
        MousePull& pull = pair.second;
        const int i = pull.hand.body;
        pull.apply(in_->woken(i), dt);
        in_->bodies[size_t(i)].velocityChanged = true;
    }
    // The engine has one gravity for all: a body that takes more or less of it gets the difference as a force.
    for (size_t i = 0; i < in_->bodies.size(); ++i)
        if (in_->moving(int(i)) && in_->bodies[i].gravityScale != 1 && !in_->world.asleep(in_->bodies[i].id)) {
            kp::Body& b = in_->world.body(in_->bodies[i].id);
            kp::applyForce(b, times((in_->bodies[i].gravityScale - 1) / b.mass.inverseMass, in_->world.gravity), b.position);
        }
    for (Inside::Entry& e : in_->bodies) // the bodies of no shape the facade leads
        if (e.alive && e.kind == Body::Kind::Kinematic && !in_->world.body(e.id).shape) {
            kp::Body& b = in_->world.body(e.id);
            b.position = b.position + times(dt, e.led);
            b.orientation = (kp::Quaternion::fromRotationVector(times(dt, e.ledSpin)) * b.orientation).unit();
        }
#ifdef KE_KP_STEP_METHOD
    in_->world.settings.substeps = substeps > 0 ? substeps : in_->substeps;
#else
    in_->world.soft.substeps = substeps > 0 ? substeps : in_->substeps;
    in_->world.soft.contactUpdates = contactUpdatesFor(in_->world.soft.substeps);
#endif
#ifdef KE_KP_GPU
    if (in_->worker) {
        try {
            in_->massStep(dt);
            in_->lastStep = dt;
            return;
        } catch (const std::exception& error) {
            // Unsupported shapes/joints or a driver failure: resume at the last
            // complete snapshot and surface the reason through sim_state.engine.
            in_->worker.reset();
            for (auto& e : in_->bodies) e.asleep = false;
            in_->engine = std::string("kinetica-physics (CPU: ") + error.what() + ")";
        }
    }
#endif
    in_->world.step(dt);
    in_->lastStep = dt;
}

} // namespace kpf
