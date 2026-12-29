// The physics boundary (src/physics) against exact answers, on every engine built in (physicsEngines(): main.cpp runs
// the list once an engine, physicsTestsOn telling which) - the numbers below are Box3D's. A falling ball's speed is g t to
// the last bits of float (semi-implicit Euler updates the speed first), its height within the
// integrator's first-order error. A torque about a principal axis spins a box at tau t / I - the
// inertia Box3D computes from the shape's volume, and one given by hand, which the state reports in the
// world's axes. A pendulum's period is the
// compound pendulum's 2 pi sqrt(I / (m g L)). The frames' conventions: a hinge's limit stops the swing
// on the side our coordinate says - softly, overshooting less with stiffer joints - and its motor
// turns it the way ours counts. A ray meets a box's top at
// its distance, past a ball it is told to ignore. A box on the floor is carried by contacts summing to
// m g; a hanging bob's joint pulls up with m g. A cantilever of welded boxes sags, less with stiffer
// joints and more substeps - the numbers go to docs/box3d-backend.md. Two worlds built alike stay
// equal to the bit.
#include "TestRunner.h"

#include "physics/PhysicsWorld.h"

#include <chrono>
#include <cmath>
#include <cstdio>

using namespace ke;

namespace {

const Real kDt = 1.0_r / 60;
const Vector3 kGravity(0, -9.81_r, 0);
std::string gEngine; // the engine the tests run on now

// The settings of a world on that engine.
PhysicsSettings on() {
    PhysicsSettings s;
    s.engine = gEngine;
    return s;
}

// A world at the scene's default settings (PhysicsSettings), or at given substeps and joint stiffness.
std::unique_ptr<PhysicsWorld> world(const Vector3& gravity = kGravity, int substeps = 0, Real jointHertz = 0) {
    PhysicsSettings s = on();
    s.sleeping = false;
    if (substeps) s.substeps = substeps, s.contactHertz = std::min(s.contactHertz, Real(15 * substeps));
    if (jointHertz > 0) s.jointHertz = jointHertz;
    return makePhysicsWorld(s, gravity);
}

ShapeDesc sphere(Real r) {
    ShapeDesc s;
    s.kind = ShapeDesc::Kind::Sphere;
    s.radius = r;
    return s;
}

ShapeDesc box(const Vector3& half) {
    ShapeDesc s;
    s.kind = ShapeDesc::Kind::Box;
    s.halfExtents = half;
    return s;
}

int body(PhysicsWorld& w, const Vector3& at, const std::vector<ShapeDesc>& shapes, BodyDesc::Type type = BodyDesc::Type::Dynamic,
         Real density = 1000, const Quaternion& turn = Quaternion()) {
    BodyDesc d;
    d.type = type, d.position = at, d.rotation = turn, d.density = density;
    std::string error;
    const int b = w.addBody(d, shapes, error);
    if (b < 0) std::printf("  addBody: %s\n", error.c_str());
    return b;
}

// Our hinge turns about its frames' x: frames that put x along the world's z swing in the xy plane.
const Quaternion kXonZ = Quaternion::fromTwoVectors({1, 0, 0}, {0, 0, 1});

// A bob of radius r on a massless arm of length L from a pivot at `pivot`, turned theta about z.
struct Pendulum {
    int bob = -1, joint = -1;
    Real mass = 0, inertia = 0; // about the pivot
};
Pendulum pendulum(PhysicsWorld& w, const Vector3& pivot, Real L, Real r, Real theta, bool limited = false, Real lower = 0, Real upper = 0) {
    Pendulum p;
    const Quaternion turn = Quaternion::fromAxisAngle({0, 0, 1}, theta);
    p.bob = body(w, pivot + turn.rotate(Vector3(0, -L, 0)), {sphere(r)}, BodyDesc::Type::Dynamic, 8000, turn);
    p.mass = w.state(p.bob).mass;
    p.inertia = 0.4_r * p.mass * r * r + p.mass * L * L;
    JointDesc j;
    j.type = JointType::Hinge, j.a = p.bob, j.b = -1;
    j.anchorA = Vector3(0, L, 0), j.anchorB = pivot;
    j.frameA = j.frameB = kXonZ;
    j.limited = limited, j.lower = lower, j.upper = upper;
    std::string error;
    p.joint = w.addJoint(j, error);
    if (p.joint < 0) std::printf("  addJoint: %s\n", error.c_str());
    return p;
}

// Our coordinate of the pendulum's hinge: frame a relative to frame b, the turn about x.
Real hingeAngle(const PhysicsWorld& w, const Pendulum& p, const Vector3& pivot, Real L) {
    const BodyState s = w.state(p.bob);
    Real c[6];
    frameCoordinates(s.position + s.rotation.rotate(Vector3(0, L, 0)), s.rotation * kXonZ, pivot, kXonZ, c);
    return c[DofRx];
}

} // namespace

void physicsTestsOn(const std::string& engine) { gEngine = engine; }

// The engine a world is built on is the one its settings name; a scene that names none gets the first of the table.
void testPhysicsEngineNamed() {
    const std::string made = makePhysicsWorld(on(), kGravity)->engine(), first = makePhysicsWorld(PhysicsSettings{}, kGravity)->engine();
    const std::string firstAgain = makePhysicsWorld(PhysicsSettings{physicsEngines().front()}, kGravity)->engine();
    std::printf("  %s: a world of «%s»; none named: «%s»\n", gEngine.c_str(), made.c_str(), first.c_str());
    CHECK(!made.empty() && first == firstAgain, "a scene naming no engine did not get the first of the table");
}

void testPhysicsFreeFall() {
    auto w = world();
    const int ball = body(*w, {0, 10, 0}, {sphere(0.1_r)});
    for (int k = 0; k < 60; ++k) w->step(kDt);
    const BodyState s = w->state(ball);
    const Real t = 1, exact = 10 - 0.5_r * 9.81_r * t * t, h = kDt / Real(PhysicsSettings{}.substeps);
    std::printf("  after 1 s: v = %.6f m/s (-g t = -9.81), y = %.4f m (exact %.4f, first-order error bound g h t = %.4f)\n",
                double(s.velocity.y), double(s.position.y), double(exact), double(9.81_r * h * t));
    CHECK(std::fabs(s.velocity.y + 9.81_r) < 1e-4_r, "the speed after 1 s is %f, not -9.81", double(s.velocity.y));
    CHECK(std::fabs(s.position.y - exact) <= 9.81_r * h * t, "the height %f is off the parabola %f by more than g h t", double(s.position.y), double(exact));
}

// What the force operations of the world stand on: an impulse is momentum at once, at the centre, with no spin, and wakes;
// a force is consumed by the step that follows it (not carried over) and accumulates before it.
void testPhysicsImpulseAndForce() {
    auto w = makePhysicsWorld(on(), Vector3(0.0_r));
    const int b = body(*w, {0, 5, 0}, {box({0.1_r, 0.2_r, 0.3_r})});
    const Real m = w->state(b).mass;
    for (int k = 0; k < 600 && w->state(b).awake; ++k) w->step(kDt);
    CHECK(!w->state(b).awake, "a body at rest in zero gravity falls asleep");
    w->applyImpulse(b, {0, 3, 0}, w->state(b).centre);
    const BodyState hit = w->state(b);
    CHECK(std::fabs(hit.velocity.y - 3 / m) < 1e-4_r * (3 / m) && length(hit.angularVelocity) < 1e-6_r && hit.awake,
          "an impulse of 3 N s: v = %f (%f), no spin, awake", double(hit.velocity.y), double(3 / m));
    auto f = world(Vector3(0.0_r));
    const int c = body(*f, {0, 5, 0}, {box({0.1_r, 0.2_r, 0.3_r})});
    f->applyForce(c, {0, 6, 0}, f->state(c).centre);
    f->step(kDt);
    const Real once = f->state(c).velocity.y;
    f->step(kDt);
    CHECK(std::fabs(once - 6 * kDt / m) < 1e-4_r * once && f->state(c).velocity.y == once, "a force acts over the step that follows it only: %f then %f", double(once), double(f->state(c).velocity.y));
    f->applyForce(c, {0, 6, 0}, f->state(c).centre);
    f->applyForce(c, {0, 6, 0}, f->state(c).centre);
    f->step(kDt);
    CHECK(std::fabs(f->state(c).velocity.y - once - 12 * kDt / m) < 1e-4_r * once, "two forces before a step add up: %f", double(f->state(c).velocity.y - once));
}

// What a picture of the world reads of a body (pose) is the state's place, turn and sleep, and whether it moves: the engine may answer it
// cheaper than a whole state (a snapshot of a hundred thousand bodies reads one a frame), never otherwise.
void testPhysicsPose() {
    auto w = world(Vector3(0, -9.81_r, 0));
    const int fall = body(*w, {0.3_r, 5, 0}, {box({0.1_r, 0.2_r, 0.3_r})});
    const int floor = body(*w, {0, -0.5_r, 0}, {box({5, 0.5_r, 5})}, BodyDesc::Type::Static);
    for (int k = 0; k < 30; ++k) w->step(kDt);
    for (int b : {fall, floor}) {
        const BodyPose p = w->pose(b);
        const BodyState s = w->state(b);
        const Real off = length(p.position - s.position), turn = std::fabs(p.rotation.w - s.rotation.w) + std::fabs(p.rotation.x - s.rotation.x) +
                                                                std::fabs(p.rotation.y - s.rotation.y) + std::fabs(p.rotation.z - s.rotation.z);
        CHECK(off < 1e-6_r && turn < 1e-6_r && p.awake == s.awake && p.movable == (s.mass > 0), "body %d: the pose is not the state's (place off by %g, turn by %g)", b, double(off), double(turn));
    }
    CHECK(w->pose(fall).movable && !w->pose(floor).movable, "a falling box moves and the floor does not");
    std::printf("  %s: the pose of a falling box and of the floor is their state's\n", gEngine.c_str());
}

void testPhysicsTorque() {
    auto w = world(Vector3(0.0_r));
    const int computed = body(*w, {0, 0, 0}, {box({0.1_r, 0.2_r, 0.3_r})});
    BodyDesc d;
    d.position = {2, 0, 0};
    d.massGiven = d.centreGiven = d.inertiaGiven = true, d.mass = 2;
    d.inertia.m[0][0] = 0.5_r, d.inertia.m[1][1] = 0.7_r, d.inertia.m[2][2] = 0.9_r;
    std::string error;
    const int given = w->addBody(d, {box({0.1_r, 0.1_r, 0.1_r})}, error);
    for (int k = 0; k < 60; ++k) {
        w->applyTorque(computed, {1, 0, 0});
        w->applyTorque(given, {0, 0, 1});
        w->step(kDt);
    }
    const Real m = w->state(computed).mass, Ixx = m / 12 * (0.4_r * 0.4_r + 0.6_r * 0.6_r);
    const Real spun = w->state(computed).angularVelocity.x, spunGiven = w->state(given).angularVelocity.z;
    std::printf("  box 0.2 x 0.4 x 0.6 m of 1000 kg/m^3: m = %.4f kg (48), after 1 s at 1 N m: %.6f rad/s (1 / Ixx = %.6f); "
                "given I_zz = 0.9: %.6f rad/s (%.6f)\n", double(m), double(spun), double(1 / Ixx), double(spunGiven), 1 / 0.9);
    CHECK(std::fabs(m - 48) < 1e-3_r, "the box's mass %f is not its volume times its density, 48 kg", double(m));
    CHECK(std::fabs(spun * Ixx - 1) < 1e-3_r, "the box spins at %f, not tau t / I = %f", double(spun), double(1 / Ixx));
    CHECK(std::fabs(spunGiven * 0.9_r - 1) < 1e-3_r && given >= 0, "the given inertia spins at %f, not 1 / 0.9", double(spunGiven));
    // The state's inertia is about the centre in the world's axes: a spin about x keeps I_xx, about z I_zz.
    const Matrix3x3 I = w->state(computed).inertia, Ig = w->state(given).inertia;
    CHECK(std::fabs(I.m[0][0] - Ixx) < 1e-3_r * Ixx && std::fabs(Ig.m[2][2] - 0.9_r) < 1e-4_r,
          "the state's world inertia I_xx = %f (%f), given I_zz = %f (0.9)", double(I.m[0][0]), double(Ixx), double(Ig.m[2][2]));
}

void testPhysicsPendulum() {
    auto w = world();
    const Vector3 pivot(0, 2, 0);
    const Real L = 1, r = 0.05_r;
    const Pendulum p = pendulum(*w, pivot, L, r, 0.05_r);
    const Real expected = 2 * kPi * std::sqrt(p.inertia / (p.mass * 9.81_r * L));
    // Upward zero crossings of the angle, interpolated within a step: their spacing is the period.
    std::vector<Real> crossings;
    Real last = hingeAngle(*w, p, pivot, L);
    for (int k = 1; k <= 60 * 8; ++k) {
        w->step(kDt);
        const Real now = hingeAngle(*w, p, pivot, L);
        if (last < 0 && now >= 0) crossings.push_back((Real(k - 1) + last / (last - now)) * kDt);
        last = now;
    }
    const Real period = crossings.size() >= 2 ? (crossings.back() - crossings.front()) / Real(crossings.size() - 1) : 0;
    std::printf("  bob of %.3f kg at L = 1 m, 0.05 rad: period %.5f s over %zu swings (compound pendulum %.5f s, %.3f %%)\n",
                double(p.mass), double(period), crossings.size() - 1, double(expected), double(100 * (period / expected - 1)));
    CHECK(p.joint >= 0 && std::fabs(period / expected - 1) < 0.005_r, "the period %f is not 2 pi sqrt(I / m g L) = %f", double(period), double(expected));
}

// The least angle of a 4 kg bob on a 1 m arm released at 1 rad against a lower limit of -0.3 rad.
Real limitedSwing(int substeps, Real hertz) {
    auto w = world(kGravity, substeps, hertz);
    const Vector3 pivot(0, 2, 0);
    const Pendulum p = pendulum(*w, pivot, 1, 0.05_r, 1.0_r, true, -0.3_r, 1.2_r);
    Real least = 1;
    for (int k = 0; k < 120; ++k) {
        w->step(kDt);
        least = std::min(least, hingeAngle(*w, p, pivot, 1));
    }
    return least;
}

void testPhysicsHingeConventions() {
    const Real least = limitedSwing(4, 60), firm = limitedSwing(16, 240);
    auto free = world(Vector3(0.0_r));
    const int disc = body(*free, {0, 0, 0}, {sphere(0.2_r)});
    JointDesc j;
    j.type = JointType::Hinge, j.a = disc, j.b = -1;
    j.frameA = j.frameB = kXonZ;
    j.motor = true, j.motorSpeed = 2, j.maxMotorForce = 10;
    std::string error;
    const int motor = free->addJoint(j, error);
    for (int k = 0; k < 60; ++k) free->step(kDt);
    const Real spin = free->state(disc).angularVelocity.z;
    std::printf("  released at 1 rad against a limit at -0.3 rad (free it would reach -1): least angle %.4f rad (4 substeps, 60 Hz), "
                "%.4f rad (16, 240 Hz); a motor at +2 rad/s about our x (world z): %.4f rad/s, its torque %.4f N m\n", double(least),
                double(firm), double(spin), double(free->motorForce(motor)));
    CHECK(least < -0.29_r && least > -0.6_r && firm > least, "the swing stopped at %f (%f stiffer): not at the lower limit -0.3 of our "
          "coordinate, or a stiffer joint overshot more", double(least), double(firm));
    CHECK(motor >= 0 && std::fabs(spin - 2) < 1e-3_r, "the motor turns the disc at %f about z, not +2 (the sign of our coordinate)", double(spin));
}

void testPhysicsRays() {
    auto w = world();
    body(*w, {0, 0, 0}, {box({0.5_r, 0.5_r, 0.5_r})}, BodyDesc::Type::Static);
    const int ball = body(*w, {0, 2, 0}, {sphere(0.25_r)});
    BodyHit first, past;
    const bool hit = w->castRay({0, 3, 0}, {0, -3, 0}, first);
    const bool hitPast = w->castRay({0, 3, 0}, {0, -3, 0}, past, ball);
    std::printf("  a ray down from y = 3: the ball at %.5f m (0.75), ignoring it the box's top at %.5f m (2.5), normal (%.2f, %.2f, %.2f)\n",
                double(first.distance), double(past.distance), double(past.normal.x), double(past.normal.y), double(past.normal.z));
    CHECK(hit && first.body == ball && std::fabs(first.distance - 0.75_r) < 1e-4_r, "the ray did not meet the ball at 0.75 m: %f", double(first.distance));
    CHECK(hitPast && past.body != ball && std::fabs(past.distance - 2.5_r) < 1e-4_r && past.normal.y > 0.999_r,
          "past the ball the ray did not meet the box's top at 2.5 m: %f", double(past.distance));
    BodyHit none;
    CHECK(!w->castRay({5, 3, 0}, {5, -3, 0}, none), "a ray past everything met something");
}

#ifdef KE_KP_POINT_FORCES
void testPhysicsEndForces() {
    for (const std::string solver : {"box_step", "exact"}) {
        PhysicsSettings settings = on();
        settings.solver = solver;
        settings.sleeping = true;
        auto w = makePhysicsWorld(settings, Vector3(0.0_r));
        body(*w, {0, -0.5_r, 0}, {box({5, 0.5_r, 5})}, BodyDesc::Type::Static);
        const int crate = body(*w, {0, 0.2_r, 0}, {box({0.2_r, 0.2_r, 0.2_r})});
        const auto check = [&](bool available, Real expected) {
            const auto points = w->contactsOf(crate);
            CHECK(points.size() == 4, "%s: expected four support points, got %zu", solver.c_str(), points.size());
            Real total = 0;
            for (const auto& c : points) {
                CHECK(!c.impulseKnown && c.endNormalForce.has_value() == available, "%s: wrong load kind", solver.c_str());
                total += c.endNormalForce.value_or(0);
            }
            if (available)
                CHECK(std::fabs(total - expected) < 0.01_r, "%s: %g N, expected %g N", solver.c_str(), double(total), double(expected));
        };
        check(false, 0);
        w->step(kDt);
        check(true, 0);
        w->setGravity(kGravity);
        for (int k = 0; k < 120; ++k) w->step(kDt);
        CHECK(!w->state(crate).awake, "%s: the box never slept", solver.c_str());
        check(solver == "box_step", 64 * 9.81_r);
        CHECK(!w->state(crate).awake, "a force query woke the sleeping body");
        w->setPose(crate, {0, 1, 0}, Quaternion());
        CHECK(w->contactsOf(crate).empty(), "stale support after moving the box");
    }
}
#endif

void testPhysicsWeightOnContacts() {
    auto w = world();
    body(*w, {0, -0.5_r, 0}, {box({5, 0.5_r, 5})}, BodyDesc::Type::Static);
    const int crate = body(*w, {0, 0.2_r, 0}, {box({0.2_r, 0.2_r, 0.2_r})});
    for (int k = 0; k < 120; ++k) w->step(kDt);
    Real support = 0;
    int points = 0;
    bool known = true;
    for (const ContactPoint& c : w->contacts()) {
        if (c.a != crate && c.b != crate) continue;
        if (const auto force = c.normalForce(kDt)) support += *force;
        else known = false;
        ++points;
    }
    Real own = 0;
    int ownPoints = 0;
    for (const ContactPoint& c : w->contactsOf(crate)) {
        if (const auto force = c.normalForce(kDt)) own += *force;
        else known = false;
        ++ownPoints;
    }
    CHECK(ownPoints == points && std::fabs(own - support) < 1e-4_r, "contactsOf(crate) is not the crate's share of contacts()");
    CHECK(points >= 3, "%d contact points under a box at rest", points);
    CHECK(known, "the engine does not publish loads for the %d support points", points);
    if (!known) return;
    const Real weight = w->state(crate).mass * 9.81_r;
    std::printf("  a crate of %.2f kg at rest: %d contact points carry %.4f N (m g = %.4f N); its own contacts: %d points, %.4f N\n",
                double(w->state(crate).mass), points, double(support), double(weight), ownPoints, double(own));
    CHECK(std::fabs(support / weight - 1) < 0.01_r, "the contacts carry %f N, not m g = %f N", double(support), double(weight));
}

void testPhysicsJointReaction() {
    auto w = world();
    const Vector3 pivot(0, 2, 0);
    const Pendulum p = pendulum(*w, pivot, 1, 0.05_r, 0);
    for (int k = 0; k < 60; ++k) w->step(kDt);
    Vector3 force, torque;
    w->reaction(p.joint, force, torque);
    const Real weight = p.mass * 9.81_r;
    std::printf("  a hanging bob of %.3f kg: the joint pulls it with (%.4f, %.4f, %.4f) N (m g = %.4f N up), torque |%.2e| N m\n",
                double(p.mass), double(force.x), double(force.y), double(force.z), double(weight), double(length(torque)));
    CHECK(std::fabs(force.y / weight - 1) < 0.01_r && std::fabs(force.x) < 1e-3_r * weight, "the joint's force %f is not m g up", double(force.y));
}

// A plate spun at 7 rad/s on a frictionless hinge, nothing driving it: after 5 s it spins as fast.
void testPhysicsHingeCoasts() {
    auto w = world(Vector3(0.0_r));
    BodyDesc d;
    d.position = {0.2_r, 1, 0}, d.velocity = {0, 1.4_r, 0}, d.angularVelocity = {0, 0, 7};
    std::string error;
    const int plate = w->addBody(d, {box({0.2_r, 0.02_r, 0.2_r})}, error);
    JointDesc j;
    j.type = JointType::Hinge, j.a = plate, j.b = -1;
    j.anchorA = {-0.2_r, 0, 0}, j.anchorB = {0, 1, 0};
    j.frameA = j.frameB = kXonZ;
    const bool hinged = w->addJoint(j, error) >= 0; // without it the plate coasts free and keeps its spin as well
    for (int k = 0; k < 300; ++k) w->step(kDt);
    const Real spin = w->state(plate).angularVelocity.z;
    std::printf("  a plate spun at 7 rad/s on a free hinge: %.4f rad/s after 5 s (%.2f %% of its energy lost)\n", double(spin),
                double(100 * (1 - spin * spin / 49)));
    CHECK(hinged, "the hinge could not be made: %s", error.c_str());
    CHECK(std::fabs(spin / 7 - 1) < 0.01_r, "the hinge took %.1f %% of the spin in 5 s", double(100 * (1 - spin / 7)));
}

// The tip of a cantilever of six welded 10 cm boxes of 1 kg, held by the world at its root, after 2 s; `welded` falls
// when a weld cannot be made (the boxes would only fall, and their order of sags would mean nothing).
Real cantileverSag(int substeps, Real hertz, bool& welded) {
    auto w = world(kGravity, substeps, hertz);
    int last = -1;
    for (int k = 0; k < 6; ++k) {
        const int b = body(*w, {0.05_r + 0.1_r * Real(k), 1, 0}, {box({0.05_r, 0.05_r, 0.05_r})});
        JointDesc j;
        j.type = JointType::Fixed, j.a = b, j.b = last;
        j.anchorA = Vector3(-0.05_r, 0, 0);
        j.anchorB = last >= 0 ? Vector3(0.05_r, 0, 0) : Vector3(0, 1, 0);
        std::string error;
        welded = w->addJoint(j, error) >= 0 && welded;
        last = b;
    }
    for (int k = 0; k < 120; ++k) w->step(kDt);
    return 1 - w->state(last).position.y;
}

void testPhysicsCantileverSag() {
    bool welded = true;
    const Real soft = cantileverSag(4, 60, welded), firm = cantileverSag(8, 120, welded), stiff = cantileverSag(16, 240, welded);
    CHECK(welded, "the welds could not be made");
    std::printf("  six welded 10 cm boxes of 1 kg: the tip sags %.2f mm (4 substeps, joints at 60 Hz), %.2f mm (8, 120 Hz), %.2f mm (16, 240 Hz)\n",
                double(soft * 1000), double(firm * 1000), double(stiff * 1000));
    CHECK(stiff < firm && firm < soft && soft > 0, "the sag does not fall with stiffer joints: %f %f %f", double(soft), double(firm), double(stiff));
}

// Rest, as the standard scenes of rigid-body engines ask it: bodies put touching, in balance, must stay -
// none moves more than `most` from where it was put, none goes faster than 1 mm/s at the end.
struct Rest {
    Real drift = 0, sink = 0, speed = 0, ms = 0; // m (any way; down), m/s, per frame
};
Rest stayPut(PhysicsWorld& w, const std::vector<int>& bodies, int frames) {
    std::vector<Vector3> start;
    for (int b : bodies) start.push_back(w.state(b).position);
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < frames; ++k) w.step(kDt);
    Rest r;
    r.ms = Real(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / frames);
    for (size_t i = 0; i < bodies.size(); ++i) {
        const BodyState s = w.state(bodies[i]);
        r.drift = std::max(r.drift, length(s.position - start[i]));
        r.sink = std::max(r.sink, start[i].y - s.position.y);
        r.speed = std::max(r.speed, length(s.velocity));
    }
    return r;
}

int floorOf(PhysicsWorld& w) { return body(w, {0, -0.5_r, 0}, {box({20, 0.5_r, 20})}, BodyDesc::Type::Static); }

void testPhysicsTower() {
    auto w = world();
    floorOf(*w);
    std::vector<int> cubes;
    for (int k = 0; k < 10; ++k) cubes.push_back(body(*w, {0, 0.1_r + 0.2_r * Real(k), 0}, {box(Vector3(0.1_r))}));
    const Rest r = stayPut(*w, cubes, 300);
    std::printf("  a tower of ten 0.2 m cubes after 5 s: drift %.3f mm, sink %.3f mm, speed %.3f mm/s, %.3f ms a frame\n",
                double(r.drift * 1000), double(r.sink * 1000), double(r.speed * 1000), double(r.ms));
    CHECK(r.drift < 0.001_r && r.speed < 0.001_r, "the tower moved %f mm, or still moves at %f mm/s", double(r.drift * 1000), double(r.speed * 1000));
}

// A pyramid of 406 cubes: 28 in its bottom row, one fewer in each row above, each row's cubes over the gaps
// of the row below.
void testPhysicsPyramid() {
    auto w = world();
    floorOf(*w);
    std::vector<int> cubes;
    const int base = 28;
    for (int row = 0; row < base; ++row)
        for (int k = 0; k < base - row; ++k)
            cubes.push_back(body(*w, {0.2_r * (Real(k) - 0.5_r * Real(base - row - 1)), 0.1_r + 0.2_r * Real(row), 0}, {box(Vector3(0.1_r))}));
    const Rest r = stayPut(*w, cubes, 180);
    std::printf("  a pyramid of %zu 0.2 m cubes after 3 s: drift %.3f mm, sink %.3f mm, speed %.3f mm/s, %.2f ms a frame\n", cubes.size(),
                double(r.drift * 1000), double(r.sink * 1000), double(r.speed * 1000), double(r.ms));
    CHECK(r.drift < 0.002_r && r.speed < 0.001_r, "the pyramid moved %f mm, or still moves at %f mm/s", double(r.drift * 1000), double(r.speed * 1000));
}

// The links of one group never touch: two boxes overlapping half way stay where they are (a robot's links
// overlap at its joints; RobotWorld gives each robot a group).
void testPhysicsGroups() {
    auto w = world(Vector3(0.0_r));
    BodyDesc d;
    d.group = 1;
    std::string error;
    const auto at = [&](Real x) { d.position = Vector3(x, 0.1_r, 0); return w->addBody(d, {box({0.1_r, 0.1_r, 0.1_r})}, error); };
    const int left = at(2), right = at(2.1_r);
    for (int k = 0; k < 60; ++k) w->step(kDt);
    const Real shift = length(w->state(left).position - Vector3(2, 0.1_r, 0)) + length(w->state(right).position - Vector3(2.1_r, 0.1_r, 0));
    std::printf("  two boxes of one group overlapping half way: moved %.2e m in 1 s\n", double(shift));
    CHECK(shift < 1e-6_r, "two bodies of one group pushed each other apart by %f m", double(shift));
}

// The mouse's hand, a soft spring solved with the contacts: a box lifted by its top 0.5 m off the floor, held 3 s
// and led 0.3 m aside, hangs under the target by its static sag g / w^2 (w = 2 pi hertz), the hand pulling it with
// m g; let go, it falls back. A hand that may pull half the weight leaves it on the floor.
void testPhysicsHand() {
    PhysicsSettings settings = on(); // sleeping on: a body held still must not fall asleep in the hand
    settings.sleeping = true;
    auto w = makePhysicsWorld(settings, kGravity);
    body(*w, {0, -0.5_r, 0}, {box({5, 0.5_r, 5})}, BodyDesc::Type::Static);
    struct Lift { Real sag = 0, aside = 0, pull = 0, fallen = 0; };
    const auto lift = [&](Real share) {
        const int b = body(*w, {0, 0.1_r, 0}, {box({0.1_r, 0.1_r, 0.1_r})});
        for (int k = 0; k < 30; ++k) w->step(kDt);
        const Real weight = w->state(b).mass * 9.81_r;
        HandDesc h;
        h.body = b, h.point = w->state(b).position + Vector3(0, 0.1_r, 0), h.maxForce = share * weight;
        h.maxTorque = 0.5_r * std::sqrt(0.2_r * 0.2_r / 6) * weight; // the editor's brake: half a weight on the gyration radius
        std::string error;
        const int hand = w->addHand(h, error);
        const Vector3 up = h.point + Vector3(0, 0.5_r, 0), target = up + Vector3(0.3_r, 0, 0);
        for (int k = 0; k < 180; ++k) w->moveHand(hand, up, kDt), w->step(kDt);
        const BodyState rest = w->state(b);
        Lift out;
        out.sag = up.y - (rest.position + rest.rotation.rotate(Vector3(0, 0.1_r, 0))).y;
        Vector3 force, torque;
        w->reaction(hand, force, torque);
        out.pull = length(force) / weight;
        for (int k = 1; k <= 120; ++k) w->moveHand(hand, up + (target - up) * std::min(1.0_r, Real(k) / 60), kDt), w->step(kDt);
        const BodyState s = w->state(b);
        const Vector3 held = s.position + s.rotation.rotate(Vector3(0, 0.1_r, 0));
        out.aside = std::fabs(target.x - held.x);
        w->reaction(hand, force, torque);
        std::printf("  after the lateral move: %.4f m g at %.3f rad/s\n", double(length(force) / weight), double(length(s.angularVelocity)));
        w->removeJoint(hand);
        for (int k = 0; k < 120; ++k) w->step(kDt);
        out.fallen = w->state(b).position.y;
        w->removeBody(b);
        return out;
    };
    const Lift strong = lift(100), weak = lift(0.5_r);
    const Real omega = 2 * kPi * HandDesc().hertz, expected = 9.81_r / (omega * omega);
    std::printf("  held 3 s: %.3f mm under target (g / w^2 %.3f mm), lateral tracking error %.2f mm, static pull %.4f m g; released: %.4f m\n",
                double(strong.sag * 1000), double(expected * 1000), double(strong.aside * 1000), double(strong.pull), double(strong.fallen));
    std::printf("  a hand of half the weight: the box %.1f cm under the target, the pull %.2f m g\n", double(weak.sag * 100), double(weak.pull));
    CHECK(std::fabs(strong.sag - expected) < 0.1_r * expected, "the held box hangs %f m under the target, not g / w^2 = %f m", double(strong.sag), double(expected));
    CHECK(strong.aside < 0.001_r, "the held box stayed %f m off the target led aside", double(strong.aside));
    CHECK(std::fabs(strong.pull - 1) < 0.01_r, "the hand pulls %f weights, not one", double(strong.pull));
    CHECK(std::fabs(strong.fallen - 0.1_r) < 0.01_r, "let go, the box is at %f, not back on the floor", double(strong.fallen));
    CHECK(weak.sag > 0.49_r && std::fabs(weak.pull - 0.5_r) < 0.01_r, "a hand of half the weight lifted the box to %f m under the target, pulling %f weights",
          double(weak.sag), double(weak.pull));
}

void testPhysicsRepeatable() {
    auto run = [] {
        auto w = world();
        body(*w, {0, -0.5_r, 0}, {box({5, 0.5_r, 5})}, BodyDesc::Type::Static);
        std::vector<int> crates;
        for (int k = 0; k < 10; ++k)
            crates.push_back(body(*w, {0.03_r * Real(k % 3), 0.3_r + 0.45_r * Real(k), 0.02_r * Real(k % 2)}, {box({0.2_r, 0.2_r, 0.2_r})}));
        for (int k = 0; k < 180; ++k) w->step(kDt);
        std::vector<Real> out;
        for (int c : crates) {
            const BodyState s = w->state(c);
            out.insert(out.end(), {s.position.x, s.position.y, s.position.z, s.rotation.w, s.rotation.x, s.rotation.y, s.rotation.z});
        }
        return out;
    };
    const std::vector<Real> a = run(), b = run();
    std::printf("  ten falling crates, two worlds built alike: %s after 3 s\n", a == b ? "equal to the bit" : "DIFFERENT");
    CHECK(a == b, "two worlds built alike went apart");
}

// The same world on 1, 2, 4 and the machine's threads: 300 boxes of three sizes, turned every way and thrown with a
// spin onto a floor and a fixed post, tumbling into a pile for 3 s - every body's pose equal to the bit, or a scene
// replayed on another machine would not be the scene that was recorded (docs/constitution.md, article 3).
void testPhysicsThreadsDeterministic() {
    const auto run = [](int threads) {
        auto w = makePhysicsWorld(on(), kGravity, threads);
        body(*w, {0, -0.5_r, 0}, {box({5, 0.5_r, 5})}, BodyDesc::Type::Static);
        body(*w, {0.1_r, 0.4_r, 0}, {box({0.05_r, 0.4_r, 0.05_r})}, BodyDesc::Type::Static);
        std::vector<int> boxes;
        uint32_t h = 7;
        const auto next = [&h] { h = h * 1664525u + 1013904223u; return Real(h >> 8) / Real(1 << 24); }; // [0, 1)
        for (int k = 0; k < 300; ++k) {
            const Real half = 0.02_r + 0.015_r * Real(k % 3);
            const Quaternion turn = Quaternion::fromAxisAngle(normalize(Vector3(next() - 0.5_r, next() - 0.5_r, next() - 0.5_r)), 6.28_r * next());
            const int b = body(*w, {0.6_r * next() - 0.2_r, 0.3_r + 1.7_r * next(), 0.6_r * next() - 0.3_r}, {box(Vector3(half))}, BodyDesc::Type::Dynamic,
                               700, turn);
            w->setVelocity(b, Vector3(next() - 0.5_r, 0, next() - 0.5_r), Vector3(8 * next() - 4, 8 * next() - 4, 8 * next() - 4));
            boxes.push_back(b);
        }
        for (int k = 0; k < 180; ++k) w->step(kDt);
        std::vector<Real> out;
        for (int b : boxes) {
            const BodyState st = w->state(b);
            out.insert(out.end(), {st.position.x, st.position.y, st.position.z, st.rotation.w, st.rotation.x, st.rotation.y, st.rotation.z});
        }
        return out;
    };
    const std::vector<Real> one = run(1);
    std::string report;
    bool same = true;
    for (int threads : {2, 4, physicsThreads()}) {
        const bool equal = run(threads) == one;
        same = same && equal;
        report += " " + std::to_string(threads) + (equal ? ": equal" : ": DIFFERENT") + ";";
    }
    std::printf("  300 tumbling boxes for 3 s, against one thread:%s\n", report.c_str());
    CHECK(same, "the world's bits depend on its threads:%s", report.c_str());
}
