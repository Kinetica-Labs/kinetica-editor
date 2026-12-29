// The assembly operations of the core (SceneOps.h, the work in Assembly.h): where a link goes against a
// face, the ready links (presets) and the one a click most likely means, putting one; a link attached to
// a face with a joint (the magnet's click), a joint between two shapes, a sensor on a face, an encoder on
// a joint, a joint's motor powered from a battery. Faces are "+x" ... "-z" of the target's own frame,
// or their sides front, rear, top, bottom, right, left; joint kinds the scene file's words.
#include "scene/SceneOps.h"

#include "scene/Assembly.h"
#include "scene/CameraHousing.h"
#include "scene/Collider.h"
#include "scene/SceneActions.h"
#include "scene/SensorSpec.h"
#include "core/Format.h"
#include "core/Units.h"
#include "math/ElementaryFunctions.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace ke {

namespace {

const char* kFaces[] = {"+x", "-x", "+y", "-y", "+z", "-z"};

// A face by its axis ("+x" ... "-z") or by its side in the body's own frame, as the modules name sides:
// front +x, rear -x, top +y, bottom -y, right +z, left -z.
bool face(const Value& v, BoxFace& out) {
    static const char* sides[] = {"front", "rear", "top", "bottom", "right", "left"};
    for (int f = 0; f < 6; ++f)
        if (v.text("") == kFaces[f] || v.text("") == sides[f]) return out = BoxFace(f), true;
    return false;
}

const Entity* entityOf(const SceneGraph& g, const Value& a, const char* key = "target") { return findEntity(g, uint32_t(a[key].integer())); }

// The place the arguments name: a face by name, or the polygon hit (point and normal), or the face
// nearest a point.
FaceSnap placeFrom(const SceneGraph& g, const Value& a, const Vector3& size) {
    const uint32_t target = uint32_t(a["target"].integer());
    BoxFace f;
    Vector3 point, normal;
    if (face(a["face"], f)) return snapToFace(g, target, f, size);
    if (!vectorArg(a, "point", point)) return FaceSnap();
    return vectorArg(a, "normal", normal) ? snapToSurface(g, target, point, normal, size) : snapToFace(g, target, point, size);
}

// A joint's kind by the API's word (weld, hinge, slider, ball, cylinder, universal, planar; none: a hinge).
bool kindOk(const Value& v) {
    JointObject probe;
    return v.isNull() || v.text("") == "shock" || setJointKind(probe, v.text(""));
}

// A shock (assembly_joint type shock): a slider limited to three sags or a quarter of a's size either way, whichever is
// more, its spring set by shareShocks (Assembly.h).
void makeShock(SceneGraph& g, uint32_t joint, uint32_t a) {
    const Entity* ea = findEntity(g, a);
    const auto at = std::find_if(g.joints.begin(), g.joints.end(), [joint](const JointObject& o) { return o.id == joint; });
    if (!ea || at == g.joints.end()) return;
    JointObject* j = &*at;
    setJointKind(*j, std::string("slider"));
    const int d = mainFreedom(*j);
    if (d < 0) return;
    const Real travel = std::max(3 * 9.81_r / (kShockOmega * kShockOmega), 0.25_r * maxComp(ea->size));
    JointFreedom& f = j->dof[d];
    f.motion = JointMotion::Limited, f.lower = -travel, f.upper = travel;
    const Entity* carried = findEntity(g, shockCarries(g, *j));
    f.spring.stiffness = (carried ? bodyMass(resolveInstance(g, *carried)) : 1) * kShockOmega * kShockOmega; // alone; shareShocks shares it
    j->name = freeJointName(g, "Амортизатор");
    shareShocks(g, shockCarries(g, *j));
}

void setKind(SceneGraph& g, uint32_t joint, const Value& v) {
    if (v.isNull()) return;
    for (JointObject& j : g.joints)
        if (j.id == joint) setJointKind(j, v.text(""));
}

PresetOptions presetOptions(const Value& a) {
    PresetOptions o;
    o.axis = a["axis"].integer(-1);
    o.flip = a["flip"].truth();
    o.mirror = a["mirror"].truth();
    return o;
}

// The new link: shaped as the target (linkFrom; its own size if asked), named "Звено N", in the next colour of a small palette.
Entity linkLike(const SceneGraph& g, const Entity& target, const Value& a) {
    static const Vector3 palette[] = {{0.85_r, 0.55_r, 0.25_r}, {0.3_r, 0.6_r, 0.9_r}, {0.45_r, 0.8_r, 0.45_r}, {0.85_r, 0.4_r, 0.55_r}, {0.75_r, 0.75_r, 0.3_r}};
    Entity e = linkFrom(g, target);
    vectorArg(a, "size", e.size);
    const auto links = std::count_if(g.entities.begin(), g.entities.end(), [](const Entity& o) { return o.name.rfind("Звено", 0) == 0; });
    e.name = a.has("name") ? a["name"].text("") : "Звено " + std::to_string(links + 1);
    e.color = palette[links % 5];
    return e;
}

Value snapValue(const FaceSnap& s) {
    Value r = Value::map(), across = Value::list();
    across.push(vectorValue(s.across[0])), across.push(vectorValue(s.across[1]));
    r.set("face", kFaces[int(s.face)]), r.set("anchor", vectorValue(s.anchor)), r.set("normal", vectorValue(s.normal));
    r.set("position", vectorValue(s.position)), r.set("rotation", vectorValue(s.rotationDeg)), r.set("across", across);
    return r;
}

std::vector<SceneOp> presetOps() {
    return {
        {"assembly_presets", "The ready links in the pie menu's order (clockwise from the top): word, name", "{}",
         [](const SceneGraph&, const Value&, Value& r, std::string&) {
             Value out = Value::list();
             for (int k = 0; k < kLinkPresets; ++k) {
                 Value row = Value::map();
                 row.set("word", presetWord(LinkPreset(k))), row.set("name", presetName(LinkPreset(k)));
                 out.push(row);
             }
             return r.set("presets", out), true;
         }, {}},
        {"assembly_suggest", "The ready link a click most likely means at a place (a face, or point + normal of the polygon hit)",
         "{target: int, face?: '+x'..'-z', point?: [x,y,z], normal?: [x,y,z]}", [](const SceneGraph& g, const Value& a, Value& r, std::string& e) {
             const Entity* t = entityOf(g, a);
             const FaceSnap at = t ? placeFrom(g, a, t->size) : FaceSnap();
             if (!at.found) return e = "no shape, or no place on it", false;
             const LinkPreset p = suggestPreset(g, t->id, at);
             return r.set("preset", presetWord(p)), r.set("name", presetName(p)), r.set("face", kFaces[int(at.face)]), true;
         }, {}},
        {"assembly_preset", "Put a ready link (assembly_presets) at a place: wheels, a hinge about the normal, a slider...",
         "{target: int, preset: str, face?: '+x'..'-z', point?: [x,y,z], normal?: [x,y,z], axis?: 0|1|2, flip?: bool, mirror?: bool}", {},
         [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
             LinkPreset p = LinkPreset::Hinge;
             const Entity* t = entityOf(g, a);
             if (!t || !presetFromWord(a["preset"].text(""), p)) return e = "needs a shape's id and a known preset", false;
             const FaceSnap at = placeFrom(g, a, t->size);
             Value links = Value::list();
             for (const Attached& l : applyPreset(g, t->id, at, p, presetOptions(a))) {
                 Value link = Value::map();
                 link.set("entity", l.entity), link.set("joint", l.joint);
                 links.push(link);
             }
             return r.set("links", links), links.size() > 0 || (e = "no place on the shape", false);
         }},
    };
}

// A wheel module at a side of a body (Assembly.h, addWheelModule): its parts by name; the wheel selected.
SceneOp wheelModuleOp() {
    return {"assembly_wheel", "A wheel module at a side of a body (forward +x, left -z of its own frame): a shock absorber, a motor wheel "
                   "whose positive duty drives forward, an encoder counting forward as positive, a driver at duty 0 on the battery",
                   "{target: int, side: front_left|front_right|rear_left|rear_right|left|right, model?: bodies|point, suspension?: bool, "
                   "encoder?: lines (0: none), power?: bool, battery?: int, radius?: m (0.002 to 5; none: from the body), rolling?: number (C_rr of a point wheel)}", {},
                   [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        Side side = Side::FrontLeft;
        if (!entityOf(g, a) || !sideFromWord(a["side"].text(""), side)) return e = "needs a shape's id and a side: front_left, front_right, rear_left, rear_right, left, right", false;
        WheelModuleOptions o;
        o.suspension = a["suspension"].truth(true), o.encoderLines = a["encoder"].integer(500), o.powered = a["power"].truth(true);
        o.battery = uint32_t(a["battery"].integer(0)), o.radius = Real(a["radius"].number(0.0));
        const std::string model = a["model"].text("bodies");
        if (model != "bodies" && model != "point") return e = "model is bodies (links and joints) or point (a point wheel: fast)", false;
        o.point = model == "point", o.rolling = Real(a["rolling"].number(double(o.rolling)));
        if (o.encoderLines < 0) return e = "encoder lines are not negative", false;
        if (o.radius != 0 && !(o.radius >= kWheelRadiusLeast && o.radius <= kWheelRadiusMost))
            return e = "radius: " + format("%g", double(o.radius)) + " m - a wheel is 0.002 to 5 m (none: from the body)", false;
        const WheelModule m = addWheelModule(g, uint32_t(a["target"].integer()), side, o);
        r.set("wheel", m.wheel), r.set("axle", m.axle), r.set("shock", m.shock), r.set("strut", m.strut);
        r.set("encoder", m.encoder), r.set("driver", m.driver), r.set("battery", m.battery);
        r.set("ids", idsValue({m.wheel})), r.set("id", m.wheel);
        return m.wheel != 0 || (e = "no wheel could be put there (its radius from the body is out of 0.002 to 5 m, or the body is gone)", false);
    }};
}

} // namespace

// assembly_drive: the freedom's drive, the fields given over the ones it has (a target changed keeps the
// stiffness), each checked: finite, not negative where a negative means nothing, a DC motor's constant above 0.
void tuneServo(const SceneGraph& g, const JointObject& j, int dof, JointDrive& drive); // below, beside assembly_actuator

bool driveOne(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    JointObject* j = nullptr;
    for (JointObject& x : g.joints)
        if (x.id == uint32_t(a["joint"].number())) j = &x;
    if (!j) return e = "no joint " + std::to_string(uint32_t(a["joint"].number())), false;
    static const char* dofs[] = {"tx", "ty", "tz", "rx", "ry", "rz"};
    int dof = mainFreedom(*j);
    if (a.has("dof")) {
        dof = -1;
        for (int k = 0; k < 6; ++k)
            if (a["dof"].text("") == dofs[k]) dof = k;
    }
    if (dof < 0) return e = "dof is tx, ty, tz, rx, ry or rz (the joint has no free one to take by default)", false;
    JointDrive d = j->dof[dof].drive;
    // The kind: as said; else as the fields given say (a stiffness or a target: a servo; a voltage, a resistance or a
    // constant: a DC motor); else the drive's own - never guessed from what the call did not give.
    const std::string own = d.constant > 0 ? "dcmotor" : !d.enabled || d.stiffness > 0 || d.damping > 0 ? "servo" : "velocity";
    const std::string kind = a["kind"].text(a.has("stiffness") || a.has("target") ? "servo"
                                            : a.has("voltage") || a.has("resistance") || a.has("constant") || a.has("ratio") ? "dcmotor" : own);
    if (kind != "servo" && kind != "velocity" && kind != "dcmotor") return e = "kind is servo, velocity or dcmotor", false;
    if (kind == "velocity" && (a.has("stiffness") || a.has("target")))
        return e = "a velocity motor has no stiffness or target: it holds a speed (velocity, force). A position: kind servo", false;
    const struct { const char* name; Real* to; bool positive; } fields[] = {
        {"stiffness", &d.stiffness, true}, {"damping", &d.damping, true}, {"target", &d.target, false}, {"velocity", &d.targetVelocity, false},
        {"force", &d.maxForce, true}, {"voltage", &d.voltage, false}, {"resistance", &d.resistance, true}, {"constant", &d.constant, true}, {"ratio", &d.ratio, true}};
    for (const auto& f : fields) {
        if (!a.has(f.name)) continue;
        const double v = a[f.name].number(std::nan(""));
        if (!std::isfinite(v) || (f.positive && v < 0)) return e = std::string(f.name) + (f.positive ? " is a number, 0 or more" : " is a number"), false;
        *f.to = Real(v);
    }
    if (kind == "velocity") d.stiffness = d.damping = 0;
    if (kind != "dcmotor") d.constant = 0;
    if (kind == "dcmotor" && !(d.constant > 0 && d.resistance > 0)) return e = "a DC motor needs constant > 0 and resistance > 0", false;
    if (kind == "dcmotor" && !(d.ratio > 0)) return e = "a gearbox's ratio is above 0 (1: none)", false;
    const bool turn = dof >= DofRx;
    if (kind == "servo" && !(d.stiffness > 0) && a.has("stiffness"))
        return e = std::string("a servo needs stiffness > 0 (") + (turn ? "N m/rad" : "N/m") + ") to hold its target; none given: tuned to its "
                   "link; a speed alone: kind velocity", false;
    std::string tuned;
    if (kind == "servo" && !(d.stiffness > 0)) { // none given: tuned to what the joint carries, said in the answer
        const Real damping = d.damping;
        tuneServo(g, *j, dof, d);
        if (a.has("damping")) d.damping = damping;
        tuned = "жёсткость подобрана по звену: " + std::to_string(int(std::lround(d.stiffness))) + (turn ? " Н·м/рад" : " Н/м") +
                ", провис под тяжестью не больше градуса";
    }
    d.enabled = a.has("on") ? a["on"].truth(true) : true;
    j->dof[dof].drive = d;
    if (j->dof[dof].motion == JointMotion::Locked) j->dof[dof].motion = JointMotion::Free; // a drive on a locked freedom would move nothing
    r.set("joint", j->id), r.set("dof", dofs[dof]), r.set("kind", kind);
    Value drive = Value::map(); // the drive as it now stands: no second call to read it back
    drive.set("on", d.enabled), drive.set("unit", turn ? "rad" : "m");
    if (kind == "servo") drive.set("stiffness", d.stiffness), drive.set("damping", d.damping), drive.set("target", d.target);
    if (kind != "dcmotor") drive.set("velocity", d.targetVelocity);
    if (kind == "dcmotor") drive.set("voltage", d.voltage), drive.set("resistance", d.resistance), drive.set("constant", d.constant), drive.set("ratio", d.ratio);
    if (std::isfinite(d.maxForce)) drive.set("force", d.maxForce);
    r.set("drive", drive);
    if (!tuned.empty()) r.set("note", tuned);
    return true;
}

// The same fields on several joints at once (joints: [...]): one edit, so a running scene takes them in the same step -
// a gripper's two fingers let go together (a call a finger, a window's frame apart, and the finger still closing
// pushed the cube a centimetre along before the other's call came).
bool driveOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    if (!a.has("joints")) return driveOne(g, a, r, e);
    Value each = Value::list();
    for (const Value& id : a["joints"].items()) {
        Value one = a, answer = Value::map();
        one.set("joint", id.number());
        if (!driveOne(g, one, answer, e)) return false;
        each.push(answer);
    }
    r.set("joints", each);
    return true;
}

// A joint holds bodies: a shape that is geometry only becomes one - a, the moving link, rigid; b, what it hangs on, rigid
// and fixed when the joint starts a mechanism (neither part joined to anything yet: a pendulum's beam, an arm's base), free
// when it extends one (a wheel on a car's hub: fixed, the car would hang on it). Called before the joint is added. The
// words for the answer's note (empty: both were bodies already).
std::string bodiesForJoint(SceneGraph& g, uint32_t a, uint32_t b, bool independent = false) {
    const bool extends = std::any_of(g.joints.begin(), g.joints.end(), [&](const JointObject& j) {
        return j.a == a || j.b == a || (b != 0 && (j.a == b || j.b == b));
    });
    std::string made;
    for (Entity& x : g.entities) {
        if ((x.id != a && x.id != b) || x.id == 0 || x.rigid.enabled) continue;
        x.rigid.enabled = true;
        if (independent) x.rigid.autoCollider = false;
        else x.collider.enabled = true;
        x.rigid.fixed = x.id == b && !extends;
        made += std::string(made.empty() ? "" : ", ") + "«" + x.name + "» " + (x.rigid.fixed ? "твёрдое и закреплено" : "твёрдое");
    }
    return made.empty() ? made : "Сочленению нужны тела: " + made;
}

// A rope or a spring (addTether) from `anchor` on a to `to` on b (0: the world), world points; the shapes made bodies as any
// joint's are. Its length, else as far apart as the points are.
bool tetherOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const uint32_t ea = uint32_t(a["a"].integer()), eb = uint32_t(a["b"].integer());
    Vector3 pa, pb;
    if (!findEntity(g, ea) || (eb != 0 && !findEntity(g, eb)) || ea == eb || !vectorArg(a, "anchor", pa) || !vectorArg(a, "to", pb))
        return e = "a rope or a spring ties point anchor of shape a to point to of shape b (0: the world) - two shapes, two world points", false;
    const Real length = a.has("length") ? Real(a["length"].number(0)) : ke::length(pa - pb);
    const Real stiffness = Real(a["stiffness"].number(0)), damping = Real(a["damping"].number(0));
    if (!(length >= 0.01_r && length <= 1000)) return e = "length is from 0.01 to 1000 m (the points are as near as that)", false;
    if (!(stiffness >= 0 && stiffness <= 1e7 && damping >= 0 && damping <= 1e6)) return e = "stiffness is 0..1e7 N/m, damping 0..1e6 N s/m", false;
    const std::string note = bodiesForJoint(g, ea, eb, a["independent"].truth());
    const bool spring = a["type"].text("") == "spring";
    const uint32_t id = addTether(g, spring, ea, pa, eb, pb, length, stiffness, damping);
    const JointObject* j = findJoint(g, id);
    r.set("id", id), r.set("joint", id), r.set("anchor", vectorValue(pa)), r.set("to", vectorValue(pb)), r.set("length", length);
    if (spring) r.set("stiffness", j->distance.drive.stiffness), r.set("damping", j->distance.drive.damping);
    if (!note.empty()) r.set("note", note);
    return true;
}

// A servo tuned to what its joint carries: it holds the pose it is told and droops under gravity a degree at most (a turn:
// k = m g d / 0.0175 rad, d the link's centre of mass off the axis; a travel: 2 mm, k = m g / 0.002), critically damped
// (c = 2 sqrt(k I), I the link's inertia about the axis; m along a travel). The link is the joint's a. Its mass, centre
// of mass and inertia are the ones given to it (the rigid line), else those of its shape: a rod of its longest side.
void tuneServo(const SceneGraph& g, const JointObject& j, int dof, JointDrive& drive) {
    const Entity* link = findEntity(g, j.a);
    const Entity body = link ? resolveInstance(g, *link) : Entity();
    const Real mass = link ? std::max(bodyMass(body), 0.01_r) : 1.0_r;
    Vector3 originA, anchor;
    Quaternion frameA, frameB;
    jointWorldFrames(g, j, originA, frameA, anchor, frameB);
    Vector3 e(0.0_r);
    e[dof % 3] = 1;
    const Vector3 axis = frameB.rotate(e);
    const AABB box = shapeBounds(g, j.a);
    Vector3 centre = box.valid() ? box.center() : anchor, at;
    Quaternion turn;
    if (link) worldPose(g, *link, at, turn);
    if (body.rigid.centerGiven) centre = at + turn.rotate(body.rigid.centerOfMass);
    const Vector3 off = centre - anchor;
    const Real d = std::max(length(off - axis * dot(off, axis)), 0.05_r), reach = link ? maxComp(body.size) : 0.1_r;
    Real about = mass * reach * reach / 12; // about the axis through the centre of mass
    if (body.rigid.inertiaGiven) {
        const Vector3 a = turn.conjugate().rotate(axis), &i = body.rigid.inertiaDiagonal, &p = body.rigid.inertiaProducts;
        about = i.x * a.x * a.x + i.y * a.y * a.y + i.z * a.z * a.z + 2 * (p.x * a.x * a.y + p.y * a.x * a.z + p.z * a.y * a.z);
    }
    const Real gravity = std::max(length(g.world.gravity), 1.0_r);
    if (dof >= DofRx) {
        drive.stiffness = std::max(mass * gravity * d / 0.0175_r, 10.0_r);
        drive.damping = 2 * std::sqrt(drive.stiffness * (mass * d * d + about));
    } else {
        drive.stiffness = std::max(mass * gravity / 0.002_r, 100.0_r);
        drive.damping = 2 * std::sqrt(drive.stiffness * mass);
    }
}

// Where two objects meet: per axis the middle of their boxes' overlap - or of the gap, where they stand apart (the middle of
// the face they touch by); and the normal of that face - the axis the boxes overlap least along (or stand furthest apart
// along), pointing from b to a. A round part meeting by its round face's centre - a ball, a cylinder or a cone by its end -
// is met on its axis: a wheel's bearing at the wheel's centre, never where the hub's smaller face happens to be.
Vector3 meeting(const SceneGraph& g, uint32_t a, uint32_t b, Vector3& normal) {
    const auto boxOf = [&](uint32_t id) { // one with no box (a model whose file is not there): the point it stands at
        AABB box = shapeBounds(g, id);
        Vector3 p;
        Quaternion q;
        if (!box.valid() && findObject(g, id)) worldPose(g, *findObject(g, id), p, q), box.expand(p);
        return box;
    };
    const AABB boxA = boxOf(a), boxB = boxOf(b);
    Vector3 at;
    for (int d = 0; d < 3; ++d) at[d] = (std::max(boxA.lo[d], boxB.lo[d]) + std::min(boxA.hi[d], boxB.hi[d])) * 0.5_r;
    int k = 1;
    Real most = -1e30_r;
    for (int d = 0; d < 3; ++d) {
        const Real gap = std::max(boxA.lo[d] - boxB.hi[d], boxB.lo[d] - boxA.hi[d]);
        if (gap > most) most = gap, k = d;
    }
    normal = Vector3(0.0_r);
    normal[k] = boxA.center()[k] >= boxB.center()[k] ? 1.0_r : -1.0_r;
    for (uint32_t id : {a, b}) {
        const Entity* e = findEntity(g, id);
        if (!e) continue;
        const ShapeKind shape = resolveInstance(g, *e).shape;
        Vector3 p;
        Quaternion q;
        worldPose(g, *e, p, q);
        const bool round = shape == ShapeKind::Sphere ||
                           ((shape == ShapeKind::Cylinder || shape == ShapeKind::Cone) && std::fabs(q.rotate(Vector3(0, 1, 0))[k]) > 0.99_r);
        if (!round) continue;
        for (int d = 0; d < 3; ++d)
            if (d != k) at[d] = p[d]; // on its axis, in the plane of the faces
        break;
    }
    return at;
}

// assembly_actuator: a hinge or a slider with a servo tuned to what it carries, put where the two meet - what a person
// means by "join these two with a motor". The anchor: given, else where the two meet (meeting; the link's
// centre on the world). The servo (tuneServo) holds the pose it is made in, target 0.
bool actuatorOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const std::string kind = a["kind"].text("rotary");
    if (kind != "rotary" && kind != "linear") return e = "kind is rotary (a turn) or linear (a travel)", false;
    const uint32_t ea = uint32_t(a["a"].integer()), eb = uint32_t(a["b"].integer(0));
    const Entity* link = findEntity(g, ea);
    if (!link || (eb != 0 && !findObject(g, eb))) return e = "a is the moving shape, b what it hangs on (0 or none: the world)", false;
    Vector3 axis(1, 0, 0), anchor;
    if (a.has("axis") && !vectorArg(a, "axis", axis)) return e = "axis is a direction [x, y, z]", false;
    if (!(length(axis) > 0)) return e = "axis is a direction [x, y, z], not zero", false;
    axis = normalize(axis);
    const AABB boxA = shapeBounds(g, ea);
    if (a.has("anchor")) {
        if (!vectorArg(a, "anchor", anchor)) return e = "anchor is a world point [x, y, z]", false;
    } else if (eb != 0 && boxA.valid() && shapeBounds(g, eb).valid()) {
        Vector3 normal;
        anchor = meeting(g, ea, eb, normal);
    } else {
        anchor = boxA.valid() ? boxA.center() : link->position;
    }
    if (!within(anchor, WorldLimits::reach)) // a lever of 1e20 m once tuned the servo's damping to infinity
        return e = "anchor is out of the world (" + format("%g", double(WorldLimits::reach)) + " m from the origin at most)", false;
    const std::string note = bodiesForJoint(g, ea, eb);
    const bool rotary = kind == "rotary";
    const uint32_t id = addJoint(g, rotary ? JointType::Hinge : JointType::Slider, ea, eb, anchor, axis);
    JointObject* j = nullptr;
    for (JointObject& x : g.joints)
        if (x.id == id) j = &x;
    const int dof = j ? mainFreedom(*j) : -1;
    if (dof < 0) return e = "the joint has no free motion to drive", false;
    JointDrive& drive = j->dof[dof].drive;
    drive.enabled = true, drive.target = 0, drive.targetVelocity = 0, drive.constant = 0;
    tuneServo(g, *j, dof, drive);
    r.set("id", id), r.set("joint", id), r.set("name", j->name);
    Value at = Value::list();
    for (int k = 0; k < 3; ++k) at.push(anchor[k]);
    r.set("anchor", at), r.set("stiffness", drive.stiffness), r.set("damping", drive.damping);
    if (!note.empty()) r.set("note", note);
    return true;
}

SceneOp driveSceneOp() {
    return {"assembly_drive", "A drive on a joint's freedom (none: its main one - a hinge's turn, a slider's travel), its output a "
                   "generalised force the robot's own code puts on the joint: servo (stiffness > 0, damping, target, velocity, force), velocity motor "
                   "(velocity, force) or DC motor (voltage, resistance, constant, ratio - its gearbox, motor turns per turn of the joint: torque and back "
                   "EMF times ratio; a driver feeds it: assembly_power); a turn in rad and N m, a "
                   "travel in m and N. The kind: as given, else as the fields given say (stiffness or target: servo; voltage, resistance or "
                   "constant or ratio: DC motor), else the drive's own. Fields not given keep their values; the answer gives the drive as it now stands; joints: several at once, in the same step of a running scene (a gripper's fingers)",
                   "{joint: int | joints: [int], dof?: tx|ty|tz|rx|ry|rz, kind?: servo|velocity|dcmotor, stiffness?: number (N m/rad or N/m), "
                   "damping?: number (N m s/rad or N s/m), target?: number (rad or m), velocity?: number (rad/s or m/s), force?: number (N m or N), "
                   "voltage?: number (V), resistance?: number (ohm), constant?: number (N m/A), ratio?: number (motor turns per joint turn; 1), on?: bool}", {}, driveOp};
}

// assembly_grip: a gripper closed or opened - a target and a force limit: closing,
// every finger slides toward its far end with its drive capped at `force`, so it stops on what it meets and presses
// with that force (a jelly is not crushed, a cube held by mu N); opening, back to its near end with the open force;
// travel: to that far from open, a step at a time (the window's wheel: an analog trigger, as a VR controller's).
// The fingers are the sliders on the effector of the goal given (an IK goal, or the effector itself), all in one edit,
// so they move in the same step (driveOp: why).
bool gripOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const uint32_t id = uint32_t(a["goal"].number());
    const Entity* goal = nullptr;
    for (const Entity& x : g.entities)
        if (x.id == id) goal = &x;
    if (!goal) return e = "no object " + std::to_string(id), false;
    const uint32_t effector = goal->goalOf ? goal->goalOf : goal->id;
    const bool byTravel = a.has("travel"); // a step of the wheel: the fingers to this travel from open, capped by force
    const bool close = byTravel || a["close"].truth(true);
    const double force = close ? a["force"].number(2.0) : a["open_force"].number(40.0), travel = a["travel"].number(0.0);
    if (byTravel && !(std::isfinite(travel) && travel >= 0)) return e = "travel is metres from open, 0 or more", false;
    if (!std::isfinite(force) || force <= 0) return e = "force is a number above 0", false;
    Value joints = Value::list();
    for (JointObject& j : g.joints) {
        const int dof = mainFreedom(j);
        if (dof < 0 || dof > 2 || (j.a != effector && j.b != effector) || j.dof[dof].motion == JointMotion::Locked) continue;
        Value one = Value::map(), answer = Value::map();
        one.set("joint", Real(j.id)), one.set("kind", "servo"), one.set("force", force);
        const Real lo = j.dof[dof].lower, hi = j.dof[dof].upper;
        one.set("target", byTravel ? std::min(hi, lo + Real(travel)) : close ? hi : lo);
        if (!driveOne(g, one, answer, e)) return false;
        joints.push(Real(j.id));
    }
    if (joints.items().empty()) return e = "no gripper fingers (sliders) on the effector of " + goal->name, false;
    r.set("joints", joints), r.set("close", close), r.set("force", force);
    if (byTravel) r.set("travel", travel);
    return true;
}

SceneOp gripSceneOp() {
    return {"assembly_grip", "A gripper closed (close: true, the default) or opened: each finger - a "
                   "slider on the effector of the IK goal given (or of the effector itself) - slides to its far end with its drive capped "
                   "at force N (default 2), so it stops on what it meets and presses with that force; opening, back to its near end with "
                   "open_force (default 40); travel: to that many metres from open, capped at force (a wheel's step). All the fingers in "
                   "one step",
                   "{goal: int, close?: bool, force?: number, open_force?: number, travel?: number}", {}, gripOp};
}

// The datasheet of a sensor as an answer: the model it came from, whether its numbers are still that model's, the
// numbers by key.
static Value specAnswer(const SensorObject& s) {
    Value out = Value::map(), spec = Value::map();
    for (const Field& f : specFields(s.kind)) spec.set(f.key, double(specValue(s, f.key)));
    const SensorModel* m = sensorCatalog().find(s.kind, s.model);
    out.set("model", s.model);
    out.set("as_model", m != nullptr && specMatches(s, *m));
    out.set("spec", spec);
    return out;
}

// A model's numbers from the tables, then the numbers given over them, each checked against its field.
static bool setSpec(SensorObject& s, const Value& a, std::string& e) {
    const std::string kind = sensorKindKey(s.kind);
    if (specFields(s.kind).empty()) return e = "a " + kind + " sensor has no datasheet", false;
    if (a.has("model")) {
        const SensorModel* m = sensorCatalog().find(s.kind, a["model"].text(""));
        if (!m) {
            e = "no model «" + a["model"].text("") + "» in the " + kind + " table; it has:";
            for (const SensorModel* x : sensorCatalog().models(s.kind)) e += " «" + x->name + "»";
            return false;
        }
        applyModel(s, *m);
    }
    const Value& spec = a["spec"];
    for (size_t k = 0; k < spec.keys().size(); ++k) {
        const std::string& key = spec.keys()[k];
        const auto f = std::find_if(specFields(s.kind).begin(), specFields(s.kind).end(), [&](const Field& x) { return key == x.key; });
        if (f == specFields(s.kind).end()) {
            e = "a " + kind + "'s datasheet has no " + key + "; its fields:";
            for (const Field& x : specFields(s.kind)) e += std::string(" ") + x.key;
            return false;
        }
        if (!checkField(*f, spec.at(k), e)) return false;
        s.spec[key] = Real(spec.at(k).number());
    }
    return true;
}

static SensorObject* sensorOf(SceneGraph& g, uint32_t id) {
    for (SensorObject& s : g.sensors)
        if (s.id == id && id != 0) return &s;
    return nullptr;
}

// assembly_sensor: a face's kinds on a shape, a joint's kinds on a joint; then its model's datasheet.
static bool placeSensor(SceneGraph& g, const Value& a, Value& r, std::string& e);
static bool sensorOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    if (!placeSensor(g, a, r, e)) return false;
    if (!a.has("model") && !a.has("spec")) return true;
    SensorObject* s = sensorOf(g, uint32_t(r["id"].integer()));
    if (!s || !setSpec(*s, a, e)) return false;
    return r.set("datasheet", specAnswer(*s)), true;
}

static bool placeSensor(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    const std::string kind = a["kind"].text("");
    if (kind == "wrench" || kind == "effort" || kind == "current") {
        const char* names[] = {"tx", "ty", "tz", "rx", "ry", "rz"}; // JointDof
        int dof = -1;
        const std::string name = a["dof"].text("");
        for (int k = 0; k < 6; ++k)
            if (name == names[k]) dof = k;
        if (!name.empty() && dof < 0) return e = "dof is one of tx, ty, tz, rx, ry, rz", false;
        const uint32_t id = attachJointSensor(g, uint32_t(a["joint"].integer()), kind == "wrench" ? SensorKind::Wrench : kind == "current" ? SensorKind::Current : SensorKind::Effort, dof);
        return r.set("id", id), id != 0 || (e = "no joint " + std::to_string(a["joint"].integer()), false);
    }
    const Entity* t = entityOf(g, a);
    if (!t || (kind != "imu" && kind != "sonar" && kind != "touch" && kind != "stereo" && kind != "camera" && kind != "lidar" && kind != "optical_flow" && kind != "barometer" && kind != "gnss"))
        return e = "needs a shape's id and kind imu, sonar, touch, stereo, camera, lidar, optical_flow, barometer or gnss - or a joint's id and kind wrench, effort or current", false;
    const SensorKind k = kind == "imu" ? SensorKind::Imu : kind == "sonar" ? SensorKind::Sonar : kind == "touch" ? SensorKind::Touch : kind == "lidar" ? SensorKind::Lidar
                       : kind == "optical_flow" ? SensorKind::OpticalFlow : kind == "barometer" ? SensorKind::Barometer : kind == "gnss" ? SensorKind::Gnss
                       : kind == "camera" ? SensorKind::Camera : SensorKind::Stereo;
    const bool placed = a.has("face") || a.has("point"), onTop = k == SensorKind::Imu || k == SensorKind::Barometer || k == SensorKind::Gnss;
    if (!placed && !onTop) return e = "face: '+x'..'-z' (or point and normal) - the side a " + kind + " looks out of", false;
    const FaceSnap at = placed ? placeFrom(g, a, Vector3(0.0_r)) : snapToFace(g, t->id, BoxFace::PlusY, Vector3(0.0_r)); // an IMU, a barometer, a GNSS antenna: flat on top
    const uint32_t id = attachSensor(g, t->id, at, k);
    return r.set("id", id), id != 0 || (e = "no place on the shape: face '+x'..'-z', or point on its surface", false);
}

// assembly_camera: a stereo camera with its housing (CameraHousing.h), on a face of a shape or free in the world.
static bool cameraOp(SceneGraph& g, const Value& a, Value& r, std::string& e) {
    CameraHousing h;
    h.model = a["model"].text("");
    h.name = a["name"].text(h.name);
    h.baseline = Real(a["baseline"].number(double(h.baseline)));
    h.fovDeg = Real(a["fov"].number(double(h.fovDeg)));
    h.width = int(a["width"].integer(h.width)), h.height = int(a["height"].integer(h.height));
    h.housed = a["housed"].truth(true);
    const std::string kind = a["kind"].text("stereo");
    if (kind != "stereo" && kind != "camera") return e = "kind: stereo or camera", false;
    if (kind == "camera") h.kind = SensorKind::Camera, h.name = a["name"].text("Камера"), h.width = int(a["width"].integer(640)), h.height = int(a["height"].integer(360)); // 16:9
    if (!(h.baseline > 0 && h.baseline < 2 && h.fovDeg > 1 && h.fovDeg < 170 && h.width >= 16 && h.height >= 16 && h.width <= 4096 && h.height <= 4096))
        return e = "baseline 0..2 m, fov 1..170 degrees, width and height 16..4096 pixels", false;
    Vector3 position, lookAt;
    PlacedCamera c;
    if (a.has("target")) {
        const Entity* t = entityOf(g, a);
        if (!t) return e = "no shape " + std::to_string(a["target"].integer()), false;
        c = mountStereoCamera(g, h, t->id, placeFrom(g, a, Vector3(0.0_r)));
    } else if (vectorArg(a, "position", position) && vectorArg(a, "look_at", lookAt)) {
        c = addStereoCamera(g, h, position, lookAt);
    } else {
        return e = "needs a target shape (and its face, or point and normal) or a position and look_at", false;
    }
    if (!c.problem.empty()) return e = c.problem, false;
    return r.set("housing", c.housing), r.set("sensor", c.sensor), r.set("joint", c.joint), true;
}

static SceneOp encoderSceneOp() {
    return {"assembly_encoder", "An incremental encoder on the joint's main freedom. A line gives four quadrature counts. "
                                "reference explicitly supplies the calibrated joint coordinate at count zero, in rad or m; "
                                "omitting it leaves absolute position unreferenced. No automatic homing or true-pose lookup.",
            "{joint: int, lines?: int, reference?: rad|m}", {},
            [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        if (a.has("reference") && (a["reference"].type() != Value::Type::Number || !std::isfinite(a["reference"].number()) ||
                                  std::fabs(a["reference"].number()) > 1e6)) return e = "reference is a finite calibrated radian or metre coordinate", false;
        const uint32_t id = attachEncoder(g, uint32_t(a["joint"].integer()), a["lines"].integer(500));
        if (id && a.has("reference"))
            for (SensorObject& sensor : g.sensors)
                if (sensor.id == id) sensor.hasEncoderReference = true, sensor.encoderReference = Real(a["reference"].number());
        return r.set("id", id), id != 0 || (e = "no joint " + std::to_string(a["joint"].integer()), false);
    }};
}

// assembly_check: the mechanism read before it plays, no physics - what the engine would be handed wrong. A joint whose
// locked freedom is not at zero was made where its links are not (a link moved after the joint: the engine pulls them
// together with a blow), a joint with a link gone, and two bodies of a mechanism whose boxes cross. Joined links are
// left out of the second: a joint's links do not collide. The boxes are the shapes' world bounds, so a turned shape
// may report a crossing that its true shape does not have.
constexpr Real kApartM = 0.002_r, kApartRad = 0.02_r, kCrossM = 0.005_r, kRatio = 20000;

// Bounds for one body's collision geometry. Child objects, including actuator glyphs, have their own identity.
AABB collisionBounds(const SceneGraph& g, const Entity& e) {
    if (!e.visible || !(e.collider.enabled || e.rigid.autoCollider)) return {};
    const TriMesh mesh = entityLocalMesh(e, g.baseDirectory);
    Entity physical = e;
    if (!e.collider.enabled) physical.collider.kind = ColliderKind::Auto;
    const ColliderRole c = heldCollider(physical, mesh);
    const Quaternion body = entityRotation(e);
    AABB world;
    if (!sizedByNumbers(c.kind)) {
        for (const Vector3& p : mesh.positions) world.expand(e.position + body.rotate(p));
        return world;
    }
    const Vector3 centre = e.position + body.rotate(c.offset);
    const Vector3 half = c.size * 0.5_r;
    if (c.kind == ColliderKind::Sphere) return AABB(centre - half, centre + half);
    const Quaternion q = body * colliderTurn(c);
    for (int i = 0; i < 8; ++i)
        world.expand(centre + q.rotate(Vector3(i & 1 ? half.x : -half.x, i & 2 ? half.y : -half.y, i & 4 ? half.z : -half.z)));
    return world;
}

// Authored geometry, including transforms and instances. Missing meshes must not
// quietly turn into plausible measurements of the renderer's placeholder box.
bool measureEntityBounds(const SceneGraph& graph, const Value& args, Value& answer, std::string& error) {
    std::set<uint32_t> requested;
    if (args["ids"].type() != Value::Type::List || !args["ids"].size())
        return error = "ids must be a nonempty list of entity IDs", false;
    for (const Value& raw : args["ids"].items()) {
        const double id = raw.number(-1);
        if (!(id > 0 && id <= UINT32_MAX && id == std::floor(id)))
            return error = "expected a positive integer entity ID", false;
        requested.insert(uint32_t(id));
    }
    auto describe = [](const AABB& box) {
        Value row = Value::map();
        row.set("min", vectorValue(box.lo)), row.set("max", vectorValue(box.hi));
        row.set("size", vectorValue(box.extent())), row.set("center", vectorValue(box.center()));
        return row;
    };
    Value objects = Value::list();
    AABB total;
    for (const Entity& entity : worldEntities(graph)) {
        if (!requested.erase(entity.id)) continue;
        const TriMesh mesh = entityLocalMesh(entity, graph.baseDirectory, &error);
        if (mesh.positions.empty() || !error.empty()) {
            error = "cannot measure entity " + std::to_string(entity.id) + ": " + error;
            return false;
        }
        const Quaternion rotation = entityRotation(entity);
        AABB box;
        for (const Vector3& p : mesh.positions) box.expand(entity.position + rotation.rotate(p));
        total.expand(box);
        Value row = describe(box);
        row.set("id", entity.id), row.set("local_size", vectorValue(mesh.bounds().extent()));
        objects.push(row);
    }
    if (!requested.empty()) return error = "not an entity: " + std::to_string(*requested.begin()), false;
    answer.set("objects", objects), answer.set("bounds", describe(total)), answer.set("unit", "m");
    return true;
}

SceneOp checkOp() {
    return {"assembly_check", "The mechanism checked before it plays (the scene untouched): a joint whose links are not where it holds "
                              "them (a locked freedom off zero: its coordinate, mm or degrees), a joint with a link gone, bodies of a "
                              "mechanism whose bounding boxes cross by more than 5 mm. Answers clean (nothing found; the answer's own ok only says the check ran) and problems: kind (joint_apart, joint_link, "
                              "overlap, joint_weak, mass_ratio, no_collider, wheel_axis, mesh_missing), id, with (the other body), text; a joint_apart also dof (tx..rz) and off (m or rad), its coordinate as a number; an overlap off (m), how deep; "
                              "a joint_weak (a driven turn whose most torque - the servo's limit, a DC motor's stall K U / R - is below the weight past it at its worst lever; not said when a model past it has no mass of its own) dof, off (N m, the torque it needs) and most (N m, what it gives); a mass_ratio (a joint whose links' masses differ over 20 000 times: from about 40 000 the light one is thrown about) with (the light link) and off (the ratio); a no_collider: a free body (no joint holds it) with no collider - it falls through everything; a wheel_axis: a hinge turning its one round link (a cylinder shape or collider, held by no other joint - a wheel, not a column) more than 10° off that link's own axis - with (the wheel), off (rad); a mesh_missing: a model file that cannot be read - a box of its size stands in for it",
            "{}", [](const SceneGraph& g, const Value&, Value& r, std::string&) {
        Value problems = Value::list();
        const auto report = [&](const char* kind, uint32_t id, uint32_t with, const std::string& text, int dof = -1, Real off = 0, Real most = 0) {
            Value p = Value::map();
            p.set("kind", kind), p.set("id", id);
            if (with) p.set("with", with);
            if (dof >= 0) p.set("dof", std::string(1, "tr"[dof / 3]) + "xyz"[dof % 3]);
            if (dof >= 0 || off != 0) p.set("off", double(off));
            if (most > 0) p.set("most", double(most));
            p.set("text", text);
            problems.push(p);
        };
        std::vector<uint32_t> held; // the bodies of a mechanism: the links of the joints
        const auto joined = [&](uint32_t x, uint32_t y) {
            return std::any_of(g.joints.begin(), g.joints.end(), [&](const JointObject& j) { return (j.a == x && j.b == y) || (j.a == y && j.b == x); });
        };
        for (const JointObject& j : g.joints) {
            if (!findEntity(g, j.a) || (j.b && !findEntity(g, j.b))) {
                report("joint_link", j.id, 0, "joint " + std::to_string(j.id) + " holds a shape that is not there");
                continue;
            }
            held.push_back(j.a), held.push_back(j.b);
            Real x[6];
            jointCoordinates(g, j, x);
            for (int k = 0; k < 6; ++k) {
                if (j.dof[k].motion != JointMotion::Locked || std::fabs(x[k]) <= (k < 3 ? kApartM : kApartRad)) continue;
                report("joint_apart", j.id, 0, "joint " + std::to_string(j.id) + " is " + (k < 3 ? format("%.1f mm", double(x[k]) * 1000) : format("%.1f°", double(x[k]) * 180 / double(kPi))) +
                       " off on a locked " + (k < 3 ? "travel" : "turn") + " (" + (k < 3 ? "xyz"[k] : "xyz"[k - 3]) + "): its two frames do not meet - put the joint again",
                       k, x[k]);
            }
        }
        // A wheel turned about the wrong axis: a hinge whose one round link (a cylinder: its shape, or its collider) does
        // not turn about its own axis - it spins like a weathervane and the car does not roll. Both halves of such a joint
        // agree, so joint_apart is silent; a tester's rear wheels got vertical hinges and the check said clean.
        for (const JointObject& j : g.joints) {
            if (j.dof[3].motion == JointMotion::Locked) continue;
            Vector3 oA, oB;
            Quaternion qA, qB;
            jointWorldFrames(g, j, oA, qA, oB, qB);
            const Vector3 turn = qB.rotate(Vector3(1, 0, 0));
            Vector3 axisA, axisB, centreA, centreB;
            const bool roundA = roundAxis(g, j.a, centreA, axisA), roundB = roundAxis(g, j.b, centreB, axisB);
            if (roundA == roundB) continue; // a body and its wheel: two rounds (gears) or none are not this case
            const uint32_t wheel = roundA ? j.a : j.b;
            // A wheel turns about a point inside it; a rod hinged at its end (a dog's shin, a pendulum) is not a wheel:
            // its joint stands off its middle by about half its length (a quadruped's four shins were all called wheels).
            const Entity* round = findEntity(g, wheel);
            const Real reach = std::max({round->size.x, round->size.y, round->size.z});
            if (length((roundA ? oA : oB) - (roundA ? centreA : centreB)) > Real(0.25) * reach) continue;
            // A wheel hangs on its axle alone; a round part with other joints is a column, a post - its joints say how it
            // turns (a crane's boom on its cylinder column was taken for a wheel).
            if (std::count_if(g.joints.begin(), g.joints.end(), [&](const JointObject& o) { return o.a == wheel || o.b == wheel; }) > 1) continue;
            const Real off = ke::acos(std::min(Real(1), std::fabs(dot(turn, roundA ? axisA : axisB))));
            if (off <= Real(10) * kPi / 180) continue;
            const Entity* e = findEntity(g, wheel);
            report("wheel_axis", j.id, wheel, "joint " + std::to_string(j.id) + " turns " + e->name + " " + format("%.0f°", double(off) * 180 / double(kPi)) +
                   " off its own axis: it spins like a weathervane, it does not roll - put the joint's axis along the wheel's", 3, off);
        }
        // A driven turn too weak to hold what hangs on it: its most torque (a servo's limit, a DC motor's stall K N U / R)
        // below the weight of everything past it at its worst lever, M |g⊥| |c⊥| about the axis - the motor that «does
        // nothing» with no word why.
        for (const JointObject& j : g.joints)
            for (int k = 3; k < 6; ++k) {
                const JointDrive& d = j.dof[k].drive;
                const Real most = d.constant > 0 ? d.jointConstant() * d.voltage / d.resistance : d.enabled ? d.maxForce : 0;
                if (j.dof[k].motion == JointMotion::Locked || !(most > 0) || !std::isfinite(most)) continue;
                Vector3 oA, oB;
                Quaternion qA, qB;
                jointWorldFrames(g, j, oA, qA, oB, qB);
                const Vector3 axis = qB.rotate(Vector3(k == 3, k == 4, k == 5));
                Real mass = 0;
                bool known = true; // a model's mass is its collider's, counted by the engine at ▶: then this says nothing
                Vector3 moment(0.0_r);
                std::vector<uint32_t> load{j.a}, seen;
                while (!load.empty()) { // the link and all past it: the links its joints hold, the shapes under them
                    const uint32_t id = load.back();
                    load.pop_back();
                    if (std::find(seen.begin(), seen.end(), id) != seen.end()) continue;
                    seen.push_back(id);
                    if (const Entity* e = findEntity(g, id); e && e->rigid.dynamic()) {
                        known = known && (e->rigid.mass > 0 || e->shape != ShapeKind::Mesh);
                        Vector3 at;
                        Quaternion turn;
                        worldPose(g, *e, at, turn);
                        mass += bodyMass(*e), moment = moment + at * bodyMass(*e);
                    }
                    for (const JointObject& next : g.joints)
                        if (next.b == id && next.id != j.id) load.push_back(next.a);
                    for (const Entity& child : g.entities)
                        if (child.parent == id) load.push_back(child.id);
                }
                if (!known || !(mass > 0)) continue;
                const Vector3 lever = moment * (1 / mass) - oB, g0 = g.world.gravity;
                const Real need = mass * length(g0 - axis * dot(g0, axis)) * length(lever - axis * dot(lever, axis));
                if (need > most)
                    report("joint_weak", j.id, 0, "joint " + std::to_string(j.id) + " holds " + format("%.2f kg", double(mass)) + ": its weight at the worst angle needs " +
                           format("%.2f N m", double(need)) + ", the drive gives at most " + format("%.2f N m", double(most)) + " - it will not lift it",
                           k, need, most);
            }
        // Two links of a joint whose masses differ by more than kRatio: measured on a double pendulum (peak 3 m/s as it
        // should be), 12 500:1 swings right, 41 667:1 reaches 8 m/s, 1 250 000:1 - 73 m/s: the light one is thrown about.
        for (const JointObject& j : g.joints) {
            const Entity *a = findEntity(g, j.a), *b = findEntity(g, j.b);
            if (!a || !b || !a->rigid.dynamic() || !b->rigid.dynamic()) continue;
            if ((a->shape == ShapeKind::Mesh && !(a->rigid.mass > 0)) || (b->shape == ShapeKind::Mesh && !(b->rigid.mass > 0))) continue;
            const Real ma = bodyMass(*a), mb = bodyMass(*b);
            if (!(ma > 0) || !(mb > 0)) continue;
            const Real ratio = std::max(ma, mb) / std::min(ma, mb);
            const Entity& light = ma < mb ? *a : *b;
            const Entity& heavy = ma < mb ? *b : *a;
            if (ratio > kRatio)
                report("mass_ratio", j.id, light.id, light.name + " (" + format("%.3g kg", double(bodyMass(light))) + ") is " + format("%.0f", double(ratio)) +
                       " times lighter than " + heavy.name + " on joint " + std::to_string(j.id) + ": from about 40 000 the light one is thrown about - make it heavier",
                       -1, ratio);
        }
        std::sort(held.begin(), held.end());
        const std::vector<Entity> entities = worldEntities(g);
        std::vector<AABB> bounds(entities.size());
        for (size_t i = 0; i < entities.size(); ++i) {
            const Entity& e = entities[i];
            if (e.rigid.dynamic() && std::binary_search(held.begin(), held.end(), e.id)) bounds[i] = collisionBounds(g, e);
        }
        for (size_t i = 0; i < entities.size(); ++i) {
            const Entity& p = entities[i];
            const AABB& pa = bounds[i];
            if (!pa.valid()) continue;
            for (size_t k = i + 1; k < entities.size(); ++k) {
                const Entity& q = entities[k];
                const AABB& qa = bounds[k];
                if (!qa.valid() || joined(p.id, q.id)) continue;
                const Vector3 depth = vmin(pa.hi, qa.hi) - vmax(pa.lo, qa.lo);
                const Real least = std::min({depth.x, depth.y, depth.z});
                if (least > kCrossM) report("overlap", p.id, q.id, p.name + " and " + q.name + ": bounding boxes cross by " + format("%.1f mm", double(least) * 1000), -1, least);
            }
        }
        // A free body nothing can touch: no collider, no joint holding it - at Play it falls through the floor and everything,
        // and a newcomer learnt why only from the height plot (-100 m). A link of a mechanism may go without one: its joints hold it.
        for (const Entity& e : entities)
            if (e.visible && e.rigid.dynamic() && !e.collider.enabled && !e.rigid.autoCollider && !std::binary_search(held.begin(), held.end(), e.id))
                report("no_collider", e.id, 0, e.name + " is a body with no collider and no joint: at Play it falls through everything - add a collider");
        // A model file that cannot be read (deleted with a cache, moved): a box of its size stands in, drawn and simulated.
        for (const Entity& e : entities) {
            std::string unread;
            if (e.shape == ShapeKind::Mesh && maxComp(modelFileExtent(e.meshFile, g.baseDirectory, &unread)) <= 0)
                report("mesh_missing", e.id, 0, e.name + ": " + unread + " - a box of its size stands in");
        }
        return r.set("clean", problems.items().empty()), r.set("problems", problems), true;
    }, {}};
}

std::vector<SceneOp> assemblySceneOps() {
    std::vector<SceneOp> ops = presetOps();
    ops.push_back({"scene_bounds", "Measure the authored meshes of explicit entities in metres: local_size, world-axis bounds per entity and their union. No implicit children, no live poses or collider approximation.",
                   "{ids: [int, ...]}", measureEntityBounds, {}});
    ops.push_back(checkOp());
    ops.push_back({"assembly_snap", "Where a link of `size` goes against a face of the target (a face, or the one nearest a world point)",
                   "{target: int, face?: '+x'..'-z', point?: [x,y,z], normal?: [x,y,z], size?: [x,y,z]}", [](const SceneGraph& g, const Value& a, Value& r, std::string& e) {
        Vector3 size(0.2_r);
        vectorArg(a, "size", size);
        const FaceSnap s = placeFrom(g, a, size);
        if (!s.found) return e = "no shape " + std::to_string(a["target"].integer()) + ", or no face or point given", false;
        const Value v = snapValue(s);
        for (size_t k = 0; k < v.keys().size(); ++k) r.set(v.keys()[k], v.at(k));
        return true;
    }, {}});
    ops.push_back({"assembly_attach", "A new link against a face of the target, joined to it at the face's centre (the magnet's click): shaped as the target, "
                   "a body of its own - default density, friction and collider, nothing of what the target is made of. "
                   "axis: 0 and 1 across the face, 2 along its normal (a wheel); the answer gives the joint's axis in the world. Answers id (the new "
                   "link, as entity) and joint",
                   "{target: int, face: '+x'..'-z', joint?: 'hinge'|'weld'|'slider'|'ball'|'cylinder'|'universal'|'planar', axis?: 0|1|2, size?: [x,y,z], name?: str}",
                   {}, [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        BoxFace f = BoxFace::PlusX;
        const Entity* t = entityOf(g, a);
        if (!t || !face(a["face"], f) || !kindOk(a["joint"])) return e = "needs a shape's id, a face and a known joint kind", false;
        const Attached done = attachToFace(g, t->id, f, linkLike(g, *t, a), JointType::Hinge, a["axis"].integer(0));
        setKind(g, done.joint, a["joint"]);
        Vector3 at, axis; // the joint's axis in the world: no second call to learn which way the link turns
        if (const JointObject* j = findJoint(g, done.joint)) jointWorldFrame(g, *j, at, axis);
        Value along = Value::list();
        for (int k = 0; k < 3; ++k) along.push(axis[k]);
        return r.set("id", done.entity), r.set("entity", done.entity), r.set("joint", done.joint), r.set("axis", along), true;
    }});
    ops.push_back({"assembly_connect", "Joints among the shapes at once, one step: each pair that touches (pattern touching) or each to the "
                                       "next in the order given (chain: the first is the base, each hangs on the one before) - each as assembly_joint "
                                       "makes it with no place given: where the two meet, of `type` (hinge). Pairs joined already are left. The joints "
                                       "are the answer",
                   "{ids, type?: 'hinge'|'weld'|'slider'|'ball'|'cylinder'|'universal'|'planar'|'shock', pattern?: 'touching'|'chain', independent?: bool}", {},
                   [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        const std::vector<uint32_t> ids = idsArg(a);
        const std::string pattern = a["pattern"].text("touching");
        if (pattern != "touching" && pattern != "chain") return e = "pattern is touching or chain", false;
        if (ids.size() < 2) return e = "connect needs two shapes or more in ids", false;
        for (uint32_t id : ids)
            if (!findEntity(g, id)) return e = "no shape " + std::to_string(id), false;
        if (a.has("type") && (a["type"].text("") == "rope" || a["type"].text("") == "spring" || !kindOk(a["type"])))
            return e = "type is a joint's kind (a rope or a spring ties two points: assembly_joint)", false;
        std::vector<std::pair<uint32_t, uint32_t>> pairs; // (a: moves, b: it hangs on)
        if (pattern == "chain") {
            for (size_t k = 1; k < ids.size(); ++k) pairs.push_back({ids[k], ids[k - 1]});
        } else {
            // what it hangs on: the part already in a mechanism (joined, or fixed) - a wheel on its hub that rides a shock -, else the bigger
            const auto base = [&](uint32_t id) {
                const Entity* e = findEntity(g, id);
                return (e && e->rigid.enabled && e->rigid.fixed) || std::any_of(g.joints.begin(), g.joints.end(), [id](const JointObject& j) { return j.a == id || j.b == id; });
            };
            const auto volume = [&](uint32_t id) { const AABB b = shapeBounds(g, id); return b.valid() ? b.extent().x * b.extent().y * b.extent().z : 0; };
            for (size_t i = 0; i < ids.size(); ++i)
                for (size_t k = i + 1; k < ids.size(); ++k) {
                    const AABB one = shapeBounds(g, ids[i]), two = shapeBounds(g, ids[k]);
                    if (!one.valid() || !two.valid() || maxComp(vmax(two.lo - one.hi, one.lo - two.hi)) > 0.005_r) continue; // 5 mm apart at most
                    const bool kHolds = base(ids[i]) != base(ids[k]) ? base(ids[k]) : volume(ids[k]) >= volume(ids[i]);
                    pairs.push_back(kHolds ? std::make_pair(ids[i], ids[k]) : std::make_pair(ids[k], ids[i]));
                }
        }
        const SceneOp* joint = findSceneOp("assembly_joint");
        Value made = Value::list();
        std::string notes;
        for (const auto& [ma, mb] : pairs) {
            if (std::any_of(g.joints.begin(), g.joints.end(), [&](const JointObject& j) { return (j.a == ma && j.b == mb) || (j.a == mb && j.b == ma); })) continue;
            Value args = Value::map(), answer = Value::map();
            args.set("a", int64_t(ma)), args.set("b", int64_t(mb));
            if (a.has("independent")) args.set("independent", a["independent"]);
            if (a.has("type")) args.set("type", a["type"].text(""));
            if (!joint->edit(g, args, answer, e)) return false;
            made.push(answer["joint"].integer());
            const std::string note = answer["note"].text("");
            if (!note.empty() && notes.find(note) == std::string::npos) notes += (notes.empty() ? "" : "; ") + note;
        }
        if (pairs.empty()) return e = "no two of the shapes touch (5 mm apart at most) - pattern chain joins them in order", false;
        if (made.size() == 0) return e = "the shapes are joined already", false;
        r.set("joints", made);
        r.set("note", "Суставов: " + std::to_string(made.size()) + (notes.empty() ? "" : "; " + notes));
        return true;
    }, true});
    ops.push_back({"assembly_joint", "A joint between two shapes (b 0: the world) at a world point along a world direction - none given, "
                                     "where the two meet, about the likeliest of three axes (jointAxes: the faces' normal and the two along them; a slider or a shock along the weight, a round part on its own axis, never coaxial with a hinge next in the chain) - the answer's axes lists them, the likeliest first; the answer says both (a shock: a slider "
                                     "whose own spring (its line spring: stiffness, damping, rest - no servo) carries a weight at 4 Hz, damping ratio 0.5, its rest set short by its sag so the weight stands where it was made from Play on - a's "
                                     "when b is fixed or the world, else the heavier one's shared by its shocks, the earlier ones set to the new share unless "
                                     "changed by hand). A shape that is geometry only becomes a body - a, the moving link, rigid; b, what it hangs on, rigid, "
                                     "and fixed when the joint starts a mechanism (neither joined yet), free when it adds to one - since a joint holds "
                                     "bodies; the answer's note says which. A rope or a spring ties point anchor of a to point to of b "
                                     "instead, turning freely at both: a rope holds them at most length apart (none: as far as they are), slack nearer; a "
                                     "spring pulls them to length at rest with stiffness N/m and damping N s/m (none: a's weight hangs on it at 1.5 Hz, "
                                     "damping ratio 0.1)",
                   "{a: int, b: int, type?: 'hinge'|'weld'|'slider'|'ball'|'cylinder'|'universal'|'planar'|'shock'|'rope'|'spring', anchor?: [x,y,z], "
                   "axis?: [x,y,z], to?: [x,y,z], length?: number (m), stiffness?: number (N/m), damping?: number (N s/m), independent?: bool}",
                   {}, [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        if (a["type"].text("") == "rope" || a["type"].text("") == "spring") return tetherOp(g, a, r, e);
        if (a.has("to") || a.has("length") || a.has("stiffness") || a.has("damping"))
            return e = "to, length, stiffness and damping are a rope's or a spring's (type rope or spring)", false;
        Vector3 anchor, axis(0, 1, 0), normal(0, 1, 0);
        const uint32_t ea = uint32_t(a["a"].integer()), eb = uint32_t(a["b"].integer());
        if (!kindOk(a["type"]) || !findObject(g, ea) || (eb != 0 && !findObject(g, eb)) || (a.has("anchor") ? !vectorArg(a, "anchor", anchor) : eb == 0))
            return e = "needs two shapes (b 0: the world, and then an anchor) and a known kind", false;
        if (ea == eb) return e = "a joint holds two different shapes: a and b are the same one", false;
        if (eb != 0) { // the faces that meet give the normal - and the anchor, unless one is given
            const Vector3 met = meeting(g, ea, eb, normal);
            if (!a.has("anchor")) anchor = met;
        }
        if (a["type"].text("") == "shock") normal = normalize(g.world.gravity) * -1.0_r; // it carries weight
        const std::vector<Vector3> axes = jointAxes(g, ea, eb, anchor, normal, a["type"].text("hinge"));
        if (!vectorArg(a, "axis", axis)) axis = axes[0];
        const std::string note = bodiesForJoint(g, ea, eb, a["independent"].truth()); // geometry alone is never built - and a shock's spring weighs the body
        const uint32_t joint = addJoint(g, JointType::Hinge, ea, eb, anchor, axis);
        if (a["type"].text("") == "shock") makeShock(g, joint, ea);
        else setKind(g, joint, a["type"]);
        if (!note.empty()) r.set("note", note);
        if (const JointObject* j = findJoint(g, joint)) jointWorldFrame(g, *j, anchor, axis);
        if (!a.has("axis")) { // the others it might have taken, likeliest first: an axis given picks one
            Value others = Value::list();
            for (const Vector3& x : axes) others.push(vectorValue(x));
            r.set("axes", others);
        }
        return r.set("id", joint), r.set("joint", joint), r.set("anchor", vectorValue(anchor)), r.set("axis", vectorValue(axis)), true;
    }});
    ops.push_back({"assembly_actuator", "Join two shapes with a motor in one step: a hinge (rotary) or a slider (linear) along a world "
                                        "axis, put where they meet (anchor: else the middle of the face they touch by), with a servo tuned to "
                                        "what it carries - it holds the pose it is made in, drooping a degree at most, critically damped. "
                                        "Then assembly_drive target turns or slides it. Geometry alone becomes a body (the note says)",
                   "{kind?: rotary|linear, a: int, b?: int, axis?: [x,y,z], anchor?: [x,y,z]}", {}, actuatorOp});
    ops.push_back({"assembly_sensor", "A sensor put on a thing, no shape of its own: on a face of a shape a sonar looks out of it (x along the "
                                      "normal), an IMU lies flat on it (z out; no face: on top), a touch pad reads the contacts' normal force through it, a stereo "
                                      "camera looks out of it (its two lenses across the face; sensor_frame takes its pair), a camera too with one lens (a picture, no "
                                      "depth), a lidar "
                                      "sends its pattern of rays out of it - a beam, a ring, a sphere, a narrow grid, by its spec's rays_h, "
                                      "fov_h_deg, rays_v, fov_v_deg (its ring level on a side face), an optical_flow looks out of it at the surface sliding by "
                                      "(on the bottom: how fast the floor goes past, rad/s - times the height, the speed), a barometer reads the air's pressure of its "
                                      "height, a gnss its fix - position, velocity, lat, lon, alt (both with no face: on top); on a joint "
                                      "a wrench reads the force and torque it passes to its link, an effort its drive's force along a freedom (the truth: no device "
                                      "measures it so), a current its DC motor's winding current through a current sensor's datasheet (A; the torque is the motor's "
                                      "K N times it)",
                   "{target: int, kind: 'imu'|'sonar'|'touch'|'stereo'|'camera'|'lidar'|'optical_flow'|'barometer'|'gnss', face?: '+x'..'-z', point?: [x,y,z], normal?: [x,y,z]} | "
                   "{joint: int, kind: 'wrench'|'effort'|'current', dof?: 'tx'..'rz'}, and for an imu, a sonar, a wrench, a lidar, an optical_flow, a barometer, a gnss or a current model?: str (a row of "
                   "its table, sensor_models; none: the table's first), spec?: {key: number} over it", {}, sensorOp});
    ops.push_back({"sensor_models", "The tables of sensor models (data/sensors/<kind>.csv, a row per model as its datasheet states it) "
                                    "and the fields of each kind's datasheet: key, words, unit, range, the value of a sensor no model gave one",
                   "{kind?: 'imu'|'sonar'|'wrench'|'lidar'|'optical_flow'|'barometer'|'gnss'|'current'}", [](const SceneGraph&, const Value& a, Value& r, std::string& e) {
        Value kinds = Value::list();
        for (SensorKind k : kTableKinds) {
            if (a.has("kind") && a["kind"].text("") != sensorKindKey(k)) continue;
            Value kind = Value::map(), fields = Value::list(), models = Value::list();
            for (const Field& f : specFields(k)) {
                Value x = Value::map();
                x.set("key", f.key), x.set("label", f.label), x.set("unit", f.unit), x.set("unit_text", unitText(f.unit)), x.set("min", f.min),
                    x.set("max", f.max), x.set("value", f.value);
                fields.push(x);
            }
            for (const SensorModel* m : sensorCatalog().models(k)) {
                Value x = Value::map(), values = Value::map();
                for (const auto& [key, v] : m->values) values.set(key, double(v));
                x.set("model", m->name), x.set("source", m->source), x.set("spec", values);
                models.push(x);
            }
            kind.set("kind", sensorKindKey(k)), kind.set("fields", fields), kind.set("models", models);
            kinds.push(kind);
        }
        if (kinds.size() == 0) return e = "kind is imu, sonar, wrench, lidar, optical_flow, barometer or gnss", false;
        Value files = Value::list();
        for (const std::string& f : sensorCatalog().files()) files.push(f);
        return r.set("kinds", kinds), r.set("files", files), true;
    }, {}});
    ops.push_back({"sensor_spec", "A sensor's datasheet: a model's numbers from its table, and numbers given over them (the model's name stays as "
                                  "where they came from; as_model says whether they still are its). Answers the datasheet",
                   "{sensor: int, model?: str, spec?: {key: number}}", {}, [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        SensorObject* s = sensorOf(g, uint32_t(a["sensor"].integer()));
        if (!s) return e = "no sensor " + std::to_string(a["sensor"].integer()), false;
        if (!setSpec(*s, a, e)) return false;
        r.set("id", s->id);
        return r.set("datasheet", specAnswer(*s)), true;
    }});
    ops.push_back({"assembly_camera", "A stereo camera with a body of its own, as one is bought: the housing (model: an OBJ or STL made in "
                                      "the mount's frame - +x out of the lenses, +y along the baseline, lenses on its mid-line, metres; none: a "
                                      "box about the lenses) and the stereo sensor its child on the lenses' axis, 1 mm before its front. On a "
                                      "face of a shape: its back on the face, looking out, welded to the shape when that moves. Free: fixed at "
                                      "position, looking at look_at, its baseline level. Answers the housing's, the sensor's and the weld's ids. housed false: the eyes alone - a sensor with a pose, free in the world or the child of the shape, no housing and no weld (housing 0). kind camera: one lens, no depth (baseline unused) - the same camera, placed the same way",
                   "{target?: int, face?: '+x'..'-z', point?: [x,y,z], normal?: [x,y,z], position?: [x,y,z], look_at?: [x,y,z], model?: str, "
                   "name?: str, baseline?: m (0.10), fov?: degrees (65), width?: px (320; a camera 640), height?: px (240; a camera 360), housed?: bool (true), kind?: 'stereo'|'camera'}", {}, cameraOp});
    ops.push_back(encoderSceneOp());
    ops.push_back(wheelModuleOp());
    ops.push_back(driveSceneOp());
    ops.push_back(gripSceneOp());
    ops.push_back({"assembly_power", "Power a DC motor with a driver at duty 0. Default: first battery or a new 3S pack. "
                                    "Pass battery for an existing pack or new_battery=true for a separate one. Returns id and battery.",
                   "{joint: int, battery?: int, new_battery?: bool}", {}, [](SceneGraph& g, const Value& a, Value& r, std::string& e) {
        const uint32_t battery = uint32_t(a["battery"].integer(0));
        const bool newBattery = a["new_battery"].truth();
        if (newBattery && battery) return e = "choose battery or new_battery, not both", false;
        if (battery && std::none_of(g.batteries.begin(), g.batteries.end(), [&](const BatteryObject& b) { return b.id == battery; }))
            return e = std::to_string(battery) + " is no battery (scene_list {kind: battery} names them; 0: the scene's first, or a new 3S pack)", false;
        const uint32_t id = powerMotor(g, uint32_t(a["joint"].integer()), battery, newBattery);
        for (const DriverObject& d : g.drivers)
            if (d.id == id) r.set("battery", d.battery); // the pack it draws on - a new one, or the scene's first
        return r.set("id", id), id != 0 || (e = "joint " + std::to_string(a["joint"].integer()) + " has no DC motor: give it one first - assembly_drive {joint, kind: 'dcmotor', voltage, resistance, constant}", false);
    }});
    return ops;
}

} // namespace ke
