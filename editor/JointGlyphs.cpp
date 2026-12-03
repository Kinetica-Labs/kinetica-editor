// The glyphs of joints and the magnet's ghost box as line pairs (JointGlyphs.h).
#include "JointGlyphs.h"

#include "math/ElementaryFunctions.h"

#include <QJsonArray>

#include <algorithm>
#include <cmath>

using ke::Vector3;

namespace {

void segment(std::vector<float>& d, const Vector3& p, const Vector3& q) {
    d.insert(d.end(), {p.x, p.y, p.z, 0, q.x, q.y, q.z, 0});
}

// An arc about `axis` through the point centre + radius * from, from angle a0 to a1 [rad].
void arc(std::vector<float>& d, const Vector3& centre, const Vector3& axis, const Vector3& from, float radius, float a0, float a1) {
    const Vector3 u = ke::normalize(from), v = ke::cross(axis, u);
    const int n = std::max(4, int(24.0f * std::abs(a1 - a0) / 6.2831853f));
    Vector3 prev = centre + (u * ke::cos(a0) + v * ke::sin(a0)) * radius;
    for (int k = 1; k <= n; ++k) {
        const float a = a0 + (a1 - a0) * float(k) / float(n);
        const Vector3 p = centre + (u * ke::cos(a) + v * ke::sin(a)) * radius;
        segment(d, prev, p);
        prev = p;
    }
}

// An arrowhead at `tip` pointing along `dir`, its two barbs in the plane of `side`.
void arrowhead(std::vector<float>& d, const Vector3& tip, const Vector3& dir, const Vector3& side, float length) {
    segment(d, tip, tip - dir * length + side * (0.5f * length));
    segment(d, tip, tip - dir * length - side * (0.5f * length));
}

Vector3 unitAxis(int k) {
    Vector3 e(0.0f);
    e[k] = 1;
    return e;
}

void triangle(std::vector<float>& d, const Vector3& p, const Vector3& q, const Vector3& s) {
    d.insert(d.end(), {p.x, p.y, p.z, 0, q.x, q.y, q.z, 0, s.x, s.y, s.z, 0});
}

// A limited freedom standing at a limit: within a millimetre, half a degree.
bool atLimit(const ke::JointVis& j, int d) {
    if (j.motion[d] != ke::JointMotion::Limited) return false;
    const float tolerance = d < 3 ? 1e-3f : 0.0087f, now = float(j.coordinates[d]);
    return now <= float(j.lowers[d]) + tolerance || now >= float(j.uppers[d]) - tolerance;
}

// A travel along frame b's axis k from its origin o: a double arrow, or the span between its limits with end bars and filled
// between them; a drive's spring beside it; `needle`, a bar where it is now; a servo's wedge where it is sent.
void travel(JointGlyphLines& out, bool red, const ke::JointVis& j, int k, const Vector3& o, float r, bool needle) {
    std::vector<float>& d = red ? out.limit : out.shape;
    const Vector3 e = j.frameB.rotate(unitAxis(k)), side = j.frameB.rotate(unitAxis((k + 1) % 3));
    const bool limited = j.motion[k] == ke::JointMotion::Limited;
    const float lo = limited ? float(j.lowers[k]) : -1.8f * r, hi = limited ? float(j.uppers[k]) : 1.8f * r;
    segment(d, o + e * lo, o + e * hi);
    if (limited) {
        for (float t : {lo, hi}) segment(d, o + e * t - side * (0.35f * r), o + e * t + side * (0.35f * r));
        std::vector<float>& f = red ? out.limitFill : out.fill;
        const Vector3 a = o + e * lo, b = o + e * hi, w = side * (0.35f * r);
        triangle(f, a - w, b - w, b + w), triangle(f, a - w, b + w, a + w);
    } else {
        arrowhead(d, o + e * hi, e, side, 0.45f * r), arrowhead(d, o + e * lo, e * -1.0f, side, 0.45f * r);
    }
    if (j.driven[k]) { // a spring's zigzag beside the span
        Vector3 prev = o + e * lo + side * (0.25f * r);
        for (int z = 1; z <= 12; ++z) {
            const Vector3 q = o + e * (lo + (hi - lo) * float(z) / 12.0f) + side * (z % 2 ? 0.5f * r : 0.25f * r);
            segment(d, prev, q);
            prev = q;
        }
    }
    if (needle) {
        const Vector3 now = o + e * float(j.coordinates[k]);
        segment(d, now - side * (0.5f * r), now + side * (0.5f * r));
    }
    if (j.servo[k]) { // a wedge beside the span, its tip at the target
        const Vector3 to = o + e * float(j.targets[k]) - side * (0.5f * r);
        triangle(out.target, to, to - side * (0.5f * r) + e * (0.25f * r), to - side * (0.5f * r) - e * (0.25f * r));
    }
}

// A turn about frame b's axis k: its ring, or the arc between its limits with end ticks and the sector between them filled,
// an arrowhead the way it counts positive; `alone` - the joint's only turn - its axis too, its head where the turn counts
// positive (the right hand); `needle`, a spoke at the turn it has now; a servo's wedge on the ring where it is sent;
// detailed, a drive's arrowhead ahead of the spoke.
void turn(JointGlyphLines& out, bool red, const ke::JointVis& j, int k, const Vector3& o, float r, bool alone, bool needle, bool detailed) {
    std::vector<float>& d = red ? out.limit : out.shape;
    const Vector3 e = j.frameB.rotate(unitAxis(k)), ref = j.frameB.rotate(unitAxis((k + 1) % 3)), v = ke::cross(e, ref);
    const auto at = [&](float a, float radius) { return o + (ref * ke::cos(a) + v * ke::sin(a)) * radius; };
    const bool limited = j.motion[k + 3] == ke::JointMotion::Limited;
    const float ring = r * (0.9f + 0.15f * float(k)); // a ball's three rings apart
    const float lo = limited ? float(j.lowers[k + 3]) : 0.0f, hi = limited ? float(j.uppers[k + 3]) : 6.2831853f;
    arc(d, o, e, ref, ring, lo, hi);
    if (limited) {
        for (float a : {lo, hi}) segment(d, at(a, 0.8f * ring), at(a, 1.2f * ring));
        std::vector<float>& f = red ? out.limitFill : out.fill;
        const int n = std::max(4, int(24.0f * (hi - lo) / 6.2831853f));
        for (int s = 0; s < n; ++s) triangle(f, o, at(lo + (hi - lo) * float(s) / float(n), ring), at(lo + (hi - lo) * float(s + 1) / float(n), ring));
    }
    const float sense = limited ? 0.5f * (lo + hi) : 0.0f;
    arrowhead(d, at(sense, ring), ref * -ke::sin(sense) + v * ke::cos(sense), e, 0.3f * r);
    if (alone) segment(d, o - e * (0.6f * ring), o + e * (1.8f * ring)), arrowhead(d, o + e * (1.8f * ring), e, ref, 0.3f * r);
    const float now = float(j.coordinates[k + 3]);
    if (needle) segment(d, o, at(now, ring));
    if (j.servo[k + 3]) { // a wedge outside the ring, its tip on it at the target
        const float to = float(j.targets[k + 3]);
        triangle(out.target, at(to, 1.02f * ring), at(to - 0.16f, 1.5f * ring), at(to + 0.16f, 1.5f * ring));
    }
    if (detailed && j.driven[k + 3]) arrowhead(d, at(now + 0.6f, ring), ref * -ke::sin(now + 0.6f) + v * ke::cos(now + 0.6f), e, 0.45f * r);
}

// A rope or a spring from a's point to b's, each end a small cross. A rope taut is straight; slack, it sags as the parabola of
// its length, down across the line (its arc d + 8 s^2 / 3d); pulled past its length (the solver's gap), the stretch is red.
// A spring is a coil of eight turns, its leads straight.
void tether(JointGlyphLines& out, const ke::JointVis& j, float r) {
    const Vector3 a = j.anchorA, b = j.anchorB, gap = a - b;
    const float d = ke::length(gap), mark = 0.18f * r;
    for (const Vector3& p : {a, b})
        for (int k = 0; k < 3; ++k) segment(out.shape, p - unitAxis(k) * mark, p + unitAxis(k) * mark);
    if (d < 1e-4f) return;
    const Vector3 u = gap / d;
    if (j.limited) {
        const float slack = float(j.upper) - d;
        Vector3 down = Vector3(0, -1, 0) - u * -u.y; // the world's down across the line
        if (ke::length(down) < 0.2f) down = j.frameB.rotate(unitAxis(1)) * -1.0f; // a rope hanging straight: any side
        down = ke::normalize(down);
        const float sag = slack > 1e-3f ? std::sqrt(3 * d * slack / 8) : 0.0f;
        Vector3 prev = b;
        for (int k = 1; k <= 24; ++k) {
            const float t = float(k) / 24.0f;
            const Vector3 p = b + gap * t + down * (4 * sag * t * (1 - t));
            segment(out.shape, prev, p);
            prev = p;
        }
        if (slack < -1e-2f) segment(out.limit, b + u * float(j.upper), a);
        return;
    }
    const Vector3 side = ke::normalize(ke::anyPerpendicular(u)), other = ke::cross(u, side);
    const float lead = 0.12f * d, radius = 0.5f * r, turns = 8;
    const Vector3 from = b + u * lead, to = a - u * lead;
    segment(out.shape, b, from), segment(out.shape, to, a);
    Vector3 prev = from;
    const int n = int(turns) * 12;
    for (int k = 1; k <= n; ++k) {
        const float t = float(k) / float(n), w = 6.2831853f * turns * t, fade = std::min(1.0f, std::min(t, 1 - t) * 24); // the coil eases in and out
        const Vector3 p = from + (to - from) * t + (side * ke::sin(w) + other * (1 - ke::cos(w)) * 0.5f) * (radius * fade);
        segment(out.shape, prev, p);
        prev = p;
    }
}

} // namespace

void appendJointGlyph(JointGlyphLines& out, const ke::JointVis& j, float size, bool detailed) {
    const float r = std::max(size, 0.01f);
    if (j.type == ke::JointType::Distance) return tether(out, j, r);
    const Vector3 o = j.anchorB;
    Vector3 gap = j.anchorA - j.anchorB; // the frames apart where the joint holds them together (not along a free travel): the solver's gap
    for (int k = 0; k < 3; ++k)
        if (j.motion[k] != ke::JointMotion::Locked) gap = gap - j.frameB.rotate(unitAxis(k)) * float(ke::dot(gap, j.frameB.rotate(unitAxis(k))));
    if (ke::length(gap) > 2e-3f) segment(out.limit, o, o + gap);
    int turns = 0, free = 0;
    for (int d = 0; d < 6; ++d) free += j.motion[d] != ke::JointMotion::Locked, turns += d >= 3 && j.motion[d] != ke::JointMotion::Locked;
    if (free == 0) appendBoxEdges(j.held ? out.shape : out.limit, o, j.frameB, Vector3(0.8f * r));
    const bool needle = detailed || free <= 2; // a ball's three or a planar's: when selected, else a tangle
    for (int k = 0; k < 3; ++k) { // red: at its limit, or the whole joint when the engine does not hold it
        if (j.motion[k] != ke::JointMotion::Locked) travel(out, !j.held || atLimit(j, k), j, k, o, r, needle);
        if (j.motion[k + 3] != ke::JointMotion::Locked) turn(out, !j.held || atLimit(j, k + 3), j, k, o, r, turns == 1, needle, detailed);
        if (!detailed) continue;
        const Vector3 e = j.frameB.rotate(unitAxis(k));
        segment(out.axis[k], o, o + e * (1.4f * r));
        arrowhead(out.axis[k], o + e * (1.4f * r), e, j.frameB.rotate(unitAxis((k + 1) % 3)), 0.25f * r);
    }
}

void appendBoxEdges(std::vector<float>& lines, const Vector3& centre, const ke::Quaternion& rotation, const Vector3& size) {
    const Vector3 h = size * 0.5f;
    auto corner = [&](int k) {
        return centre + rotation.rotate(Vector3(k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z));
    };
    for (int k = 0; k < 8; ++k)
        for (int bit : {1, 2, 4})
            if (!(k & bit)) segment(lines, corner(k), corner(k | bit));
}

namespace {

QJsonArray json3(const Vector3& v) { return QJsonArray{double(v.x), double(v.y), double(v.z)}; }
QJsonArray json4(const ke::Quaternion& q) { return QJsonArray{double(q.w), double(q.x), double(q.y), double(q.z)}; }

Vector3 vec3(const QJsonValue& v) {
    const QJsonArray a = v.toArray();
    return Vector3(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble()));
}

ke::Quaternion quat(const QJsonValue& v) {
    const QJsonArray a = v.toArray();
    return a.size() == 4 ? ke::Quaternion{float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble()), float(a[3].toDouble())}
                         : ke::Quaternion();
}

ke::JointType typeOf(const QString& word) {
    return word == "hinge" ? ke::JointType::Hinge : word == "slider" ? ke::JointType::Slider : word == "ball" ? ke::JointType::Ball
         : word == "weld" ? ke::JointType::Fixed : word == "rope" || word == "spring" ? ke::JointType::Distance : ke::JointType::Generic;
}

} // namespace

QJsonObject jointVisJson(const ke::JointVis& v, const char* kindWord) {
    QJsonArray motion, lower, upper, driven;
    for (int k = 0; k < 6; ++k) {
        motion.append(int(v.motion[k]));
        lower.append(double(v.lowers[k]));
        upper.append(double(v.uppers[k]));
        driven.append(v.driven[k]);
    }
    return QJsonObject{{"kind", kindWord}, {"anchor", json3(v.anchorA)}, {"axis", json3(v.axis)}, {"reference", json3(v.reference)},
                       {"size", double(v.size)}, {"limited", v.limited}, {"lower", double(v.lower)}, {"upper", double(v.upper)},
                       {"frame_a", json4(v.frameA)}, {"frame_b", json4(v.frameB)}, {"motion", motion}, {"lowers", lower},
                       {"uppers", upper}, {"driven", driven}, {"to", json3(v.anchorB)}};
}

ke::JointVis jointVisFromJson(const QJsonObject& j) {
    ke::JointVis v; // a ghost of a joint not made yet: no id, and no tie - its bodies' places are its anchor
    v.type = typeOf(j.value("kind").toString());
    v.anchorA = v.anchorB = v.bodyA = v.bodyB = vec3(j.value("anchor"));
    if (v.type == ke::JointType::Distance) v.anchorB = v.bodyB = vec3(j.value("to")); // a rope's or a spring's other end
    v.axis = vec3(j.value("axis"));
    v.reference = vec3(j.value("reference"));
    v.size = float(j.value("size").toDouble());
    v.limited = j.value("limited").toBool(), v.lower = float(j.value("lower").toDouble()), v.upper = float(j.value("upper").toDouble());
    v.frameA = quat(j.value("frame_a")), v.frameB = quat(j.value("frame_b"));
    const QJsonArray motion = j.value("motion").toArray(), lower = j.value("lowers").toArray(), upper = j.value("uppers").toArray(),
                     driven = j.value("driven").toArray();
    for (int k = 0; k < 6 && k < motion.size(); ++k) {
        v.motion[k] = ke::JointMotion(motion[k].toInt());
        v.lowers[k] = float(lower[k].toDouble()), v.uppers[k] = float(upper[k].toDouble()), v.driven[k] = driven[k].toBool();
    }
    return v;
}
