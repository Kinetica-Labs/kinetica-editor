#pragma once
// The frame a shape stands in on an anchor and an axis - a face's point and normal, an edge, a shaft: its own up (y) is the
// axis, its x is the world's x laid flat across it (the world's z where the axis looks along x), its z is x × up - so an axis
// looking up gives the world's own axes and a shape put there is turned by nothing. The turn about the axis is that rule's:
// it is the one freedom a hinge on the axis keeps. scene_add {anchor, axis} stands a shape so; the window's magnet «На грань»
// (SurfaceMagnet) calls it with the point and the normal of the face under the mouse.
#include "math/Math.h"
#include "scene/SceneGraph.h"

namespace ke {

struct FaceFrame {
    Vector3 x{1.0_r, 0.0_r, 0.0_r}, up{0.0_r, 1.0_r, 0.0_r}, z{0.0_r, 0.0_r, 1.0_r};

    FaceFrame() = default;
    explicit FaceFrame(const Vector3& normal) { // a zero normal (no polygon: not a mesh) leaves the floor's frame
        if (length2(normal) < 1e-12_r) return;
        up = normalize(normal);
        const Vector3 flat = std::fabs(up.x) < 0.95_r ? Vector3(1.0_r, 0.0_r, 0.0_r) : Vector3(0.0_r, 0.0_r, 1.0_r);
        x = normalize(flat - up * dot(flat, up));
        z = cross(x, up);
    }

    Quaternion turn() const { return Quaternion::fromMatrix3x3(Matrix3x3::fromColumns(x, up, z)).normalized(); }
    Vector3 degrees() const { return flat() ? Vector3(0.0_r) : eulerDegrees(turn()); } // as SceneObject::rotationDeg
    Vector3 local(const Vector3& world) const { return {dot(world, x), dot(world, up), dot(world, z)}; } // a step along the face
    Vector3 world(const Vector3& local) const { return x * local.x + up * local.y + z * local.z; }
    bool flat() const { return up.y > 0.99999_r; } // the floor's frame, or a face looking up (a ramp of a degree is not flat)
    Vector3 standing(const Vector3& anchor, Real height) const { return anchor + up * (0.5_r * height); } // the centre of a shape on it
};

} // namespace ke
