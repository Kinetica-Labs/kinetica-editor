#pragma once
// A camera's lens beyond the pinhole: OpenCV's distortion model (ROS' plumb_bob), on the normalised image plane - a
// point x = X/Z, y = Y/Z of an ideal pinhole lands at distorted(x, y) in the picture (times the focal length, plus the
// principal point: pixels). undistort inverts it by Newton's steps. The
// camera that carries the five numbers is scene/SceneGraph.h's SensorObject (kind camera); its picture is warped by them
// (editor/EditorOpsSim.cpp, sensor_frame), its glyph draws them as Zemax's grid distortion (editor/SensorGlyphs.cpp).
#include "math/Real.h"

namespace ke {

struct LensDistortion {
    Real k1 = 0, k2 = 0, k3 = 0, p1 = 0, p2 = 0;

    bool ideal() const { return k1 == 0 && k2 == 0 && k3 == 0 && p1 == 0 && p2 == 0; }
    // r^2 = x^2 + y^2: x' = x (1 + k1 r^2 + k2 r^4 + k3 r^6) + 2 p1 x y + p2 (r^2 + 2 x^2), y' likewise with p1, p2 swapped.
    void distort(Real x, Real y, Real& xd, Real& yd) const {
        const Real r2 = x * x + y * y, radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
    }
    // Newton's steps on distorted(x, y) = (xd, yd) from (xd, yd), the 2 x 2 Jacobian by central differences: the plain
    // fixed-point iteration (OpenCV's) runs away at the corners of a wide lens's frame, where the radial factor changes fast.
    void undistort(Real xd, Real yd, Real& x, Real& y) const {
        x = xd, y = yd;
        const Real h = Real(1e-4);
        for (int k = 0; k < 30; ++k) {
            Real fx, fy, ax, ay, bx, by, cx, cy, dx, dy;
            distort(x, y, fx, fy);
            fx -= xd, fy -= yd;
            if (fx * fx + fy * fy < Real(1e-14)) break;
            distort(x + h, y, ax, ay), distort(x - h, y, bx, by), distort(x, y + h, cx, cy), distort(x, y - h, dx, dy);
            const Real j11 = (ax - bx) / (2 * h), j21 = (ay - by) / (2 * h), j12 = (cx - dx) / (2 * h), j22 = (cy - dy) / (2 * h);
            const Real det = j11 * j22 - j12 * j21;
            if (det == 0) break; // past where the lens folds back: no inverse to look for
            x -= (j22 * fx - j12 * fy) / det, y -= (j11 * fy - j21 * fx) / det;
        }
    }
};

} // namespace ke
