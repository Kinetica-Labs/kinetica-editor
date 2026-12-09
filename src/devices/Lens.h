#pragma once
// A camera's lens beyond the pinhole: OpenCV's distortion model on the normalised image plane, in OpenCV's and ROS' own
// order D = [k1, k2, p1, p2, k3, k4, k5, k6] - five numbers are ROS' plumb_bob, eight OpenCV's rational model (a factory
// calibration's, DEPZ Minima's): a point x = X/Z, y = Y/Z of an ideal pinhole lands at distorted(x, y) in the picture
// (times the focal length, plus the principal point: pixels). undistort inverts it by Newton's steps. The camera that
// carries D is scene/SceneGraph.h's SensorObject (kind camera, scene word distortion); its picture is warped by it
// (editor/EditorOpsSim.cpp, sensor_frame), its glyph draws it as Zemax's grid distortion (editor/SensorGlyphs.cpp).
#include "math/Real.h"

#include <array>

namespace ke {

struct LensDistortion {
    std::array<Real, 8> D{}; // k1 k2 p1 p2 k3 k4 k5 k6

    bool ideal() const {
        for (const Real d : D)
            if (d != 0) return false;
        return true;
    }
    // r^2 = x^2 + y^2, radial = (1 + k1 r^2 + k2 r^4 + k3 r^6) / (1 + k4 r^2 + k5 r^4 + k6 r^6):
    // x' = x radial + 2 p1 x y + p2 (r^2 + 2 x^2), y' = y radial + p1 (r^2 + 2 y^2) + 2 p2 x y.
    Real radial(Real r2) const {
        return (1 + r2 * (D[0] + r2 * (D[1] + r2 * D[4]))) / (1 + r2 * (D[5] + r2 * (D[6] + r2 * D[7])));
    }
    void distort(Real x, Real y, Real& xd, Real& yd) const {
        const Real r2 = x * x + y * y, f = radial(r2), p1 = D[2], p2 = D[3];
        xd = x * f + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        yd = y * f + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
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
    // The radial model holds while a farther ray lands farther: d(r radial(r^2))/dr > 0 (by a difference); past that radius
    // the polynomial folds back - no lens does that.
    bool holds(Real r) const {
        const Real h = Real(1e-3);
        return (r + h) * radial((r + h) * (r + h)) > r * radial(r * r);
    }
};

} // namespace ke
