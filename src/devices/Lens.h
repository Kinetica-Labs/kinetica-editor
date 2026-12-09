#pragma once
// A camera's lens beyond the pinhole: OpenCV's distortion model on the normalised image plane, in OpenCV's and ROS' own
// order D = [k1, k2, p1, p2, k3, k4, k5, k6] - five numbers are ROS' plumb_bob, eight OpenCV's rational model (a factory
// calibration's, DEPZ Minima's): a point x = X/Z, y = Y/Z of an ideal pinhole lands at distorted(x, y) in the picture
// (times the focal length, plus the principal point: pixels). undistort inverts it by Newton's steps. The camera that
// carries D is scene/SceneGraph.h's SensorObject (kind camera, scene word distortion); its picture is warped by it
// (editor/EditorOpsSim.cpp, sensor_frame), its glyph draws it as Zemax's grid distortion (editor/SensorGlyphs.cpp).
// A fisheye (four numbers, OpenCV's cv::fisheye - Kannala and Brandt, ROS' equidistant) maps the ray's angle from the axis
// instead: theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8), the point at theta_d / r along (x, y) - so
// it sees to 90 degrees off the axis and beyond the 110 a pinhole's polynomial can stretch to.
#include "math/ElementaryFunctions.h"
#include "math/Real.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace ke {

struct LensDistortion {
    std::array<Real, 8> D{}; // a pinhole's k1 k2 p1 p2 k3 k4 k5 k6; a fisheye's k1 k2 k3 k4
    bool fisheye = false;    // the angle mapped, not the tangent: an equidistant lens (k all 0: theta_d = theta)

    bool ideal() const {
        if (fisheye) return false;
        for (const Real d : D)
            if (d != 0) return false;
        return true;
    }
    // How many numbers of D the lens is told by (the scene word distortion, ROS' camera_info): 4 a fisheye, 8 the rational
    // model, 5 plumb_bob, 0 an ideal pinhole.
    int count() const {
        if (fisheye) return 4;
        if (D[5] != 0 || D[6] != 0 || D[7] != 0) return 8;
        return ideal() ? 0 : 5;
    }
    // A fisheye's angle in the picture for a ray theta off the axis (radians).
    Real fisheyeAngle(Real theta) const {
        const Real t2 = theta * theta;
        return theta * (1 + t2 * (D[0] + t2 * (D[1] + t2 * (D[2] + t2 * D[3]))));
    }
    // The focal length in pixels that puts the picture's width w under the horizontal field of view fovDeg: the picture's edge
    // half a field off the axis - tan for a pinhole, the fisheye's own angle for a fisheye.
    Real focalFor(int width, Real fovDeg) const {
        const Real half = fovDeg * Real(3.14159265358979) / 360;
        const Real edge = fisheye ? fisheyeAngle(half) : Real(ke::sin(double(half)) / ke::cos(double(half)));
        return Real(0.5) * Real(width) / std::max(edge, Real(1e-6));
    }
    // focalFor's inverse: the horizontal field [degrees] of a calibration's fx (fy the same: square pixels), within 1..170 -
    // a pinhole's 2 atan(w/2 / f); a fisheye's angle whose bent one is w/2 / f, found by halving (its edge grows with it).
    Real fovFor(int width, Real focal) const {
        const double edge = 0.5 * double(width) / std::max(double(focal), 1e-6);
        double half = 0;
        if (!fisheye) half = ke::atan2(edge, 1.0);
        else {
            double lo = 0, hi = 85 * 3.14159265358979 / 180;
            for (int k = 0; k < 60; ++k) (double(fisheyeAngle(Real(0.5 * (lo + hi)))) < edge ? lo : hi) = 0.5 * (lo + hi);
            half = 0.5 * (lo + hi);
        }
        return Real(std::clamp(half * 360 / 3.14159265358979, 1.0, 170.0));
    }
    // r^2 = x^2 + y^2, radial = (1 + k1 r^2 + k2 r^4 + k3 r^6) / (1 + k4 r^2 + k5 r^4 + k6 r^6):
    // x' = x radial + 2 p1 x y + p2 (r^2 + 2 x^2), y' = y radial + p1 (r^2 + 2 y^2) + 2 p2 x y.
    Real radial(Real r2) const {
        return (1 + r2 * (D[0] + r2 * (D[1] + r2 * D[4]))) / (1 + r2 * (D[5] + r2 * (D[6] + r2 * D[7])));
    }
    void distort(Real x, Real y, Real& xd, Real& yd) const {
        if (fisheye) {
            const Real r = std::sqrt(x * x + y * y);
            const Real scale = r < Real(1e-9) ? Real(1) : fisheyeAngle(Real(ke::atan2(double(r), 1.0))) / r;
            xd = x * scale, yd = y * scale;
            return;
        }
        const Real r2 = x * x + y * y, f = radial(r2), p1 = D[2], p2 = D[3];
        xd = x * f + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        yd = y * f + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
    }
    // Newton's steps on distorted(x, y) = (xd, yd) from (xd, yd), the 2 x 2 Jacobian by central differences: the plain
    // fixed-point iteration (OpenCV's) runs away at the corners of a wide lens's frame, where the radial factor changes fast.
    void undistort(Real xd, Real yd, Real& x, Real& y) const {
        if (fisheye) return undistortFisheye(xd, yd, x, y);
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
        if (fisheye) return fisheyeAngle(Real(ke::atan2(double(r + h), 1.0))) > fisheyeAngle(Real(ke::atan2(double(r), 1.0)));
        return (r + h) * radial((r + h) * (r + h)) > r * radial(r * r);
    }
    // The ray angle's tangent where the model first folds back (holds fails), 1 % apart; past it no pixel of this lens looks.
    // A lens that never folds out to tan 85 deg answers that.
    Real foldRadius() const {
        const Real most = Real(11.43); // tan 85 deg
        for (Real r = Real(0.01); r < most; r *= Real(1.01))
            if (!holds(r)) return r;
        return most;
    }
    // The picture made straight again (OpenCV's undistort, ROS' image_rect): an ideal camera of the same w x h pixels whose
    // focal length f' and centre (cx', cy') take in, on the ideal plane, the rectangle inside every ray of the picture's
    // border (alpha 0: all pixels valid, the corners cut) out to the one round all of them (alpha 1: every pixel kept, black
    // where the lens has none) - as getOptimalNewCameraMatrix; square pixels, the smaller of the two scales.
    struct Rectified {
        Real f = 0, cx = 0, cy = 0;
    };
    Rectified rectified(int w, int h, Real f, Real cx, Real cy, Real alpha) const {
        Real in[4] = {-1e9, 1e9, -1e9, 1e9}, out[4] = {1e9, -1e9, 1e9, -1e9}; // x0 x1 y0 y1: inner, outer
        const int n = 64;
        for (int k = 0; k <= n; ++k) {
            const Real t = Real(k) / n;
            const Real edge[4][2] = {{0, t * (h - 1)}, {Real(w - 1), t * (h - 1)}, {t * (w - 1), 0}, {t * (w - 1), Real(h - 1)}}; // left right top bottom
            for (int e = 0; e < 4; ++e) {
                Real x, y;
                undistort((edge[e][0] - cx) / f, (edge[e][1] - cy) / f, x, y);
                if (e == 0) in[0] = std::max(in[0], x);
                if (e == 1) in[1] = std::min(in[1], x);
                if (e == 2) in[2] = std::max(in[2], y);
                if (e == 3) in[3] = std::min(in[3], y);
                out[0] = std::min(out[0], x), out[1] = std::max(out[1], x), out[2] = std::min(out[2], y), out[3] = std::max(out[3], y);
            }
        }
        Real r[4];
        for (int k = 0; k < 4; ++k) r[k] = in[k] + alpha * (out[k] - in[k]);
        Rectified result;
        result.f = std::min(Real(w - 1) / (r[1] - r[0]), Real(h - 1) / (r[3] - r[2]));
        result.cx = Real(w - 1) / 2 - result.f * (r[0] + r[1]) / 2, result.cy = Real(h - 1) / 2 - result.f * (r[2] + r[3]) / 2;
        return result;
    }

    // The unit ray (x right... as the plane's x, y; z along the axis) a point (xd, yd) of the picture looks along: a pinhole's
    // through its undistorted point, a fisheye's at its angle - 90 degrees off the axis and past it too. NaN: no ray.
    std::array<Real, 3> ray(Real xd, Real yd) const {
        const Real rd = std::sqrt(xd * xd + yd * yd);
        if (fisheye && rd > Real(1e-9)) {
            Real theta = rd;
            for (int k = 0; k < 30; ++k) {
                const Real t2 = theta * theta;
                const Real slope = 1 + t2 * (3 * D[0] + t2 * (5 * D[1] + t2 * (7 * D[2] + t2 * 9 * D[3])));
                if (slope <= 0) return {std::numeric_limits<Real>::quiet_NaN(), 0, 0};
                const Real step = (fisheyeAngle(theta) - rd) / slope;
                theta -= step;
                if (std::abs(step) < Real(1e-9)) break;
            }
            const Real side = Real(ke::sin(double(theta))) / rd;
            return {xd * side, yd * side, Real(ke::cos(double(theta)))};
        }
        Real x, y;
        undistort(xd, yd, x, y);
        const Real n = std::sqrt(x * x + y * y + 1);
        return {x / n, y / n, 1 / n};
    }

private:
    // A fisheye backwards: the ray's angle theta from the picture's angle theta_d by Newton's steps on the polynomial (its
    // derivative exact), then the point on the ideal plane at tan theta. A ray 90 degrees or more off the axis has no point
    // there: NaN, as a pixel no ray of the plane reaches.
    void undistortFisheye(Real xd, Real yd, Real& x, Real& y) const {
        const Real rd = std::sqrt(xd * xd + yd * yd);
        if (rd < Real(1e-9)) return void((x = xd, y = yd));
        Real theta = rd;
        for (int k = 0; k < 30; ++k) {
            const Real t2 = theta * theta;
            const Real slope = 1 + t2 * (3 * D[0] + t2 * (5 * D[1] + t2 * (7 * D[2] + t2 * 9 * D[3])));
            if (slope <= 0) break;
            const Real step = (fisheyeAngle(theta) - rd) / slope;
            theta -= step;
            if (std::abs(step) < Real(1e-9)) break;
        }
        const Real quarter = Real(3.14159265358979) / 2;
        if (!(theta > 0 && theta < quarter - Real(1e-4))) return void((x = y = std::numeric_limits<Real>::quiet_NaN()));
        const Real scale = Real(ke::sin(double(theta)) / ke::cos(double(theta))) / rd;
        x = xd * scale, y = yd * scale;
    }
};

} // namespace ke
