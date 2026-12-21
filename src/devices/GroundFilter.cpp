// Gyro integration, slow gravity correction and scan-time floor classification.
#include "math/ElementaryFunctions.h"
#include "devices/GroundFilter.h"
#include "devices/Attitude.h"
#include <algorithm>
#include <cmath>

namespace ke {

static double horizontalDistance(const Vector3& a, const Vector3& b) {
    const double x = double(a.x) - b.x, y = double(a.y) - b.y;
    return std::sqrt(x*x + y*y);
}

void BodyAttitude::update(int64_t ns, const Vector3& accel, const Vector3& gyro, const Quaternion& mount) {
    if (ns < 0 || ns == last_) return;
    if (ns < last_ || (last_ >= 0 && ns - last_ > 100000000)) *this = {};
    const Real dt = Real((ns - last_) * 1e-9);
    last_ = ns;
    const auto a = mount.rotate(accel);
    const auto w = mount.rotate(gyro);
    const Vector3 up(0, 1, 0);
    if (!ready()) {
        if (first_ < 0) first_ = ns;
        accelZero_ = accelZero_ + a;
        bias_ = bias_ + w;
        ++count_;
        if ((ns - first_) * 1e-9 < AttitudeFilter::kStillSeconds) return;
        bias_ = bias_ * (1.0_r / count_);
        accelZero_ = accelZero_ * (1.0_r / count_) - up * 9.81_r;
    } else {
        q_ = (q_ * Quaternion::fromRotationVector((w - bias_) * dt)).normalized();
        const auto corrected = a - accelZero_;
        const auto g = length(corrected);
        if (g > 0.8_r * 9.81_r && g < 1.2_r * 9.81_r) {
            const auto error = cross(corrected * (1.0_r / g), q_.conjugate().rotate(up));
            bias_ = bias_ - error * (0.01_r * dt);
            q_ = (q_ * Quaternion::fromRotationVector(error * (0.23_r * dt))).normalized();
        }
    }
    history_.push_back({ns, q_});
    while (history_.size() > 128 || ns - history_.front().ns > 500000000) history_.pop_front();
}

bool BodyAttitude::at(int64_t ns, Quaternion& q) const {
    if (!ready() || ns < history_.front().ns || ns > history_.back().ns) return false;
    const auto hi = std::lower_bound(history_.begin(), history_.end(), ns,
                                     [](const Frame& frame, int64_t t) { return frame.ns < t; });
    if (hi->ns == ns) q = hi->q;
    else {
        const auto& lo = *(hi - 1);
        q = slerp(lo.q, hi->q, Real(ns - lo.ns) / Real(hi->ns - lo.ns));
    }
    return true;
}

// At grazing incidence even a small tilt error can shift returns by many centimetres.
// Refine the vertical for this scan only. Fit two tangent components, rejecting
// sparse, narrow and inconsistent clusters. Never feed the fit back to the IMU.
static Vector3 scanUp(const std::vector<Real>& ranges, const std::vector<Vector3>& rays,
                      const Vector3& up, Real h, Real band) {
    if (h <= band || ranges.size() < 12) return up;
    const auto x = anyPerpendicular(up), z = cross(up, x);
    constexpr double limit = 0.035; // about two degrees
    Vector3 normal = up;
    for (int pass = 0; pass < 2; ++pass) {
        double xx = 0, xz = 0, zz = 0, xb = 0, zb = 0;
        int count = 0;
        for (size_t i = 0; i < rays.size(); ++i) {
            const double r = ranges[i];
            if (!(r > 0) || !std::isfinite(r) || dot(up,rays[i]) >= 0) continue;
            const double residual = h + r * dot(normal,rays[i]);
            if (std::abs(residual) > band + (pass ? 0. : limit * r)) continue;
            const double a = r * dot(x,rays[i]), b = r * dot(z,rays[i]);
            xx += a*a; xz += a*b; zz += b*b;
            xb -= a*residual; zb -= b*residual;
            ++count;
        }
        const double det = xx*zz - xz*xz;
        if (count < 12 || det <= .0025 * (xx+zz)*(xx+zz)) return up;
        const auto shift = x * Real((zz*xb-xz*zb)/det) + z * Real((xx*zb-xz*xb)/det);
        normal = normalize(normal + shift);
        // Saturate the correction instead of discarding a whole scan at the
        // angular boundary. The second pass still requires in-band support.
        const auto delta = normal - up;
        const auto magnitude = length(delta);
        if (magnitude > limit) {
            const auto tangent = normal - up * dot(up,normal);
            if (length(tangent) < 1e-6_r) return up;
            normal = normalize(up + normalize(tangent) * Real(limit));
        }
    }
    return normal;
}

// On a planar scanner the floor cuts a line x*nx + y*ny = -h. Only the
// projection of the vertical onto the scan plane is observable. Use a wide
// consensus to refine it without changing the IMU or widening the height band.
static Vector3 ringVertical(const std::vector<Real>& ranges, const std::vector<Vector3>& rays,
                            const Vector3& up, Real h, Real band, Real maxRange) {
    const Vector3 unknown(0); // no downward rays: preserve ambiguous returns
    if (h <= band || !(maxRange > h) || ranges.size() < 12) return unknown;
    constexpr double limit = .115; // projected tilt correction, about 6.6 degrees near level
    const double inlier = std::min(double(band), .025 * h);
    std::vector<Vector3> points;
    points.reserve(ranges.size());
    for (size_t i = 0; i < ranges.size(); ++i) {
        const auto r = ranges[i];
        if (!(r > 0) || !std::isfinite(r)) continue;
        if (std::abs(h + r * dot(up,rays[i])) <= band + limit * r)
            points.push_back(rays[i] * r);
    }
    if (points.size() < 12) return unknown;

    // Deterministic pairs spanning the arc, including across the index seam.
    // Bound the number of hypotheses independently of the lidar resolution.
    size_t best = 0;
    Vector3 normal(0);
    const size_t stride = points.size() / 12;
    for (size_t i = 0; i < points.size(); i += stride) {
        const auto& a = points[i];
        for (size_t j = i + stride; j < points.size(); j += stride) {
            const auto& b = points[j];
            const double det = a.x*b.y - a.y*b.x;
            if (det*det < .04 * dot(a,a) * dot(b,b)) continue;
            const Vector3 candidate(Real(h*(a.y-b.y)/det), Real(h*(b.x-a.x)/det), 0);
            if (horizontalDistance(candidate, up) > limit) continue;
            size_t count = 0;
            for (const auto& p : points) count += std::abs(h + dot(candidate,p)) <= inlier;
            if (count > best) {
                best = count;
                normal = candidate;
            }
        }
    }
    if (best < 12) return unknown;

    // Refit only the supporting points. A narrow patch on a wall is ill-conditioned.
    double xx = 0, xy = 0, yy = 0, sx = 0, sy = 0;
    for (const auto& p : points) {
        if (std::abs(h + dot(normal,p)) > inlier) continue;
        xx += p.x*p.x;
        xy += p.x*p.y;
        yy += p.y*p.y;
        sx += p.x;
        sy += p.y;
    }
    const double det = xx*yy - xy*xy;
    if (det < .005 * (xx+yy)*(xx+yy)) return unknown;
    normal = Vector3(Real(h*(xy*sy-yy*sx)/det), Real(h*(xy*sx-xx*sy)/det), 0);
    if (horizontalDistance(normal, up) > limit || dot(normal,normal) > 1) return unknown;
    // Reject a wall in an almost level scan. The IMU must also indicate a
    // downward slope in the fitted direction.
    if (dot(normal,up) < .25 * h / maxRange * length(normal)) return unknown;

    // An uninterrupted floor should return every in-range beam, or be
    // occluded by something closer. Allow up to 10% dropout near the cutoff.
    size_t expected = 0, missing = 0;
    for (size_t i = 0; i < rays.size(); ++i) {
        const auto dy = dot(normal,rays[i]);
        if (maxRange * dy >= -h) continue;
        ++expected;
        if (!(ranges[i] > 0) || h + ranges[i]*dy < -band) ++missing;
    }
    return expected >= 12 && 10*missing <= expected ? normal : unknown;
}

GroundScan splitGround(int64_t ns, const std::vector<Real>& ranges, const std::vector<Vector3>& directions,
                       const Quaternion& body, const Quaternion& lidarMount, const Vector3& lidarFromPivot,
                       Real pivotHeight, Real tolerance, Real ringMaxRange) {
    GroundScan out;
    if (ranges.size() != directions.size() || ns < 0 || !(tolerance >= 0)) return out;
    const Real h = pivotHeight + body.rotate(lidarFromPivot).y;
    const auto up = (body * lidarMount).conjugate().rotate(Vector3(0, 1, 0));
    const auto normal = ringMaxRange > 0
        ? ringVertical(ranges, directions, up, h, tolerance, ringMaxRange)
        : scanUp(ranges, directions, up, h, tolerance);
    out.sampleNs = ns;
    out.ground.resize(ranges.size(), -1);
    out.obstacles.resize(ranges.size(), -1);
    for (size_t i = 0; i < ranges.size(); ++i) {
        const auto r = ranges[i];
        if (!std::isfinite(r) || r <= 0) continue;
        const auto dy = dot(normal, directions[i]);
        if (h > 0 && dy < 0 && dot(up,directions[i]) < 0 && std::abs(h + dy * r) <= tolerance) {
            out.ground[i] = r;
            ++out.groundHits;
        } else {
            out.obstacles[i] = r;
            ++out.obstacleHits;
        }
    }
    return out;
}

} // namespace ke
