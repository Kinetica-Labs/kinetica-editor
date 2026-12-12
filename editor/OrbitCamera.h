#pragma once
// The camera: an eye looking at a target point from yaw / pitch at a distance, and the screen-to-world
// ray under a pixel. Besides the plain orbit around its target it turns around any point (the one
// under the cursor: that point
// stays where it is on screen), zooms towards the point under the cursor, flies (the eye and the
// target move together) and looks along an axis (the navigation cube's views).

#include "math/Math.h"

#include <QMatrix4x4>
#include <QPointF>
#include <QSize>
#include <QVector3D>

struct Ray {
    ke::Vector3 origin;
    ke::Vector3 dir; // unit
    ke::Vector3 at(float t) const { return origin + dir * t; }
};

class OrbitCamera {
public:
    QMatrix4x4 view() const;
    QMatrix4x4 projection(float aspect) const;
    QVector3D eye() const;
    QVector3D forward() const { return (target_ - eye()).normalized(); }
    float fovDeg() const { return fov_; }
    float distance() const { return distance_; }

    float yaw() const { return yaw_; }
    float pitch() const { return pitch_; }
    bool finite() const { // no NaN in the pose: what a box of infinities once framed it to
        return std::isfinite(target_.x() + target_.y() + target_.z()) && std::isfinite(distance_) && std::isfinite(yaw_) && std::isfinite(pitch_);
    }
    QVector3D target() const { return target_; }

    void rotate(float dxPixels, float dyPixels);
    // Turns the eye around `pivot` by the same angles as rotate(): the view turns with it, so the
    // pivot keeps its place on screen. Around the eye itself it is looking about (flying).
    void orbitAround(const QVector3D& pivot, float dxPixels, float dyPixels);
    void pan(float dxPixels, float dyPixels);
    void zoom(float wheelSteps);
    // Zoom by wheel steps towards `point` (the point under the cursor): it stays under the cursor.
    void zoomToward(const QVector3D& point, float wheelSteps);
    // Moves the eye and the target together (flying), in world units.
    void translate(const QVector3D& delta) { target_ += delta; }
    void turnYaw(float deg) { yaw_ += deg; } // about the target, as a sideways orbit
    // Looks along a direction (the view's forward), keeping the target: the axis views.
    void lookAlong(const QVector3D& forward);
    QVector3D right() const; // the screen's right in the world
    QVector3D up() const;    // the screen's up in the world
    // Looking through a scene camera: the eye there, looking along `forward` with `up` as the screen's
    // up (the roll about the view axis kept), and that camera's lens. The orbit's target is put
    // `distance()` ahead, so orbiting, panning and flying go on from there.
    void setEyeFrame(const QVector3D& eye, const QVector3D& forward, const QVector3D& up);
    void setLens(float fovDeg, float nearClip, float farClip);
    float nearClip() const { return near_; }
    float farClip() const { return far_; }
    // The eye at `eye`, orbiting `target` (no roll): what the API's view_look sets.
    void lookAt(const QVector3D& eye, const QVector3D& target);
    // The orbit itself - its target, distance, yaw and pitch (degrees), no roll: a glide sets it step by step.
    void set(const QVector3D& target, float distance, float yawDeg, float pitchDeg) {
        target_ = target, distance_ = distance, yaw_ = yawDeg, pitch_ = pitchDeg, roll_ = 0.0f;
    }
    float roll() const { return roll_; }
    // Fit the whole box in view; yaw/pitch in degrees.
    void frame(const ke::AABB& box, float yawDeg, float pitchDeg);

    // Ray through a pixel (logical coordinates, origin top-left): the inverse view-projection
    // maps the pixel at NDC depth -1 (near plane) and +1 (far plane) back to world space.
    Ray screenRay(const QPointF& pixel, const QSize& viewport) const;

private:
    QVector3D target_{0, 0.5f, 0};
    float distance_ = 3.5f, yaw_ = 55.0f, pitch_ = 22.0f, fov_ = 40.0f;
    float roll_ = 0.0f;                 // degrees about the view axis (a scene camera's)
    float near_ = 0.0f, far_ = 0.0f;   // a scene camera's clip planes; 0: from the distance
};

// Ray / axis-aligned plane intersection: plane {p : p[axis] == coord}. Returns t or -1.
float intersectAxisPlane(const Ray& r, int axis, float coord);
// Ray / box: entry and exit distances (tNear clamped to 0). False if missed.
bool intersectBox(const Ray& r, const ke::AABB& b, float& tNear, float& tFar);
