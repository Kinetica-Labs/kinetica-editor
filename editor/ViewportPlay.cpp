// What the viewport draws on top of its picture while it is used, and where it looks (see Viewport.h):
//   - the play mode's frame: a border round the view while the scene runs, in the run's colour - green playing, amber
//     paused, red recording (MainWindow::syncRecord) -, so nobody edits a running scene thinking it is the one kept;
//   - the orbit pivot: while the camera orbits, a ring with a dot on the point it turns around -
//     the turn is no longer a mystery when the point is far away;
//   - following a body: the camera keeps its own orbit about a moving body of the frame - or, chasing, recentres
//     behind its motion as games do: after a while with no hand on it, only going forward, aiming a little ahead.
#include "Viewport.h"

#include <QPainter>
#include <QTimer>

#include <algorithm>
#include <cmath>

namespace {

// The chase camera, as games make theirs (Cinemachine's recentering, a SpringArm's lag): it recentres behind the motion
// only after kWait s with no hand on the orbit, only going forward, the faster the faster (full at kFullSpeed), in
// kRecentre s; a body turning by itself faster than kTurning deg/s - a drone yawing on the spot - it follows behind its
// nose in kTurnLag s; it aims kLead s ahead of the body and catches that up in kCatch s.
constexpr float kWait = 1.0f, kRecentre = 1.2f, kFullSpeed = 2.0f, kLead = 0.3f, kCatch = 0.15f, kTurning = 10.0f, kTurnLag = 0.4f;

float wrapped(float deg) { return deg - 360.0f * std::floor((deg + 180.0f) / 360.0f); }

} // namespace

void Viewport::setPlayFrame(bool on) {
    if (playFrame_ == on) return;
    playFrame_ = on;
    update();
}

void Viewport::setOrbitPivot(const QVector3D& pivot, bool on) {
    orbitPivot_ = pivot;
    if (orbiting_ == on && !on) return;
    orbiting_ = on;
    update();
}

void Viewport::drawPlayFrame(QPainter& p) {
    if (!playFrame_) return;
    p.save();
    p.setRenderHint(QPainter::Antialiasing, false);
    p.setPen(QPen(runFrame_.isValid() ? runFrame_ : QColor(240, 160, 32), 2.0)); // thin: it says the mode, it does not hide the scene
    p.setBrush(Qt::NoBrush);
    p.drawRect(QRectF(rect()).adjusted(1, 1, -1, -1));
    p.restore();
}

// A dark ring under a light one (readable on any background) and a dot in the middle.
void Viewport::drawOrbitPivot(QPainter& p) {
    if (!orbiting_) return;
    const ke::Vector2 at = gizmoView().project(ke::Vector3(orbitPivot_.x(), orbitPivot_.y(), orbitPivot_.z()));
    if (at.x < 0 || at.y < 0 || at.x > width() || at.y > height()) return;
    const QPointF c(at.x, at.y);
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(0, 0, 0, 150), 4.0));
    p.drawEllipse(c, 9.0, 9.0);
    p.setPen(QPen(QColor(255, 255, 255, 230), 1.6));
    p.drawEllipse(c, 9.0, 9.0);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 196, 64));
    p.drawEllipse(c, 2.8, 2.8);
    p.restore();
}

// Viewer-only tracking uses the immutable render snapshot, never a controller observation.
// Body::pos is the solver centre of mass, not the mesh bounding-box centre.
bool Viewport::followBody(uint32_t object) {
    if (object==followedBody_) return true;
    if (!object) {
        if (followedBody_) { bodyOrbit_=camera_; bodyOrbitSaved_=true; camera_=sceneOrbit_; }
        followedBody_=0;
        stopFlying();
        update(); return true;
    }
    const ke::Frame::Body* body=nullptr;
    if (snap_) for (const auto& b:snap_->bodies) if (b.object==object && b.movable) { body=&b; break; }
    if (!body || lookingThrough()) return false;
    stopFlying();
    if (!followedBody_) sceneOrbit_=camera_;
    const QVector3D centre(body->pos.x,body->pos.y,body->pos.z);
    chaseTime_ = -1; // chasing too: no jump behind - it starts where it looks and recentres as it drives
    if (bodyOrbitSaved_) camera_=bodyOrbit_;
    else camera_.lookAt(centre+QVector3D(1.8f,1.0f,1.8f),centre);
    followedBody_=object;
    updateBodyOrbit();
    update(); return true;
}
void Viewport::glideTo(const QVector3D& eye, const QVector3D& target, float seconds, float orbit) {
    if (!camera_.finite()) camera_.lookAt(eye, target); // a glide from NaN stays NaN: be there at once
    OrbitCamera to = camera_;
    to.lookAt(eye, target);
    glide_.target[0] = camera_.target(), glide_.target[1] = to.target();
    glide_.distance[0] = camera_.distance(), glide_.distance[1] = to.distance();
    glide_.yaw[0] = camera_.yaw(), glide_.yaw[1] = camera_.yaw() + std::remainder(to.yaw() - camera_.yaw(), 360.0f); // the shorter way round
    glide_.pitch[0] = camera_.pitch(), glide_.pitch[1] = to.pitch();
    glide_.seconds = std::max(0.0f, seconds), glide_.orbit = orbit, glide_.last = 0, glide_.landed = false;
    glide_.clock.start();
    if (!glideTimer_) {
        glideTimer_ = new QTimer(this);
        glideTimer_->setInterval(15);
        connect(glideTimer_, &QTimer::timeout, this, &Viewport::glideTick);
    }
    glideTick(); // a glide of no time is there at once
}

void Viewport::glideTick() {
    const double now = glide_.clock.elapsed() / 1000.0, dt = now - glide_.last;
    glide_.last = now;
    const double t = glide_.seconds > 0 ? std::min(1.0, now / double(glide_.seconds)) : 1.0;
    const float e = float(t < 0.5 ? 4 * t * t * t : 1 - std::pow(-2 * t + 2, 3) / 2); // ease in and out (cubic)
    const auto mix = [e](const float* v) { return v[0] + (v[1] - v[0]) * e; };
    if (!glide_.landed) { // on the way, and once at its end exactly - however late the frame that reaches it
        camera_.set(glide_.target[0] + (glide_.target[1] - glide_.target[0]) * e, mix(glide_.distance), mix(glide_.yaw), mix(glide_.pitch));
        glide_.landed = t >= 1;
    } else if (glide_.orbit != 0) {
        camera_.turnYaw(glide_.orbit * float(dt));
    }
    if (t >= 1 && glide_.orbit == 0) glideTimer_->stop();
    else if (!glideTimer_->isActive()) glideTimer_->start();
    update();
}

void Viewport::stopGlide() {
    if (glideTimer_) glideTimer_->stop();
}

bool Viewport::gliding() const { return glideTimer_ && glideTimer_->isActive(); }

void Viewport::setFollow(uint32_t body) {
    if (body) stopGlide();
    const bool changed = body != followWish_;
    followWish_ = body;
    if (followedBody_ && followedBody_ != body) followBody(0);
    updateBodyOrbit(); // playing: at once
    if (changed) emit followChanged(body);
}

void Viewport::setChase(bool on) {
    if (chase_ == on) return;
    chase_ = on;
    if (const uint32_t body = followedBody_) followBody(0), followBody(body); // placed anew, behind it or as it was
}

void Viewport::updateBodyOrbit() {
    if (followWish_ && followedBody_ != followWish_ && !editMode_ && !lookThrough_) followBody(followWish_); // its ▶, or it is back
    if (!followedBody_) return;
    if (snap_) for (const auto& b:snap_->bodies) if (b.object==followedBody_ && b.movable) {
        const QVector3D centre(b.pos.x,b.pos.y,b.pos.z);
        if (!chase_) return camera_.translate(centre-camera_.target());
        const double now = double(snap_->time);
        const float dt = chaseTime_ < 0 || now < chaseTime_ ? -1.0f : float(now - chaseTime_); // back in time: a new run
        chaseTime_ = now;
        const ke::Vector3 nose = b.rot.rotate(ke::Vector3(1, 0, 0));
        const float noseYaw = qRadiansToDegrees(std::atan2(-nose.z, -nose.x)); // the yaw that looks from behind the nose
        if (dt < 0) { // the first frame: as the plain follow, the books started
            chaseCentre_ = centre, chaseVelocity_ = QVector3D(), chaseYaw_ = camera_.yaw(), chaseTouched_ = now, chaseNose_ = noseYaw;
            return camera_.translate(centre-camera_.target());
        }
        if (dt == 0) return;
        if (camera_.yaw() != chaseYaw_) chaseTouched_ = now; // the mouse turned it since: it waits again
        chaseVelocity_ += ((centre - chaseCentre_) / dt - chaseVelocity_) * (1.0f - std::exp(-dt / 0.2f));
        chaseCentre_ = centre;
        const QVector3D flat(chaseVelocity_.x(), 0, chaseVelocity_.z());
        const float speed = flat.length(), turning = std::abs(wrapped(noseYaw - chaseNose_)) / dt;
        chaseNose_ = noseYaw;
        if (now - chaseTouched_ > kWait && speed > 0.3f && QVector3D::dotProduct(flat, QVector3D(nose.x, 0, nose.z)) > 0) {
            const float behind = qRadiansToDegrees(std::atan2(-flat.z(), -flat.x())); // behind the motion, not the body
            camera_.turnYaw((1.0f - std::exp(-dt / kRecentre)) * std::min(1.0f, speed / kFullSpeed) * wrapped(behind - camera_.yaw()));
        } else if (now - chaseTouched_ > kWait && turning > kTurning) {
            camera_.turnYaw((1.0f - std::exp(-dt / kTurnLag)) * wrapped(noseYaw - camera_.yaw()));
        }
        chaseYaw_ = camera_.yaw();
        camera_.translate((centre + flat * kLead - camera_.target()) * (1.0f - std::exp(-dt / kCatch))); // where it will be
        return;
    }
    followBody(0); // removed body or reset: restore the scene view (the wish waits for the next run)
}
