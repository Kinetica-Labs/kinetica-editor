// Temporary world-space translations for inspecting an assembly. Meshes stay shared with the edit frame.
#include "Viewport.h"

#include <algorithm>
#include <QtMath>

namespace {

ke::Vector3 shift(const Viewport::Offsets& offsets, uint32_t id) {
    const auto it = offsets.find(id);
    return it == offsets.end() ? ke::Vector3(0) : it->second;
}

} // namespace

void Viewport::setLayoutOffsets(Offsets offsets, double seconds, bool guides, bool fit) {
    if (offsets.empty() && layout_.home) {
        glideTo(layout_.home->eye(), layout_.home->target(), float(seconds), 0);
    } else if (fit && !offsets.empty() && snap_ && !lookingThrough()) {
        // Fit the displaced meshes in the current viewing direction, allowing for perspective
        // and narrow windows. Never move a sensor or an authored camera to frame the layout.
        const auto forward = camera_.forward(), right = camera_.right(), up = camera_.up();
        const float slope = std::tan(qDegreesToRadians(camera_.fovDeg() * 0.5f)) * 0.82f;
        const float aspect = float(std::max(1, width())) / std::max(1, height());
        ke::AABB bounds;
        std::vector<QVector3D> corners;
        for (const auto& body : snap_->bodies) {
            if (!offsets.count(body.object) || !body.mesh || body.opacity <= 0) continue;
            const auto box = body.mesh->bounds();
            if (!box.valid()) continue;
            for (int mask = 0; mask < 8; ++mask) {
                const auto point = body.pos + shift(offsets, body.object) + body.rot.rotate(
                    {mask & 1 ? box.hi.x : box.lo.x, mask & 2 ? box.hi.y : box.lo.y, mask & 4 ? box.hi.z : box.lo.z});
                bounds.expand(point);
                corners.emplace_back(point.x, point.y, point.z);
            }
        }
        if (bounds.valid()) {
            const auto c = bounds.center();
            const QVector3D target(c.x, c.y, c.z);
            float distance = 0.01f;
            for (const auto& point : corners) {
                const auto v = point - target;
                const float extent = std::max(std::abs(QVector3D::dotProduct(v, right)) / aspect, std::abs(QVector3D::dotProduct(v, up)));
                distance = std::max(distance, extent / slope - QVector3D::dotProduct(v, forward));
            }
            if (!layout_.home) layout_.home = camera_;
            glideTo(target - distance * forward, target, float(seconds), 0);
        }
    }
    if (offsets.empty() && (!layout_.frame || seconds == 0)) {
        layout_ = {};
        ++snapSerial_;
        return update();
    }
    layout_.from = layout_.current; // reversing partway starts exactly where the user sees the parts
    layout_.to = std::move(offsets);
    if (!layout_.to.empty()) layout_.guides = guides;
    layout_.seconds = seconds;
    layout_.clock.start();
    stepLayout();
    update();
}

void Viewport::stepLayout() {
    if (!snap_ || !layout_.clock.isValid()) return;
    const double t = layout_.seconds > 0 ? std::min(1.0, layout_.clock.elapsed() / (1000 * layout_.seconds)) : 1;
    ++snapSerial_;
    if (t >= 1) {
        if (layout_.to.empty()) {
            layout_ = {};
            return;
        }
        layout_.current = std::move(layout_.to);
        layout_.from.clear();
        layout_.clock.invalidate();
    } else {
        const auto u = ke::Real(t * t * (3 - 2 * t));
        layout_.current.clear();
        for (const auto& [id, by] : layout_.from) layout_.current[id] = by * (1 - u);
        for (const auto& [id, by] : layout_.to) layout_.current[id] = shift(layout_.current, id) + by * u;
        update();
    }
    auto frame = std::make_shared<ke::Frame>(*snap_);
    for (auto& body : frame->bodies) {
        body.pos += shift(layout_.current, body.object);
        if (body.marker) body.opacity = 0;
    }
    layout_.frame = std::move(frame);
}

// Dashes follow the two actual attachment points. Depth testing keeps them behind the solid parts.
void Viewport::drawLayoutGuides(const QMatrix4x4& vp) {
    if (!layout_.guides) return;
    std::vector<float> lines;
    for (const auto& joint : snap_->joints) {
        if (joint.grounded || !layout_.current.count(joint.a) || !layout_.current.count(joint.b)) continue;
        const auto a = joint.anchorA + shift(layout_.current, joint.a);
        const auto b = joint.anchorB + shift(layout_.current, joint.b);
        const auto d = b - a;
        if (ke::length2(d) < 1e-10f) continue;
        for (int i = 0; i < 12; ++i) {
            const auto start = a + d * (i / 12.0f), end = a + d * ((i + 0.6f) / 12.0f);
            lines.insert(lines.end(), {start.x, start.y, start.z, 0, end.x, end.y, end.z, 0});
        }
    }
    if (lines.empty()) return;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    drawThick(lines, vp, QVector4D(1.0f, 0.73f, 0.28f, 0.92f), 1.7f);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}
