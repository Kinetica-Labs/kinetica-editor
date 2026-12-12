// The pictures of view_draw (Viewport::Drawing): their lines in the scene's depth, their points, words, plates, leaders and
// callouts over it (moved from Viewport.cpp, which had reached its budget); and the filled ones (Drawing::fill): a plugin's or an agent's flat outlines - a formula's
// glyphs, a label's plate, an arrowhead - painted over the picture after the scene. A picture is put by its space: in
// the world on its own plane, in the view's perspective; on the screen at a point of the world, facing the viewer; in
// the frame at its place. One that belongs to an object goes where the object goes, and a click on it takes the object.
// They are not in the depth buffer: a body in front does not hide one.
#include "Viewport.h"

#include <QPainter>
#include <QTransform>

#include <algorithm>
#include <cmath>
#include <numeric>

using ke::Vector3;

namespace {

// A path's units a unit of the picture: a curve mapped by a perspective is cut into chords in the path's own units, so
// they are small.
constexpr double kUnits = 1000;

// The picture's plane into the screen: a path's point (u right, v down) is the world's at + (u X - v Y) * metres, then
// the view's perspective - one projective map; `depth` gives a point's w, and a box is in front when all its corners'
// are above nought (a point behind the eye has no place on the screen).
struct PlaneMap {
    QTransform to;
    double wu = 0, wv = 0, w0 = 0;
    bool inFront(const QRectF& box) const {
        for (const QPointF& corner : {box.topLeft(), box.topRight(), box.bottomRight(), box.bottomLeft()})
            if (wu * corner.x() + wv * corner.y() + w0 < 0.05) return false; // nearer than 5 cm: coordinates past what a painter takes
        return true;
    }
};

PlaneMap planeToScreen(const QMatrix4x4& vp, const ke::Vector3& at, const ke::Quaternion& turn, float scale, const QSizeF& view) {
    const auto clip = [&](const ke::Vector3& v, float w) { return vp * QVector4D(v.x, v.y, v.z, w); };
    const float metres = scale / float(kUnits);
    const QVector4D a = clip(turn.rotate(ke::Vector3(metres, 0, 0)), 0), b = clip(turn.rotate(ke::Vector3(0, -metres, 0)), 0), c = clip(at, 1);
    const auto x = [&](const QVector4D& v) { return double(v.x() + v.w()) * 0.5 * view.width(); };
    const auto y = [&](const QVector4D& v) { return double(v.w() - v.y()) * 0.5 * view.height(); };
    return {QTransform(x(a), y(a), double(a.w()), x(b), y(b), double(b.w()), x(c), y(c), double(c.w())), double(a.w()), double(b.w()), double(c.w())};
}

} // namespace

std::shared_ptr<const Viewport::Fill> Viewport::fillOf(const QStringList& rows, QString& error, double edge) {
    auto fill = std::make_shared<Fill>();
    QPainterPathStroker pen; // an edge is the outline stroked twice as wide: half of it lies outside the part
    pen.setWidth(2 * edge * kUnits);
    pen.setJoinStyle(Qt::RoundJoin);
    int numbers = 0;
    for (const QString& row : rows) {
        const QStringList words = row.split(' ', Qt::SkipEmptyParts);
        QPainterPath path;
        path.setFillRule(Qt::WindingFill);
        int i = 0;
        bool fine = !words.isEmpty() && words.first() == "M";
        const auto point = [&](QPointF& out) {
            bool x = false, y = false;
            if (i + 1 >= words.size()) return false;
            out = QPointF(words[i].toDouble(&x) * kUnits, -words[i + 1].toDouble(&y) * kUnits); // y up in the picture, down in the painter
            i += 2, numbers += 2;
            return x && y && std::isfinite(out.x()) && std::isfinite(out.y()) && std::fabs(out.x()) < 1e7 && std::fabs(out.y()) < 1e7;
        };
        while (fine && i < words.size()) {
            const QString op = words[i++];
            QPointF a, b, c;
            if (op == "M") fine = point(a), path.moveTo(a);
            else if (op == "L") fine = point(a), path.lineTo(a);
            else if (op == "C") fine = point(a) && point(b) && point(c), path.cubicTo(a, b, c);
            else if (op == "Z") path.closeSubpath();
            else fine = false;
        }
        if (!fine) return error = "fill: each outline is a row of M x y, L x y, C x1 y1 x2 y2 x y and Z, beginning with M", nullptr;
        fill->box = fill->box.united(path.boundingRect());
        if (edge > 0) fill->edges.push_back(pen.createStroke(path));
        fill->parts.push_back(std::move(path));
    }
    if (numbers > 400000) return error = "fill: at most 200000 points a drawing", nullptr;
    return fill;
}

// Where the object is now: a body of the frame the view shows (in play, where the world has it), else as the scene has it.
bool Viewport::objectPose(uint32_t id, ke::Vector3& position, ke::Quaternion& rotation) const {
    if (snap_)
        for (const ke::Frame::Body& b : snap_->bodies)
            if (b.object == id) return position = b.pos, rotation = b.rot, true;
    return objectPose_ && objectPose_(id, position, rotation);
}

void Viewport::drawOverlayFills(QPainter& p) {
    fillsDrawn_.clear();
    if (drawings_.empty()) return;
    arrangeCallouts(p); // the callouts placed aside, for this frame (the words' too: drawOverlayMarks comes after)
    const QSizeF view(width(), height());
    const QMatrix4x4 vp = camera_.projection(float(view.width() / std::max(1.0, view.height()))) * camera_.view();
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    for (const auto& [key, d] : drawings_) {
        if (!d.fill || d.fill->parts.empty() || !shown(key)) continue;
        ke::Vector3 at = d.at;
        ke::Quaternion turn = d.turn;
        if (d.object) { // the object's: one in the world lies on it, a label hangs from its place along the world's axes
            ke::Vector3 where;
            ke::Quaternion how;
            if (!objectPose(d.object, where, how)) continue; // the object is gone: nothing to draw it on
            at = where + (d.space == Drawing::Space::World ? how.rotate(d.at) : d.at), turn = how * d.turn;
        }
        QTransform to;
        std::vector<size_t> seen(d.fill->parts.size()); // the outlines drawn: in the world, only those wholly before the eye -
        std::iota(seen.begin(), seen.end(), size_t(0)); // a path on the floor, seen from the robot's own camera, keeps its far part
        if (d.space == Drawing::Space::World) {
            const PlaneMap plane = planeToScreen(vp, at, turn, d.scale, view);
            seen.erase(std::remove_if(seen.begin(), seen.end(), [&](size_t k) { return !plane.inFront(d.fill->parts[k].boundingRect()); }), seen.end());
            if (seen.empty()) continue;
            to = plane.to;
        } else {
            QPointF on(d.place.x() * view.width(), d.place.y() * view.height());
            if (d.space == Drawing::Space::Label) {
                const QVector4D clip = vp * QVector4D(at.x, at.y, at.z, 1);
                if (clip.w() < 1e-3f) continue; // behind the eye
                on = QPointF(double(clip.x() / clip.w() + 1) * 0.5 * view.width(), double(1 - clip.y() / clip.w()) * 0.5 * view.height());
            }
            const double unit = double(d.scale) * view.height() / kUnits;
            to = QTransform().translate(on.x(), on.y()).scale(unit, unit);
        }
        const QRectF& box = d.fill->box;
        QPolygonF drawn = to.map(QPolygonF(QVector<QPointF>{box.topLeft(), box.topRight(), box.bottomRight(), box.bottomLeft()}));
        if (const auto placed = calloutAt_.find(key); placed != calloutAt_.end()) { // laid out aside: moved there whole, shrunk to its room
            const QRectF was = drawn.boundingRect();
            const double fit = was.width() > 0 ? std::min(1.0, placed->second.width() / was.width()) : 1.0;
            to = to * QTransform::fromTranslate(-was.left(), -was.top()) * QTransform::fromScale(fit, fit) *
                 QTransform::fromTranslate(placed->second.left(), placed->second.top());
            drawn = to.map(QPolygonF(QVector<QPointF>{box.topLeft(), box.topRight(), box.bottomRight(), box.bottomLeft()}));
        }
        if (!drawn.boundingRect().intersects(QRectF(QPointF(0, 0), view))) continue; // out of the view
        p.setOpacity(d.opacity * (d.leader ? d.leaderWords : 1.0f));
        p.setPen(Qt::NoPen);
        p.setBrush(d.stroke);
        if (d.glow > 0)
            for (const size_t k : seen) paintGlow(p, to.map(d.fill->parts[k]), d.colour, d.glow);
        for (const size_t k : seen) // all the edges first: none lies over a neighbour's fill
            if (k < d.fill->edges.size()) p.drawPath(to.map(d.fill->edges[k]));
        p.setBrush(d.colour);
        for (const size_t k : seen) p.drawPath(to.map(d.fill->parts[k])); // each by itself: a root's roof laps over its sign
        if (d.leader) paintLeader(p, d, drawn.boundingRect());
        p.setOpacity(1);
        fillsDrawn_.push_back({key, d.object, drawn, at});
    }
    p.restore();
}

QPolygonF Viewport::fillBox(const QString& key) const {
    for (const FillDrawn& f : fillsDrawn_)
        if (f.key == key) return f.box;
    return {};
}

// What a click along the ray takes, nearest first: the object of a filled picture under it before everything - the
// picture is painted over everything.
std::vector<PickHit> Viewport::pickAll(const Ray& ray) const {
    std::vector<PickHit> hits = picker_ ? picker_(ray) : std::vector<PickHit>();
    if (!editMode_) return hits;
    const ke::Vector2 at = gizmoView().project(ray.at(1.0f));
    for (const FillDrawn& f : fillsDrawn_)
        if (f.object && f.box.containsPoint(QPointF(double(at.x), double(at.y)), Qt::OddEvenFill) &&
            std::none_of(hits.begin(), hits.end(), [&](const PickHit& h) { return h.t == 0.0f && h.id == f.object; }))
            hits.insert(hits.begin(), PickHit{f.object, 0.0f, f.anchor, std::string()});
    return hits;
}

// The pictures of view_draw: lines in the scene's depth (behind a body faint, as the paths), points and words over it.
void Viewport::setDrawing(const QString& key, Drawing d) {
    drawings_[key] = std::move(d);
    update();
}

void Viewport::clearPlayDrawings() {
    for (auto it = drawings_.begin(); it != drawings_.end();) it = it->second.play ? drawings_.erase(it) : std::next(it);
    update();
}

int Viewport::clearDrawings(const QString& prefix) {
    int gone = 0;
    for (auto it = drawings_.begin(); it != drawings_.end();)
        it = it->first.startsWith(prefix) ? (++gone, drawings_.erase(it)) : std::next(it);
    if (gone) update();
    return gone;
}

void Viewport::drawOverlayLines(const QMatrix4x4& vp) {
    if (drawings_.empty()) return;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    for (const auto& [key, d] : drawings_) {
        if (!shown(key)) continue;
        const QVector4D seen(d.colour.redF(), d.colour.greenF(), d.colour.blueF(), 1.0f), hidden(seen.x(), seen.y(), seen.z(), 0.35f);
        glDepthFunc(GL_GREATER);
        drawLines(d.strip, GL_LINE_STRIP, vp, hidden), drawLines(d.segments, GL_LINES, vp, hidden);
        glDepthFunc(GL_LEQUAL);
        drawLines(d.strip, GL_LINE_STRIP, vp, seen), drawLines(d.segments, GL_LINES, vp, seen);
        // Points - a lidar's echoes, a map's cells - are the scene's surface: what stands in front of one hides it, as
        // RViz draws a cloud. A disc of `size` pixels facing the eye, drawn 8 cm and a disc's width nearer to it than its
        // point: an echo lies on the surface it hit and a 10 cm map cell's centre up to 7 cm inside what it marks, so its
        // own surface does not hide it; a robot a metre in front does. Painted over the frame, they showed through it.
        if (d.points.empty()) continue;
        const GizmoView view = gizmoView();
        const Vector3 eye = view.eye();
        Vector3 right, up;
        view.screenAxes(right, up);
        std::vector<float> discs;
        discs.reserve(d.points.size() * 8 * 12);
        for (const Vector3& w : d.points) {
            const float r = 0.5f * d.size * view.worldPerPixel(w);
            const Vector3 toward = ke::length(eye - w) > 1e-6f ? ke::normalize(eye - w) : Vector3(0.0f);
            const Vector3 c = w + toward * (2 * r + 0.08f);
            for (int k = 0; k < 8; ++k) {
                const float a0 = float(k) * 0.785398f, a1 = float(k + 1) * 0.785398f;
                const Vector3 p0 = c + (right * std::cos(a0) + up * std::sin(a0)) * r, p1 = c + (right * std::cos(a1) + up * std::sin(a1)) * r;
                discs.insert(discs.end(), {c.x, c.y, c.z, 0, p0.x, p0.y, p0.z, 0, p1.x, p1.y, p1.z, 0});
            }
        }
        drawLines(discs, GL_TRIANGLES, vp, seen);
    }
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}


void Viewport::drawOverlayMarks(QPainter& p) {
    if (drawings_.empty()) return;
    const QMatrix4x4 view = camera_.view(), projection = camera_.projection(float(width()) / std::max(1, height()));
    const auto screen = [&](const Vector3& w, QPointF& out) {
        const QVector3D eye = view.map(QVector3D(w.x, w.y, w.z));
        if (eye.z() > -1e-3f) return false; // behind the eye
        const QVector3D n = projection.map(eye);
        out = QPointF((n.x() + 1) * 0.5 * width(), (1 - n.y()) * 0.5 * height());
        return true;
    };
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    QPointF at;
    const QFont plain = p.font();
    std::vector<QRectF> taken; // the plates already drawn: a point's words never lie over another's
    for (const auto& [key, d] : drawings_) {
        if (!shown(key)) continue;
        if (d.text.isEmpty()) continue; // its points went with the lines, into the depth (drawOverlayLines)
        if (d.space == Drawing::Space::Screen) { // in the frame: `place`, fractions of the view from its left top
            at = QPointF(d.place.x() * width(), d.place.y() * height());
        } else {
            Vector3 where = d.at; // an object's words hang from where it is now, along the world's axes (or on it, in the world)
            if (d.object) {
                Vector3 position;
                ke::Quaternion rotation;
                if (!objectPose(d.object, position, rotation)) continue;
                where = position + (d.space == Drawing::Space::World ? rotation.rotate(d.at) : d.at);
            }
            if (!screen(where, at)) continue;
        }
        QFont letters = plain; // size: a point's width - and a label's letters, when they are to be larger than plain ones
        letters.setPointSizeF(std::max(plain.pointSizeF(), qreal(d.size)));
        p.setFont(letters);
        p.setOpacity(d.opacity * (d.leader ? d.leaderWords : 1.0f));
        const QStringList lines = d.text.split('\n'); // lines up from the point: the last one where a single line stands
        const QFontMetricsF metrics(letters);
        const qreal step = metrics.lineSpacing();
        QRectF box;
        for (int k = 0; k < lines.size(); ++k) {
            const QPointF line = at + QPointF(6, -6 - step * (lines.size() - 1 - k));
            box = box.united(QRectF(line.x(), line.y() - metrics.ascent(), metrics.horizontalAdvance(lines[k]), metrics.ascent() + metrics.descent()));
        }
        QFont heading = letters; // the title: small capitals a little apart, bold - a lower third's label over its line
        heading.setBold(true), heading.setCapitalization(QFont::AllUppercase), heading.setLetterSpacing(QFont::PercentageSpacing, 108);
        heading.setPointSizeF(letters.pointSizeF() * 0.68);
        const QFontMetricsF headingMetrics(heading);
        const QPointF titleAt = QPointF(box.left(), box.top() - 7 - headingMetrics.descent());
        if (!d.title.isEmpty())
            box = box.united(QRectF(titleAt.x(), titleAt.y() - headingMetrics.ascent(), headingMetrics.horizontalAdvance(d.title.toUpper()) * 1.08,
                                    headingMetrics.ascent() + headingMetrics.descent()));
        const auto placed = calloutAt_.find(key);
        QPointF shift = placed != calloutAt_.end() ? placed->second.topLeft() - box.topLeft() : QPointF();
        box.translate(shift);
        if (placed == calloutAt_.end() && !d.leader && d.space != Drawing::Space::Screen) {
            // Words at a point, as a map's labels: moved down past every plate they would cover (a drone's four thrusts read
            // as one pile); the frame's own cards and the callouts keep the places they were given
            QRectF plate = box.adjusted(-12, -9, 14, 9);
            for (bool moved = true; moved;) {
                moved = false;
                for (const QRectF& other : taken)
                    if (other.intersects(plate)) {
                        const qreal down = other.bottom() - plate.top() + 2;
                        plate.translate(0, down), box.translate(0, down), shift += QPointF(0, down);
                        moved = true;
                    }
            }
            taken.push_back(plate);
        }
        if (d.background.isValid()) { // the plate: as WebVTT's cue box, a little wider than the words
            const QRectF plate = box.adjusted(-12, -9, 14, 9);
            p.setPen(d.stroke.isValid() ? QPen(QColor(d.stroke.red(), d.stroke.green(), d.stroke.blue(), 90), 1) : QPen(Qt::NoPen)); // a glass card's edge
            QColor glass = d.background;
            glass.setAlpha(std::min(glass.alpha(), kPlateAlpha));
            p.setBrush(glass);
            p.drawRoundedRect(plate, 9, 9);
            if (d.stroke.isValid()) { // the accent bar down its left side
                p.setPen(Qt::NoPen), p.setBrush(d.stroke);
                p.drawRoundedRect(QRectF(plate.left() + 4, plate.top() + 8, 3, plate.height() - 16), 1.5, 1.5);
            }
        }
        if (!d.title.isEmpty()) {
            p.setFont(heading);
            p.setPen(d.stroke.isValid() ? d.stroke : d.colour);
            p.drawText(titleAt + shift, d.title);
            p.setFont(letters);
        }
        for (int k = 0; k < lines.size(); ++k) {
            const QPointF line = at + shift + QPointF(6, -6 - step * (lines.size() - 1 - k));
            if (d.glow > 0) {
                QPainterPath letters;
                letters.addText(line, p.font(), lines[k]);
                paintGlow(p, letters, d.colour, d.glow);
            }
            p.setPen(QColor(0, 0, 0, 200));
            p.drawText(line + QPointF(1, 1), lines[k]);
            p.setPen(d.colour);
            p.drawText(line, lines[k]);
        }
        if (d.leader) paintLeader(p, d, box);
        p.setOpacity(1);
    }
    p.restore();
}

bool Viewport::leaderAnchor(const Drawing& d, QPointF& out) const {
    Vector3 anchor = d.leaderPoint; // on the part, turning with it
    if (d.object) {
        Vector3 position;
        ke::Quaternion rotation;
        if (!objectPose(d.object, position, rotation)) return false;
        anchor = position + rotation.rotate(d.leaderPoint);
    }
    const QMatrix4x4 vp = camera_.projection(float(width()) / std::max(1, height())) * camera_.view();
    const QVector4D clip = vp * QVector4D(anchor.x, anchor.y, anchor.z, 1);
    if (clip.w() < 1e-3f) return false; // behind the eye
    out = QPointF(double(clip.x() / clip.w() + 1) * 0.5 * width(), double(1 - clip.y() / clip.w()) * 0.5 * height());
    return true;
}

void Viewport::arrangeCallouts(QPainter& p) {
    calloutAt_.clear();
    struct Note { QString key; QPointF point; QSizeF size; bool picture; };
    std::vector<Note> notes;
    const QFont plain = p.font();
    for (const auto& [key, d] : drawings_) {
        QPointF point;
        if (!d.leader || !d.aside || !shown(key) || !leaderAnchor(d, point)) continue;
        QSizeF size;
        if (d.fill && !d.fill->parts.empty()) {
            const double unit = double(d.scale) * height() / 1000.0; // ViewportFills.cpp: kUnits
            size = d.fill->box.size() * unit;
        } else if (!d.text.isEmpty()) {
            QFont letters = plain;
            letters.setPointSizeF(std::max(plain.pointSizeF(), qreal(d.size)));
            const QFontMetricsF m(letters);
            const QStringList lines = d.text.split('\n');
            qreal wide = 0;
            for (const QString& line : lines) wide = std::max(wide, m.horizontalAdvance(line));
            size = QSizeF(wide, m.lineSpacing() * lines.size());
        }
        if (!size.isEmpty()) notes.push_back({key, point, size, bool(d.fill)});
    }
    if (notes.empty()) return;
    double middle = 0, leftmost = width(), rightmost = 0;
    for (const Note& n : notes) middle += n.point.x() / notes.size(), leftmost = std::min(leftmost, n.point.x()), rightmost = std::max(rightmost, n.point.x());
    // The columns stand clear of the parts themselves, not only of their points: the silhouette of every body a callout
    // labels, its mesh's box turned and projected.
    std::set<uint32_t> labelled;
    for (const auto& [key, d] : drawings_)
        if (d.leader && d.aside && d.object && shown(key)) labelled.insert(d.object);
    const QMatrix4x4 vp = camera_.projection(float(width()) / std::max(1, height())) * camera_.view();
    for (const ke::Frame::Body& b : snap_ ? snap_->bodies : std::vector<ke::Frame::Body>()) {
        if (!b.mesh || !labelled.count(b.object)) continue;
        const ke::AABB box = b.mesh->bounds();
        for (int corner = 0; corner < 8; ++corner) {
            const Vector3 local(corner & 1 ? box.hi.x : box.lo.x, corner & 2 ? box.hi.y : box.lo.y, corner & 4 ? box.hi.z : box.lo.z);
            const Vector3 w = b.pos + b.rot.rotate(local);
            const QVector4D clip = vp * QVector4D(w.x, w.y, w.z, 1);
            if (clip.w() < 1e-3f) continue;
            const double x = double(clip.x() / clip.w() + 1) * 0.5 * width();
            leftmost = std::min(leftmost, x), rightmost = std::max(rightmost, x);
        }
    }
    constexpr double aside = 36, gap = 16, edge = 8; // px: from the parts' silhouette, between notes, from the view's edge
    // A callout keeps its side until its point is well past the middle, and its place in its column until its point is
    // well past its neighbour's: no jumping across, no shuffling, as a turning car's points cross each other.
    constexpr double stay = 30, keep = 20; // px
    std::map<QString, bool> side;
    for (const Note& n : notes) {
        const auto was = calloutLeft_.find(n.key);
        side[n.key] = was == calloutLeft_.end() ? n.point.x() < middle : was->second ? n.point.x() < middle + stay : n.point.x() < middle - stay;
    }
    calloutLeft_ = side;
    for (Note& n : notes) { // a picture wider than its column's room shrinks to it (to half at most): a long formula stays in the frame
        const double room = side[n.key] ? leftmost - aside - edge : width() - edge - rightmost - aside;
        if (n.picture && n.size.width() > room) n.size *= std::max(0.5, room / n.size.width());
    }
    const double dt = calloutClock_.isValid() ? std::min(0.1, calloutClock_.restart() / 1000.0) : (calloutClock_.start(), 0.0);
    const double follow = dt > 0 ? 1 - std::exp(-dt / 0.08) : 1; // each glides to its new place, eased, about a tenth of a second
    std::map<QString, QPointF> shown;
    bool moving = false;
    for (const bool left : {true, false}) {
        std::vector<Note> column;
        for (const Note& n : notes)
            if (side[n.key] == left) column.push_back(n);
        std::vector<QString>& order = calloutOrder_[left ? 0 : 1];
        const auto rank = [&](const Note& n) { const auto at = std::find(order.begin(), order.end(), n.key); return at == order.end() ? 1e9 + n.point.y() : double(at - order.begin()); };
        std::sort(column.begin(), column.end(), [&](const Note& a, const Note& b) { return rank(a) < rank(b); });
        for (bool swapped = true; swapped;) { // the kept order, but a point clearly above the one before it goes first
            swapped = false;
            for (size_t i = 1; i < column.size(); ++i)
                if (column[i].point.y() + keep < column[i - 1].point.y()) std::swap(column[i], column[i - 1]), swapped = true;
        }
        order.clear();
        for (const Note& n : column) order.push_back(n.key);
        std::vector<double> top(column.size());
        for (size_t i = 0; i < column.size(); ++i) { // each where its point is, its shelf at the point's height - pushed down past the one above
            top[i] = column[i].point.y() - column[i].size.height() - 6;
            if (i) top[i] = std::max(top[i], top[i - 1] + column[i - 1].size.height() + gap);
            top[i] = std::max(top[i], edge);
        }
        for (size_t i = column.size(); i-- > 0;) { // and back up when the last ones ran past the view's bottom
            const double limit = i + 1 < column.size() ? top[i + 1] - gap : height() - edge;
            top[i] = std::min(top[i], limit - column[i].size.height());
        }
        double below = -1e9; // what is seen keeps apart too, while the notes glide
        for (size_t i = 0; i < column.size(); ++i) {
            const double x = left ? std::max(edge, leftmost - aside - column[i].size.width()) : std::min(width() - edge - column[i].size.width(), rightmost + aside);
            const QPointF to(x, top[i]);
            const auto was = calloutShown_.find(column[i].key);
            QPointF at = was == calloutShown_.end() ? to : was->second + (to - was->second) * follow;
            at.setY(std::max(at.y(), below));
            below = at.y() + column[i].size.height() + gap;
            moving = moving || std::hypot(to.x() - at.x(), to.y() - at.y()) > 0.5;
            calloutAt_[column[i].key] = QRectF(at, column[i].size), shown[column[i].key] = at;
        }
    }
    calloutShown_ = std::move(shown);
    if (moving) update(); // the next frame carries them on
}

void Viewport::paintLeader(QPainter& p, const Drawing& d, const QRectF& label) const {
    QPointF tip;
    if (label.isEmpty() || !leaderAnchor(d, tip)) return;
    const qreal y = label.bottom() + 4, left = label.left() - 3, right = label.right() + 3;
    const bool nearLeft = tip.x() < label.center().x();
    const QPointF from(nearLeft ? left : right, y); // the reference line's end nearer the part
    const QColor dark(0, 0, 0, 170);
    p.save();
    p.setOpacity(d.opacity);
    if (d.leaderPulse >= 0) { // a ring at the point, as wide as its phase and as faint
        QColor ring = d.colour;
        ring.setAlphaF(0.9f * (1 - d.leaderPulse));
        p.setPen(QPen(ring, 2.0)), p.setBrush(Qt::NoBrush);
        p.drawEllipse(tip, 4 + 16 * d.leaderPulse, 4 + 16 * d.leaderPulse);
    }
    // grow: from the part, the line (its first 3/4) and then the reference line, sliding out from where the line arrived.
    const double drawn = std::clamp(d.leaderGrow / 0.75, 0.0, 1.0), shelf = std::clamp((d.leaderGrow - 0.75) / 0.25, 0.0, 1.0);
    const QPointF reached = tip + (from - tip) * drawn;
    const qreal far = nearLeft ? right : left, shelfEnd = from.x() + (far - from.x()) * shelf;
    const auto stroke = [&](const QColor& colour, qreal width) {
        p.setPen(QPen(colour, width, Qt::SolidLine, Qt::RoundCap));
        if (shelf > 0) p.drawLine(from, QPointF(shelfEnd, y));
        p.drawLine(tip, reached);
    };
    if (d.glow > 0) {
        QPainterPath path(tip);
        path.lineTo(reached);
        if (shelf > 0) path.moveTo(from), path.lineTo(shelfEnd, y);
        paintGlow(p, path, d.colour, d.glow);
    }
    stroke(dark, 3.4), stroke(d.colour, 1.6); // a dark edge under it: it reads on any background
    const QLineF line(from, tip);
    if (drawn < 1) return p.restore(); // the end's mark comes with the whole line
    if (d.leaderEnd == Drawing::End::Dot) {
        p.setPen(QPen(dark, 1.4)), p.setBrush(d.colour);
        p.drawEllipse(tip, 3.6, 3.6);
    } else if (d.leaderEnd == Drawing::End::Arrow && line.length() > 1) {
        const QPointF along = (tip - from) / line.length(), across(-along.y(), along.x());
        const QPolygonF head{tip, tip - along * 11 + across * 4, tip - along * 11 - across * 4};
        p.setPen(QPen(dark, 1.2)), p.setBrush(d.colour);
        p.drawPolygon(head);
    }
    p.restore();
}

bool Viewport::shown(const QString& key) const {
    if (key.startsWith("editor/") || key.startsWith("sequencer/")) return true;
    const auto it = drawings_.find(key);
    const bool card = it != drawings_.end() && (it->second.space == Drawing::Space::Screen || it->second.objectOnly());
    return card ? cardsShown_ : labelsShown_;
}

void Viewport::paintGlow(QPainter& p, const QPainterPath& path, const QColor& colour, float glow) {
    p.save();
    p.setBrush(Qt::NoBrush);
    QColor halo = colour;
    halo.setAlphaF(0.11f * glow); // layered: near the line they add up, outwards only the widest is left
    for (const qreal wide : {18.0, 12.0, 7.0, 3.5}) {
        p.setPen(QPen(halo, wide, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPath(path);
    }
    p.restore();
}
