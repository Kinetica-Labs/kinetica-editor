// The sensors' glyphs in the view (SensorGlyphs.h): rings, chips and beams in the sensor's own frame,
// turned and placed into the world.
#include "SensorGlyphs.h"
#include "devices/Lens.h"
#include "devices/StereoMatcher.h"

#include "UiLanguage.h"

#include <QLocale>

#include <algorithm>
#include <cmath>

using namespace ke;

namespace {

const float kPiF = 3.14159265f;

void segment(std::vector<float>& out, const Vector3& a, const Vector3& b) { out.insert(out.end(), {a.x, a.y, a.z, 0, b.x, b.y, b.z, 0}); }

// A circle of radius r about c in the plane of u and w.
void circle(std::vector<float>& out, const Vector3& c, const Vector3& u, const Vector3& w, float r, int n = 32) {
    for (int k = 0; k < n; ++k) {
        const float a0 = 2 * kPiF * float(k) / float(n), a1 = 2 * kPiF * float(k + 1) / float(n);
        segment(out, c + u * (r * std::cos(a0)) + w * (r * std::sin(a0)), c + u * (r * std::cos(a1)) + w * (r * std::sin(a1)));
    }
}

void encoderLines(SensorGlyphLines& out, const Vector3& o, const Vector3& y, const Vector3& z, float s, float angle) {
    const float r = 1.2f * s;
    circle(out.encoder, o, y, z, r);
    for (int k = 0; k < 8; ++k) {
        const float a = 2 * kPiF * float(k) / 8;
        const Vector3 d = y * std::cos(a) + z * std::sin(a);
        segment(out.encoder, o + d * r, o + d * (1.3f * r));
    }
    segment(out.encoder, o, o + (y * std::cos(angle) + z * std::sin(angle)) * r);
}

void imuLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s) {
    const float h = 0.7f * s;
    const Vector3 c[4] = {o + (axes[0] + axes[1]) * h, o + (axes[1] - axes[0]) * h, o - (axes[0] + axes[1]) * h, o + (axes[0] - axes[1]) * h};
    for (int k = 0; k < 4; ++k) segment(out.chip, c[k], c[(k + 1) % 4]);
    for (int k = 0; k < 3; ++k) segment(out.axis[k], o, o + axes[k] * (2.5f * s));
}

void sonarLines(SensorGlyphLines& out, const Vector3& o, const Vector3& x, const Vector3& y, const Vector3& z, float s, float echo) {
    circle(out.chip, o + y * (0.6f * s), y, z, 0.35f * s, 16);
    circle(out.chip, o - y * (0.6f * s), y, z, 0.35f * s, 16);
    const bool heard = echo > 0;
    const float length = heard ? echo : 4.0f, r = length * std::tan(7.5f * kPiF / 180);
    std::vector<float>& beam = heard ? out.beam : out.faint;
    const Vector3 end = o + x * length;
    circle(beam, end, y, z, r, 24);
    for (int k = 0; k < 8; ++k) {
        const float a = 2 * kPiF * float(k) / 8;
        segment(beam, o, end + (y * std::cos(a) + z * std::sin(a)) * r);
    }
}

// A lidar: its housing as a real one's is seen - a drum about z (two rings, eight staves) under a dome (two arches
// across) - so a person finds it on the robot; and its rays - faint and a metre long before it scans (its pattern,
// not its range: a ring of 12 m rays drawn through the walls is a grey fog); scanning, bright to what each hit and
// faint on to its full range (faint all the way: a ray that hit nothing). At most 256 of them are drawn. A ray that
// meets the floor near the robot is the robot pitching, not a fault: the ring tilts with the body it is fixed to.
void lidarLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, const SensorVis& v, bool detailed) {
    const float r = 0.8f * s, h = 0.7f * s;
    const Vector3 low = o - axes[2] * (0.35f * h), high = o + axes[2] * (0.65f * h);
    circle(out.chip, low, axes[0], axes[1], r, 24);
    circle(out.chip, high, axes[0], axes[1], r, 24);
    for (int k = 0; k < 8; ++k) { // the drum's staves
        const float a = kPiF * float(k) / 4;
        const Vector3 rim = axes[0] * (r * std::cos(a)) + axes[1] * (r * std::sin(a));
        segment(out.chip, low + rim, high + rim);
    }
    for (int across = 0; across < 2; ++across) { // the dome: two arches over the drum
        const Vector3 side = across ? axes[1] : axes[0];
        Vector3 prev = high + side * r;
        for (int k = 1; k <= 8; ++k) {
            const float a = kPiF * float(k) / 8; // a half turn in 8 steps
            const Vector3 next = high + side * (r * std::cos(a)) + axes[2] * (0.6f * r * std::sin(a));
            segment(out.chip, prev, next);
            prev = next;
        }
    }
    const std::vector<Vector3> rays = Lidar::directions(v.lidar);
    const bool scanned = v.ranges.size() == rays.size();
    // Not selected: 64 rays round the whole ring - each to its hit, bright, or a faint stub where nothing answered (the
    // ring all round, not a few hits here and there: the user asked to see the lidar's 360 degrees)
    const size_t stride = std::max<size_t>(rays.size() / (detailed ? 256 : 64), 1);
    const float far = float(v.lidar.maxM);
    for (size_t k = 0; k < rays.size(); k += stride) {
        const Vector3 dir = axes[0] * rays[k].x + axes[1] * rays[k].y + axes[2] * rays[k].z;
        if (!scanned) {
            segment(out.faint, o, o + dir * std::min(far, detailed ? 1.0f : 4 * s)); // not scanned yet: where it looks
            continue;
        }
        const float d = float(v.ranges[k]);
        if (d > 0) segment(out.beam, o, o + dir * d);
        if (detailed) segment(out.faint, o + dir * std::max(d, 0.0f), o + dir * far);
        else if (d <= 0) segment(out.faint, o, o + dir * std::min(far, 6 * s)); // no echo: where it looks, short
    }
}

// A touch pad: its square on the face, and the force pressing it as an arrow into the face, 1 cm a newton.
void touchLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, float force) {
    const float h = 0.8f * s;
    const Vector3 c[4] = {o + (axes[1] + axes[2]) * h, o + (axes[2] - axes[1]) * h, o - (axes[1] + axes[2]) * h, o + (axes[1] - axes[2]) * h};
    for (int k = 0; k < 4; ++k) segment(out.chip, c[k], c[(k + 1) % 4]);
    if (force > 0) segment(out.beam, o + axes[0] * std::min(0.01f * force, 0.3f), o);
}

QString metres(float m) { return QLocale().toString(double(m), 'f', m < 1 ? 2 : 1) + uiText("Kinetica", " м"); }

// One lens, drawn as optics books draw it (Hartley and Zisserman, fig. 6.1). A pixel (u, v) of its picture lies at
// x = (u - cx) / f, y = (v - cy) / f on the picture plane one unit ahead, and the ray through it is look(x, y). The sensor
// is that plane put behind the lens (the picture upside down); its mirror stands as far ahead (the picture upright).
class LensDrawing {
public:
    LensDrawing(SensorGlyphLines& out, const Vector3& centre, const Vector3 axes[3], const SensorVis& camera)
        : out_(out), centre_(centre), forward_(axes[0]), left_(axes[1]), up_(axes[2]), camera_(camera), bends_(camera.lens) {
        width_ = float(std::max(1, camera.width)), height_ = float(std::max(1, camera.height));
        focal_ = float(bends_.focalFor(camera.width, camera.fovDeg));
        frameLeft_ = -float(camera.cx) / focal_, frameRight_ = (width_ - 1 - float(camera.cx)) / focal_;
        frameTop_ = -float(camera.cy) / focal_, frameBottom_ = (height_ - 1 - float(camera.cy)) / focal_;
    }

    float focalPixels() const { return focal_; }
    float widthPixels() const { return width_; }

    // The rim of the lens.
    void ring(float radius) { circle(out_.chip, centre_, left_, up_, radius, 16); }

    // The view as a pyramid through the frame's corners (the rays their pixels really look along, unit long - a fisheye's
    // may look sideways or back): faint up to `nearPlane`, in `line` over the working range to
    // `farPlane`, faint again to twice that. The far plane is marked only by its corners, as a viewfinder marks its frame.
    void viewPyramid(std::vector<float>& line, float nearPlane, float farPlane) {
        for (int k = 0; k < 4; ++k) {
            const Vector3 ray = cornerRay(k), next = cornerRay(k + 1), previous = cornerRay(k + 3);
            segment(out_.faint, centre_, centre_ + ray * nearPlane);
            segment(line, centre_ + ray * nearPlane, centre_ + ray * farPlane);
            segment(out_.faint, centre_ + ray * farPlane, centre_ + ray * (2 * farPlane));
            segment(line, centre_ + ray * nearPlane, centre_ + next * nearPlane);
            const Vector3 corner = centre_ + ray * farPlane;
            segment(line, corner, corner + (centre_ + next * farPlane - corner) * 0.12f);
            segment(line, corner, corner + (centre_ + previous * farPlane - corner) * 0.12f);
        }
    }

    // Words on the middle of the frame's top or bottom edge, `distance` ahead.
    void wordsAtTop(float distance, const QString& words) { out_.words.push_back({centre_ + (cornerRay(0) + cornerRay(1)) * (0.5f * distance), words}); }
    void wordsAtBottom(float distance, const QString& words) { out_.words.push_back({centre_ + (cornerRay(2) + cornerRay(3)) * (0.5f * distance), words}); }

    // Its angles across and up and its pixels, on the top edge `distance` ahead.
    void anglesAndPixels(float distance) {
        const QLocale here;
        const float upright = 2 * std::atan(0.5f * height_ / focal_) * 180 / kPiF;
        wordsAtTop(distance, here.toString(double(camera_.fovDeg), 'f', 0) + "° × " + here.toString(double(upright), 'f', 0) + "°, " +
                                 QString::number(camera_.width) + " × " + QString::number(camera_.height) + uiText("Kinetica", " пикс"));
    }

    // A ruler on the optical axis out to `length`: ticks on a «good» step 1-2-5, three or four of them, each with its words
    // (`said(z)`), bright inside the working range.
    template <class Said>
    void distanceRuler(float tickHalf, float length, float farPlane, Said said) {
        segment(out_.beam, centre_, centre_ + forward_ * std::min(length, farPlane));
        segment(out_.faint, centre_ + forward_ * farPlane, centre_ + forward_ * length);
        float step = 0.1f;
        for (const float m : {0.1f, 0.2f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f}) if (length / m >= 3) step = m;
        for (float z = step; z <= length; z += step) {
            const Vector3 at = centre_ + forward_ * z;
            segment(z <= farPlane ? out_.beam : out_.faint, at - up_ * tickHalf, at + up_ * tickHalf);
            out_.words.push_back({at, said(z)});
        }
    }

    // The sensor `depth` behind the lens, the picture's size at that focus (so its angles are the camera's own), and the chief
    // rays from its corners through the lens's centre out to `reach` - the crossing that makes the field of view. A lens that
    // bends sends each ray where its corner's pixel really looks.
    void sensorAndChiefRays(float depth, float reach) {
        for (int k = 0; k < 4; ++k) {
            float x, y;
            corner(k, x, y);
            segment(out_.faint, behind(x, y, depth), centre_);
            segment(out_.chip, centre_, centre_ + cornerRay(k) * reach);
            float nx, ny;
            corner(k + 1, nx, ny);
            segment(out_.faint, behind(x, y, depth), behind(nx, ny, depth));
        }
    }

    // The lens as a biconvex profile across and up with its aperture's ring: the shorter its focus against its picture, the
    // more it bulges (sag ~ r^2 / f, shown 3x).
    void lensProfile(float depth) {
        const float aperture = 0.55f * 0.5f * std::hypot(width_, height_) / focal_ * depth;
        const float sag = std::min(0.6f * aperture, aperture * aperture / depth * 1.5f);
        circle(out_.chip, centre_, left_, up_, aperture, 32);
        for (const Vector3& across : {left_, up_})
            for (const float side : {1.0f, -1.0f})
                for (int k = 0; k < 12; ++k) {
                    const auto point = [&](int i) {
                        const float t = -1 + 2 * float(i) / 12;
                        return centre_ + across * (t * aperture) + forward_ * (side * sag * (1 - t * t));
                    };
                    segment(out_.chip, point(k), point(k + 1));
                }
    }

    // The lens's distortion on the sensor's mirror `depth` ahead, as Zemax's «Grid Distortion»: the frame's grid as a pinhole
    // puts it (faint) and where this lens puts it (in `bright`) - a barrel bows its lines out of the corners' way, a
    // pincushion into them. Past a fold the grid stops: no lens folds back. With words: the distortion at the corner.
    void distortionGrid(float depth, bool withWords) {
        if (bends_.ideal()) return;
        const auto at = [&](float x, float y, bool real) {
            ke::Real bentX = x, bentY = y;
            if (real) bends_.distort(x, y, bentX, bentY);
            return ahead(float(bentX), float(bentY), depth);
        };
        const auto holds = [&](float x, float y) { return bends_.holds(std::hypot(x, y)); };
        bool folds = false;
        const int lines = 6, steps = 16;
        for (const bool real : {false, true})
            for (int i = 0; i <= lines; ++i) {
                std::vector<float>& line = real ? out_.beam : out_.faint;
                const float t = float(i) / lines, x = lerp(frameLeft_, frameRight_, t), y = lerp(frameTop_, frameBottom_, t);
                for (int k = 0; k < steps; ++k) {
                    const float a = float(k) / steps, b = float(k + 1) / steps;
                    const float ya = lerp(frameTop_, frameBottom_, a), yb = lerp(frameTop_, frameBottom_, b);
                    const float xa = lerp(frameLeft_, frameRight_, a), xb = lerp(frameLeft_, frameRight_, b);
                    const bool column = !real || (holds(x, ya) && holds(x, yb)), row = !real || (holds(xa, y) && holds(xb, y));
                    folds = folds || !column || !row;
                    if (column) segment(line, at(x, ya, real), at(x, yb, real));
                    if (row) segment(line, at(xa, y, real), at(xb, y, real));
                }
            }
        if (!withWords) return;
        if (folds) return out_.words.push_back({at(frameRight_, frameBottom_, false), uiText("Kinetica", "модель линзы не держит край кадра")});
        ke::Real bentX, bentY;
        bends_.distort(frameRight_, frameBottom_, bentX, bentY);
        const float r = std::hypot(frameRight_, frameBottom_), bent = float(std::hypot(double(bentX), double(bentY)));
        out_.words.push_back({at(frameRight_, frameBottom_, true), uiText("Kinetica", "дисторсия на краю ") + QLocale().toString(double((bent - r) / r * 100), 'f', 1) + " %"});
    }

    // The principal axis from the lens's centre through the picture plane `depth` ahead, the principal point p where it meets
    // that plane (pixel cx, cy), and the focal length f as a dimension line above the frame from the centre to the plane.
    void focalLengthAndPrincipalPoint(float depth) {
        const Vector3 p = centre_ + forward_ * depth;
        const float tick = 0.06f * depth;
        segment(out_.faint, centre_, centre_ + forward_ * (1.6f * depth));
        segment(out_.chip, p - left_ * tick, p + left_ * tick);
        segment(out_.chip, p - up_ * tick, p + up_ * tick);
        const Vector3 above = up_ * (-1.15f * frameTop_ * depth); // the frame's top edge (picture y grows down, against up)
        const Vector3 from = centre_ + above, to = p + above;
        segment(out_.chip, from, to);
        segment(out_.chip, from - up_ * tick, from + up_ * tick);
        segment(out_.chip, to - up_ * tick, to + up_ * tick);
        segment(out_.faint, centre_, from);
        segment(out_.faint, p, to);
        out_.words.push_back({(from + to) * 0.5f + up_ * (2 * tick), QString("f = ") + QLocale().toString(double(focal_), 'f', 0) + uiText("Kinetica", " пикс")});
        out_.words.push_back({p + (up_ - left_) * tick, QString("p")});
    }

private:
    static float lerp(float a, float b, float t) { return a + (b - a) * t; }
    Vector3 look(float x, float y) const { return forward_ - left_ * x - up_ * y; }        // the ray through (x, y)
    Vector3 ahead(float x, float y, float d) const { return centre_ + look(x, y) * d; }   // on the picture plane d ahead
    Vector3 behind(float x, float y, float d) const { return centre_ - look(x, y) * d; }  // on the sensor d behind
    void corner(int k, float& x, float& y) const { // the frame's corners, clockwise from the top left
        k %= 4;
        x = k == 0 || k == 3 ? frameLeft_ : frameRight_;
        y = k < 2 ? frameTop_ : frameBottom_;
    }
    Vector3 cornerRay(int k) const { // where the corner's pixel really looks, unit long
        float x, y;
        corner(k, x, y);
        const std::array<ke::Real, 3> r = bends_.ray(x, y);
        if (!std::isfinite(float(r[0]))) return normalize(look(x, y));
        return forward_ * float(r[2]) - left_ * float(r[0]) - up_ * float(r[1]);
    }

    SensorGlyphLines& out_;
    Vector3 centre_, forward_, left_, up_;
    const SensorVis& camera_;
    ke::LensDistortion bends_;
    float width_ = 1, height_ = 1, focal_ = 1;
    float frameLeft_ = 0, frameRight_ = 0, frameTop_ = 0, frameBottom_ = 0;
};

// The camera body's basis: its three axes from the centre.
void basisArrows(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s) {
    for (int k = 0; k < 3; ++k) segment(out.axis[k], o, o + axes[k] * (2.5f * s));
}

// A stereo camera: its mount as a bar between the two lenses (y toward the left one), the basis's axes at its centre,
// and each lens's pyramid. Its depth's working range: from where both lenses see the same point (B / 2 tan(fov/2)) or,
// nearer, where the matcher's search ends (f B / maxDisparity), to where one pixel of disparity moves the depth by 5 %
// (dz = z^2 / (f B): z = 0.05 f B) - the left lens (the depth's eye) green, the right faint. Detailed: the range in words
// and the depth's step for a pixel of disparity on the ruler.
void stereoLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, const SensorVis& v, bool detailed) {
    const float b = float(v.baseline);
    const float mw = b / 2 + 0.6f * s, mh = 0.5f * s;
    const Vector3 c[4] = {o + axes[1] * mw + axes[2] * mh, o - axes[1] * mw + axes[2] * mh, o - axes[1] * mw - axes[2] * mh, o + axes[1] * mw - axes[2] * mh};
    for (int k = 0; k < 4; ++k) segment(out.chip, c[k], c[(k + 1) % 4]);
    basisArrows(out, o, axes, s);
    for (const float side : {1.0f, -1.0f}) {
        LensDrawing eye(out, o + axes[1] * (side * b / 2), axes, v);
        const float f = eye.focalPixels();
        const float nearPlane = std::max(0.5f * b * f / (0.5f * eye.widthPixels()), f * b / float(ke::StereoSettings{}.maxDisparity));
        const float farPlane = std::max(0.05f * f * b, 1.5f * nearPlane);
        eye.ring(0.4f * s);
        if (!detailed) { // not selected: where it looks, a sign as long as the sensor is wide - not metres of lines over the robot
            eye.viewPyramid(out.faint, 0, 3 * s);
            continue;
        }
        eye.viewPyramid(side > 0 ? out.beam : out.faint, nearPlane, farPlane);
        if (side < 0 || !detailed) continue;
        eye.anglesAndPixels(nearPlane);
        eye.wordsAtBottom(nearPlane, uiText("Kinetica", "глубина с ") + metres(nearPlane));
        eye.wordsAtBottom(farPlane, uiText("Kinetica", "до ") + metres(farPlane) + uiText("Kinetica", ": 1 пикс = 5 %"));
        eye.distanceRuler(0.6f * s, 2 * farPlane, farPlane, [&](float z) {
            const float step = z * z / (f * b); // m of depth per pixel of disparity
            return metres(z) + ": ±" + QLocale().toString(double(step * 100), 'f', step < 0.1f ? 1 : 0) + uiText("Kinetica", " см");
        });
    }
}

// A camera: one lens - its rim, the basis's axes and its pyramid. With no depth its working range is how fine it sees: bright
// out to where one pixel covers 1 cm across (z = 0.01 f), faint beyond. The lens's grid stands on the sensor's mirror.
// Detailed: the optics - sensor, chief rays, lens profile, f and p - and what one pixel covers on the ruler.
void cameraLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, const SensorVis& v, bool detailed) {
    LensDrawing lens(out, o, axes, v);
    const float farPlane = 0.01f * lens.focalPixels(), nearPlane = 0.2f * farPlane, sensorDepth = 1.3f * s;
    lens.ring(0.6f * s);
    basisArrows(out, o, axes, s);
    if (!detailed) return lens.viewPyramid(out.faint, 0, 3 * s); // not selected: where it looks, a sign - its range and its lens when picked
    lens.viewPyramid(out.beam, nearPlane, farPlane);
    lens.distortionGrid(sensorDepth, true);
    lens.anglesAndPixels(nearPlane);
    lens.focalLengthAndPrincipalPoint(sensorDepth);
    lens.sensorAndChiefRays(sensorDepth, nearPlane);
    lens.lensProfile(sensorDepth);
    lens.wordsAtBottom(farPlane, uiText("Kinetica", "до ") + metres(farPlane) + uiText("Kinetica", ": 1 пикс = 1 см"));
    lens.distanceRuler(0.6f * s, 2 * farPlane, farPlane, [&](float z) {
        return metres(z) + ": " + QLocale().toString(double(z / lens.focalPixels() * 1000), 'f', z / lens.focalPixels() < 0.01f ? 1 : 0) + uiText("Kinetica", " мм/пикс");
    });
}

} // namespace

void appendSensorGlyph(SensorGlyphLines& out, const SensorVis& v, bool detailed) {
    const Quaternion q = v.rotation;
    const Vector3 axes[3] = {q.rotate(Vector3(1, 0, 0)), q.rotate(Vector3(0, 1, 0)), q.rotate(Vector3(0, 0, 1))};
    const float s = float(v.size), reading = float(v.reading);
    if (v.kind == 1 || v.kind == 4) imuLines(out, v.position, axes, s); // an IMU, a force-torque sensor: its three axes
    else if (v.kind == 2) sonarLines(out, v.position, axes[0], axes[1], axes[2], s, reading);
    else if (v.kind == 3) touchLines(out, v.position, axes, s, reading);
    else if (v.kind == 6) stereoLines(out, v.position, axes, s, v, detailed);
    else if (v.kind == 11) cameraLines(out, v.position, axes, s, v, detailed);
    else if (v.kind == 7) lidarLines(out, v.position, axes, s, v, detailed);
    else encoderLines(out, v.position, axes[1], axes[2], s, v.kind == 5 ? 0.0f : reading); // an effort: the ring of its freedom
}

bool sensorHit(const SensorVis& v, const Ray& ray, float& t) {
    const float radius = 2.0f * float(v.size);
    const Vector3 m = ray.origin - v.position;
    const float b = dot(m, ray.dir), c = dot(m, m) - radius * radius;
    if (c <= 0) return false; // inside the ball: a click from within must not catch it
    const float disc = b * b - c;
    if (b > 0 || disc < 0) return false;
    t = -b - std::sqrt(disc);
    return true;
}
