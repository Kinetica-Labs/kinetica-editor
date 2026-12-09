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

// A lidar: its puck as a ring about z, and its rays - faint and a metre long before it scans (its pattern, not its
// range: a ring of 12 m rays drawn through the walls is a grey fog); scanning, bright to what each hit and faint on to
// its full range (faint all the way: a ray that hit nothing). At most 256 of them are drawn, spread over the pattern.
void lidarLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, const SensorVis& v) {
    circle(out.chip, o, axes[0], axes[1], 0.8f * s, 16);
    const std::vector<Vector3> rays = Lidar::directions(v.lidar);
    const bool scanned = v.ranges.size() == rays.size();
    const size_t stride = std::max<size_t>(rays.size() / 256, 1);
    const float far = float(v.lidar.maxM);
    for (size_t k = 0; k < rays.size(); k += stride) {
        const Vector3 dir = axes[0] * rays[k].x + axes[1] * rays[k].y + axes[2] * rays[k].z;
        if (!scanned) {
            segment(out.faint, o, o + dir * std::min(far, 1.0f));
            continue;
        }
        const float d = float(v.ranges[k]);
        if (d > 0) segment(out.beam, o, o + dir * d);
        segment(out.faint, o + dir * std::max(d, 0.0f), o + dir * far);
    }
}

// A touch pad: its square on the face, and the force pressing it as an arrow into the face, 1 cm a newton.
void touchLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, float force) {
    const float h = 0.8f * s;
    const Vector3 c[4] = {o + (axes[1] + axes[2]) * h, o + (axes[2] - axes[1]) * h, o - (axes[1] + axes[2]) * h, o + (axes[1] - axes[2]) * h};
    for (int k = 0; k < 4; ++k) segment(out.chip, c[k], c[(k + 1) % 4]);
    if (force > 0) segment(out.beam, o + axes[0] * std::min(0.01f * force, 0.3f), o);
}

// A lens's pyramid of view out along x through its principal point (pixel u, v looks along x - (u - cx)/f y - (v - cy)/f
// z, f = w/2 / tan(fov/2) px): faint up to `nearPlane`, in `line` over the working range to `farPlane`, faint again out to
// twice that. Detailed: its angles and pixels written on the near plane. Answers the four corner rays.
struct Lens {
    float f, width, height;
};
Lens lensOf(const SensorVis& v) {
    const float tanHalf = std::tan(float(v.fovDeg) * kPiF / 360), width = float(std::max(1, v.width)), height = float(std::max(1, v.height));
    return {0.5f * width / std::max(tanHalf, 1e-3f), width, height};
}
QString metres(float m) { return QLocale().toString(double(m), 'f', m < 1 ? 2 : 1) + uiText("Kinetica", " м"); }
void pyramid(SensorGlyphLines& out, std::vector<float>& line, const Vector3& lens, const Vector3 axes[3], const SensorVis& v, const Lens& l,
             float nearPlane, float farPlane, bool detailed, Vector3 ray[4]) {
    const float us[4] = {0, l.width - 1, l.width - 1, 0}, vs[4] = {0, 0, l.height - 1, l.height - 1};
    for (int k = 0; k < 4; ++k) ray[k] = axes[0] - axes[1] * ((us[k] - float(v.cx)) / l.f) - axes[2] * ((vs[k] - float(v.cy)) / l.f);
    for (int k = 0; k < 4; ++k) {
        segment(out.faint, lens, lens + ray[k] * nearPlane);                       // before the working range
        segment(line, lens + ray[k] * nearPlane, lens + ray[k] * farPlane);         // the working range
        segment(out.faint, lens + ray[k] * farPlane, lens + ray[k] * (2 * farPlane)); // and on, too coarse to trust
        segment(line, lens + ray[k] * nearPlane, lens + ray[(k + 1) % 4] * nearPlane);
        // the far plane - where the working range ends - only by its corners, as a viewfinder's frame marks: a whole rectangle
        // out there is large and takes the eye, and the edges turning faint already say where it is
        const Vector3 corner = lens + ray[k] * farPlane, next = lens + ray[(k + 1) % 4] * farPlane, previous = lens + ray[(k + 3) % 4] * farPlane;
        segment(line, corner, corner + (next - corner) * 0.12f);
        segment(line, corner, corner + (previous - corner) * 0.12f);
    }
    if (!detailed) return;
    const QLocale here;
    const float vfov = 2 * std::atan(0.5f * l.height / l.f) * 180 / kPiF;
    out.words.push_back({lens + (ray[0] + ray[1]) * (0.5f * nearPlane), here.toString(double(v.fovDeg), 'f', 0) + "° × " + here.toString(double(vfov), 'f', 0) + "°, " +
                                                                          QString::number(v.width) + " × " + QString::number(v.height) + uiText("Kinetica", " пикс")});
}
// A ruler on the optical axis (pixel (cx, cy) looks along it) out to `length`: ticks on a «good» step 1-2-5, three or four of
// them, each with its words (`said(z, bright)`), bright inside the working range.
template <class Said>
void ruler(SensorGlyphLines& out, const Vector3& lens, const Vector3 axes[3], float s, float length, float farPlane, Said said) {
    segment(out.beam, lens, lens + axes[0] * std::min(length, farPlane));
    segment(out.faint, lens + axes[0] * farPlane, lens + axes[0] * length);
    float tick = 0.1f;
    for (const float m : {0.1f, 0.2f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f}) if (length / m >= 3) tick = m;
    for (float z = tick; z <= length; z += tick) {
        const Vector3 at = lens + axes[0] * z;
        segment(z <= farPlane ? out.beam : out.faint, at - axes[2] * (0.6f * s), at + axes[2] * (0.6f * s));
        out.words.push_back({at, said(z)});
    }
}

// A stereo camera: its mount as a bar between the two lenses (y toward the left one), the basis's axes at its centre,
// and each lens's pyramid. Its depth's working range: from where both lenses see the same point (B / 2 tan(fov/2)) or,
// nearer, where the matcher's search ends (f B / maxDisparity), to where one pixel of disparity moves the depth by 5 %
// (dz = z^2 / (f B): z = 0.05 f B) - the left lens (the depth's eye) green, the right faint. Detailed: the range in words
// and the depth's step for a pixel of disparity on the ruler.
void stereoLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, const SensorVis& v, bool detailed) {
    const float b = float(v.baseline);
    const Lens l = lensOf(v);
    const float nearPlane = std::max(0.5f * b * l.f / (0.5f * l.width), l.f * b / float(ke::StereoSettings{}.maxDisparity));
    const float farPlane = std::max(0.05f * l.f * b, 1.5f * nearPlane);
    const float mw = b / 2 + 0.6f * s, mh = 0.5f * s;
    const Vector3 c[4] = {o + axes[1] * mw + axes[2] * mh, o - axes[1] * mw + axes[2] * mh, o - axes[1] * mw - axes[2] * mh, o + axes[1] * mw - axes[2] * mh};
    for (int k = 0; k < 4; ++k) segment(out.chip, c[k], c[(k + 1) % 4]);
    for (int k = 0; k < 3; ++k) segment(out.axis[k], o, o + axes[k] * (2.5f * s));
    for (const float side : {1.0f, -1.0f}) {
        const Vector3 lens = o + axes[1] * (side * b / 2);
        circle(out.chip, lens, axes[1], axes[2], 0.4f * s, 16);
        Vector3 ray[4];
        pyramid(out, side > 0 ? out.beam : out.faint, lens, axes, v, l, nearPlane, farPlane, detailed && side > 0, ray);
        if (side < 0 || !detailed) continue;
        out.words.push_back({lens + (ray[2] + ray[3]) * (0.5f * nearPlane), uiText("Kinetica", "глубина с ") + metres(nearPlane)});
        out.words.push_back({lens + (ray[2] + ray[3]) * (0.5f * farPlane), uiText("Kinetica", "до ") + metres(farPlane) + uiText("Kinetica", ": 1 пикс = 5 %")});
        ruler(out, lens, axes, s, 2 * farPlane, farPlane, [&](float z) {
            const float step = z * z / (l.f * b); // m of depth per pixel of disparity
            return metres(z) + ": ±" + QLocale().toString(double(step * 100), 'f', step < 0.1f ? 1 : 0) + uiText("Kinetica", " см");
        });
    }
}

// A lens's distortion as Zemax OpticStudio's «Grid Distortion» draws it, on the near plane: a grid of the frame as an ideal
// pinhole would put it (faint) and the same grid where the lens puts it in the picture (bright) - a barrel bows its lines
// out of the corners' way, a pincushion into them; selected, the distortion at the frame's corner in words, (r' - r) / r.
void distortionGrid(SensorGlyphLines& out, const Vector3& lens, const Vector3 axes[3], const SensorVis& v, const Lens& l, float plane, bool detailed) {
    const ke::LensDistortion d{v.distortion};
    if (d.ideal()) return;
    const float x0 = -float(v.cx) / l.f, x1 = (l.width - 1 - float(v.cx)) / l.f, y0 = -float(v.cy) / l.f, y1 = (l.height - 1 - float(v.cy)) / l.f;
    const auto at = [&](float x, float y, bool real) {
        ke::Real xd = x, yd = y;
        if (real) d.distort(x, y, xd, yd);
        return lens + (axes[0] - axes[1] * float(xd) - axes[2] * float(yd)) * plane;
    };
    const auto holds = [&](float x, float y) { return d.holds(std::hypot(x, y)); }; // past a fold the grid stops: no lens folds back
    bool folds = false;
    const int lines = 6, steps = 16;
    for (const bool real : {false, true})
        for (int i = 0; i <= lines; ++i) {
            std::vector<float>& line = real ? out.beam : out.faint;
            const float t = float(i) / lines;
            for (int k = 0; k < steps; ++k) {
                const float a = float(k) / steps, b = float(k + 1) / steps;
                const float x = x0 + (x1 - x0) * t, y = y0 + (y1 - y0) * t;
                const float ya = y0 + (y1 - y0) * a, yb = y0 + (y1 - y0) * b, xa = x0 + (x1 - x0) * a, xb = x0 + (x1 - x0) * b;
                const bool column = !real || (holds(x, ya) && holds(x, yb)), row = !real || (holds(xa, y) && holds(xb, y));
                folds = folds || !column || !row;
                if (column) segment(line, at(x, ya, real), at(x, yb, real));   // a column of the frame
                if (row) segment(line, at(xa, y, real), at(xb, y, real));      // a row
            }
        }
    if (!detailed) return;
    ke::Real xd, yd;
    d.distort(x1, y1, xd, yd);
    const float r = std::hypot(x1, y1), rd = float(std::hypot(double(xd), double(yd)));
    if (folds) return out.words.push_back({at(x1, y1, false), uiText("Kinetica", "модель линзы не держит край кадра")});
    out.words.push_back({at(x1, y1, true), uiText("Kinetica", "дисторсия на краю ") + QLocale().toString(double((rd - r) / r * 100), 'f', 1) + " %"});
}

// A lens as optics draws it, magnified to be seen (its proportions kept, so its angles are the camera's own): the lens a
// biconvex profile across and up with its aperture's ring - the shorter its focus against its picture, the more it bulges;
// the sensor a rectangle `depth` behind it, the picture's size at that focus (w/f, h/f of depth), upside down as a
// picture is; and the chief rays from the sensor's corners through the lens's centre out to the pyramid's near corners -
// the crossing that makes the field of view. A lens that bends (distortion) bends those rays: each leaves the lens toward
// where its corner's pixel really looks. Its focus in words.
void opticsLines(SensorGlyphLines& out, const Vector3& lens, const Vector3 axes[3], const SensorVis& v, const Lens& l, float nearPlane, float depth,
                 const Vector3 ray[4]) {
    const ke::LensDistortion d{v.distortion};
    const float us[4] = {0, l.width - 1, l.width - 1, 0}, vs[4] = {0, 0, l.height - 1, l.height - 1};
    Vector3 chip[4];
    for (int k = 0; k < 4; ++k) {
        const float x = (us[k] - float(v.cx)) / l.f, y = (vs[k] - float(v.cy)) / l.f; // the corner's pixel on the ideal plane
        chip[k] = lens - axes[0] * depth + (axes[1] * x + axes[2] * y) * depth;      // behind the lens: the picture inverted
        ke::Real ux = x, uy = y;
        if (!d.ideal()) d.undistort(x, y, ux, uy); // where that pixel really looks through a bending lens
        const Vector3 look = axes[0] - axes[1] * float(ux) - axes[2] * float(uy);
        segment(out.faint, chip[k], lens); // inside the camera: faint, the view ahead is what matters
        segment(out.chip, lens, lens + look * nearPlane);
        (void)ray;
    }
    for (int k = 0; k < 4; ++k) segment(out.faint, chip[k], chip[(k + 1) % 4]);
    const float half = 0.5f * std::hypot(l.width, l.height) / l.f * depth; // the sensor's half diagonal at this scale
    const float aperture = 0.55f * half, sag = std::min(0.6f * aperture, aperture * aperture / depth * 1.5f); // bulge ~ r^2 / f, shown 3x
    circle(out.chip, lens, axes[1], axes[2], aperture, 32);
    for (const Vector3& across : {axes[1], axes[2]}) // a biconvex profile in each section: two arcs meeting at the rim
        for (const float side : {1.0f, -1.0f})
            for (int k = 0; k < 12; ++k) {
                const auto point = [&](int i) {
                    const float t = -1 + 2 * float(i) / 12;
                    return lens + across * (t * aperture) + axes[0] * (side * sag * (1 - t * t));
                };
                segment(out.chip, point(k), point(k + 1));
            }
    out.words.push_back({lens - axes[0] * depth + axes[2] * (0.6f * half), QString("f = ") + QLocale().toString(double(l.f), 'f', 0) + uiText("Kinetica", " пикс")});
}

// A camera: one lens - its ring, the basis's axes and its pyramid. With no depth its working range is how fine it sees: bright
// out to where one pixel covers 1 cm across (z = 0.01 f), faint beyond. Detailed: what one pixel covers on the ruler.
void cameraLines(SensorGlyphLines& out, const Vector3& o, const Vector3 axes[3], float s, const SensorVis& v, bool detailed) {
    const Lens l = lensOf(v);
    const float farPlane = 0.01f * l.f, nearPlane = 0.2f * farPlane; // the near plane far enough to read the lens's grid on
    circle(out.chip, o, axes[1], axes[2], 0.6f * s, 16);
    for (int k = 0; k < 3; ++k) segment(out.axis[k], o, o + axes[k] * (2.5f * s));
    Vector3 ray[4];
    pyramid(out, out.beam, o, axes, v, l, nearPlane, farPlane, detailed, ray);
    distortionGrid(out, o, axes, v, l, nearPlane, detailed);
    if (!detailed) return;
    opticsLines(out, o, axes, v, l, nearPlane, 1.3f * s, ray); // the inside of a camera's body, not of the scene
    out.words.push_back({o + (ray[2] + ray[3]) * (0.5f * farPlane), uiText("Kinetica", "до ") + metres(farPlane) + uiText("Kinetica", ": 1 пикс = 1 см")});
    ruler(out, o, axes, s, 2 * farPlane, farPlane, [&](float z) {
        return metres(z) + ": " + QLocale().toString(double(z / l.f * 1000), 'f', z / l.f < 0.01f ? 1 : 0) + uiText("Kinetica", " мм/пикс");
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
    else if (v.kind == 7) lidarLines(out, v.position, axes, s, v);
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
