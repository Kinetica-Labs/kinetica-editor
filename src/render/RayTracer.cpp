// The reference render (RayTracer.h).
#include "render/RayTracer.h"

#include "core/Random.h"
#include "math/ElementaryFunctions.h"
#include "render/SurfacePattern.h"
#include "scene/SceneGraph.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <map>
#include <cmath>
#include <thread>

namespace ke {
namespace {

constexpr Real kSkin = 2e-4_r;       // how far a ray starts off the surface it left, m
constexpr Real kLampRadius = 0.08_r; // the body of a lamp a shadow ray aims into, m: soft shadow edges
constexpr Real kSunSpread = 0.012_r; // the sun's share of the sky, as a spread of its direction
constexpr Real kSkyReach = 2.0_r;    // how far an occluder shades a point's sky, m
constexpr Real kSkyShare = 0.35_r;   // how much of the sky's light a point takes
constexpr Real kFireflies = 20.0_r;  // no single ray adds more than this: a lone bright path is noise, not light

// --- colour ----------------------------------------------------------------------------------------------------------------------------------------------------

Real smoothstep(Real from, Real to, Real x) {
    const Real t = clampv((x - from) / (to - from), 0.0_r, 1.0_r);
    return t * t * (3 - 2 * t);
}
Real pow5(Real x) { return x * x * x * x * x; }
Vector3 mix(const Vector3& a, const Vector3& b, Real t) { return a + (b - a) * t; }

Real linearFromSrgb(Real c) { return c <= 0 ? 0.0_r : ke::exp(2.2_r * ke::log(c)); }
Real srgbFromLinear(Real c) { return c <= 0 ? 0.0_r : ke::exp(ke::log(c) / 2.2_r); }
Vector3 linearFromSrgb(const Vector3& c) { return {linearFromSrgb(c.x), linearFromSrgb(c.y), linearFromSrgb(c.z)}; }

// What a mirror sees beyond the scene: the studio of shaders/mesh.frag - a dim sky growing lighter overhead, a dark floor, a big softbox up and to the left, a cool strip
// to the right, a thin back light. `sky` is the same without the lamps, what lights a point from above.
Vector3 sky(const Vector3& d) {
    if (d.y >= 0) return mix(Vector3(0.045_r, 0.05_r, 0.075_r), Vector3(0.20_r, 0.23_r, 0.32_r), smoothstep(0.0_r, 1.0_r, d.y));
    return mix(Vector3(0.05_r, 0.055_r, 0.07_r), Vector3(0.015_r, 0.017_r, 0.025_r), smoothstep(0.0_r, -0.8_r, d.y));
}
Vector3 studio(const Vector3& d) {
    Vector3 c = sky(d);
    c += Vector3(5.0_r, 4.5_r, 3.9_r) * smoothstep(0.90_r, 0.975_r, dot(d, normalize(Vector3(-0.45_r, 0.75_r, 0.5_r))));
    c += Vector3(2.2_r, 2.8_r, 4.0_r) * smoothstep(0.955_r, 0.985_r, dot(d, normalize(Vector3(0.85_r, 0.30_r, -0.45_r))));
    c += Vector3(1.6_r, 1.7_r, 2.0_r) * smoothstep(0.975_r, 0.995_r, dot(d, normalize(Vector3(-0.2_r, 0.35_r, -0.9_r))));
    return c;
}
// Behind the scene on the screen: the window's own gradient (shaders/background.frag), `up` 0 at the bottom of the picture, 1 at the top.
Vector3 backdrop(Real up) { return linearFromSrgb(mix(Vector3(0.06_r, 0.07_r, 0.09_r), Vector3(0.17_r, 0.19_r, 0.23_r), up)); }

// The shader's soft shoulder: below the knee a colour is kept, above it brought under 1 and turned a little towards white.
Vector3 toneMapped(Vector3 c) {
    constexpr Real knee = 0.8_r, whitening = 0.15_r;
    const Real peak = std::max(c.x, std::max(c.y, c.z));
    if (peak < knee) return c;
    const Real room = 1 - knee, folded = 1 - room * room / (peak + room - knee);
    c = c * (folded / peak);
    return mix(c, Vector3(folded), 1 - 1 / (whitening * (peak - folded) + 1));
}

// --- directions ------------------------------------------------------------------------------------------------------------------------------------------------

// A point in the unit ball, normalised (a direction, evenly), from the pixel's own sequence.
Vector3 unitVector(Random& rng) {
    for (int tries = 0; tries < 8; ++tries) {
        const Vector3 v = rng.symmetric3();
        const Real l2 = length2(v);
        if (l2 <= 1 && l2 > 1e-4_r) return v * (1 / std::sqrt(l2));
    }
    return {0.0_r, 1.0_r, 0.0_r};
}
// A direction over the hemisphere of `n`, the more likely the nearer the normal (cosine-weighted).
Vector3 cosineAbove(const Vector3& n, Random& rng) {
    const Real u1 = rng.uniform(), phi = 2 * kPi * rng.uniform(), r = std::sqrt(u1);
    const Vector3 t = normalize(cross(n, std::fabs(n.y) < 0.9_r ? Vector3(0.0_r, 1.0_r, 0.0_r) : Vector3(1.0_r, 0.0_r, 0.0_r)));
    return t * (r * ke::cos(phi)) + cross(n, t) * (r * ke::sin(phi)) + n * std::sqrt(1 - u1);
}
Vector3 reflect(const Vector3& incoming, const Vector3& n) { return incoming - n * (2 * dot(incoming, n)); }

} // namespace

// One pixel's rays: its own random sequence and the recursion of a ray into what it hits.
class RayTracer::Pixel {
public:
    Pixel(const RayTracer& world, int bounces, uint32_t seed) : world_(world), bounces_(bounces), rng_(seed) {}

    // The light a ray brings from `origin` along `direction`; `behind` is what it sees if it leaves the scene.
    Vector3 trace(const Vector3& origin, const Vector3& direction, int depth, const Vector3& behind) {
        Hit hit;
        if (!world_.intersect(origin, direction, kInf, hit)) return behind;
        Vector3 colour = direct(hit, -direction) + ambient(hit) + hit.emission;
        if (hit.gloss > 0 && depth < bounces_) colour += mirror(hit, -direction, depth);
        if (hit.opacity < 1 && ++layers_ < 8) // see-through: the rest of the scene, by what the body lets pass
            colour = colour * hit.opacity + trace(hit.point + direction * kSkin, direction, depth, behind) * (1 - hit.opacity);
        return colour;
    }

    Random& random() { return rng_; }

private:
    // The lamps that reach the point: a shadow ray to a point of each lamp's body, then the shader's own lighting - Lambert and a soft highlight, a lamp fading to
    // nothing at its range, a spotlight's cone with a soft edge.
    Vector3 direct(const Hit& h, const Vector3& view) {
        Vector3 sum(0.0_r);
        for (const Frame::LightInfo& lamp : world_.lights_) {
            Vector3 toLamp;
            Real distance = kInf, reach = 1;
            if (lamp.kind == int(LightKind::Sun)) {
                toLamp = normalize(-normalize(lamp.direction) + unitVector(rng_) * kSunSpread);
            } else {
                const Vector3 aim = lamp.position + unitVector(rng_) * kLampRadius - h.point;
                distance = length(aim), toLamp = aim * (1 / std::max(distance, 1e-5_r));
                const Real x = clampv(distance / std::max(lamp.range, 0.01_r), 0.0_r, 1.0_r), fade = (1 - x * x) * (1 - x * x);
                reach = fade;
                if (lamp.kind == int(LightKind::Spot)) {
                    const Real outer = ke::cos(0.5_r * lamp.coneDeg * kPi / 180), inner = ke::cos(std::max(0.0_r, 0.5_r * lamp.coneDeg - lamp.softnessDeg) * kPi / 180);
                    reach *= smoothstep(outer, std::max(inner, outer + 1e-3_r), dot(-toLamp, normalize(lamp.direction)));
                }
            }
            const Real facing = dot(h.normal, toLamp);
            if (facing <= 0 || reach <= 0) continue;
            if (world_.occluded(h.point + h.normal * kSkin, toLamp, distance - 2 * kSkin)) continue;
            Real highlight = std::max(dot(h.normal, normalize(toLamp + view)), 0.0_r);
            highlight *= highlight, highlight *= highlight, highlight *= highlight, highlight *= highlight, highlight *= highlight; // ^32
            sum += (h.albedo * (facing * 0.8_r) + Vector3(highlight * 0.25_r)) * (linearFromSrgb(lamp.color) * lamp.intensity) * reach;
        }
        return sum;
    }

    // The sky above the point, one ray over its hemisphere: dark in a crease and under a thing, bright in the open.
    Vector3 ambient(const Hit& h) {
        const Vector3 toSky = cosineAbove(h.normal, rng_);
        if (world_.occluded(h.point + h.normal * kSkin, toSky, kSkyReach)) return Vector3(0.0_r);
        return h.albedo * sky(toSky) * kSkyShare;
    }

    // What a polished surface shows: the scene in the mirror direction, by Schlick's Fresnel - a face-on lens reflects a few percent, a rim nearly all - and the
    // rougher it is, the more the direction is fuzzed.
    Vector3 mirror(const Hit& h, const Vector3& view, int depth) {
        const Real f0 = 0.04_r + 0.30_r * (1 - h.gloss), fresnel = f0 + (1 - f0) * pow5(1 - std::max(dot(h.normal, view), 0.0_r));
        const Real rough = (1 - h.gloss) * (1 - h.gloss) * 0.6_r;
        Vector3 d = normalize(reflect(-view, h.normal) + unitVector(rng_) * rough);
        if (dot(d, h.normal) < 0) d = reflect(d, h.normal); // a fuzzed ray that went into the surface is brought back out
        return trace(h.point + h.normal * kSkin, d, depth + 1, studio(d)) * (fresnel * h.gloss);
    }

    const RayTracer& world_;
    int bounces_;
    Random rng_;
    int layers_ = 0;
};

RayTracer::RayTracer(const Frame& frame, const PictureSource& pictures) : lights_(frame.lights) {
    std::map<std::string, std::shared_ptr<const Picture>> read; // each file once, however many bodies and materials name it
    const auto pictureOf = [&](const std::string& file) -> std::shared_ptr<const Picture> {
        if (file.empty() || !pictures) return nullptr;
        const auto known = read.find(file);
        return known != read.end() ? known->second : read[file] = pictures(file);
    };
    for (const Frame::Body& b : frame.bodies) {
        if (b.marker || !b.mesh || b.mesh->triangles.empty()) continue;
        const uint32_t part = uint32_t(parts_.size()), first = uint32_t(world_.positions.size());
        const Vector3 emitted = b.emission.enabled ? linearFromSrgb(b.emission.color) * b.emission.intensity : Vector3{};
        parts_.push_back({b.mesh, b.pos, b.rot, b.color, emitted, b.texture, b.opacity, b.smooth, pictureOf(b.texture.file), {}});
        for (const MeshMaterial& m : b.mesh->materials) parts_.back().materialPictures.push_back(pictureOf(m.picture));
        for (const Vector3& p : b.mesh->positions) world_.positions.push_back(b.pos + b.rot.rotate(p));
        for (size_t t = 0; t < b.mesh->triangles.size(); ++t) {
            const auto& tri = b.mesh->triangles[t];
            world_.triangles.push_back({first + tri[0], first + tri[1], first + tri[2]});
            partOf_.push_back(part), localOf_.push_back(uint32_t(t));
        }
    }
    bvh_.build(world_);
    // A smooth body (a sphere) takes the normal of each vertex: its faces' normals, each by the angle it makes there.
    smoothNormals_.assign(world_.positions.size(), Vector3(0.0_r));
    for (size_t t = 0; t < world_.triangles.size(); ++t) {
        if (!parts_[partOf_[t]].smooth) continue;
        const auto& tri = world_.triangles[t];
        const Vector3& n = bvh_.faceNormal(t);
        for (int k = 0; k < 3; ++k) {
            const Vector3 e1 = normalize(world_.positions[tri[(k + 1) % 3]] - world_.positions[tri[k]]);
            const Vector3 e2 = normalize(world_.positions[tri[(k + 2) % 3]] - world_.positions[tri[k]]);
            smoothNormals_[tri[k]] += n * ke::acos(clampv(dot(e1, e2), -1.0_r, 1.0_r));
        }
    }
}

bool RayTracer::intersect(const Vector3& origin, const Vector3& direction, Real farthest, Hit& hit) const {
    RayHit found;
    if (!bvh_.raycast(origin, direction, farthest, found)) return false;
    const size_t t = size_t(found.triangle);
    const Part& part = parts_[partOf_[t]];
    const auto& tri = world_.triangles[t];
    Vector3 n = bvh_.faceNormal(t);
    if (part.smooth) {
        const Vector3 blended = smoothNormals_[tri[0]] * (1 - found.u - found.v) + smoothNormals_[tri[1]] * found.u + smoothNormals_[tri[2]] * found.v;
        if (length2(blended) > 1e-12_r) n = normalize(blended);
    }
    if (dot(n, direction) > 0) n = -n; // seen from the side it is drawn on
    hit.distance = found.t, hit.point = origin + direction * found.t, hit.normal = n, hit.opacity = part.opacity;
    const TriMesh& mesh = *part.mesh;
    const uint32_t local = localOf_[t];
    const Quaternion toLocal = part.rotation.conjugate();
    const Vector3 base = mesh.coloured() ? mesh.triangleColors[local] : part.colour;
    const Picture* byUv = nullptr; // a picture laid by the mesh's own texture coordinates: a model's material, or a body's picture set to follow them
    if (mesh.textured()) {
        if (mesh.hasMaterials()) byUv = part.materialPictures[mesh.triangleMaterials[local]].get();
        if (!byUv && part.texture.kind == TextureKind::Image && part.texture.uv) byUv = part.picture.get();
    }
    Vector3 shown;
    if (byUv) {
        const auto& uv = mesh.uvs;
        const Real w1 = found.u, w2 = found.v, w0 = 1 - w1 - w2;
        shown = byUv->at(w0 * uv[3 * local][0] + w1 * uv[3 * local + 1][0] + w2 * uv[3 * local + 2][0], w0 * uv[3 * local][1] + w1 * uv[3 * local + 1][1] + w2 * uv[3 * local + 2][1]);
    } else {
        shown = surfaceColour(part.texture, base, toLocal.rotate(hit.point - part.position), toLocal.rotate(n), part.picture.get());
    }
    hit.albedo = linearFromSrgb(shown);
    hit.emission = byUv || (part.texture.kind == TextureKind::Image && part.picture) ? part.emission * hit.albedo : part.emission;
    hit.gloss = mesh.hasMaterials() ? mesh.materials[mesh.triangleMaterials[local]].gloss : 0.0_r;
    return true;
}

bool RayTracer::occluded(const Vector3& origin, const Vector3& direction, Real farthest) const {
    RayHit found;
    return bvh_.raycast(origin, direction, farthest, found);
}

LinearImage RayTracer::render(const TraceCamera& camera, const TraceSettings& settings, const std::function<void(double)>& progress) const {
    LinearImage image{settings.width, settings.height, std::vector<float>(size_t(settings.width) * size_t(settings.height) * 3)};
    const Vector3 forward = normalize(camera.forward), right = normalize(cross(forward, camera.up)), up = cross(right, forward);
    const Real halfHeight = ke::sin(0.5_r * camera.verticalFovDeg * kPi / 180) / ke::cos(0.5_r * camera.verticalFovDeg * kPi / 180);
    const Real halfWidth = halfHeight * Real(settings.width) / Real(settings.height);

    std::atomic<int> nextRow{0}, rowsDone{0};
    const auto work = [&] {
        for (int y = nextRow++; y < settings.height; y = nextRow++) {
            for (int x = 0; x < settings.width; ++x) {
                Pixel pixel(*this, settings.bounces, uint32_t(y * settings.width + x) * 2654435761u + 12345u);
                Vector3 sum(0.0_r);
                for (int s = 0; s < settings.samples; ++s) {
                    const Real px = (Real(x) + pixel.random().uniform()) / Real(settings.width), py = (Real(y) + pixel.random().uniform()) / Real(settings.height);
                    const Vector3 direction = normalize(forward + right * ((2 * px - 1) * halfWidth) + up * ((1 - 2 * py) * halfHeight));
                    const Vector3 c = pixel.trace(camera.eye, direction, 0, backdrop(1 - py));
                    sum += Vector3(clampv(c.x, 0.0_r, kFireflies), clampv(c.y, 0.0_r, kFireflies), clampv(c.z, 0.0_r, kFireflies));
                }
                sum = sum * (1 / Real(settings.samples));
                float* out = &image.rgb[(size_t(y) * size_t(settings.width) + size_t(x)) * 3];
                out[0] = float(sum.x), out[1] = float(sum.y), out[2] = float(sum.z);
            }
            ++rowsDone;
        }
    };
    const int threads = settings.threads > 0 ? settings.threads : int(std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (int k = 0; k < threads; ++k) pool.emplace_back(work);
    while (rowsDone < settings.height) {
        if (progress) progress(double(rowsDone) / double(settings.height));
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    for (std::thread& t : pool) t.join();
    if (progress) progress(1.0);
    return image;
}

std::vector<uint8_t> toSrgb8(const LinearImage& image) {
    std::vector<uint8_t> out(image.rgb.size());
    for (size_t i = 0; i + 2 < image.rgb.size(); i += 3) {
        const Vector3 c = toneMapped(Vector3(Real(image.rgb[i]), Real(image.rgb[i + 1]), Real(image.rgb[i + 2])));
        const Real channels[3] = {c.x, c.y, c.z};
        for (int k = 0; k < 3; ++k) out[i + size_t(k)] = uint8_t(clampv(srgbFromLinear(channels[k]) * 255 + 0.5_r, 0.0_r, 255.0_r));
    }
    return out;
}

} // namespace ke
