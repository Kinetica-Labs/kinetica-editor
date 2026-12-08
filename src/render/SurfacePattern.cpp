// The procedural surface patterns (SurfacePattern.h): the same hashes and the same noise as shaders/mesh.frag.
#include "render/SurfacePattern.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ke {
namespace {

struct Cell {
    int x, y;
};

// A cell's hash, the shader's: the same bits on any machine, since it is all integers.
uint32_t hash(Cell c, uint32_t salt = 0x9e3779b9u) {
    uint32_t h = uint32_t(c.x) * 73856093u ^ uint32_t(c.y) * 19349663u ^ salt;
    h ^= h >> 16u, h *= 0x7feb352du, h ^= h >> 15u, h *= 0x846ca68bu, h ^= h >> 16u;
    return h;
}
Real unit(uint32_t h) { return Real(h >> 8u) / 16777216.0_r; } // [0, 1)
Real cellValue(Cell c) { return unit(hash(c)); }
Cell cellOf(Real u, Real v) { return {int(std::floor(u)), int(std::floor(v))}; }

Real mix(Real a, Real b, Real t) { return a + (b - a) * t; }
Vector3 mix(const Vector3& a, const Vector3& b, Real t) { return a + (b - a) * t; }
Real clamp01(Real x) { return std::clamp(x, 0.0_r, 1.0_r); }

Real checker(Real u, Real v) {
    const Cell c = cellOf(u * 2, v * 2);
    return mix(0.08_r, 0.95_r, Real((c.x + c.y) & 1));
}

// Each cell a grey of its own, no period.
Real speckle(Real u, Real v) { return 0.08_r + 0.87_r * cellValue(cellOf(u * 2, v * 2)); }

Real valueNoise(Real u, Real v) {
    const Real fu = std::floor(u), fv = std::floor(v), du = u - fu, dv = v - fv;
    const Real su = du * du * (3 - 2 * du), sv = dv * dv * (3 - 2 * dv);
    const Cell c{int(fu), int(fv)};
    return mix(mix(cellValue(c), cellValue({c.x + 1, c.y}), su), mix(cellValue({c.x, c.y + 1}), cellValue({c.x + 1, c.y + 1}), su), sv);
}

// A granite: four octaves of value noise and round grains, dark and light, at an eighth of a cell.
Real stone(Real u, Real v) {
    const Real su = u * 2, sv = v * 2;
    const Real noise = 0.5_r * valueNoise(su, sv) + 0.25_r * valueNoise(2 * su + 17.3_r, 2 * sv + 5.1_r) +
                       0.125_r * valueNoise(4 * su + 3.7_r, 4 * sv + 29.9_r) + 0.0625_r * valueNoise(8 * su + 41.2_r, 8 * sv + 13.4_r);
    const Real fu = 8 * su, fv = 8 * sv, iu = std::floor(fu), iv = std::floor(fv);
    const Cell c8{int(iu), int(iv)};
    const Real g = cellValue({c8.x + 1013, c8.y + 7919});
    Real fleck = 0;
    if (g > 0.70_r) {
        const Real du = fu - iu - (0.3_r + 0.4_r * cellValue({c8.x + 2027, c8.y + 113}));
        const Real dv = fv - iv - (0.3_r + 0.4_r * cellValue({c8.x + 331, c8.y + 4093}));
        fleck = clamp01((0.09_r - (du * du + dv * dv)) / 0.03_r) * (g > 0.85_r ? -0.30_r : 0.18_r);
    }
    return std::clamp(0.66_r + 0.9_r * (noise - 0.47_r) + fleck, 0.05_r, 1.0_r);
}

Real pattern(TextureKind kind, Real u, Real v) {
    switch (kind) {
        case TextureKind::Checker: return checker(u, v);
        case TextureKind::Speckle: return speckle(u, v);
        case TextureKind::Stone: return stone(u, v);
        default: return 1;
    }
}

Real pow8(Real x) {
    x *= x, x *= x, x *= x;
    return x;
}

} // namespace

Vector3 Picture::at(Real u, Real v) const {
    if (width <= 0 || height <= 0) return Vector3(0.0_r);
    const Real x = (u - std::floor(u)) * Real(width) - 0.5_r, y = ((1 - v) - std::floor(1 - v)) * Real(height) - 0.5_r;
    const int x0 = int(std::floor(x)), y0 = int(std::floor(y));
    const Real fx = x - Real(x0), fy = y - Real(y0);
    const auto texel = [&](int px, int py) {
        const uint8_t* p = &rgb[(size_t((py % height + height) % height) * size_t(width) + size_t((px % width + width) % width)) * 3];
        return Vector3(p[0], p[1], p[2]) * (1.0_r / 255.0_r);
    };
    return mix(mix(texel(x0, y0), texel(x0 + 1, y0), fx), mix(texel(x0, y0 + 1), texel(x0 + 1, y0 + 1), fx), fy);
}

Vector3 surfaceColour(const SurfaceTexture& texture, const Vector3& base, const Vector3& local, const Vector3& localNormal, const Picture* picture) {
    const bool image = texture.kind == TextureKind::Image;
    if (texture.kind == TextureKind::None || (image && !picture)) return base;
    const Vector3 frameNormal = texture.frame * localNormal;
    Vector3 weight(pow8(std::fabs(frameNormal.x)), pow8(std::fabs(frameNormal.y)), pow8(std::fabs(frameNormal.z)));
    weight = weight * (1.0_r / std::max(weight.x + weight.y + weight.z, 1e-8_r));
    const Vector3 p = (texture.frame * local + texture.offset) * texture.repeats;
    if (image) // a picture is read along the three axes and blended, offset half a repeat as the shader does
        return picture->at(p.z + 0.5_r, p.y + 0.5_r) * weight.x + picture->at(p.x + 0.5_r, p.z + 0.5_r) * weight.y + picture->at(p.x + 0.5_r, p.y + 0.5_r) * weight.z;
    Real grey = 0;
    if (weight.x > 0.004_r) grey += weight.x * pattern(texture.kind, p.z, p.y);
    if (weight.y > 0.004_r) grey += weight.y * pattern(texture.kind, p.x, p.z);
    if (weight.z > 0.004_r) grey += weight.z * pattern(texture.kind, p.x, p.y);
    return texture.kind == TextureKind::Checker ? Vector3(grey) : base * grey;
}

} // namespace ke
