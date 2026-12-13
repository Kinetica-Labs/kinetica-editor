#pragma once
// Rendering-only material coordinates. They follow the object and are inherited by fragments;
// contact, mass, friction and all physics equations remain independent of this descriptor.
#include "math/Matrix3x3.h"
#include <cstring>
#include <string>

namespace ke {
// A self-lit surface. Its sRGB tint and optional image are converted to linear light before scaling.
// No falloff or illumination of neighbours: a scene light does that independently.
struct SurfaceEmission {
    bool enabled = false;
    Vector3 color{1.0_r};
    Real intensity = 1;
};

// Checker: two grey squares; Image: a picture's file; Speckle: cells of the body's colour times a random grey (a hash
// of the cell, no period) - the texture a stereo camera can match anywhere, as the speckle painted on parts for stereo
// and image correlation; Stone: the colour times a granite - value noise in four octaves, from a base cell down to an
// eighth of it, and round dark and light grains of the finest size - a floor that looks like one and that stereo matches.
enum class TextureKind { None, Checker, Image, Speckle, Stone };
struct SurfaceTexture {
    TextureKind kind = TextureKind::None;
    std::string file;
    Real repeats = 8; // pattern periods per metre in the original object's local frame
    std::string heightFile; // empty: use the colour texture's brightness
    Real bumpHeight = 0; // apparent height range in metres; shading only, never displacement
    std::string normalFile; // a normal map - a picture of the surface's own normals, green up (OpenGL's way); shading only. Empty: none
    bool uv = false;        // Image: the picture is laid by the mesh's own texture coordinates (an OBJ's vt), not by the world; a mesh with none keeps the world's way
    Matrix3x3 frame;
    Vector3 offset;
};
// The same in every word: a run of bodies of one surface is one state of the renderer, set once.
inline bool operator==(const SurfaceTexture& a, const SurfaceTexture& b) {
    return a.kind == b.kind && a.repeats == b.repeats && a.bumpHeight == b.bumpHeight && a.file == b.file && a.heightFile == b.heightFile && a.normalFile == b.normalFile && a.uv == b.uv &&
           std::memcmp(&a.frame, &b.frame, sizeof a.frame) == 0 && std::memcmp(&a.offset, &b.offset, sizeof a.offset) == 0;
}
} // namespace ke
