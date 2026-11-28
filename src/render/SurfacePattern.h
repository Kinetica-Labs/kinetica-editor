#pragma once
// The procedural surfaces of a body - checker, speckle, stone - as the mesh shader draws them (shaders/mesh.frag), written again for the reference render, so that
// a traced frame shows the same floor and the same board as the window does. A picture (TextureKind::Image) is not read here: the body's own colour stands in for it.
#include "core/SurfaceTexture.h"
#include "math/Vector3.h"

#include <cstdint>
#include <vector>

namespace ke {

// A picture read into memory (the core decodes nothing: the window reads the file and hands the pixels over): 8-bit sRGB, three bytes a pixel, the rows from the top.
struct Picture {
    int width = 0, height = 0;
    std::vector<uint8_t> rgb;
    // The colour (sRGB, 0..1) at (u, v), v up as an OBJ's vt has it; bilinear, and the picture repeats outside 0..1.
    Vector3 at(Real u, Real v) const;
};

// The surface's colour (sRGB, 0..1) at `local`, a point in the body's own frame, where its surface turns towards `localNormal` (the same frame): the body's colour
// `base` - times the pattern, or the pattern's grey alone for a checker, or the `picture` when the texture is one. The pattern is laid along the three axes of the
// texture's frame and the three blended by how squarely the surface faces each (triplanar), as in the shader.
Vector3 surfaceColour(const SurfaceTexture& texture, const Vector3& base, const Vector3& local, const Vector3& localNormal, const Picture* picture = nullptr);

} // namespace ke
