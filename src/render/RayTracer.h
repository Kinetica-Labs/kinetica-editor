#pragma once
// The reference frame («Точно»): the scene of a Frame drawn by tracing rays, the way a still is rendered where a window frame has to be fast. Every triangle of every
// body goes into one BVH; a ray from the eye meets the nearest surface, and what that surface shows is the sum of three things - the lights that reach it (a shadow
// ray to each, to a point of the lamp's small body, so the edge of a shadow is soft), the sky above it (one ray over its hemisphere, so creases and contacts are dark),
// and, if it is polished (an MTL's Ns), what lies in the mirror direction (Fresnel's share by Schlick's rule, the direction fuzzed by how rough it is). A see-through body
// lets the rest of the scene through by its opacity. Each pixel averages `samples` rays through slightly different points of it - that is the anti-aliasing and, with
// the soft lamps and the fuzz, what the noise averages out of. Nothing here knows Qt or the window; the same frame and the same settings give the same picture on any
// machine and any number of threads (each pixel has its own random sequence).
#include "math/Math.h"
#include "render/SurfacePattern.h"
#include "sim/Frame.h"
#include "spatial/BVH.h"

#include <functional>
#include <memory>
#include <vector>

namespace ke {

struct TraceCamera {
    Vector3 eye{0.0_r}, forward{1.0_r, 0.0_r, 0.0_r}, up{0.0_r, 1.0_r, 0.0_r};
    Real verticalFovDeg = 40;
};

struct TraceSettings {
    int width = 1280, height = 720;
    int samples = 16;  // rays a pixel
    int bounces = 3;   // how many mirrors a ray may be thrown on
    int threads = 0;   // 0: as many as the machine has
};

// Linear light, three floats a pixel, the rows from the top.
struct LinearImage {
    int width = 0, height = 0;
    std::vector<float> rgb;
};

class RayTracer {
public:
    // Where a picture's pixels come from, by the file's path (null: no such file, the body keeps its colour). The core reads no files: the window does.
    using PictureSource = std::function<std::shared_ptr<const Picture>(const std::string& file)>;

    // What it needs of the frame is copied: the frame may go.
    explicit RayTracer(const Frame& frame, const PictureSource& pictures = {});

    // `progress` is called now and then from the calling thread with the share done, 0..1.
    LinearImage render(const TraceCamera& camera, const TraceSettings& settings, const std::function<void(double)>& progress = {}) const;

    size_t triangles() const { return partOf_.size(); }

private:
    struct Part { // a body as the tracer keeps it
        std::shared_ptr<const TriMesh> mesh;
        Vector3 position{0.0_r};
        Quaternion rotation;
        Vector3 colour{0.8_r}; // sRGB
        Vector3 emission{0.0_r}; // linear
        SurfaceTexture texture;
        Real opacity = 1;
        bool smooth = false;
        std::shared_ptr<const Picture> picture;                        // the body's own texture file
        std::vector<std::shared_ptr<const Picture>> materialPictures; // a model's materials' map_Kd, by material
    };
    struct Hit {
        Vector3 point{0.0_r}, normal{0.0_r};
        Vector3 albedo{0.0_r}, emission{0.0_r}; // linear
        Real distance = 0, gloss = 0, opacity = 1;
    };
    class Pixel; // one pixel's rays: its random sequence and the recursion

    bool intersect(const Vector3& origin, const Vector3& direction, Real farthest, Hit& hit) const;
    bool occluded(const Vector3& origin, const Vector3& direction, Real farthest) const;

    std::vector<Part> parts_;
    TriMesh world_;                     // every body's triangles at their poses, one mesh
    MeshBVH bvh_;
    std::vector<uint32_t> partOf_, localOf_; // for a triangle of world_: its body, and its number in the body's own mesh
    std::vector<Vector3> smoothNormals_;     // per vertex of world_, for the bodies drawn smooth (zero elsewhere)
    std::vector<Frame::LightInfo> lights_;
};

// What a display shows of linear light: the shader's own soft shoulder for highlights, then the sRGB curve, 8 bits, RGB, rows from the top.
std::vector<uint8_t> toSrgb8(const LinearImage& image);

} // namespace ke
