// The reference render (src/render/RayTracer.h) on a scene small enough to know the answer: a floor, a sphere, a sun slanting from the left. What must hold: the picture
// is not a thing of the threads (one thread or three give the same floats), a floor in the sphere's shadow is darker than the floor in the open, a polished sphere
// (no lamps: only the studio shines in it) takes the studio's highlights and a matte one does not, and the patterns of the surface are the shader's (a checker alternates by the cell).
#include "Tests.h"

#include "render/RayTracer.h"
#include "render/SurfacePattern.h"
#include "scene/SceneGraph.h"
#include "TestRunner.h"

#include <cmath>
#include <cstdio>

using namespace ke;

namespace {

Frame sunnyScene(Real gloss, bool lit = true) {
    Frame frame;
    auto floor = std::make_shared<TriMesh>(primitives::box(Vector3(5.0_r, 0.05_r, 5.0_r)));
    auto ball = std::make_shared<TriMesh>(primitives::sphere(0.5_r));
    if (gloss > 0) {
        ball->materials.push_back({"polished", Vector3(0.8_r), "", float(gloss)});
        ball->triangleMaterials.assign(ball->triangles.size(), 0);
    }
    Frame::Body ground;
    ground.mesh = floor, ground.pos = Vector3(0.0_r, -0.05_r, 0.0_r), ground.color = Vector3(0.7_r);
    Frame::Body sphere;
    sphere.mesh = ball, sphere.pos = Vector3(0.0_r, 0.5_r, 0.0_r), sphere.color = Vector3(0.8_r, 0.3_r, 0.2_r), sphere.smooth = true;
    frame.bodies = {ground, sphere};
    Frame::LightInfo sun;
    sun.kind = int(LightKind::Sun), sun.direction = normalize(Vector3(1.0_r, -1.0_r, 0.0_r)), sun.intensity = 2.0_r;
    if (lit) frame.lights = {sun};
    return frame;
}

TraceCamera topDown() {
    TraceCamera c;
    c.eye = Vector3(0.0_r, 8.0_r, 0.0_r), c.forward = Vector3(0.0_r, -1.0_r, 0.0_r), c.up = Vector3(0.0_r, 0.0_r, -1.0_r), c.verticalFovDeg = 40;
    return c;
}

float luminanceAt(const LinearImage& image, int x, int y) {
    const float* p = &image.rgb[(size_t(y) * size_t(image.width) + size_t(x)) * 3];
    return p[0] + p[1] + p[2];
}

} // namespace

void testRayTracerShadowsAndThreads() {
    const RayTracer tracer(sunnyScene(0));
    TraceSettings settings;
    settings.width = 48, settings.height = 27, settings.samples = 8, settings.threads = 1;
    const LinearImage one = tracer.render(topDown(), settings);
    settings.threads = 3;
    const LinearImage three = tracer.render(topDown(), settings);
    CHECK(one.rgb == three.rgb, "one thread and three draw the same floats: every pixel has its own random sequence");
    // The sun slants towards +x: the sphere's shadow lies on the floor at about x = +0.5 .. 1.0 m; the floor at z = +1.5 m is in the open.
    const float shadow = luminanceAt(one, 28, 13), open = luminanceAt(one, 24, 20);
    CHECK(shadow < 0.6f * open && open > 0.05f, "the floor in the sphere's shadow (%.3f) is darker than the floor in the open (%.3f)", double(shadow), double(open));
    Frame lit = sunnyScene(0);
    lit.bodies.back().emission = {true, Vector3(1, 0, 0), 2};
    const LinearImage red = RayTracer(lit).render(topDown(), settings);
    const size_t centre = (13 * 48 + 24) * 3;
    CHECK(std::fabs(red.rgb[centre] - one.rgb[centre] - 2) < 1e-5f && red.rgb[centre + 1] == one.rgb[centre + 1] &&
          red.rgb[centre + 2] == one.rgb[centre + 2], "only red gains two units of linear emission");
    const float sphereTop = luminanceAt(one, 24, 13);
    CHECK(sphereTop > 0.01f && sphereTop != open, "the sphere is drawn over the floor");
    const std::vector<uint8_t> bytes = toSrgb8(one);
    CHECK(bytes.size() == one.rgb.size(), "the display transform keeps the size: 3 bytes a pixel");
}

void testRayTracerPolish() {
    TraceSettings settings;
    settings.width = 32, settings.height = 18, settings.samples = 16, settings.threads = 2;
    TraceCamera side;
    side.eye = Vector3(-3.0_r, 1.2_r, 0.5_r), side.forward = normalize(Vector3(3.0_r, -0.7_r, -0.5_r)), side.up = Vector3(0.0_r, 1.0_r, 0.0_r), side.verticalFovDeg = 40;
    const LinearImage matte = RayTracer(sunnyScene(0, false)).render(side, settings), polished = RayTracer(sunnyScene(0.95_r, false)).render(side, settings);
    float brightest[2] = {0, 0};
    for (size_t i = 0; i < matte.rgb.size(); ++i) brightest[0] = std::max(brightest[0], matte.rgb[i]), brightest[1] = std::max(brightest[1], polished.rgb[i]);
    CHECK(brightest[1] > 1.3f * brightest[0], "a polished sphere takes the studio's highlights, a matte one does not: %.2f against %.2f", double(brightest[1]), double(brightest[0]));
}

void testSurfacePatterns() {
    SurfaceTexture checker;
    checker.kind = TextureKind::Checker, checker.repeats = 1;
    const Vector3 up(0.0_r, 1.0_r, 0.0_r), white(1.0_r);
    const Vector3 a = surfaceColour(checker, white, Vector3(0.1_r, 0.0_r, 0.1_r), up), b = surfaceColour(checker, white, Vector3(0.6_r, 0.0_r, 0.1_r), up);
    CHECK(std::fabs(double(a.x - b.x)) > 0.5, "a checker alternates by the cell (half a unit): %.2f then %.2f", double(a.x), double(b.x));
    SurfaceTexture stone;
    stone.kind = TextureKind::Stone, stone.repeats = 4;
    const Vector3 s1 = surfaceColour(stone, white, Vector3(0.3_r, 0.0_r, 0.2_r), up), s2 = surfaceColour(stone, white, Vector3(0.3_r, 0.0_r, 0.2_r), up);
    CHECK(s1.x == s2.x && s1.x > 0.04_r && s1.x <= 1.0_r, "the granite is the same at the same point and within 0.05..1: %.3f", double(s1.x));
    SurfaceTexture none;
    CHECK(surfaceColour(none, Vector3(0.2_r, 0.4_r, 0.6_r), Vector3(1.0_r), up).y == 0.4_r, "no texture: the body's own colour");
}
