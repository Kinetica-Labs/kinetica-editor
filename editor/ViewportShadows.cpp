// The shadows of the scene's lights (see Viewport.h). Every light with "Отбрасывает тени" ticked -
// up to kMaxShadowLights of them a frame - first draws what it sees into a shadow map:
//   - a sun: the depth of every body seen from far along its rays, through an orthographic box that
//     holds the whole world (Williams 1978, "Casting curved shadows on curved surfaces");
//   - a spotlight: the same from where it stands, through a lens as wide as its cone and soft edge;
//   - a lamp: it shines every way, so it keeps, on the six faces of a cube around it, the distance to
//     the nearest surface in every direction (omnidirectional shadow maps; Gerasimov, "GPU Gems",
//     ch. 12, 2004).
// The mesh shader then asks the map whether a point is the nearest thing the light sees (Shaders.h:
// litByMap, litByCube) and softens the edge with a few neighbouring samples (percentage-closer
// filtering; Reeves, Salesin & Cook 1987).
//
// Why a budget: a sun or a spotlight redraws every body once more, a lamp six times more, every
// frame. So lamps and spotlights start without shadows, and past
// kMaxShadowLights the suns keep theirs first, then the lamps and spotlights that look brightest from
// the eye; the others are named in the status bar (the shadowsLeftOut signal).
// What casts: every opaque body of the frame, from its mesh.
#include "Viewport.h"

#include <QVector2D>

#include <algorithm>
#include <cmath>

using namespace ke;
using LightInfo = Frame::LightInfo;

namespace {

const int kDepthMapSize = 4096; // a sun's or a spotlight's map on a card: 4096 x 4096 depths, 64 MB of video memory
const int kSoftwareMapSize = 2048; // on the processor: 16 MB, and a fourth of the work
const int kCubeFaceSize = 512;  // a lamp's cube: 6 faces of 512 x 512 distances, 6 MB
// Texture units no other pass uses: 5 .. 8 the depth maps, 9 .. 12 the cubes. Every sampler keeps a unit
// of its own even while unused - OpenGL refuses to draw when a 2D and a cube sampler share one.
const int kFirstMapUnit = 5;
const int kFirstCubeUnit = kFirstMapUnit + Viewport::kMaxShadowLights;

QVector3D qv(const Vector3& v) { return QVector3D(v.x, v.y, v.z); }

// How much a light's shadow matters, to choose among too many: a sun lights everything (always
// first); a lamp or a spotlight by how bright it looks from the eye - its intensity over its distance.
float shadowPriority(const LightInfo& l, const QVector3D& eye) {
    if (l.kind == int(LightKind::Sun)) return 1e9f + l.intensity;
    return l.intensity / (1.0f + (qv(l.position) - eye).length());
}

// The depth-test state of a shadow pass: every caster writes its depth, nothing is blended.
void depthPassState(QOpenGLExtraFunctions& gl) {
    gl.glEnable(GL_DEPTH_TEST);
    gl.glDepthMask(GL_TRUE);
    gl.glDepthFunc(GL_LESS);
    gl.glDisable(GL_BLEND);
}

} // namespace

int Viewport::depthMapSize() const {
    const bool software = renderer_.contains(QLatin1String("llvmpipe"), Qt::CaseInsensitive) || renderer_.contains(QLatin1String("softpipe"), Qt::CaseInsensitive);
    return software ? kSoftwareMapSize : kDepthMapSize;
}

// ---------------------------------------------------------------------------
// Choosing, then drawing
// ---------------------------------------------------------------------------
// The lights that cast a shadow this frame (indices into the snapshot's lights), best first; `without`
// gets the ticked ones over the budget. Only the first eight lights are lit at all (the shader's
// arrays), so only they are candidates.
std::vector<int> Viewport::pickShadowLights(std::vector<int>& without) const {
    const QVector3D eye = camera_.eye();
    std::vector<int> wanted;
    const int lit = std::min(8, int(snap_->lights.size()));
    for (int k = 0; k < lit; ++k)
        if (snap_->lights[size_t(k)].shadows) wanted.push_back(k);
    std::stable_sort(wanted.begin(), wanted.end(), [&](int a, int b) {
        return shadowPriority(snap_->lights[size_t(a)], eye) > shadowPriority(snap_->lights[size_t(b)], eye);
    });
    const size_t kept = std::min(wanted.size(), size_t(kMaxShadowLights));
    without.assign(wanted.begin() + std::ptrdiff_t(kept), wanted.end());
    wanted.resize(kept);
    return wanted;
}

// One frame's shadows, before the picture:
//   1. choose the lights (the budget above);
//   2. draw each one's map into its slot - a lamp's cube, a sun's or a spotlight's depth map;
//   3. tell the window when the lights left without a shadow changed (it names them in the status bar).
void Viewport::renderShadows() {
    std::vector<int> without;
    std::vector<int> chosen = pickShadowLights(without);
    // In the order of the lights, not of their brightness: a slot keeps its kind (map or cube) while
    // the camera moves, and the mesh shader is not rebuilt every time two of them trade places.
    std::sort(chosen.begin(), chosen.end());
    sunShadowDrawn_ = false;
    for (int s = 0; s < kMaxShadowLights; ++s) {
        ShadowMap& m = shadowMaps_[s];
        m.light = -1;
        if (s >= int(chosen.size())) continue;
        const LightInfo& light = snap_->lights[size_t(chosen[size_t(s)])];
        const bool drawn = light.kind == int(LightKind::Point) ? renderDistanceCube(s, light) : renderDepthMap(s, light);
        if (!drawn) continue;
        m.light = chosen[size_t(s)];
        sunShadowDrawn_ = sunShadowDrawn_ || light.kind == int(LightKind::Sun);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    if (without != shadowLess_) {
        shadowLess_ = without;
        emit shadowsLeftOut(shadowLess_);
    }
}

// A sun's or a spotlight's depth map into slot `slot`:
//   1. the light's eye - a sun from far along its rays, looking at the world box's centre through an
//      orthographic box that holds the whole world; a spotlight from where it stands, through a lens
//      as wide as its cone plus its soft edge, as far as its light reaches;
//   2. every caster's depth, each face pushed back a little by its slope (glPolygonOffset), so that a
//      lit face does not shadow itself ("shadow acne").
bool Viewport::renderDepthMap(int slot, const LightInfo& light) {
    ShadowMap& m = shadowMaps_[slot];
    const bool sun = light.kind == int(LightKind::Sun);
    const AABB& world = snap_->domain;
    if ((sun && !world.valid()) || !ensureDepthMap(slot)) return false;
    const QVector3D dir = qv(light.direction).normalized();
    const QVector3D up = std::fabs(dir.y()) > 0.99f ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0);
    QMatrix4x4 view, proj;
    // What casts a shadow: the box of the bodies that matter (a floor or a wall casts nothing that matters), the world's when there are none.
    AABB casters;
    for (const Frame::Body& b : snap_->bodies) {
        if (!b.mesh || b.opacity < 1 || b.cameraGhost) continue;
        const GpuMesh& g = gpuMesh(b.mesh, b.smooth);
        if (g.slab) continue;
        const Vector3 reach(g.radius, g.radius, g.radius);
        casters.expand(AABB(b.pos - reach, b.pos + reach));
    }
    const AABB box = casters.valid() ? casters : world;
    if (sun) {
        // The map is laid over what casts, not over the whole world: a floor four metres wide made every texel three millimetres, and the
        // shadows of a chess piece or a robot's link went in steps. The box of the casters seen from the sun gives the square the map covers;
        // the depth range takes the world too, for a shadow falls a long way on a low sun. The square grows in steps and its centre sits on
        // the texel grid, so that a moving arm does not make the edges swim.
        const QVector3D centre = qv(box.center());
        const float back = length(world.extent()) + length(box.center() - world.center()) + 1.0f;
        view.lookAt(centre - dir * back, centre, up);
        float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
        const auto take = [&](const AABB& a) {
            for (int c = 0; c < 8; ++c) {
                const QVector3D q = view.map(QVector3D(c & 1 ? float(a.hi.x) : float(a.lo.x), c & 2 ? float(a.hi.y) : float(a.lo.y), c & 4 ? float(a.hi.z) : float(a.lo.z)));
                for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], q[k]), hi[k] = std::max(hi[k], q[k]);
            }
        };
        take(box);
        const float half = std::ceil(0.5f * std::max(hi[0] - lo[0], hi[1] - lo[1]) / 0.05f + 0.5f) * 0.05f;
        const float texel = 2.0f * half / float(depthMapSize());
        const float cx = std::round(0.5f * (lo[0] + hi[0]) / texel) * texel, cy = std::round(0.5f * (lo[1] + hi[1]) / texel) * texel;
        if (casters.valid()) take(world); // the depth only; the sides stay the casters'
        const float zNear = std::max(0.01f, -hi[2] - 0.2f), zFar = -lo[2] + 0.2f;
        proj.ortho(cx - half, cx + half, cy - half, cy + half, zNear, zFar);
        m.texelWorld = 2.0f * half / float(depthMapSize());
        m.nearClip = m.farClip = 0.0f; // a sun's depth is linear already
    } else {
        const QVector3D at = qv(light.position);
        m.nearClip = 0.05f;
        m.farClip = std::max(light.range, 0.2f);
        QVector3D axis = dir;
        float fov = std::min(light.coneDeg + light.softnessDeg, 170.0f);
        // The same for a spotlight: its cone and its eight metres of reach made a texel a millimetre or two, and a shadow edge under a camera on its
        // stand went in steps. A ray from the light that meets a caster meets the sphere round the casters first, so a view of that sphere alone
        // holds every shadow there is; the sphere is rounded up and its centre onto a grid, so that a moving arm does not make the edges swim.
        if (casters.valid()) {
            const QVector3D c = qv(box.center());
            const QVector3D snapped(std::round(c.x() / 0.05f) * 0.05f, std::round(c.y() / 0.05f) * 0.05f, std::round(c.z() / 0.05f) * 0.05f);
            const float radius = std::ceil(0.5f * length(box.extent()) / 0.1f) * 0.1f + 0.05f;
            const float away = (snapped - at).length();
            if (away > 1.3f * radius) {
                const float fitted = 2.0f * std::asin(radius / away) * 57.29578f + 2.0f;
                if (fitted < fov) {
                    axis = (snapped - at) / away;
                    fov = fitted;
                    m.nearClip = std::max(0.05f, away - radius - 0.2f);
                    m.farClip = std::min(m.farClip, (qv(world.center()) - at).length() + 0.5f * length(world.extent()) + 0.2f);
                }
            }
        }
        const QVector3D spotUp = std::fabs(axis.y()) > 0.99f ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0);
        view.lookAt(at, at + axis, spotUp);
        proj.perspective(fov, 1.0f, m.nearClip, m.farClip);
        m.texelWorld = 2.0f * std::tan(0.5f * fov * 0.017453292f) / float(depthMapSize());
    }
    m.cube = false;
    m.viewProj = proj * view;
    glBindFramebuffer(GL_FRAMEBUFFER, m.fbo);
    glViewport(0, 0, depthMapSize(), depthMapSize());
    depthPassState(*this);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(2.0f, 4.0f);
    shadowProg_.bind();
    shadowProg_.setUniformValue("uLightVP", m.viewProj);
    drawShadowCasters(shadowProg_);
    glDisable(GL_POLYGON_OFFSET_FILL);
    return true;
}

// A lamp's cube of distances into slot `slot`: six square views from the lamp, 90 degrees wide, one
// along each axis, turned as OpenGL lays out the faces of a cube map (the +x face with its up at -y,
// and so on); every pixel keeps the distance to the nearest caster in its direction, over the lamp's
// reach (1.0: nothing there).
bool Viewport::renderDistanceCube(int slot, const LightInfo& light) {
    static const QVector3D kFaceDir[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    static const QVector3D kFaceUp[6] = {{0, -1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0, -1, 0}, {0, -1, 0}};
    ShadowMap& m = shadowMaps_[slot];
    if (!ensureDistanceCube(slot)) return false;
    m.cube = true;
    m.lampAt = light.position;
    m.farClip = std::max(light.range, 0.2f);
    const QVector3D at = qv(light.position);
    QMatrix4x4 proj;
    proj.perspective(90.0f, 1.0f, 0.02f, m.farClip);
    distanceProg_.bind();
    distanceProg_.setUniformValue("uLamp", at);
    distanceProg_.setUniformValue("uFar", m.farClip);
    glBindFramebuffer(GL_FRAMEBUFFER, m.cubeFbo);
    glViewport(0, 0, kCubeFaceSize, kCubeFaceSize);
    depthPassState(*this);
    glClearColor(1.0f, 1.0f, 1.0f, 1.0f);
    for (int face = 0; face < 6; ++face) {
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_X + face), m.cubeTex, 0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        QMatrix4x4 view;
        view.lookAt(at, at + kFaceDir[face], kFaceUp[face]);
        distanceProg_.setUniformValue("uLightVP", proj * view);
        drawShadowCasters(distanceProg_);
    }
    return true;
}

// Everything that casts a shadow, drawn with `program` (it needs uModel; the light's matrix is set):
// every opaque body from its mesh (see-through ones, an IK goal's mark, cast none).
void Viewport::drawShadowCasters(QOpenGLShaderProgram& program) {
    const int uModel = program.uniformLocation("uModel");
    const GpuMesh* bound = nullptr; // a run of bodies of one mesh binds it once (drawBodies)
    for (const Frame::Body& b : snap_->bodies) {
        if (!b.mesh || b.opacity < 1 || b.cameraGhost) continue;
        const GpuMesh& g = gpuMesh(b.mesh, b.smooth);
        program.setUniformValue(uModel, modelMatrix(b));
        if (&g != bound) g.vao->bind(), bound = &g;
        glDrawArrays(GL_TRIANGLES, 0, g.count);
    }
    if (bound) bound->vao->release();
}

// ---------------------------------------------------------------------------
// The maps in the mesh shader
// ---------------------------------------------------------------------------
// Each slot's maps on units of their own, and what the shader needs to read them: the matrix from
// view space into the depth map's [0, 1] cube (`toTexture` maps clip space [-1, 1] there), a
// spotlight's lens (its depth made linear again), a lamp's position and reach.
void Viewport::bindShadowMaps(const QMatrix4x4& view) {
    static const char* mapNames[kMaxShadowLights] = {"uShadowMap0", "uShadowMap1", "uShadowMap2", "uShadowMap3"};
    static const char* cubeNames[kMaxShadowLights] = {"uShadowCube0", "uShadowCube1", "uShadowCube2", "uShadowCube3"};
    QMatrix4x4 toTexture;
    toTexture.translate(0.5f, 0.5f, 0.5f);
    toTexture.scale(0.5f);
    const QMatrix4x4 viewToWorld = view.inverted();
    QMatrix4x4 fromView[kMaxShadowLights];
    QVector2D lens[kMaxShadowLights];
    QVector3D lamp[kMaxShadowLights];
    float texel[kMaxShadowLights], reach[kMaxShadowLights], world[kMaxShadowLights];
    for (int s = 0; s < kMaxShadowLights; ++s) {
        const ShadowMap& m = shadowMaps_[s];
        const bool used = m.light >= 0;
        meshProg_.setUniformValue(mapNames[s], kFirstMapUnit + s);
        meshProg_.setUniformValue(cubeNames[s], kFirstCubeUnit + s);
        glActiveTexture(GLenum(GL_TEXTURE0 + kFirstMapUnit + s));
        glBindTexture(GL_TEXTURE_2D, used && !m.cube ? m.depth : 0);
        glActiveTexture(GLenum(GL_TEXTURE0 + kFirstCubeUnit + s));
        glBindTexture(GL_TEXTURE_CUBE_MAP, used && m.cube ? m.cubeTex : 0);
        fromView[s] = toTexture * m.viewProj * viewToWorld;
        lens[s] = m.cube ? QVector2D(0, 0) : QVector2D(m.nearClip, m.farClip);
        lamp[s] = qv(m.lampAt);
        texel[s] = 1.0f / float(depthMapSize());
        world[s] = m.texelWorld;
        reach[s] = std::max(m.farClip, 1e-3f);
    }
    glActiveTexture(GL_TEXTURE0);
    meshProg_.setUniformValueArray("uShadowFromView", fromView, kMaxShadowLights);
    meshProg_.setUniformValueArray("uShadowLens", lens, kMaxShadowLights);
    meshProg_.setUniformValueArray("uShadowLamp", lamp, kMaxShadowLights);
    meshProg_.setUniformValueArray("uShadowTexel", texel, kMaxShadowLights, 1);
    meshProg_.setUniformValueArray("uShadowWorld", world, kMaxShadowLights, 1);
    meshProg_.setUniformValueArray("uShadowFar", reach, kMaxShadowLights, 1);
    meshProg_.setUniformValue("uViewToWorld", viewToWorld);
}

// ---------------------------------------------------------------------------
// The GPU targets, made once per slot when first needed
// ---------------------------------------------------------------------------
// A depth texture and a framebuffer that writes only depth into it.
bool Viewport::ensureDepthMap(int slot) {
    ShadowMap& m = shadowMaps_[slot];
    if (m.fbo) return true;
    glGenTextures(1, &m.depth);
    glBindTexture(GL_TEXTURE_2D, m.depth);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, depthMapSize(), depthMapSize(), 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    glGenFramebuffers(1, &m.fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m.fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, m.depth, 0);
    const GLenum none = GL_NONE;
    glDrawBuffers(1, &none);
    glReadBuffer(GL_NONE);
    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    if (!ok) qWarning("A shadow map framebuffer is incomplete: that light casts no shadow");
    return ok;
}

// A cube of single-float distances and a framebuffer that draws into one face at a time, with its own
// depth buffer so that each face keeps the nearest surface.
bool Viewport::ensureDistanceCube(int slot) {
    ShadowMap& m = shadowMaps_[slot];
    if (m.cubeFbo) return true;
    glGenTextures(1, &m.cubeTex);
    glBindTexture(GL_TEXTURE_CUBE_MAP, m.cubeTex);
    for (int face = 0; face < 6; ++face)
        glTexImage2D(GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_X + face), 0, GL_R32F, kCubeFaceSize, kCubeFaceSize, 0, GL_RED, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    for (GLenum wrap : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T, GL_TEXTURE_WRAP_R}) glTexParameteri(GL_TEXTURE_CUBE_MAP, wrap, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
    glGenRenderbuffers(1, &m.cubeDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, m.cubeDepth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kCubeFaceSize, kCubeFaceSize);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glGenFramebuffers(1, &m.cubeFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m.cubeFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X, m.cubeTex, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, m.cubeDepth);
    const GLenum colour = GL_COLOR_ATTACHMENT0;
    glDrawBuffers(1, &colour);
    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    if (!ok) qWarning("A lamp's shadow cube framebuffer is incomplete: that lamp casts no shadow");
    return ok;
}

// Every slot's GPU objects, freed (the context must be current: the destructor makes it so).
void Viewport::releaseShadowMaps() {
    for (ShadowMap& m : shadowMaps_) {
        if (m.depth) glDeleteTextures(1, &m.depth);
        if (m.fbo) glDeleteFramebuffers(1, &m.fbo);
        if (m.cubeTex) glDeleteTextures(1, &m.cubeTex);
        if (m.cubeDepth) glDeleteRenderbuffers(1, &m.cubeDepth);
        if (m.cubeFbo) glDeleteFramebuffers(1, &m.cubeFbo);
        m = ShadowMap();
    }
}
