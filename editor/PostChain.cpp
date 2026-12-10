// The «Красиво» frame's chain of passes (PostChain.h).
#include "PostChain.h"
#include "GlDesktopNames.h"

#include "Shaders.h"

#include <QDebug>
#include <algorithm>

namespace {
// How the chain looks, in one place: the occlusion's reach (a share of a point's distance) and strength, and how much of each layer the picture takes.
constexpr float kOcclusionRadius = 0.10f, kOcclusionStrength = 1.35f;
constexpr float kOcclusionShare = 0.9f, kGlowShare = 0.45f;
} // namespace

bool PostChain::build(QOpenGLShaderProgram& p, const QString& header, const char* fragment, const char* label) {
    const bool ok = p.addShaderFromSourceCode(QOpenGLShader::Vertex, header + shaderSource("post.vert")) &&
                    p.addShaderFromSourceCode(QOpenGLShader::Fragment, header + shaderSource(fragment)) && p.link();
    if (!ok) qWarning("The %s pass of the «Красиво» frame does not build: %s", label, qPrintable(p.log()));
    return ok;
}

bool PostChain::init(const QString& glslHeader) {
    if (ready_) return true;
    initializeOpenGLFunctions();
    ready_ = build(aoProg_, glslHeader, "post-ao.frag", "occlusion") && build(aoBlurProg_, glslHeader, "post-aoblur.frag", "occlusion blur") &&
             build(brightProg_, glslHeader, "post-bright.frag", "bright") && build(blurProg_, glslHeader, "post-blur.frag", "glow blur") &&
             build(compositeProg_, glslHeader, "post-composite.frag", "composite") && build(fxaaProg_, glslHeader, "post-fxaa.frag", "FXAA");
    if (ready_) {
        glGenVertexArrays(1, &vao_);
        glGenQueries(1, &query_);
    }
    return ready_;
}

void PostChain::destroy(Target& t) {
    if (t.fbo) glDeleteFramebuffers(1, &t.fbo);
    if (t.tex) glDeleteTextures(1, &t.tex);
    if (t.depth) glDeleteTextures(1, &t.depth);
    t = Target();
}

void PostChain::destroyMultisampled() {
    if (msaaFbo_) glDeleteFramebuffers(1, &msaaFbo_);
    if (msaaColour_) glDeleteRenderbuffers(1, &msaaColour_);
    if (msaaDepth_) glDeleteRenderbuffers(1, &msaaDepth_);
    msaaFbo_ = msaaColour_ = msaaDepth_ = 0;
}

// The scene's edges: the window's own multisampling is lost the moment the scene goes into a target of its own, and the edge smoothing of the
// chain works from the picture alone, so a thin silhouette still stepped. The scene is drawn into a four-sample twin of the target and
// resolved into it before the passes. The processor (llvmpipe) draws without: four samples there cost four times the work.
void PostChain::makeMultisampled(int w, int h) {
    destroyMultisampled();
    const QByteArray renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    if (renderer.contains("llvmpipe") || renderer.contains("softpipe")) return;
    GLint most = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &most);
    const int samples = std::min(4, int(most));
    if (samples < 2) return;
    glGenRenderbuffers(1, &msaaColour_);
    glBindRenderbuffer(GL_RENDERBUFFER, msaaColour_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA8, w, h);
    glGenRenderbuffers(1, &msaaDepth_);
    glBindRenderbuffer(GL_RENDERBUFFER, msaaDepth_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH24_STENCIL8, w, h);
    glGenFramebuffers(1, &msaaFbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, msaaFbo_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, msaaColour_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, msaaDepth_);
    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    if (!ok) destroyMultisampled();
}

void PostChain::release() {
    destroyMultisampled();
    for (Target* t : {&scene_, &ao_[0], &ao_[1], &bright_, &glow_[0], &glow_[1], &composite_}) destroy(*t);
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (query_) glDeleteQueries(1, &query_);
    vao_ = query_ = 0;
    ready_ = false, w_ = h_ = 0;
}

void PostChain::make(Target& t, int w, int h, bool withDepth, bool linear) {
    destroy(t);
    t.w = w, t.h = h;
    const auto texture = [&](GLenum internal, GLenum format, GLenum type, bool filter) {
        unsigned id = 0;
        glGenTextures(1, &id);
        glBindTexture(GL_TEXTURE_2D, id);
        glTexImage2D(GL_TEXTURE_2D, 0, GLint(internal), w, h, 0, format, type, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter ? GL_LINEAR : GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter ? GL_LINEAR : GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        return id;
    };
    t.tex = texture(GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, linear);
    glGenFramebuffers(1, &t.fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, t.fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.tex, 0);
    if (withDepth) { // the depth is read by the occlusion pass, so a texture, not a renderbuffer; with the stencil the scene's outline pass may use
        t.depth = texture(GL_DEPTH24_STENCIL8, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, false);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D, t.depth, 0);
    }
}

bool PostChain::begin(int w, int h) {
    if (!ready_ || w <= 0 || h <= 0) return false;
    if (w != w_ || h != h_) {
        const int hw = std::max(1, w / 2), hh = std::max(1, h / 2), qw = std::max(1, w / 4), qh = std::max(1, h / 4);
        make(scene_, w, h, true, false);
        make(ao_[0], w, h, false, true), make(ao_[1], w, h, false, true);
        make(bright_, hw, hh, false, true);
        make(glow_[0], qw, qh, false, true), make(glow_[1], qw, qh, false, true);
        make(composite_, w, h, false, true);
        makeMultisampled(w, h);
        w_ = w, h_ = h;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, msaaFbo_ ? msaaFbo_ : scene_.fbo);
    return true;
}

void PostChain::sample(int unit, unsigned texture) {
    glActiveTexture(GLenum(GL_TEXTURE0 + unit));
    glBindTexture(GL_TEXTURE_2D, texture);
}

// One triangle over the target with `program`, its textures and uniforms set by the caller.
void PostChain::draw(QOpenGLShaderProgram& program, unsigned framebuffer, int w, int h) {
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    glViewport(0, 0, w, h);
    program.bind();
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void PostChain::draw(QOpenGLShaderProgram& program, const Target& into) { draw(program, into.fbo, into.w, into.h); }

void PostChain::timeBegin() {
    if (queryPending_) {
        GLuint available = 0;
        glGetQueryObjectuiv(query_, GL_QUERY_RESULT_AVAILABLE, &available);
        if (!available) return;
        GLuint ns = 0;
        glGetQueryObjectuiv(query_, GL_QUERY_RESULT, &ns);
        passMs_ = double(ns) * 1e-6, queryPending_ = false;
    }
    glBeginQuery(GL_TIME_ELAPSED, query_);
    timing_ = true;
}

void PostChain::timeEnd() {
    if (!timing_) return;
    glEndQuery(GL_TIME_ELAPSED);
    timing_ = false, queryPending_ = true;
}

void PostChain::occlusion(const QMatrix4x4& proj) {
    sample(0, scene_.depth);
    aoProg_.bind();
    aoProg_.setUniformValue("uDepth", 0);
    aoProg_.setUniformValue("uProj", proj);
    aoProg_.setUniformValue("uInvProj", proj.inverted());
    aoProg_.setUniformValue("uTexel", QVector2D(1.0f / float(w_), 1.0f / float(h_)));
    aoProg_.setUniformValue("uRadius", kOcclusionRadius);
    aoProg_.setUniformValue("uStrength", kOcclusionStrength);
    draw(aoProg_, ao_[0]);
}

void PostChain::blurOcclusion() {
    sample(0, ao_[0].tex), sample(1, scene_.depth);
    aoBlurProg_.bind();
    aoBlurProg_.setUniformValue("uAo", 0);
    aoBlurProg_.setUniformValue("uDepth", 1);
    aoBlurProg_.setUniformValue("uTexel", QVector2D(1.0f / float(ao_[0].w), 1.0f / float(ao_[0].h)));
    draw(aoBlurProg_, ao_[1]);
}

void PostChain::glow() {
    sample(0, scene_.tex);
    brightProg_.bind();
    brightProg_.setUniformValue("uScene", 0);
    draw(brightProg_, bright_);
    blurProg_.bind();
    blurProg_.setUniformValue("uTex", 0);
    sample(0, bright_.tex);
    blurProg_.setUniformValue("uDir", QVector2D(1.0f / float(bright_.w), 0.0f));
    draw(blurProg_, glow_[0]);
    sample(0, glow_[0].tex);
    blurProg_.setUniformValue("uDir", QVector2D(0.0f, 1.0f / float(glow_[0].h)));
    draw(blurProg_, glow_[1]);
}

void PostChain::composite() {
    sample(0, scene_.tex), sample(1, ao_[1].tex), sample(2, glow_[1].tex), sample(3, scene_.depth);
    compositeProg_.bind();
    compositeProg_.setUniformValue("uScene", 0);
    compositeProg_.setUniformValue("uAo", 1);
    compositeProg_.setUniformValue("uGlow", 2);
    compositeProg_.setUniformValue("uDepth", 3);
    compositeProg_.setUniformValue("uAoTexel", QVector2D(1.0f / float(ao_[1].w), 1.0f / float(ao_[1].h)));
    compositeProg_.setUniformValue("uAoStrength", kOcclusionShare);
    compositeProg_.setUniformValue("uGlowStrength", kGlowShare);
    draw(compositeProg_, composite_);
}

void PostChain::smoothEdges(unsigned framebuffer) {
    sample(0, composite_.tex);
    fxaaProg_.bind();
    fxaaProg_.setUniformValue("uTex", 0);
    fxaaProg_.setUniformValue("uTexel", QVector2D(1.0f / float(w_), 1.0f / float(h_)));
    draw(fxaaProg_, framebuffer, w_, h_);
}

void PostChain::copyDepth(unsigned framebuffer) {
    glBindFramebuffer(GL_READ_FRAMEBUFFER, scene_.fbo);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, framebuffer);
    glBlitFramebuffer(0, 0, w_, h_, 0, 0, w_, h_, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
}

void PostChain::finish(const QMatrix4x4& proj, unsigned framebuffer) {
    timeBegin();
    glDisable(GL_DEPTH_TEST), glDisable(GL_BLEND), glDisable(GL_CULL_FACE), glDisable(GL_SCISSOR_TEST), glDisable(GL_STENCIL_TEST);
    glDepthMask(GL_FALSE);
    glBindVertexArray(vao_);

    if (msaaFbo_) { // the samples of the scene into its single-sample target, where the passes read it
        glBindFramebuffer(GL_READ_FRAMEBUFFER, msaaFbo_);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, scene_.fbo);
        glBlitFramebuffer(0, 0, w_, h_, 0, 0, w_, h_, GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    }
    occlusion(proj);
    blurOcclusion();
    glow();
    composite();
    smoothEdges(framebuffer);
    copyDepth(framebuffer);

    glBindVertexArray(0);
    glUseProgram(0);
    glActiveTexture(GL_TEXTURE0);
    glDepthMask(GL_TRUE);
    timeEnd();
}
