// The view looked through a camera sensor whose lens bends (Viewport.h, lens_): drawn wider by an ideal lens into a target of
// its own, then every window pixel taken through the camera's lens (shaders/lens.frag) - the scene, its marks and the gizmo
// bend together, as the camera's own picture does (sensor_frame, warped by the same model, src/devices/Lens.h).
#include "Viewport.h"
#include "Shaders.h"
#include "devices/Lens.h"

#include <QOpenGLShaderProgram>

#include <algorithm>
#include <cmath>

void Viewport::setThroughLens(const ke::LensDistortion& lens, float frameX, float frameY) {
    lens_.model = lens, lens_.frameX = frameX, lens_.frameY = frameY;
    lens_.on = !lens.ideal();
    update();
}

bool Viewport::lensBegin(int w, int h) {
    if (!lens_.program) {
        lens_.program = std::make_unique<QOpenGLShaderProgram>();
        if (!lens_.program->addShaderFromSourceCode(QOpenGLShader::Vertex, glslHeader_ + shaderSource("post.vert")) ||
            !lens_.program->addShaderFromSourceCode(QOpenGLShader::Fragment, glslHeader_ + shaderSource("lens.frag")) || !lens_.program->link()) {
            qWarning("The camera's lens over the view does not build: %s", qPrintable(lens_.program->log()));
            lens_.on = false;
            return false;
        }
        glGenVertexArrays(1, &lens_.vao);
    }
    if (lens_.w != w || lens_.h != h || !lens_.fbo) {
        if (!lens_.tex) glGenTextures(1, &lens_.tex);
        glBindTexture(GL_TEXTURE_2D, lens_.tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        if (!lens_.depth) glGenRenderbuffers(1, &lens_.depth);
        glBindRenderbuffer(GL_RENDERBUFFER, lens_.depth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, w, h);
        if (!lens_.fbo) glGenFramebuffers(1, &lens_.fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, lens_.fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, lens_.tex, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, lens_.depth);
        const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
        glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
        lens_.w = w, lens_.h = h;
        if (!ok) return lens_.on = false, false;
    }
    // The camera's focal length in window pixels (its vertical field fills the window), and how far its picture's border looks:
    // the wide drawing's ideal lens takes all of that in, its pixels as many as the window's.
    const float tanHalf = std::tan(camera_.fovDeg() * 3.14159265f / 360.0f);
    lens_.fs = 0.5f * float(h) / tanHalf;
    const ke::LensDistortion& model = lens_.model;
    lens_.fold = float(model.foldRadius());
    float reachX = 0, reachY = 0; // how far the camera's own picture's border looks (the window beyond it shows nothing)
    const float fx = lens_.frameX > 0 ? lens_.frameX : 0.5f * float(w) / lens_.fs, fy = lens_.frameY > 0 ? lens_.frameY : 0.5f * float(h) / lens_.fs;
    for (int k = 0; k <= 32; ++k)
        for (const auto& [u, v] : {std::pair<float, float>{-fx + 2 * fx * k / 32.0f, -fy}, {-fx + 2 * fx * k / 32.0f, fy}, {-fx, -fy + 2 * fy * k / 32.0f}, {fx, -fy + 2 * fy * k / 32.0f}}) {
            ke::Real x, y;
            model.undistort(u, v, x, y);
            if (std::isfinite(float(x)) && std::isfinite(float(y)) && std::hypot(float(x), float(y)) < lens_.fold) reachX = std::max(reachX, std::abs(float(x))), reachY = std::max(reachY, std::abs(float(y)));
        }
    const float tanWide = std::min(std::max({reachY, reachX * float(h) / float(w), tanHalf}) * 1.02f, std::tan(85.0f * 3.14159265f / 180.0f));
    lens_.fw = 0.5f * float(h) / tanWide;
    lens_.savedFov = camera_.fovDeg();
    camera_.setLens(2.0f * std::atan(tanWide) * 180.0f / 3.14159265f, camera_.nearClip(), camera_.farClip());
    return true;
}

void Viewport::lensFinish(int w, int h) {
    camera_.setLens(lens_.savedFov, camera_.nearClip(), camera_.farClip()); // the camera's own lens again
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    lens_.program->bind();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, lens_.tex);
    lens_.program->setUniformValue("uWide", 0);
    float D[8];
    for (int k = 0; k < 8; ++k) D[k] = float(lens_.model.D[size_t(k)]);
    lens_.program->setUniformValueArray("uD", D, 8, 1);
    lens_.program->setUniformValue("uFisheye", lens_.model.fisheye ? 1 : 0);
    lens_.program->setUniformValue("uSize", QVector2D(float(w), float(h)));
    lens_.program->setUniformValue("uFs", lens_.fs);
    lens_.program->setUniformValue("uFw", lens_.fw);
    lens_.program->setUniformValue("uFold", lens_.fold);
    lens_.program->setUniformValue("uFrame", QVector2D(lens_.frameX > 0 ? lens_.frameX : 1e6f, lens_.frameY > 0 ? lens_.frameY : 1e6f));
    glBindVertexArray(lens_.vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glEnable(GL_DEPTH_TEST);
}
