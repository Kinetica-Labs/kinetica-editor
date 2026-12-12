// The stereo camera's pair drawn by the 3D view (see Viewport.h): the whole pair at once for a caller that waits for it (renderStereo - the agent's sensor_frame, the tests),
// the pair for a network that never leaves the card (renderStereoOnGpu), and the live panel's way - the pair in parts, one eye a window frame, each read back into a buffer the card
// fills while the window goes on (requestStereo, drawn and collected by the window's own frames). The scene's drawing itself is in Viewport.cpp, the panel that asks for the pairs in StereoPanel.cpp.
#include "Viewport.h"

#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>

#include <cmath>
#include <cstring>

QMatrix4x4 Viewport::stereoLens(const ke::SensorVis& s, int w, int h) {
    // The sensor's own K (fx = fy: square pixels; fx from its horizontal field of view), scaled about the centre to a w x h picture.
    const double k = double(w) / double(s.width), fx = 0.5 * double(s.width) / std::tan(double(s.fovDeg) * M_PI / 360.0) * k;
    const double cx = (w - 1) / 2.0 + (double(s.cx) - (s.width - 1) / 2.0) * k, cy = (h - 1) / 2.0 + (double(s.cy) - (s.height - 1) / 2.0) * k;
    // OpenCV's pixel u is GL's window x - 0.5: the picture's left edge is u = -0.5, its right w - 0.5; its top v = -0.5 looks up (+y in the eye's frame).
    const double n = kEyeNear;
    QMatrix4x4 lens;
    lens.frustum(float(n * (-0.5 - cx) / fx), float(n * (w - 0.5 - cx) / fx), float(-n * (h - 0.5 - cy) / fx), float(n * (cy + 0.5) / fx), kEyeNear, kEyeFar);
    return lens;
}

// A picture drawn k times finer, back to its own size: each pixel the mean of its k x k block in linear light (the renderer's sRGB is a 2.2 power, mesh.frag);
// a depth, the block's centre sample - k odd, so it is the pixel's own centre.
static void gatherPixels(int k, int w, int h, QImage& picture, std::vector<float>* depth) {
    if (k == 1) return;
    static float linear[256];
    if (linear[255] == 0.0f)
        for (int i = 0; i < 256; ++i) linear[i] = std::pow(float(i) / 255.0f, 2.2f);
    QImage out(w, h, QImage::Format_RGB888);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < 3; ++c) {
                float sum = 0;
                for (int j = 0; j < k; ++j) {
                    const uchar* row = picture.constScanLine(y * k + j) + size_t(x) * k * 3 + c;
                    for (int i = 0; i < k; ++i) sum += linear[row[i * 3]];
                }
                out.scanLine(y)[x * 3 + c] = uchar(std::lround(255.0f * std::pow(sum / float(k * k), 1.0f / 2.2f)));
            }
    picture = out;
    if (depth) {
        std::vector<float> centres(size_t(w) * size_t(h));
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) centres[size_t(y) * w + x] = (*depth)[size_t(y * k + k / 2) * size_t(w * k) + size_t(x * k + k / 2)];
        *depth = std::move(centres);
    }
}

bool Viewport::renderStereo(const ke::SensorVis& s, QImage& left, QImage& right, std::vector<float>* leftDepth, std::vector<float>* rightDepth, int samples) {
    if ((s.kind != 6 && s.kind != 11) || s.width <= 0 || s.height <= 0 || !glOk_ || !snap_ || samples < 1 || samples % 2 == 0) return false;
    const ke::Matrix3x3 R = s.rotation.toMatrix3x3();
    const ke::Vector3 ahead = R * ke::Vector3(1, 0, 0), toLeft = R * ke::Vector3(0, 1, 0), up = R * ke::Vector3(0, 0, 1);
    const int k = samples, W = s.width * k, H = s.height * k;
    const QMatrix4x4 lens = stereoLens(s, W, H); // the same K, k times finer: fx k, (c + 0.5) k - 0.5
    makeCurrent();
    prepareScene(); // once for the pair: the shadow maps and the meshes are the same for both eyes
    dots_ = s.projector ? &s : nullptr;
    left = drawEye(s.position + toLeft * (s.baseline / 2), ahead, up, lens, W, H, leftDepth);
    if (s.kind == 6) right = drawEye(s.position - toLeft * (s.baseline / 2), ahead, up, lens, W, H, rightDepth); // a camera: one eye
    dots_ = nullptr;
    gatherPixels(k, s.width, s.height, left, leftDepth);
    if (s.kind == 6) gatherPixels(k, s.width, s.height, right, rightDepth);
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    doneCurrent();
    return !left.isNull() && (s.kind != 6 || !right.isNull());
}

void Viewport::ensureGpuPair(int w, int h) {
    if (gpuPair_.width == w && gpuPair_.height == h && gpuPair_.normalise) return;
    for (int e = 0; e < 2; ++e) {
        if (gpuPair_.inputFbo[e]) glDeleteFramebuffers(1, &gpuPair_.inputFbo[e]);
        if (gpuPair_.input[e]) glDeleteTextures(1, &gpuPair_.input[e]);
        glGenTextures(1, &gpuPair_.input[e]);
        glBindTexture(GL_TEXTURE_2D, gpuPair_.input[e]);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, w, 3 * h, 0, GL_RED, GL_FLOAT, nullptr); // three planes, one under the other: an NCHW tensor as it lies in memory
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glGenFramebuffers(1, &gpuPair_.inputFbo[e]);
        glBindFramebuffer(GL_FRAMEBUFFER, gpuPair_.inputFbo[e]);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, gpuPair_.input[e], 0);
    }
    if (gpuPair_.disparity) glDeleteTextures(1, &gpuPair_.disparity);
    glGenTextures(1, &gpuPair_.disparity);
    glBindTexture(GL_TEXTURE_2D, gpuPair_.disparity);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, w, h, 0, GL_RED, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glBindTexture(GL_TEXTURE_2D, 0);
    gpuPair_.width = w, gpuPair_.height = h;
    if (!gpuPair_.normalise) {
        gpuPair_.normalise = std::make_unique<QOpenGLShaderProgram>();
        const QByteArray vertex = glslHeader_.toUtf8() + R"(
out vec2 vUV;
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    vUV = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";
        const QByteArray fragment = glslHeader_.toUtf8() + R"(
in vec2 vUV;
out float o;
uniform sampler2D uEye;
uniform float uScale, uMean, uDeviation; // of this plane
void main() {
    vec3 c = texture(uEye, vec2(vUV.x, 1.0 - vUV.y)).rgb; // GL's rows start at the bottom, the network's at the top
    float grey = dot(c, vec3(0.34375, 0.5, 0.15625)) * 255.0; // qGray's weights: the same grey the CPU path gives
    o = (grey * uScale - uMean) / uDeviation;
}
)";
        gpuPair_.normalise->addShaderFromSourceCode(QOpenGLShader::Vertex, vertex);
        gpuPair_.normalise->addShaderFromSourceCode(QOpenGLShader::Fragment, fragment);
        gpuPair_.normalise->link();
    }
}

bool Viewport::renderStereoOnGpu(const ke::SensorVis& s, const StereoInput& in, const std::function<bool(const StereoTextures&)>& compute, StereoTextures* kept, bool* busy, std::vector<float>* disparity) {
    if (busy) *busy = false;
    if (s.kind != 6 || in.width <= 0 || in.height <= 0 || !glOk_ || !snap_) return false;
    const ke::Matrix3x3 R = s.rotation.toMatrix3x3();
    const ke::Vector3 ahead = R * ke::Vector3(1, 0, 0), toLeft = R * ke::Vector3(0, 1, 0), up = R * ke::Vector3(0, 0, 1);
    // The horizontal field of view stays the lens's; the vertical one follows the network's own shape (square pixels).
    const QMatrix4x4 lens = stereoLens(s, in.width, in.height);
    makeCurrent();
    if (gpuFence_) { // the last pass still on the card: this one waits for the next frame, the queue does not grow
        const GLenum waited = glClientWaitSync(gpuFence_, GL_SYNC_FLUSH_COMMANDS_BIT, 0);
        if (waited == GL_TIMEOUT_EXPIRED) {
            if (busy) *busy = true;
            doneCurrent();
            return false;
        }
        glDeleteSync(gpuFence_);
        gpuFence_ = nullptr;
    }
    prepareScene();
    ensureGpuPair(in.width, in.height);
    const ke::Vector3 eyes[2] = {s.position + toLeft * (s.baseline / 2), s.position - toLeft * (s.baseline / 2)};
    for (int e = 0; e < 2; ++e) {
        dots_ = s.projector ? &s : nullptr;
        paintEye(eyes[e], ahead, up, lens, in.width, in.height);
        dots_ = nullptr;
        glBindFramebuffer(GL_FRAMEBUFFER, gpuPair_.inputFbo[e]);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        gpuPair_.normalise->bind();
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, eyeTarget_->texture());
        gpuPair_.normalise->setUniformValue("uEye", 0);
        gpuPair_.normalise->setUniformValue("uScale", in.scale);
        GLuint vao = 0;
        if (!glVaoForNormalise_) glGenVertexArrays(1, &glVaoForNormalise_);
        vao = glVaoForNormalise_;
        glBindVertexArray(vao);
        for (int plane = 0; plane < 3; ++plane) { // one pass a plane, each into its band of the texture
            glViewport(0, plane * in.height, in.width, in.height);
            gpuPair_.normalise->setUniformValue("uMean", in.mean[plane]);
            gpuPair_.normalise->setUniformValue("uDeviation", in.deviation[plane]);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        glBindVertexArray(0);
        gpuPair_.normalise->release();
    }
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    const StereoTextures textures{gpuPair_.input[0], gpuPair_.input[1], gpuPair_.disparity};
    const bool ok = compute(textures);
    if (ok && disparity) { // the answer only, a few hundred thousand floats: the pictures never left the card
        disparity->resize(size_t(in.width) * size_t(in.height));
        glBindTexture(GL_TEXTURE_2D, textures.disparity);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        // A desktop function the portable function set leaves out (Windows links it only from opengl32): taken from the context.
        using GetTexImage = void (*)(GLenum, GLint, GLenum, GLenum, void*);
        if (const auto getTexImage = reinterpret_cast<GetTexImage>(context()->getProcAddress("glGetTexImage")))
            getTexImage(GL_TEXTURE_2D, 0, GL_RED, GL_FLOAT, disparity->data());
        glBindTexture(GL_TEXTURE_2D, 0);
    }
    if (kept) *kept = textures;
    gpuFence_ = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    doneCurrent();
    return ok;
}

quint64 Viewport::requestStereo(const ke::SensorVis& sensor, bool truth) {
    livePair_.sensor = sensor, livePair_.requested = true, livePair_.truth = truth, livePair_.ticket = ++stereoTickets_;
    update(); // the next frame draws it
    return livePair_.ticket;
}

void Viewport::dropStereoRequest() { livePair_.requested = false; }

// Called by a frame of the window with its context current and its shadow maps drawn: a pair asked for is drawn, both eyes at the scene this frame is about to draw, each read into a
// buffer of its own (the call returns at once, the card writes the buffer when it gets there); a pair drawn is collected once the card is through with it. Either way the framebuffer
// is the widget's again afterwards. The frame costs the window this and no more: nothing waits for the card, and nothing is made current for the pair.
void Viewport::stepLivePair() {
    LivePair& p = livePair_;
    QElapsedTimer clock;
    clock.start();
    if (p.waiting) {
        for (GLsync f : p.fence)
            if (glClientWaitSync(f, GL_SYNC_FLUSH_COMMANDS_BIT, 0) == GL_TIMEOUT_EXPIRED) return update(); // the card is still at it: the next frame looks again
        QImage pictures[2];
        bool ok = true;
        for (int e = 0; e < 2; ++e) {
            pictures[e] = QImage(p.width, p.height, QImage::Format_RGB888);
            glBindBuffer(GL_PIXEL_PACK_BUFFER, p.buffer[e]);
            const auto* src = static_cast<const uchar*>(glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, GLsizeiptr(p.width) * p.height * 3, GL_MAP_READ_BIT));
            if (!src) ok = false;
            else {
                for (int y = 0; y < p.height; ++y) std::memcpy(pictures[e].scanLine(y), src + size_t(p.height - 1 - y) * size_t(p.width) * 3, size_t(p.width) * 3); // GL's rows start at the bottom
                glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
            }
        }
        p.depth.clear();
        if (ok && p.drawnTruth) {
            glBindBuffer(GL_PIXEL_PACK_BUFFER, p.depthBuffer);
            if (const auto* raw = static_cast<const float*>(glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, GLsizeiptr(p.width) * p.height * 4, GL_MAP_READ_BIT))) {
                depthMetres(raw, p.width, p.height, p.depth);
                glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
            }
        }
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        for (GLsync& f : p.fence) glDeleteSync(f), f = nullptr;
        p.waiting = false;
        p.ms += double(clock.nsecsElapsed()) * 1e-6;
        emit stereoPair(p.drawn, ok ? pictures[0] : QImage(), ok ? pictures[1] : QImage(), p.ms);
        return;
    }
    if (!p.requested) return;
    p.requested = false;
    ke::SensorVis s = p.sensor;
    for (const ke::SensorVis& now : snap_->sensors) // the camera as the scene this frame draws has it (the scene may be a frame newer than the request): both eyes and the world agree
        if (now.id == s.id) s = now;
    if (s.kind != 6 || s.width <= 0 || s.height <= 0) return emit stereoPair(p.ticket, QImage(), QImage(), 0.0);
    if (p.width != s.width || p.height != s.height || !p.buffer[0]) { // the buffers: three bytes a pixel, the depth's four, made again when the sensor's size changes
        for (GLuint* b : {&p.buffer[0], &p.buffer[1], &p.depthBuffer})
            if (*b) glDeleteBuffers(1, b), *b = 0;
        glGenBuffers(2, p.buffer);
        glGenBuffers(1, &p.depthBuffer);
        for (GLuint b : {p.buffer[0], p.buffer[1], p.depthBuffer}) {
            glBindBuffer(GL_PIXEL_PACK_BUFFER, b);
            glBufferData(GL_PIXEL_PACK_BUFFER, GLsizeiptr(s.width) * s.height * (b == p.depthBuffer ? 4 : 3), nullptr, GL_STREAM_READ);
        }
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        p.width = s.width, p.height = s.height;
    }
    const ke::Matrix3x3 R = s.rotation.toMatrix3x3();
    const ke::Vector3 ahead = R * ke::Vector3(1, 0, 0), toLeft = R * ke::Vector3(0, 1, 0), up = R * ke::Vector3(0, 0, 1);
    const QMatrix4x4 lens = stereoLens(s, p.width, p.height);
    for (int e = 0; e < 2; ++e) {
        dots_ = s.projector ? &s : nullptr;
        paintEye(s.position + toLeft * ((e == 0 ? 0.5f : -0.5f) * float(s.baseline)), ahead, up, lens, p.width, p.height);
        dots_ = nullptr;
        glBindBuffer(GL_PIXEL_PACK_BUFFER, p.buffer[e]);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, p.width, p.height, GL_RGB, GL_UNSIGNED_BYTE, nullptr); // into the buffer: the call returns at once
        if (e == 0 && p.truth) { // the left eye's depth beside it, the same way
            glBindBuffer(GL_PIXEL_PACK_BUFFER, p.depthBuffer);
            glReadPixels(0, 0, p.width, p.height, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        }
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        p.fence[e] = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
        eyeTarget_->release();
    }
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    p.waiting = true, p.drawn = p.ticket, p.drawnTruth = p.truth, p.ms = double(clock.nsecsElapsed()) * 1e-6;
    update(); // the frame after this one collects it, if the window would otherwise rest
}
