#pragma once
// The «Красиво» frame: the scene is drawn into a target of its own (colour and depth), and a chain of passes turns it into the picture - ambient occlusion in
// screen space at half size and its noise blurred away, a glow round what is bright at quarter size, both laid on the picture, then FXAA on the edges - and the
// result is written to the window's framebuffer with the scene's depth blitted after it, so the marks and gizmos drawn next still stand in front of and behind
// things as they did. The «Быстро» frame never comes here: nothing of this exists until the chain is first asked for. Only the window's view is made this
// way: a camera's own picture (renderEye, sensor_frame) stays what a lens would film.
#include <QMatrix4x4>
#include <QOpenGLExtraFunctions>
#include <QOpenGLShaderProgram>

#include <memory>

class PostChain : protected QOpenGLExtraFunctions {
public:
    // The OpenGL context current; false when this GL cannot run it (the caller stays on the quick frame).
    bool init(const QString& glslHeader);
    // Binds the scene's target, sized w x h pixels (made again when the size changed); the caller sets the frame's state and draws.
    bool begin(int w, int h);
    // Runs the passes and writes the picture to `finalFramebuffer` (the widget's), then blits the depth after it. `proj`: the scene's projection.
    void finish(const QMatrix4x4& proj, unsigned finalFramebuffer);
    void release(); // the resources freed (the context current)
    bool ready() const { return ready_; }
    // The passes' own time on the card, ms, of the last frame measured (0: none yet).
    double passMs() const { return passMs_; }

private:
    struct Target {
        unsigned fbo = 0, tex = 0, depth = 0;
        int w = 0, h = 0;
    };

    // The targets and programs.
    bool build(QOpenGLShaderProgram& program, const QString& header, const char* fragment, const char* label);
    void make(Target& target, int w, int h, bool withDepth, bool linear);
    void destroy(Target& target);
    void makeMultisampled(int w, int h);  // the scene is drawn into this (4 samples a pixel) and resolved into scene_; none where the card cannot or the processor draws
    void destroyMultisampled();

    // The passes, in the order `finish` runs them: each reads textures and draws one triangle over its target.
    void occlusion(const QMatrix4x4& proj);   // half size, from the depth
    void blurOcclusion();                     // its noise out, the edges kept
    void glow();                              // what is bright, half size, blurred along x then y at quarter size
    void composite();                         // the picture shaded by the occlusion and lit by the glow
    void smoothEdges(unsigned framebuffer);   // FXAA, into the window's framebuffer
    void copyDepth(unsigned framebuffer);     // the scene's depth after it, for the marks drawn next

    // Small helpers of the passes.
    void sample(int unit, unsigned texture);  // a texture to a unit
    void draw(QOpenGLShaderProgram& program, const Target& into);
    void draw(QOpenGLShaderProgram& program, unsigned framebuffer, int w, int h);
    void timeBegin();                         // the passes' time on the card: asked of the last frame that is there, never waited for
    void timeEnd();

    bool ready_ = false;
    int w_ = 0, h_ = 0;
    Target scene_, ao_[2], bright_, glow_[2], composite_;
    unsigned msaaFbo_ = 0, msaaColour_ = 0, msaaDepth_ = 0; // the multisampled twin of scene_ (0: the scene is drawn into scene_ itself)
    QOpenGLShaderProgram aoProg_, aoBlurProg_, brightProg_, blurProg_, compositeProg_, fxaaProg_;
    unsigned vao_ = 0, query_ = 0;
    bool queryPending_ = false, timing_ = false;
    double passMs_ = 0;
};
