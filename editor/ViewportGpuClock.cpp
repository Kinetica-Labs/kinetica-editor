// The view's GPU clock on desktop OpenGL (timer queries, QOpenGLTimeMonitor) for the performance plate (ViewportHud.cpp);
// OpenGL ES has no timer queries in its core: ViewportGpuClock_es.cpp, no clock. CMake picks the file.
#include "Viewport.h"

#include <QOpenGLTimeMonitor>

// The GPU's clock: three marks a frame - its start, after the shadow pass, its end - in one of two monitors by turns,
// read when the GPU has passed them (a frame later, never waiting), smoothed for reading.
void Viewport::beginGpuFrame() {
    gpuTimed_ = false;
    if (!snap_) return;
    if (!gpuClock_[0]) {
        for (QOpenGLTimeMonitor*& m : gpuClock_) {
            m = new QOpenGLTimeMonitor(this);
            m->setSampleCount(3);
            if (!m->create()) delete m, m = nullptr;
        }
        if (!gpuClock_[0] || !gpuClock_[1]) return;
    }
    const auto read = [this](int k, bool wait) {
        if (!gpuPending_[k] || (!wait && !gpuClock_[k]->isResultAvailable())) return;
        const QVector<GLuint64> ns = gpuClock_[k]->waitForIntervals();
        if (ns.size() == 2 && ns[0] < 1000000000ull && ns[1] < 1000000000ull) { // a mark lost (a context's reset) reads as ages: dropped
            const float shadow = float(double(ns[0]) * 1e-6), all = float(double(ns[0] + ns[1]) * 1e-6);
            gpuShadowMs_ = gpuShadowMs_ < 0 ? shadow : 0.9f * gpuShadowMs_ + 0.1f * shadow;
            gpuMs_ = gpuMs_ < 0 ? all : 0.9f * gpuMs_ + 0.1f * all;
        }
        gpuClock_[k]->reset();
        gpuPending_[k] = false;
    };
    read(1 - gpuAt_, false);
    read(gpuAt_, true); // two frames old: the GPU is through it
    gpuClock_[gpuAt_]->recordSample();
    gpuTimed_ = true;
}

void Viewport::markGpuShadows() {
    if (gpuTimed_) gpuClock_[gpuAt_]->recordSample();
}

void Viewport::endGpuFrame() {
    if (!gpuTimed_) return;
    gpuClock_[gpuAt_]->recordSample();
    gpuPending_[gpuAt_] = true;
    gpuAt_ = 1 - gpuAt_;
    gpuTimed_ = false;
}

void Viewport::releaseGpuClock() {
    for (QOpenGLTimeMonitor*& m : gpuClock_) delete m, m = nullptr; // its queries too: a child QObject would outlive the context
}
