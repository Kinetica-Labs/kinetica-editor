// The view's GPU clock on OpenGL ES (Android): none - its core has no timer queries; the performance plate leaves the GPU's
// time out (ViewportGpuClock.cpp has the desktop's).
#include "Viewport.h"

void Viewport::beginGpuFrame() {}
void Viewport::markGpuShadows() {}
void Viewport::endGpuFrame() {}
void Viewport::releaseGpuClock() {}
