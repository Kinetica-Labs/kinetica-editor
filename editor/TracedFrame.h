#pragma once
// A frame of the scene traced by rays (render/RayTracer.h) from the 3D view's eye: what a traced picture and every frame of the animation render are made of.
// `tracedFrame` takes what the view shows now, on the window's thread; `traceToFile` does the long work on a thread of the pool.
#include "render/RayTracer.h"
#include "sim/Frame.h"

#include <QString>

#include <memory>

class Viewport;

struct TracedFrame {
    std::shared_ptr<const ke::Frame> frame; // null: nothing has been shown yet
    ke::TraceCamera eye;
    ke::TraceSettings settings;
};

// The view's frame and eye as they stand (the screen's up kept: a scene camera's roll), `width` pixels across (0: the view's own) and `samples` rays a pixel.
TracedFrame tracedFrame(Viewport& view, int width, int samples);
// The frame traced and written as a PNG; `seconds` is what it took. False, and `why`, when the file cannot be written.
bool traceToFile(const TracedFrame& job, const QString& file, double* seconds, QString* why);
