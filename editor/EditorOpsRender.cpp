// sequence_render in the API (EditorOps.h): the active sequence rendered into numbered PNG files by the animation render (AnimationRender.h) - the job the window's
// «Рендер ▾» ▸ «Анимация…» dialog starts through this same operation.
#include "AnimationRender.h"
#include "EditorOps.h"

void EditorOps::addRenderOps() {
    render_ = new AnimationRender(this, builder_, view_);
    addSync("sequence_render", "The active sequence rendered into numbered PNG files, frame_0001.png and on, in `folder` - a sequence of pictures, the video made of them afterwards - one frame "
            "after another in the background; the scene is left as it was, and nothing should be edited meanwhile. traced: true (default) - each frame by tracing rays (`width`, `samples` "
            "as of view_screenshot: seconds to minutes a frame); false - the frames of the window's own view as it is drawn, without the editor's marks, at its size. fps: frames a "
            "second (30); from, to: the seconds to render (the whole sequence); resume: a frame whose file is there is not made again; cancel: stop it. It answers at once; asked "
            "with none of folder and cancel it only says running, done, total, folder",
            "{folder?: str, traced?: bool, width?: int, samples?: int, fps?: number, from?: number, to?: number, resume?: bool, cancel?: bool}", [this](const QJsonObject& a) {
        if (a.value("cancel").toBool()) {
            render_->cancel();
        } else if (a.contains("folder")) {
            RenderSettings s;
            s.folder = a.value("folder").toString();
            s.traced = a.value("traced").toBool(s.traced);
            s.width = a.value("width").toInt(s.width), s.samples = a.value("samples").toInt(s.samples);
            s.fps = a.value("fps").toDouble(s.fps), s.from = a.value("from").toDouble(s.from), s.to = a.value("to").toDouble(s.to);
            s.resume = a.value("resume").toBool(s.resume);
            if (const QString why = render_->start(s); !why.isEmpty()) return error(why);
        }
        return ok({{"running", render_->running()}, {"done", render_->done()}, {"total", render_->total()}});
    });
}
