// The animation render (AnimationRender.h): what a job is made of, one frame after another.
#include "AnimationRender.h"
#include "EditorOps.h"
#include "SceneBuilder.h"
#include "TracedFrame.h"
#include "Viewport.h"
#include "scene/Animation.h"

#include <QDir>
#include <QFileInfo>
#include <QPointer>
#include <QThreadPool>
#include <QTimer>

#include <algorithm>
#include <cmath>

AnimationRender::AnimationRender(EditorOps* ops, SceneBuilder* builder, Viewport* view) : QObject(ops), ops_(ops), builder_(builder), view_(view) {}

QString AnimationRender::fileOf(int frame) const { return QDir(settings_.folder).filePath(QString("frame_%1.png").arg(frame + 1, 4, 10, QChar('0'))); }

QString AnimationRender::start(const RenderSettings& s) {
    if (running_) return "a render is running: wait for it, or cancel it";
    const ke::SequenceObject* q = ke::activeSequence(builder_->graph());
    if (!builder_->editing() || builder_->previewing() || !q || q->tracks.empty())
        return "needs the scene in the edit, an active sequence with keys, and no preview playing";
    if (!(s.fps > 0 && s.fps <= 240)) return "fps: frames a second, above 0 and up to 240";
    if (s.folder.isEmpty() || !QDir().mkpath(s.folder)) return "cannot make the folder '" + s.folder + "'";
    settings_ = s;
    settings_.to = s.to < 0 ? double(q->length()) : std::min(s.to, double(q->length()));
    settings_.from = std::clamp(s.from, 0.0, settings_.to);
    total_ = int(std::floor((settings_.to - settings_.from) * settings_.fps + 1e-9)) + 1;
    done_ = skipped_ = 0, cancelled_ = false, running_ = true;
    builder_->beginSequencePreview();
    clock_.start();
    QTimer::singleShot(0, this, &AnimationRender::step);
    return {};
}

void AnimationRender::cancel() { cancelled_ = running_; }

void AnimationRender::step() {
    if (!running_) return;
    if (cancelled_) return finish(false, "cancelled");
    if (done_ >= total_) return finish(true, QString());
    const QString file = fileOf(done_);
    if (settings_.resume && QFileInfo::exists(file)) { // a frame of an earlier run
        ++done_, ++skipped_;
        emit progress(done_, total_, -1);
        return QTimer::singleShot(0, this, &AnimationRender::step);
    }
    builder_->previewSequence(settings_.from + double(done_) / settings_.fps); // the scene and the view's eye at this time
    if (!settings_.traced) {
        ops_->run("view_screenshot", {{"file", file}, {"clean", true}, {"marks", false}}, [this](const QJsonObject& r) {
            frameDone(r.value("ok").toBool() ? QString() : r.value("error").toString());
        }, "render");
        return;
    }
    const TracedFrame job = tracedFrame(*view_, settings_.width, settings_.samples);
    if (!job.frame) return finish(false, "nothing to trace yet: the scene has not been shown");
    QThreadPool::globalInstance()->start([self = QPointer<AnimationRender>(this), job, file] {
        QString why;
        traceToFile(job, file, nullptr, &why);
        if (self) QMetaObject::invokeMethod(self.data(), [self, why] { if (self) self->frameDone(why); }, Qt::QueuedConnection);
    });
}

void AnimationRender::frameDone(const QString& why) {
    if (!why.isEmpty()) return finish(false, why);
    ++done_;
    const int made = done_ - skipped_;
    emit progress(done_, total_, made > 0 ? double(clock_.elapsed()) / 1000.0 / made * (total_ - done_) : -1);
    QTimer::singleShot(0, this, &AnimationRender::step);
}

void AnimationRender::finish(bool ok, const QString& why) {
    builder_->endSequencePreview(); // the scene as it stood, the view with it
    running_ = false;
    emit finished(ok, why);
}
