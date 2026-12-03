// Self-test of the animation render (AnimationRender.h, sequence_render): a sequence led frame by frame into numbered pictures - traced, or as the window draws them -, the
// scene as it was afterwards, the files of an earlier run kept by `resume`, and `cancel` stopping the job.
#include "SelfTestSupport.h"
#include "AnimationRender.h"
#include "EditorOps.h"
#include "MainWindow.h"

#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QJsonArray>
#include <QJsonObject>

#include <cstdlib>

using namespace selftest;

namespace {

// How much two pictures of one size differ, grey levels a pixel.
double difference(const QImage& a, const QImage& b) {
    if (a.isNull() || a.size() != b.size()) return -1;
    const QImage x = a.convertToFormat(QImage::Format_Grayscale8), y = b.convertToFormat(QImage::Format_Grayscale8);
    double sum = 0;
    for (int row = 0; row < x.height(); ++row)
        for (int col = 0; col < x.width(); ++col) sum += std::abs(int(x.constScanLine(row)[col]) - int(y.constScanLine(row)[col]));
    return sum / (double(x.width()) * double(x.height()));
}

} // namespace

int runAnimationTests(QMainWindow& w, SceneBuilder& b, Viewport*, const QString&) {
    Checker c;
    EditorOps& ops = *dynamic_cast<MainWindow&>(w).operators();
    const auto call = [&](const QString& op, const QJsonObject& args) { return ops.runNow(op, args); };
    const auto finished = [&] { waitUntil([&] { return !ops.animationRender()->running(); }, 60000); };
    const auto frames = [](const QString& folder) { return QDir(folder).entryList({"frame_*.png"}, QDir::Files).size(); };
    const QString root = QDir::temp().filePath("kinetica-selftest-animation");
    QDir(root).removeRecursively();
    b.newScene();
    pump(100);
    // A box that goes a metre in a second, seen from the side: two keys.
    const int box = call("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.3, 0.0}}, {"size", QJsonArray{0.4, 0.4, 0.4}}, {"role", "rigid"}}).value("id").toInt();
    call("sequence_key", {{"ids", QJsonArray{box}}, {"time", 0.0}});
    call("scene_move", {{"ids", QJsonArray{box}}, {"by", QJsonArray{1.0, 0.0, 0.0}}});
    call("sequence_key", {{"ids", QJsonArray{box}}, {"time", 1.0}});
    call("view_look", {{"eye", QJsonArray{0.5, 1.0, 2.5}}, {"target", QJsonArray{0.5, 0.3, 0.0}}});
    pump(150);
    const std::string before = b.graph().save();

    // By rays: one second at two frames a second is three frames; a second job is refused while one runs.
    const QJsonObject started = call("sequence_render", {{"folder", root + "/traced"}, {"width", 96}, {"samples", 1}, {"fps", 2}});
    const QJsonObject second = call("sequence_render", {{"folder", root + "/other"}});
    finished();
    const QImage first(root + "/traced/frame_0001.png"), last(root + "/traced/frame_0003.png");
    const double moved = difference(first, last);
    std::printf("  traced: %lld frames, 96 px across, the box moved: %.1f grey levels between the first and the last\n", frames(root + "/traced"), moved);
    c.check(started.value("ok").toBool() && started.value("total").toInt() == 3 && started.value("running").toBool() && !second.value("ok").toBool(),
            "sequence_render starts a job of three frames for one second at two a second, and refuses a second while it runs");
    c.check(frames(root + "/traced") == 3 && first.width() == 96 && moved > 1.0, "the three frames are there, as wide as asked, and the box has moved between the first and the last");
    c.check(b.graph().save() == before, "the scene is as it was after the render: the preview's copy put back");
    const QJsonObject status = call("sequence_render", {});
    c.check(status.value("ok").toBool() && !status.value("running").toBool() && status.value("done").toInt() == 3, "asked for nothing it answers running, done, total");

    // Resume: a frame that is gone is made again, the others are left as they were.
    const QDateTime stamp = QFileInfo(root + "/traced/frame_0001.png").lastModified();
    QFile::remove(root + "/traced/frame_0002.png");
    call("sequence_render", {{"folder", root + "/traced"}, {"width", 96}, {"samples", 1}, {"fps", 2}, {"resume", true}});
    finished();
    c.check(frames(root + "/traced") == 3 && QFileInfo(root + "/traced/frame_0001.png").lastModified() == stamp, "resume makes the missing frame and leaves the ones that are there");

    // As the window draws it: the frames of the view, without marks.
    call("sequence_render", {{"folder", root + "/window"}, {"traced", false}, {"fps", 2}});
    finished();
    const QImage view1(root + "/window/frame_0001.png"), view3(root + "/window/frame_0003.png");
    c.check(frames(root + "/window") == 3 && !view1.isNull() && difference(view1, view3) > 0.3, "the window's way: three frames of the view, and the box has moved between them");

    // Cancel: the job stops where it stands.
    call("sequence_render", {{"folder", root + "/cancelled"}, {"width", 96}, {"samples", 1}, {"fps", 120}});
    call("sequence_render", {{"cancel", true}});
    finished();
    c.check(!ops.animationRender()->running() && ops.animationRender()->done() < ops.animationRender()->total() && b.graph().save() == before,
            "cancel stops the job before the last frame, and the scene is as it was");
    QDir(root).removeRecursively();
    return c.failures;
}
