#pragma once
// The animation render: the Sequencer's active sequence played frame by frame into numbered PNG files (frame_0001.png, ...) - a sequence of pictures, the video made of them
// afterwards: a crash loses one frame, and `resume` goes on from the files that are there. Each frame is the scene at its time
// (SceneBuilder::previewSequence, which leaves the undo history alone) and its picture either traced by rays (TracedFrame.h, on a thread of the pool: seconds to minutes) or the
// window's own view without the editor's marks (the operation view_screenshot, at the view's size). One frame at a time with the event loop between, so the window stays alive.
// The scene is left as it was. A person's window shows the job as a progress dialog that blocks edits meanwhile (MainWindowShots.cpp); an edit an agent makes meanwhile is
// lost when the job ends, for the preview's copy of the scene is put back.
#include <QElapsedTimer>
#include <QObject>
#include <QString>

class EditorOps;
class SceneBuilder;
class Viewport;

struct RenderSettings {
    QString folder;
    bool traced = true;               // by rays; false: the frames of the window's view
    int width = 1920, samples = 16;   // of a traced frame
    double fps = 30;
    double from = 0, to = -1;         // seconds of the sequence; to < 0: its end
    bool resume = false;              // a frame whose file is there is not made again
};

class AnimationRender : public QObject {
    Q_OBJECT
public:
    AnimationRender(EditorOps* ops, SceneBuilder* builder, Viewport* view);
    QString start(const RenderSettings& settings); // empty: it runs; else why it does not
    void cancel();                                 // the frame in hand is finished, then it stops
    bool running() const { return running_; }
    int done() const { return done_; }             // frames made or skipped
    int total() const { return total_; }
    QString folder() const { return settings_.folder; }

signals:
    void progress(int done, int total, double secondsLeft); // secondsLeft < 0: not known yet
    void finished(bool ok, QString why);                    // why: empty when every frame is there, "cancelled", or what went wrong

private:
    void step();                       // the next frame: the scene at its time, then its picture
    void frameDone(const QString& why); // empty: the frame is written
    void finish(bool ok, const QString& why);
    QString fileOf(int frame) const;

    EditorOps* ops_;
    SceneBuilder* builder_;
    Viewport* view_;
    RenderSettings settings_;
    bool running_ = false, cancelled_ = false;
    int total_ = 0, done_ = 0, skipped_ = 0;
    QElapsedTimer clock_;
};
