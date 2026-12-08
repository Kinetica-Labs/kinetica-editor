#pragma once
// The hint of the next step: when a person has made a shape - by «Фигура ▾», the magnet «На грань» or the menu - the
// window asks the core what most likely comes next (scene_suggest, src/scene/Suggest.h) and shows the first guess as a
// callout over the shape - its words, how often the rule met the step made (share, from the journal), and what Play would
// then do in its first second (sim_preview on a copy: «упадёт на 90 см», dots along the path); Tab in the view does it, as one call of the API (a line of the journal and one undo step) -
// taken before the view's own keys (a magnet's Tab) and before Tab's walk through the window's fields. The next edit
// of the scene, play, or the step done takes it away. A guess with no words of its own (another shape: the core's
// step and mirrors) is not shown yet - on the journal those rules seldom met what a person did.
#include <QObject>
#include <QJsonObject>

class EditorOps;
class QAction;
class SceneBuilder;
class Viewport;

class NextHint : public QObject {
    Q_OBJECT
public:
    NextHint(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent);
    QAction* action() const { return action_; } // on while a hint stands; its text the hint's words

protected:
    bool eventFilter(QObject* watched, QEvent* event) override; // Tab in the view while a hint stands

private:
    void offer(int after);
    void clear();
    void take();

    EditorOps* ops_;
    SceneBuilder* builder_;
    Viewport* view_;
    QAction* action_ = nullptr;
    QJsonObject call_; // the guess shown: {op, args, note}
    bool taking_ = false;
};
