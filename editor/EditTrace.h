#pragma once
// The trace of an edit: what an edit changed beyond what was asked - a link carried along by its joint (one it did not name), a
// shape a joint made a body or fixed (named or not: the joint was asked for, not the role) - glows for a moment in the view with one word over it, then fades; a refusal's words stand at the
// object it is about until the next edit; a joint whose frames part stands red at its point with how far, until it meets. The window compares the scene before and after the call (any caller: a button, the
// console, an agent), so no operation needs a word of its own for it: a CAD's «faces the last edit touched», and the
// reports that fade while an error stays. Undo, opening and the like name nothing and leave no trace. The drawings are
// the view's (Viewport::Drawing, the keys under "trace:"); NextHint (the next step's guess) is the forecast beside it.
#include "scene/SceneGraph.h"

#include <QObject>
#include <QJsonObject>

class EditorOps;
class QTimer;
class SceneBuilder;
class Viewport;

class EditTrace : public QObject {
    Q_OBJECT
public:
    EditTrace(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent);

private:
    void edited(const QString& op, const QJsonObject& args, const QJsonObject& answer);
    void fade();
    void status();

    SceneBuilder* builder_;
    Viewport* view_;
    QTimer* timer_;
    ke::SceneGraph last_; // the scene after the last edit: what the next one is compared with
    int tick_ = 0;
    std::vector<QString> keys_; // the trace's drawings now
};
