// The core's operations (ke::sceneOps - the API's core in kecore, src/scene/SceneOps.h) registered as the
// editor's own: the scene's queries, its edits, the actions and the assembly. One name means one thing in
// the window, in the console's Python (clients/python/kinetica) and for an agent. The editor adds only what a window has: objects a call does not
// name are the selection (an action's `ids`), a light goes over the selected object, a camera stands at
// the view's eye; after an action the window selects what it answered (the new shape, the copies) and
// says on its status line what the action switched on besides. Each edit is one undo step (transact).
#include "EditorOps.h"

#include "SceneBuilder.h"
#include "Viewport.h"
#include "scene/SceneOps.h"

#include <QMainWindow>
#include <QStatusBar>

#include <cmath>

using namespace ke;

// What the window adds to a call: its selection as `ids` (the active object last), a light over the
// selected object, a camera at the view's eye.
Value EditorOps::withWindow(const SceneOp& op, const QJsonObject& a) {
    Value args = coreValue(QJsonValue(a));
    if (op.takesIds && !args.has("ids")) args.set("ids", idsValue(builder_->orderedSelection()));
    if (op.name == "scene_add_light" && !args.has("at")) args.set("at", vectorValue(builder_->spawnTarget()));
    if (op.name == "scene_add_camera" && !args.has("eye")) {
        const QVector3D eye = view_->camera().eye();
        args.set("eye", vectorValue(Vector3(eye.x(), eye.y(), eye.z())));
    }
    return args;
}

void EditorOps::afterAction(const Value& answer) {
    if (answer.has("ids")) builder_->selectMany(idsArg(answer));
    if (auto* w = qobject_cast<QMainWindow*>(window_); w && answer.has("note")) w->statusBar()->showMessage(QString::fromStdString(answer["note"].text("")), 6000);
}

void EditorOps::addCoreOps() {
    for (const SceneOp& op : sceneOps()) {
        const QString name = QString::fromStdString(op.name), help = QString::fromStdString(op.help), args = QString::fromStdString(op.args);
        if (op.query) {
            addSync(name, help, args, [this, &op](const QJsonObject& a) {
                Value answer = Value::map();
                std::string why;
                return op.query(builder_->graph(), withWindow(op, a), answer, why) ? coreAnswerJson(answer) : error(QString::fromStdString(why));
            });
            continue;
        }
        addSync(name, help, args, [this, &op](const QJsonObject& a) {
            const Value args = withWindow(op, a);
            Value answer = Value::map();
            const bool moves = op.name == "scene_move" || op.name == "scene_turn"; // a goal moved: its solve for its card
            const SceneGraph before = moves ? builder_->graph() : SceneGraph();
            const QJsonObject reply = transact([&](SceneGraph& g) {
                std::string why;
                return op.edit(g, args, answer, why) ? coreAnswerJson(answer) : error(QString::fromStdString(why));
            });
            if (reply.value("ok").toBool()) afterAction(answer);
            if (reply.value("ok").toBool() && moves) builder_->noteGoalSolves(before);
            QJsonObject out = reply;
            out.insert("_args", coreJson(args)); // the journal keeps the ids and places the window filled in: a replay needs no window
            return out;
        });
    }
}
