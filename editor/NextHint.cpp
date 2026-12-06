// The hint of the next step (NextHint.h): the core's first guess after a shape a person made, a callout over it; Tab does it.
#include "NextHint.h"

#include "EditorOps.h"
#include "SceneBuilder.h"
#include "UiLanguage.h"
#include "Viewport.h"

#include <QAction>
#include <QJsonArray>
#include <QAbstractSpinBox>
#include <QApplication>
#include <QComboBox>
#include <QKeyEvent>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QTextEdit>

namespace {

const char* kDrawings = "next:"; // the hint's words, the forecast's path and its end
const QColor kInk(236, 238, 242);
constexpr size_t kForecastShapes = 400; // a scene this large is not forecast: its world costs as much to build as Play's

ke::Vector3 pointOf(const QJsonValue& v) {
    const QJsonArray p = v.toArray();
    return ke::Vector3(float(p.at(0).toDouble()), float(p.at(1).toDouble()), float(p.at(2).toDouble()));
}

// The words of a guess, by its rule; none: not shown.
QString wordsOf(const QString& note) { return note == "body" ? uiText("Kinetica", "Tab — добавить твёрдое тело") : QString(); }

} // namespace

NextHint::NextHint(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent)
    : QObject(parent), ops_(ops), builder_(builder), view_(view) {
    action_ = new QAction(view);
    action_->setObjectName("nextHint");
    action_->setEnabled(false);
    view->addAction(action_);
    qApp->installEventFilter(this); // Tab is the hint's wherever the keyboard is - a button of the bar had it after a click
    connect(action_, &QAction::triggered, this, &NextHint::take);
    ops->addListener([this](const QString& source, const QString& name, const QJsonObject&, const QJsonObject& answer, bool query) {
        if (query || taking_) return;
        if (source == "ui" && name == "scene_add" && answer.value("ok").toBool()) return offer(answer.value("id").toInt());
        const QString kind = ops_->kind(name);
        if (kind == "edit" || name == "sim_play") clear(); // the person went on: the guess is stale
    });
}

bool NextHint::eventFilter(QObject* watched, QEvent* event) {
    if (!action_->isEnabled() || (event->type() != QEvent::ShortcutOverride && event->type() != QEvent::KeyPress)) return QObject::eventFilter(watched, event);
    const auto* k = static_cast<QKeyEvent*>(event);
    if (k->key() != Qt::Key_Tab || (k->modifiers() & ~Qt::KeypadModifier) != Qt::NoModifier) return QObject::eventFilter(watched, event);
    auto* to = qobject_cast<QWidget*>(watched);
    if (!to || to->window() != view_->window()) return QObject::eventFilter(watched, event); // a dialog's Tab is its own
    const auto typing = [](const QWidget* w) { // a field being typed in walks to the next one, as Tab does in every form
        return qobject_cast<const QLineEdit*>(w) || qobject_cast<const QAbstractSpinBox*>(w) || qobject_cast<const QTextEdit*>(w) ||
               qobject_cast<const QPlainTextEdit*>(w) || (qobject_cast<const QComboBox*>(w) && static_cast<const QComboBox*>(w)->isEditable());
    };
    if (typing(to) || (to->parentWidget() && typing(to->parentWidget()))) return QObject::eventFilter(watched, event);
    event->accept(); // the hint's: no shortcut, no walk to the next button
    if (event->type() == QEvent::KeyPress) action_->trigger();
    return true;
}

void NextHint::offer(int after) {
    clear();
    QJsonObject ask{{"count", 1}};
    if (after) ask["id"] = after;
    const QJsonArray guesses = ops_->runNow("scene_suggest", ask).value("ops").toArray();
    if (guesses.isEmpty()) return;
    const QJsonObject call = guesses.first().toObject();
    const QString words = wordsOf(call.value("note").toString());
    const QJsonArray ids = call.value("args").toObject().value("ids").toArray();
    const ke::Entity* shape = ids.isEmpty() ? nullptr : ke::findEntity(builder_->graph(), uint32_t(ids.first().toInt()));
    if (words.isEmpty() || !shape) return;
    QString said = words;
    if (const int share = qRound(call.value("share").toDouble() * 100); share > 0)
        said += QString(uiText("Kinetica", " · так делают в %1 % случаев")).arg(share);
    // The forecast: Play's first second with the guess made, on a copy of the scene (sim_preview) - in words under the hint, and
    // as dots every 1/20 s along the path with a larger one where it ends.
    const QJsonObject made{{"op", call.value("op")}, {"args", call.value("args")}};
    const QJsonArray path = builder_->graph().entities.size() > kForecastShapes ? QJsonArray()
        : ops_->runNow("sim_preview", {{"ops", QJsonArray{made}}, {"ids", QJsonArray{int(shape->id)}}, {"time", 1}})
              .value("paths").toObject().value(QString::number(shape->id)).toArray();
    if (path.size() >= 2) {
        const ke::Vector3 from = pointOf(path.first()), to = pointOf(path.last());
        const float moved = float(ke::length(to - from)), drop = float(from.y - to.y);
        said += "\n" + (moved < 0.01f ? QString(uiText("Kinetica", "После Tab и пуска: останется на месте"))
                         : drop > 0.7f * moved ? QString(uiText("Kinetica", "После Tab и пуска: упадёт на %1 см")).arg(qRound(drop * 100))
                                               : QString(uiText("Kinetica", "После Tab и пуска: съедет на %1 см")).arg(qRound(moved * 100)));
        if (moved >= 0.01f) {
            Viewport::Drawing trail, end;
            for (const QJsonValue& p : path) trail.points.push_back(pointOf(p));
            trail.colour = QColor(kInk.red(), kInk.green(), kInk.blue(), 170), trail.size = 4;
            end.points = {to}, end.colour = kInk, end.size = 10;
            view_->setDrawing("next:path", std::move(trail));
            view_->setDrawing("next:path end", std::move(end));
        }
    }
    Viewport::Drawing d; // a callout: the words on a plate over the shape, a leader down to its top
    d.text = said;
    d.space = Viewport::Drawing::Space::Label;
    d.object = shape->id;
    const float top = 0.5f * shape->size.y;
    d.at = ke::Vector3(0.0f, top + 0.12f, 0.0f);
    d.leader = true;
    d.leaderPoint = ke::Vector3(0.0f, top, 0.0f);
    d.colour = kInk;
    d.background = QColor(20, 22, 28, 200);
    d.size = 11;
    view_->setDrawing("next:hint", std::move(d));
    call_ = call;
    action_->setText(words);
    action_->setEnabled(true);
}

void NextHint::clear() {
    call_ = {};
    action_->setEnabled(false);
    view_->clearDrawings(kDrawings);
}

void NextHint::take() {
    if (call_.isEmpty()) return;
    const QJsonObject call = call_;
    clear();
    taking_ = true;
    ops_->runNow(call.value("op").toString(), call.value("args").toObject()); // as the person's own call: a line, an undo step
    taking_ = false;
}
