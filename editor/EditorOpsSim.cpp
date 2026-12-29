// Time and the view in the API (EditorOps.h): play, pause, stop, N frames stepped, the live state and the world's
// own operations (src/sim/WorldOps.h) put on the simulation's thread; a screenshot, framing, an agent's note in the
// console, and every button of the window by its text (what the UI can do, a script can).
#include "devices/Lens.h"
#include "TracedFrame.h"

#include <QThreadPool>
#include "EditorOps.h"
#include "ApiConsole.h"
#include "EditorRuntime.h"
#include "SceneBuilder.h"
#include "SimController.h"
#include "UiWindowSpace.h"
#include "PlotPanel.h"
#include "SequencerPanel.h"
#include "scene/Animation.h"
#include "SequencerViews.h"
#include "StereoPanel.h"
#include "SignalPanel.h"
#include "Viewport.h"
#include "api/Scene.h"
#include "scene/SceneGraph.h"
#include "sim/WorldOps.h"

#include <QAbstractButton>
#include <QAction>
#include <QApplication>
#include <QCoreApplication>
#include <QDialog>
#include <QDockWidget>
#include <QMenuBar>
#include <QDir>
#include <QFile>
#include <QImage>
#include <QJsonDocument>
#include <QJsonArray>
#include <QLabel>
#include <QMenu>
#include <QMetaObject>
#include <QPainter>
#include <QPointer>
#include <QTabBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QWidget>
#include <map>

using namespace ke;

namespace {

QJsonObject activateVisibleTab(QWidget* window, const QString& text) {
    QTabBar* selected = nullptr;
    int index = -1;
    for (QTabBar* bar : window->findChildren<QTabBar*>())
        if (bar->isVisible() && bar->isEnabled())
            for (int k = 0; k < bar->count(); ++k)
                if (bar->isTabEnabled(k) && bar->isTabVisible(k) && bar->tabText(k).remove('&') == text) {
                    if (selected) return EditorOps::error("more than one visible tab has text '" + text + "'");
                    selected = bar, index = k;
                }
    if (!selected) return EditorOps::error("no enabled action, button or tab '" + text + "'");
    selected->setCurrentIndex(index);
    return EditorOps::ok();
}

QJsonObject worldAnswer(bool done, const Value& value, const std::string& why) {
    return done ? coreAnswerJson(value) : EditorOps::error(QString::fromStdString(why));
}

} // namespace

// Where a screenshot goes: the file asked for, or a numbered one in the temporary folder.
static QString shotFile(const QJsonObject& a) {
    static int shots = 0;
    return a.contains("file") ? a.value("file").toString() : QDir::tempPath() + QString("/kinetica-shot-%1-%2.png").arg(QCoreApplication::applicationPid()).arg(++shots);
}

// The 3D view as the reference render draws it (render/RayTracer.h, TracedFrame.h): the frame the view shows now and the eye the view has now, traced at the size asked on a thread
// of the pool - the window goes on meanwhile - and the answer comes when the picture is saved.
void EditorOps::tracedPicture(const QJsonObject& a, const QString& file, const Reply& reply) {
    const TracedFrame job = tracedFrame(*view_, a.value("width").toInt(0), a.contains("samples") ? a.value("samples").toInt() : 16);
    if (!job.frame) return reply(error("nothing to trace yet: the scene has not been shown"));
    QThreadPool::globalInstance()->start([this, job, file, reply] {
        double seconds = 0;
        QString why;
        const QJsonObject answer = traceToFile(job, file, &seconds, &why)
                                       ? ok({{"file", file}, {"width", job.settings.width}, {"height", job.settings.height}, {"samples", job.settings.samples}, {"traced", true}, {"seconds", seconds}})
                                       : error(why);
        QMetaObject::invokeMethod(this, [reply, answer] { reply(answer); }, Qt::QueuedConnection);
    });
}

void EditorOps::addSimOps() {
    auto mode = [this] { return ok({{"mode", modeWord(builder_->mode())}}); };
    addSync("sim_play", "Run the scene (built from the graph); unset: the components' object fields that must be said and are not", "{}",
            [this, mode](const QJsonObject&) {
        if (runtime_->stopping()) return error("runtime is stopping");
        builder_->play();
        QJsonObject r = mode();
        if (const QStringList unset = builder_->unsetComponentFields(); !unset.isEmpty()) r.insert("unset", QJsonArray::fromStringList(unset));
        return r;
    });
    addSync("sim_pause", "Pause it", "{}", [this, mode](const QJsonObject&) { builder_->pause(); return mode(); });
    addHostSync("sim_stop", [this, mode](const QJsonObject&) { builder_->stop(); return mode(); });
    // Paused (built from the graph first when editing), then exactly N frames on the simulation's
    // thread; the answer is the state after them.
    addStepOp();
    addRecordOp();
    // The world's own operations (WorldOps.h): the edit mode answers each at once with no world, else the simulation's
    // thread does and the reply comes back to this one. The controllers' side of the observability contract: sensor_read
    // gives what the sensors read, never the truth beside it.
    for (const WorldOp& op : worldOps())
        add(QString::fromStdString(op.name), QString::fromStdString(op.help), QString::fromStdString(op.args), [this, &op](const QJsonObject& a, const Reply& reply) {
            const Value args = coreValue(a);
            const std::vector<ControllerObject>& controllers = builder_->graph().controllers; // here: the simulation's thread must not read the graph
            const uint32_t first = controllers.empty() ? 0 : controllers.front().id;
            if (builder_->editing()) {
                Value value = Value::map();
                std::string why;
                const bool done = op.run(nullptr, first, args, value, why);
                return reply(worldAnswer(done, value, why));
            }
            QPointer<EditorOps> self(this);
            ctrl_->post([self, reply, &op, first, args](Simulation& s) {
                Value value = Value::map();
                std::string why;
                const bool done = op.run(&s, first, args, value, why);
                QMetaObject::invokeMethod(qApp, [self, reply, done, value, why] {
                    if (self) reply(worldAnswer(done, value, why));
                }, Qt::QueuedConnection);
            }, op.name.c_str());
        });
    addStateOp();
}

// console_note: a line in the API console and nothing else - an agent's reasoning between its calls, so that
// whoever watches reads why it does what the lines under it do.
void EditorOps::addNoteOp() {
    addSync("console_note", "A line of an agent's reasoning in the API console, between its calls (changes nothing)", "{text: str}",
            [](const QJsonObject&) { return ok(); });
    // console_type: the call an agent is about to make, typed into the console's line first - filmed, it is seen written
    // before it runs (ke_editor_mcp.py --typing sends it before every call).
    add("console_type", "Types an operation's call into the API console's input line, letter by letter as a person types (at "
                        "most 1.2 s), and answers when it is typed; the call itself, sent next, shows in the log as entered "
                        "from that line - an agent filmed while it works is seen writing each call before it runs. Changes nothing",
        "{op: str, args?: {}}", [this](const QJsonObject& a, const Reply& reply) {
        const QString op = a.value("op").toString();
        if (op.isEmpty()) return reply(error("op: the operation whose call is typed"));
        if (!typer_) return reply(ok({{"typed", false}}));
        typer_(ApiConsole::pythonCall(op, a.value("args").toObject(), 120), [reply] { reply(ok({{"typed", true}})); });
    });
}

// The window as a person sees it: the window itself, then the application's other windows on it - dialogs, then open
// menus, then tooltips - painted where they stand (a dialog left out once hid that it held the keyboard). Drawn by the
// application, not read from the screen: the user's other programs on top are not in it (they were, and they are the
// user's), and a monitor gone to sleep does not blind it.
// The 3D view is put in again from its own framebuffer: a grab of the window leaves out what the view paints over its
// picture (the scene's name, the clock, «Схват: держит», the navigation cube, the HUD) - a newcomer's trial saw none of
// it - and the view's own child widgets (a bubble, a banner) go back on top of it.
static QImage wholeWindow(QWidget* window) {
    QImage image = window->grab().toImage();
    QPainter painter(&image);
    if (auto* view = window->findChild<Viewport*>(); view && view->isVisible()) {
        painter.drawImage(QRectF(view->mapTo(window, QPoint(0, 0)), QSizeF(view->size())), view->grabFramebuffer());
        for (QWidget* child : view->findChildren<QWidget*>(QString(), Qt::FindDirectChildrenOnly))
            if (child->isVisible()) painter.drawPixmap(child->mapTo(window, QPoint(0, 0)), child->grab());
        // What the window raised over the view (a list grown up out of a panel, «Ещё величины…») is over it in the picture
        // too: the view's pixels went in last and hid its top - a tester read a cut list as the window's own.
        const QRect seen(view->mapTo(window, QPoint(0, 0)), view->size());
        bool above = false;
        for (QObject* o : window->children()) { // stacking order: later is higher
            auto* w = qobject_cast<QWidget*>(o);
            if (!w || w->isWindow()) continue;
            if (w == view || w->isAncestorOf(view)) above = true;
            else if (above && w->isVisible() && w->geometry().intersects(seen)) painter.drawPixmap(w->pos(), w->grab());
        }
    }
    return image;
}

// The window's parts a picture can be of (view_screenshot part), by the words a person calls them.
static const std::pair<const char*, const char*> kParts[] = {
    {"view", ""}, {"toolbar", "createBar"}, {"tools", "toolShelf"}, {"inspector", "inspectorDock"}, {"sequencer", "sequencerDock"},
    {"plots", "resultsDock"}, {"console", "consoleDock"}, {"laboratory", "labDock"}};

// Where a widget stands in the window's picture, in its pixels (what ui_pointer space window takes) - a dialog's button
// where the picture draws the dialog over the window (seenWindow).
static QJsonObject placeIn(QWidget* window, QWidget* w, const QRect& r) {
    const double k = window->devicePixelRatioF();
    QWidget* top = w->window();
    const QPoint at = top == window ? w->mapTo(window, r.topLeft())
                                    : uiWindowOrigin(top) - window->mapToGlobal(QPoint()) + w->mapTo(top, r.topLeft());
    return QJsonObject{{"x", at.x() * k}, {"y", at.y() * k}, {"width", r.width() * k}, {"height", r.height() * k}};
}

// The window as a person sees it: its open menus and tooltips, and the hand where ui_pointer left it - an arrow.
static QImage seenWindow(QWidget* window, const QPoint& pointer) {
    QImage image = wholeWindow(window);
    QPainter painter(&image);
    const QPoint corner = window->mapToGlobal(QPoint(0, 0));
    for (QWidget* w : uiWindowLayers(window)) painter.drawPixmap(uiWindowOrigin(w) - corner, w->grab());
    if (pointer.x() >= 0) {
        const QPointF tip(pointer);
        const QPointF arrow[] = {tip, tip + QPointF(0, 17), tip + QPointF(4, 13), tip + QPointF(7, 20), tip + QPointF(10, 19),
                                 tip + QPointF(7, 12), tip + QPointF(12, 12)};
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(QPen(Qt::black, 1.2));
        painter.setBrush(Qt::white);
        painter.drawPolygon(arrow, 7);
    }
    return image;
}

void EditorOps::addViewOps() {
    addSync("view_screenshot", "A PNG of the 3D view (window: the whole window, panels too; screen: the window as a person sees it, its open "
                               "menus and tooltips painted where they stand and the hand where ui_pointer left it - drawn by the editor, never read from the screen, so no other "
                               "program's window is in it; "
                               "width: scaled to so many pixels across, smoothly; clean: without the text and the navigation cube over the view - "
                               "a picture for the documentation; marks: false - without the editor's own marks in the scene either (joints and their ties, "
                               "sensors, lights, cameras, the gizmo, the selection's outline): what a camera would film - what a plugin or an agent drew (view_draw) stays in both; view_frame {id} first puts an object in the middle of it; file: where to save it - none, a new file in the temporary folder, "
                               "named in the answer; a picture of the window answers where the view stands in it, `view` in its pixels; "
                               "part: one part of the window - the 3D view, the top bar, the tool shelf, a panel -, cut out of the window's picture; "
                               "traced: the 3D view as the reference render draws it - by tracing rays (soft shadows, the sky in the creases, mirrors on polished parts), "
                               "from the view's own eye, `width` across (the view's size if none), `samples` rays a pixel (16): seconds, not a frame; no marks, no overlay, "
                               "the window's own GL frame is not what it is made from)",
            "{file?: str, window?: bool, screen?: bool, width?: int, clean?: bool, marks?: bool, "
            "part?: 'view'|'toolbar'|'tools'|'inspector'|'sequencer'|'plots'|'console'|'laboratory', traced?: bool, samples?: int}",
            [this](const QJsonObject& a) {
        const QString file = shotFile(a);
        if (refresh_) refresh_();
        const bool clean = a.value("clean").toBool();
        std::vector<QWidget*> over; // the bar «an agent drives» and «Смотрю через»: words over the view, out of a clean picture
        for (const char* name : {"apiBanner", "cameraPicker"})
            if (QWidget* w = clean ? window_->findChild<QWidget*>(name) : nullptr; w && w->isVisible()) over.push_back(w);
        const bool marks = a.value("marks").toBool(true);
        if (clean) view_->setOverlayVisible(false);
        const bool hadMarks = view_->marksVisible(); // the person's own switch (view_show marks) comes back as it was
        if (!marks) view_->setMarksVisible(false), view_->setGizmoHidden(true);
        for (QWidget* w : over) w->hide();
        QWidget* part = nullptr; // one part of the window: cut out of its picture, the 3D view in it as it is drawn
        if (const QString want = a.value("part").toString(); !want.isEmpty()) {
            for (const auto& [word, name] : kParts)
                if (want == word) part = *name ? window_->findChild<QWidget*>(name) : static_cast<QWidget*>(view_);
            if (!part || !part->isVisible()) {
                for (QWidget* w : over) w->show();
                if (clean) view_->setOverlayVisible(true);
                if (!marks) view_->setMarksVisible(hadMarks), view_->setGizmoHidden(false);
                return error("the " + want + " is not shown now: open it first (ui_trigger its tab or button)");
            }
        }
        const bool whole = a.value("screen").toBool() || a.value("window").toBool() || part;
        QImage image = a.value("screen").toBool() ? seenWindow(window_, pointer_) : whole ? wholeWindow(window_) : view_->grabFramebuffer();
        if (part) {
            const QJsonObject r = placeIn(window_, part, part->rect());
            image = image.copy(QRect(int(r["x"].toDouble()), int(r["y"].toDouble()), int(r["width"].toDouble()), int(r["height"].toDouble())));
        }
        if (clean) view_->setOverlayVisible(true);
        if (!marks) view_->setMarksVisible(hadMarks), view_->setGizmoHidden(false);
        for (QWidget* w : over) w->show();
        const double logical = image.width() / image.devicePixelRatio(); // the window's own pixels: the view stands in them
        if (const int width = a.value("width").toInt(); width > 0 && width < image.width())
            image = image.scaledToWidth(width, Qt::SmoothTransformation);
        if (file.isEmpty() || !image.save(file)) return error("cannot save '" + file + "'");
        QJsonObject answer{{"file", file}, {"width", image.width()}, {"height", image.height()}};
        if (whole && !part && view_->isVisible()) { // where the 3D view stands in the picture, in its pixels
            const double k = image.width() / logical;
            const QPoint at = view_->mapTo(window_, QPoint(0, 0));
            answer["view"] = QJsonObject{{"x", at.x() * k}, {"y", at.y() * k}, {"width", view_->width() * k}, {"height", view_->height() * k}};
        }
        return ok(answer);
    });
    // A traced picture takes seconds: the same op, answering when the picture is made, rather than holding the window.
    Op& screenshot = ops_["view_screenshot"];
    screenshot.run = [this, grab = screenshot.run](const QJsonObject& a, const Reply& reply) {
        if (a.value("traced").toBool()) tracedPicture(a, shotFile(a), reply);
        else grab(a, reply);
    };
    addSync("view_set_quality", "How the 3D view is drawn: quick (the scene as it is, the lightest), beautiful (the same through the chain of shaders: occlusion in the "
            "creases, a glow round highlights, smooth edges - a few milliseconds of the card more) or wire (every body its edges only, no fill: what is inside "
            "and behind shows). The window's view only: a camera's picture and sensor_frame are "
            "never touched by it. Nothing given: only the answer. beautiful_ms: what the chain's passes took on the card last (0: not drawn that way yet)",
            "{quality?: 'quick'|'beautiful'|'wire'}", [this](const QJsonObject& a) {
        if (a.contains("quality")) {
            const QString word = a.value("quality").toString();
            static const std::map<QString, const char*> menu = {{"quick", "qualityQuick"}, {"beautiful", "qualityBeautiful"}, {"wire", "qualityWire"}};
            const auto it = menu.find(word);
            if (it == menu.end()) return error("quality: quick, beautiful or wire");
            QAction* action = window_->findChild<QAction*>(it->second);
            if (!action) return error("the window has no render quality choice");
            action->setChecked(true); // the menu's own choice, so the window and the API never disagree
        }
        static const char* words[] = {"quick", "beautiful", "wire"};
        return ok({{"quality", words[int(view_->renderQuality())]}, {"beautiful_ms", view_->beautifulMs()}});
    });
    addSync("view_frame", "Show the object (selected), or the whole scene without an id", "{id?: int}", [this](const QJsonObject& a) {
        if (a.contains("id")) builder_->select(uint32_t(a.value("id").toInt())), builder_->frameSelected();
        else builder_->frameAll();
        return ok();
    });
    // The transport of the Sequencer, ▶ and ■: reachable with its panel hidden, which a recording of the bare view needs.
    addSync("sequence_preview", "The Sequencer's preview, as its ▶ and ■: the active sequence played in the edit - its objects led along their tracks, a camera's place and "
            "lens too, the physics off. on: true plays from the playhead (from the start when it stands at the end), false stops; reverse: back, as ◀ - "
            "towards the start (from the end when it stands at the start); the panel may be hidden. Nothing given: only "
            "the answer - playing, and the playhead's time, s", "{on?: bool, reverse?: bool}", [this](const QJsonObject& a) {
        auto* panel = window_->findChild<SequencerPanel*>();
        if (!panel) return error("the window has no Sequencer");
        if (a.contains("on")) panel->setPreview(a.value("on").toBool(), a.value("reverse").toBool());
        const ke::SequenceObject* q = ke::activeSequence(builder_->graph());
        return ok({{"playing", panel->previewing()}, {"time", q ? double(q->time) : 0.0}});
    });
    // The Sequencer's view, as the wheel, the middle button and F set it: the window's state, no change of the scene.
    addSync("sequence_frame", "The Sequencer's view, as F, the wheel and the middle button set it, answered as it stands: from, to - the "
            "time in sight, s; fit - the whole sequence again and the values fitted (F); curves - one track's curves (the selected "
            "object's) or the tracks; range - the curves' values [low, high] from the bottom to the top ([]: fitted to the curve in "
            "sight). Nothing given: only the answer. The window's view, no change of the scene",
            "{from?: number, to?: number, fit?: bool, curves?: bool, range?: [number]}", [this](const QJsonObject& a) {
        auto* panel = window_->findChild<SequencerPanel*>();
        if (!panel) return error("the window has no Sequencer");
        if (a.contains("from") != a.contains("to")) return error("from and to come together: the time in sight, s");
        const double from = a.value("from").toDouble(), to = a.value("to").toDouble();
        if (a.contains("from") && !(from >= 0 && to > from)) return error("the time in sight: 0 <= from < to, s");
        const QJsonArray range = a.value("range").toArray();
        if (a.contains("range") && !(range.isEmpty() || (range.size() == 2 && range[1].toDouble() > range[0].toDouble())))
            return error("range: [low, high], low below high - or [] to fit it");
        if (a.value("fit").toBool()) panel->fitTime();
        if (a.contains("from")) panel->frameTime(from, to);
        if (a.contains("curves")) panel->setCurves(a.value("curves").toBool());
        if (a.contains("range")) range.isEmpty() ? panel->curvesView()->fitValues() : panel->curvesView()->setValueRange(range[0].toDouble(), range[1].toDouble());
        const sequencer::Axis in = panel->axis(panel->curvesView()->width());
        const std::array<double, 2> values = panel->curvesView()->valueRange();
        return ok({{"from", in.from}, {"to", in.from + in.span}, {"curves", panel->curvesShown()}, {"range", QJsonArray{values[0], values[1]}}});
    });
    // The plots' view as one value (PlotPanel::View): what the reader sees there - read, set, saved by name.
    const auto plotsAnswer = [this](PlotPanel* plots) {
        QJsonArray names;
        for (const QString& n : plots->layouts()) names.append(n);
        return ok({{"view", plots->viewJson()}, {"charts", plots->chartsJson()}, {"channels", plots->channelsJson()}, {"presets", names},
                   {"words", plots->viewWords()}});
    };
    addSync("plots_get", "The plots' view (Графики) as one value: view - {arrangement: overlay | lanes | normalized, whole_run, hidden: "
            "[chart keys], focus: a chart key alone in the whole width (\"\": all), time: {axis words: [from, to]} (\"\": the run's "
            "time), values: {chart key: [low, high]}}; charts - every chart: key, section, title, shown; channels - every quantity "
            "there is (plots_show puts it on a chart): id, name, unit, value now, shown; presets - the views saved "
            "by name (▤, «Раскладка»); words - what is not the plain view. The window's view, no change of the scene", "{}", [this, plotsAnswer](const QJsonObject&) {
        auto* plots = window_->findChild<PlotPanel*>();
        return plots ? plotsAnswer(plots) : error("the window has no plots");
    });
    addSync("plots_set", "The plots' view changed, in this order: reset - the plain view (the arrangement kept); view - the whole value "
            "as plots_get gives it (a part left out is the plain one); preset - a saved view by name; save - the view as it stands "
            "saved by name; delete - a saved view gone. Answered as plots_get. The window's view, no change of the scene",
            "{reset?: bool, view?: {…}, preset?: str, save?: str, delete?: str}", [this, plotsAnswer](const QJsonObject& a) {
        auto* plots = window_->findChild<PlotPanel*>();
        if (!plots) return error("the window has no plots");
        if (a.value("reset").toBool()) plots->resetView();
        if (a.contains("view")) {
            PlotPanel::View v;
            QString why;
            if (!PlotPanel::viewFrom(a.value("view").toObject(), &v, &why)) return error("view: " + why);
            plots->setView(v);
        }
        if (a.contains("preset") && !plots->loadLayout(a.value("preset").toString()))
            return error(QString("no preset «%1»; saved: %2").arg(a.value("preset").toString(), plots->layouts().join(", ")));
        if (a.contains("save")) {
            QString why;
            if (!plots->saveLayout(a.value("save").toString(), &why)) return error(why);
        }
        if (a.contains("delete") && !plots->deleteLayout(a.value("delete").toString()))
            return error(QString("no preset «%1»").arg(a.value("delete").toString()));
        return plotsAnswer(plots);
    });
    addSync("plots_show", "Quantities on the plots, by their ids (plots_get channels): each on the chart of its unit, or a new chart of "
            "its own; on false - off every chart. As «Ещё величины…» does. Answered as plots_get", "{channels: [str], on?: bool (true)}",
            [this, plotsAnswer](const QJsonObject& a) {
        auto* plots = window_->findChild<PlotPanel*>();
        if (!plots) return error("the window has no plots");
        QStringList known;
        for (const QJsonValue& c : plots->channelsJson()) known << c.toObject().value("id").toString();
        for (const QJsonValue& c : a.value("channels").toArray())
            if (!known.contains(c.toString())) return error(QString("no quantity «%1»: plots_get channels names them (a run measures them)").arg(c.toString()));
        for (const QJsonValue& c : a.value("channels").toArray()) {
            const std::string id = c.toString().toStdString();
            if (a.value("on").toBool(true)) plots->showChannel(id);
            else plots->setChannelShown(id, false);
        }
        return plotsAnswer(plots);
    });
    addSync("plots_watch", "Bodies and joints whose quantities the plots may show, measured from the next frame on, without selecting "
            "them: objects - the entity ids of bodies (each gives <name>/speed, centre y, height, contact force ...), joints - ids of joints "
            "(each freedom's <name>/<tx..rz> coordinate, target and effort). The scene must run (sim_play, then sim_step {frames: 1}); then "
            "plots_get channels names the quantities and plots_show puts them on a chart. A body or joint watched once stays watched until the "
            "scene is edited. Answers the names; unknown: ids that are no body or joint", "{objects?: [int], joints?: [int]}",
            [this](const QJsonObject& a) {
        if (builder_->editing()) return error("the scene is not running: sim_play first - quantities are measured from a run");
        QJsonArray objects, joints, unknown;
        for (const QJsonValue& v : a.value("objects").toArray()) {
            const QString label = watchBody_ ? watchBody_(v.toInt()) : QString();
            if (label.isEmpty()) unknown.append(v.toInt());
            else objects.append(QJsonObject{{"id", v.toInt()}, {"name", label}});
        }
        for (const QJsonValue& v : a.value("joints").toArray()) {
            const QString label = watchJoint_ ? watchJoint_(v.toInt()) : QString();
            if (label.isEmpty()) unknown.append(v.toInt());
            else joints.append(QJsonObject{{"id", v.toInt()}, {"name", label}});
        }
        return ok({{"objects", objects}, {"joints", joints}, {"unknown", unknown}});
    });
    addSync("sensor_frame", "A camera's picture - a stereo camera's pair - as it films the scene now - the editor's own picture of it, in the camera's own size: the left "
            "picture and the right as PNG files (the sensor's width and height, its baseline between the two lenses), and what a matcher needs "
            "with them: two ideal pinholes, already rectified - fx, fy, cx, cy (pixels, OpenCV's: the top left pixel's centre is 0, 0; focal_px is fx), "
            "baseline_m, fov_deg, and the left eye's pose in the world (left_position, left_rotation [w, x, y, z]: its x the optical axis, y to the "
            "left eye, z up; the right eye baseline_m along its -y). The same answer goes to <file>_camera.json. `sensor`: the id of a camera or a stereo "
            "sensor (scene_list kind sensor). truth: true also writes, for the left picture and for the one who verifies - never for a robot's input - "
            "the renderer's true depth of every pixel (<file>_depth.f32: float32, metres along the optical axis, rows from the top, 0: nothing "
            "drawn), its disparity fx B / Z (<file>_disparity.f32, pixels, 0 where the depth is) and seen: the pixels the right eye sees too - in "
            "its frame and not hidden there by something nearer (<file>_seen.png, 255 seen, 0 not). file: where to put them (prefix; none: the "
            "temporary folder). samples: odd, 1..7 (1) - each picture drawn samples x samples times finer and a pixel the mean of its block in "
            "linear light, as a sensor's pixel gathers its whole area; the truth stays at the pixels' centres. A camera (one lens, kind camera) "
            "answers the same with its one picture as left, its own pose as left_position and left_rotation and baseline_m 0; no right, no seen; "
            "its lens (scene word distortion, OpenCV's D) bends the picture as the lens would, and distortion gives D: 5 numbers [k1, k2, p1, "
            "p2, k3] (ROS' plumb_bob) or 8 with k4 k5 k6 (rational_polynomial); a pair: zeros - rectified. A camera with rectify (crop "
            "alpha 0..1) gives rectified too: the picture made straight again (<file>_rect.png) and its ideal camera fx fy cx cy. "
            "time: simulation seconds at exposure. Stereo only: raw writes packed top-down rgb8 (.rgb) instead of PNG and only left depth for truth. "
            "stereo overrides the centred pinhole pair for this exposure (no projector), retaining the sensor's pose.",
            "{sensor: int, truth?: bool, file?: str, samples?: int, raw?: bool, stereo?: {width: int, height: int, focal_px: number, baseline_m: number}}", [this](const QJsonObject& a) {
        const auto frame = view_->snapshot();
        const int id = a.value("sensor").toInt();
        const ke::SensorVis* found = nullptr;
        if (frame)
            for (const ke::SensorVis& s : frame->sensors)
                if (int(s.id) == id && (s.kind == 6 || s.kind == 11)) found = &s;
        if (!found) return error(QString("no camera sensor %1 in the scene - stereo or camera (scene_list kind sensor names them)").arg(id));
        ke::SensorVis s = *found;
        const bool mono = s.kind == 11; // one lens: the pair's left eye at the sensor itself
        if (mono) s.baseline = 0;
        QImage left, right;
        std::vector<float> depth, rightDepth;
        const bool truth = a.value("truth").toBool(false);
        const bool raw = a.value("raw").toBool(false);
        const int samples = a.value("samples").toInt(1);
        if (samples < 1 || samples > 7 || samples % 2 == 0) return error("samples is odd, 1..7");
        if (mono && (raw || a.contains("stereo"))) return error("raw and stereo require a stereo sensor");
        if (a.contains("stereo")) {
            const auto camera = a.value("stereo").toObject();
            const int w = camera.value("width").toInt(), h = camera.value("height").toInt();
            const double f = camera.value("focal_px").toDouble(), b = camera.value("baseline_m").toDouble();
            const double fov = 2 * std::atan2(0.5 * w, f) * 180 / M_PI;
            if (w < 1 || h < 1 || w > 4096 / samples || h > 4096 / samples || !(fov >= 1 && fov <= 170 && b > 0 && b <= 100))
                return error("stereo needs width and height (1..4096 including samples), focal_px (1..170 degrees) and baseline_m (0..100, positive)");
            s.width = w, s.height = h, s.cx = ke::Real((w - 1) / 2.0), s.cy = ke::Real((h - 1) / 2.0);
            s.fovDeg = ke::Real(fov);
            s.baseline = ke::Real(b);
            s.projector = false;
        }
        const ke::LensDistortion& lensModel = s.lens;
        QImage straight; // the picture made straight again (rectify): drawn from the same wide drawing by the rectified camera's K
        ke::LensDistortion::Rectified rect;
        if (mono && !lensModel.ideal()) { // a lens that bends: drawn wider by an ideal one, each pixel of the picture taken through the lens
            const double f = double(lensModel.focalFor(s.width, s.fovDeg));
            double reach[2] = {0, 0}; // how far the picture's border looks, in the ideal plane, across and down
            for (int k = 0; k <= 64; ++k)
                for (const auto& [u, v] : {std::pair<double, double>{k * (s.width - 1) / 64.0, 0}, {k * (s.width - 1) / 64.0, s.height - 1.0},
                                           {0, k * (s.height - 1) / 64.0}, {s.width - 1.0, k * (s.height - 1) / 64.0}}) {
                    ke::Real x, y;
                    lensModel.undistort(ke::Real((u - s.cx) / f), ke::Real((v - s.cy) / f), x, y);
                    if (std::isfinite(double(x)) && std::isfinite(double(y))) // a border pixel the lens has no ray for is left out
                        reach[0] = std::max(reach[0], std::abs(double(x))), reach[1] = std::max(reach[1], std::abs(double(y)));
                }
            ke::SensorVis wide = s;
            wide.width = std::clamp(int(std::ceil(2 * reach[0] * f)) + 3, s.width, 4 * s.width), wide.height = std::clamp(int(std::ceil(2 * reach[1] * f)) + 3, s.height, 4 * s.height);
            wide.fovDeg = ke::Real(2 * std::atan(0.5 * wide.width / f) * 180 / M_PI), wide.cx = ke::Real((wide.width - 1) / 2.0), wide.cy = ke::Real((wide.height - 1) / 2.0);
            QImage source, unused;
            std::vector<float> sourceDepth;
            if (!view_->renderStereo(wide, source, unused, truth ? &sourceDepth : nullptr, nullptr, samples))
                return error("the view could not draw the picture (no OpenGL, or nothing in the scene yet)");
            source = source.convertToFormat(QImage::Format_RGB888);
            const auto sample = [&](double su, double sv, uchar* to) { // bilinear in the wide drawing; black where it has nothing
                if (!std::isfinite(su) || !std::isfinite(sv) || su < -1 || sv < -1 || su > wide.width || sv > wide.height) return void(std::fill_n(to, 3, uchar(0)));
                const int u0 = std::clamp(int(std::floor(su)), 0, wide.width - 2), v0 = std::clamp(int(std::floor(sv)), 0, wide.height - 2);
                const double a = std::clamp(su - u0, 0.0, 1.0), b = std::clamp(sv - v0, 0.0, 1.0);
                for (int c = 0; c < 3; ++c) {
                    const auto px = [&](int x, int y) { return double(source.constScanLine(y)[3 * x + c]); };
                    to[c] = uchar(std::lround((1 - b) * ((1 - a) * px(u0, v0) + a * px(u0 + 1, v0)) + b * ((1 - a) * px(u0, v0 + 1) + a * px(u0 + 1, v0 + 1))));
                }
            };
            if (s.rectify >= 0) {
                rect = lensModel.rectified(s.width, s.height, ke::Real(f), s.cx, s.cy, s.rectify);
                straight = QImage(s.width, s.height, QImage::Format_RGB888);
                for (int v = 0; v < s.height; ++v)
                    for (int u = 0; u < s.width; ++u)
                        sample((u - double(rect.cx)) / double(rect.f) * f + wide.cx, (v - double(rect.cy)) / double(rect.f) * f + wide.cy, straight.scanLine(v) + 3 * u);
            }
            left = QImage(s.width, s.height, QImage::Format_RGB888);
            if (truth) depth.assign(size_t(s.width) * size_t(s.height), 0.0f);
            for (int v = 0; v < s.height; ++v)
                for (int u = 0; u < s.width; ++u) {
                    ke::Real x, y;
                    lensModel.undistort(ke::Real((u - s.cx) / f), ke::Real((v - s.cy) / f), x, y);
                    const double su = double(x) * f + wide.cx, sv = double(y) * f + wide.cy; // bilinear, as a lens blurs the in-between
                    if (!std::isfinite(su) || !std::isfinite(sv) || su < -1 || sv < -1 || su > wide.width || sv > wide.height) { // no ray: black
                        std::fill_n(left.scanLine(v) + 3 * u, 3, uchar(0));
                        continue;
                    }
                    const int u0 = std::clamp(int(std::floor(su)), 0, wide.width - 2), v0 = std::clamp(int(std::floor(sv)), 0, wide.height - 2);
                    const double a = std::clamp(su - u0, 0.0, 1.0), b = std::clamp(sv - v0, 0.0, 1.0);
                    uchar* out = left.scanLine(v) + 3 * u;
                    for (int c = 0; c < 3; ++c) {
                        const auto px = [&](int x, int y) { return double(source.constScanLine(y)[3 * x + c]); };
                        out[c] = uchar(std::lround((1 - b) * ((1 - a) * px(u0, v0) + a * px(u0 + 1, v0)) + b * ((1 - a) * px(u0, v0 + 1) + a * px(u0 + 1, v0 + 1))));
                    }
                    if (truth) depth[size_t(v) * size_t(s.width) + size_t(u)] = sourceDepth[size_t(std::clamp(int(std::lround(sv)), 0, wide.height - 1)) * size_t(wide.width) +
                                                                            size_t(std::clamp(int(std::lround(su)), 0, wide.width - 1))];
                }
        } else if (!view_->renderStereo(s, left, right, truth ? &depth : nullptr, truth && !raw ? &rightDepth : nullptr, samples))
            return error("the view could not draw the pair (no OpenGL, or nothing in the scene yet)");
        static int counter = 0;
        const QString base = a.contains("file") ? a.value("file").toString() : QDir::temp().filePath(QString("kinetica-stereo-%1-%2").arg(QCoreApplication::applicationPid()).arg(++counter));
        const double fx = double(s.lens.focalFor(s.width, s.fovDeg)), B = double(s.baseline);
        const ke::Vector3 eye = s.position + s.rotation.toMatrix3x3() * ke::Vector3(0, B / 2, 0); // the left eye: b/2 along the sensor's +y
        const QString suffix = raw ? ".rgb" : ".png";
        QJsonObject out{{"left", base + "_left" + suffix}, {"right", base + "_right" + suffix}, {"width", s.width}, {"height", s.height},
                        {"time", double(frame->time)},
                        {"baseline_m", B}, {"fov_deg", double(s.fovDeg)}, {"focal_px", fx}, {"fx", fx}, {"fy", fx}, {"cx", double(s.cx)}, {"cy", double(s.cy)}, {"samples", samples},

                        {"left_position", QJsonArray{double(eye.x), double(eye.y), double(eye.z)}},
                        {"left_rotation", QJsonArray{double(s.rotation.w), double(s.rotation.x), double(s.rotation.y), double(s.rotation.z)}}};
        QJsonArray D; // OpenCV's order; 8 only when the rational part is there
        const int count = s.lens.count() ? s.lens.count() : 5; // 4 a fisheye, 8 the rational model, else 5 (an ideal lens: zeros)
        for (int k = 0; k < count; ++k) D.append(double(s.lens.D[size_t(k)]));
        out["distortion"] = D;
        if (mono && s.rectify >= 0) { // the straight picture beside the raw one, as ROS' image_proc gives image_rect, and its camera
            if (straight.isNull()) straight = left, rect = {ke::Real(fx), s.cx, s.cy}; // an ideal lens: already straight
            if (!straight.save(base + "_rect.png")) return error("could not write the straight picture: " + base);
            out["rectified"] = QJsonObject{{"file", base + "_rect.png"}, {"fx", double(rect.f)}, {"fy", double(rect.f)}, {"cx", double(rect.cx)}, {"cy", double(rect.cy)}, {"alpha", double(s.rectify)}};
        }
        if (mono) out.remove("right");
        const auto saveEye = [raw](const QImage& image, const QString& path) {
            if (!raw) return image.save(path);
            const QImage rgb = image.convertToFormat(QImage::Format_RGB888);
            QFile file(path);
            if (rgb.isNull() || !file.open(QIODevice::WriteOnly)) return false;
            const int row = rgb.width() * 3;
            if (rgb.bytesPerLine() == row)
                return file.write(reinterpret_cast<const char*>(rgb.constBits()), rgb.sizeInBytes()) == rgb.sizeInBytes();
            for (int y = 0; y < rgb.height(); ++y)
                if (file.write(reinterpret_cast<const char*>(rgb.constScanLine(y)), row) != row) return false;
            return true;
        };
        if (!saveEye(left, out["left"].toString()) || (!mono && !saveEye(right, out["right"].toString()))) return error("could not write the pictures: " + base);
        if (truth && (mono || raw)) {
            QFile f(base + "_depth.f32");
            if (!f.open(QIODevice::WriteOnly) || f.write(reinterpret_cast<const char*>(depth.data()), qint64(depth.size() * sizeof(float))) != qint64(depth.size() * sizeof(float)))
                return error("could not write the truth: " + base);
            out["depth"] = base + "_depth.f32";
        } else if (truth) {
            const int w = s.width, h = s.height;
            std::vector<float> disparity(depth.size(), 0.0f);
            QImage seen(w, h, QImage::Format_Grayscale8);
            seen.fill(0);
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) {
                    const float z = depth[size_t(y) * size_t(w) + size_t(x)];
                    if (z <= 0) continue;
                    const double d = fx * B / z, at = x - d; // where the right eye sees the same point: the same row, d pixels to the left
                    disparity[size_t(y) * size_t(w) + size_t(x)] = float(d);
                    const int x0 = int(std::floor(at));
                    bool visible = false; // the right eye's nearest surface there is this one (either pixel about the point, within 1 % or 5 mm)
                    for (int xr = x0; xr <= x0 + 1; ++xr)
                        if (xr >= 0 && xr < w) {
                            const float zr = rightDepth[size_t(y) * size_t(w) + size_t(xr)];
                            visible = visible || (zr > 0 && std::abs(zr - z) < std::max(0.005f, 0.01f * z));
                        }
                    if (visible && at >= -0.5 && at <= w - 0.5) seen.scanLine(y)[x] = 255;
                }
            const auto writeFloats = [](const QString& file, const std::vector<float>& v) {
                QFile f(file);
                return f.open(QIODevice::WriteOnly) && f.write(reinterpret_cast<const char*>(v.data()), qint64(v.size() * sizeof(float))) == qint64(v.size() * sizeof(float));
            };
            if (!writeFloats(base + "_depth.f32", depth) || !writeFloats(base + "_disparity.f32", disparity) || !seen.save(base + "_seen.png"))
                return error("could not write the truth: " + base);
            out["depth"] = base + "_depth.f32", out["disparity"] = base + "_disparity.f32", out["seen"] = base + "_seen.png";
        }
        QFile camera(base + "_camera.json");
        if (!camera.open(QIODevice::WriteOnly) || camera.write(QJsonDocument(out).toJson()) < 0) return error("could not write " + base + "_camera.json");
        out["camera"] = base + "_camera.json";
        return ok(out);
    });
    addSync("ui_show_signals", "Show the inspector's scrolling list of stereo cameras and graph outputs. Filter by mode and text, "
            "scroll to a zero-based filtered index, focus camera/ID, node/ID or node/ID/PORT with key (empty returns to the list), or set a favourite with key and on. Returns mode, text, count and optional focused key.",
            "{mode?: 'all'|'cameras'|'values'|'favorites', text?: str, index?: int, key?: str, on?: bool}", [this](const QJsonObject& a) {
        auto* panel = window_->findChild<SignalPanel*>();
        auto* dock = window_->findChild<QDockWidget*>("inspectorDock");
        auto* tabs = window_->findChild<QTabWidget*>("inspectorTabs");
        if (!panel || !dock || !tabs) return error("missing signals inspector");
        const auto answer = panel->configure(a);
        if (!answer["ok"].toBool()) return answer;
        if (tabs->currentWidget() != panel || !panel->isVisible()) {
            tabs->setCurrentWidget(panel);
            dock->show();
            dock->raise();
        }
        return answer;
    });
    addSync("sensor_watch", "The «Стерео» panel, live: what the scene's stereo cameras see and the depth a matcher finds from it, the pair read back the way the "
            "window draws its frames - no files, the window never waits for it; a camera shows on it when its output is on (scene word depth). on: open "
            "it (true) or close it; truth: beside the depth the renderer's true depth of the left eye and where the estimate is off by more than 2 % - "
            "for the one who verifies, never a robot's input. Answers on, truth, fps (passes shown a second) and within: of the last pass with the "
            "truth, the share of estimated pixels within 2 % of it (-1: none yet). models: list depth sources without loading weights. "
            "grayscale: near white, far dark, missing black. model: a listed matcher word or stereo model path. engine: auto (default for a new model) or a built-in inference engine",
            "{on?: bool, truth?: bool, grayscale?: bool, models?: bool, model?: str, engine?: str}", [this](const QJsonObject& a) {
        auto* panel = window_->findChild<StereoPanel*>();
        auto* dock = window_->findChild<QDockWidget*>("stereoDock");
        if (!panel || !dock) return error("the window has no «Стерео» panel");
        const bool select = a.contains("model") || a.contains("engine");
        const bool list = a.value("models").toBool();
        if (select) {
            if ((a.contains("model") && !a.value("model").isString()) || (a.contains("engine") && !a.value("engine").isString()))
                return error("model and engine must be strings");
            QString why;
            if (!panel->selectDepthSource(a.value("model").toString(panel->depthSource()), a.value("engine").toString("auto"), why))
                return error(why);
        }
        if (a.contains("truth")) panel->showTruth(a.value("truth").toBool());
        if (a.contains("grayscale")) panel->setGrayscale(a["grayscale"].toBool());
        if (a.contains("on") || (!list && !a.contains("grayscale")) || select) {
            if (a.value("on").toBool(true)) dock->show(), dock->raise();
            else dock->hide();
        }
        QJsonObject out{{"on", dock->isVisible()}, {"truth", panel->truthShown()}, {"grayscale", panel->grayscale()}, {"fps", panel->fps()}, {"within", panel->within()}};
        if (list) out.insert("models", QJsonArray::fromStringList(panel->depthSources()));
        if (list || select) {
            out.insert("model", panel->depthSource());
            out.insert("engine", panel->engineWord());
        }
        return ok(out);
    });
    addSync("plots_clear", "The plots' recorded history erased, as «Очистить»: the charts stay, empty till the next numbers", "{}", [this](const QJsonObject&) {
        auto* plots = window_->findChild<PlotPanel*>();
        if (!plots) return error("the window has no plots");
        plots->clear();
        return ok();
    });
    addSync("plots_save", "The lines on the plots to a CSV file, as «Сохранить CSV»: the time and a column a line, with its name and unit",
            "{file: str}", [this](const QJsonObject& a) {
        auto* plots = window_->findChild<PlotPanel*>();
        if (!plots) return error("the window has no plots");
        const QString file = a.value("file").toString();
        if (!plots->writeVisibleCsv(file)) return error("could not write " + file);
        return ok({{"file", file}});
    });
    addSync("view_hud", "The performance plate in the view's lower left corner: the frames a second in large figures coloured by "
            "smoothness, the last two seconds of frame times, one frame's paint and the physics' step, the scene's speed against the "
            "wall clock, the renderer (a GPU or the processor). on: show or hide it; answers whether it shows and its numbers",
            "{on?: bool}", [this](const QJsonObject& a) {
        if (a.contains("on")) view_->setShowHud(a.value("on").toBool());
        if (auto* act = window_->findChild<QAction*>("actionHud")) act->setChecked(view_->showHud()); // the menu says what the view shows
        return ok({{"on", view_->showHud()}, {"fps", view_->liveFps()}, {"physics_hz", view_->physicsHz()}, {"paint_ms", double(view_->paintMs())},
                   {"gpu_ms", double(view_->gpuMs())}, {"gpu_shadow_ms", double(view_->gpuShadowMs())},
                   {"realtime", view_->realtime()}, {"renderer", view_->renderer()}});
    });
    addSync("view_debug", "Extra viewport layers, also in clean screenshots. Collider wireframes, contact dots and sensor signals "
                          "(lidar rays and hits, sonar beams, touch forces). stride samples every Nth lidar ray and hit, 1..256. "
                          "Independent of view_show and sensor settings. No arguments reads the current layers. Does not change sensor frames.",
            "{colliders?: bool, contacts?: bool, sensors?: bool, stride?: int}", [this](const QJsonObject& a) {
        auto layers = view_->debugLayers();
        if (!a.isEmpty()) {
            const int stride = a.value("stride").toInt(a.contains("stride") ? 0 : layers.stride);
            if (stride < 1 || stride > 256) return error("stride must be an integer from 1 to 256");
            layers.stride = stride;
            layers.colliders = a.value("colliders").toBool(layers.colliders);
            layers.contacts = a.value("contacts").toBool(layers.contacts);
            layers.sensors = a.value("sensors").toBool(layers.sensors);
            builder_->setCaptureColliders(layers.colliders, view_->snapshot().get());
            view_->setDebugLayers(layers);
        }
        return ok({{"colliders", layers.colliders}, {"contacts", layers.contacts},
                   {"sensors", layers.sensors}, {"stride", layers.stride}});
    });
    addSync("view_show", "What the view shows besides the scene, by kind: cards - what plugins and "
                         "agents stand in the frame (view_draw: a step's card, a title, an object's glow); labels - what they stand in "
                         "the scene (formulas, leaders, words over the parts, a plugin's lines); drawings - both; marks - the editor's "
                         "own marks (joints and their ties, sensors, lights, cameras, the selection's outline, colliders' "
                         "wireframes): off, the view is what a camera would film (the gizmo stays: it is the hand's); signals - the gate over what "
                         "sensors sense (a lidar's rays and dots, a sonar's beam, a pad's force): off, no sensor draws it; on, each draws what its "
                         "card has on, the marks on or off. The ruler and motion paths always shown. The tool "
                         "shelf's eyes. lens_grid - the world's angles every 10 degrees over the view, whatever it looks through: straight "
                         "for the editor's view and a scene camera, bent by a camera sensor's lens (the shelf's own group). Answers what shows",
            "{drawings?: bool, cards?: bool, labels?: bool, marks?: bool, signals?: bool, lens_grid?: bool}", [this](const QJsonObject& a) {
        if (a.contains("drawings")) view_->setCardsShown(a.value("drawings").toBool()), view_->setLabelsShown(a.value("drawings").toBool());
        if (a.contains("cards")) view_->setCardsShown(a.value("cards").toBool());
        if (a.contains("labels")) view_->setLabelsShown(a.value("labels").toBool());
        if (a.contains("marks")) view_->setMarksVisible(a.value("marks").toBool());
        if (a.contains("signals")) view_->setSignalsShown(a.value("signals").toBool());
        if (a.contains("lens_grid")) view_->setThroughLensGrid(a.value("lens_grid").toBool());
        // the shelf says what the view shows
        for (const auto& [name, on] : {std::pair{"toolDrawings", view_->cardsShown()}, {"toolLabels", view_->labelsShown()}, {"toolMarks", view_->marksVisible()},
                                       {"toolSignals", view_->signalsShown()}, {"toolLensGrid", view_->throughLensGrid()}})
            if (auto* act = window_->findChild<QAction*>(name)) act->setChecked(on);
        return ok({{"drawings", view_->cardsShown() && view_->labelsShown()}, {"cards", view_->cardsShown()}, {"labels", view_->labelsShown()},
                   {"marks", view_->marksVisible()}, {"signals", view_->signalsShown()}, {"lens_grid", view_->throughLensGrid()}});
    });
    addSync("ui_actions", "Every button and menu item of the window, a panel's own buttons, an open dialog's buttons and the visible tabs: text, name, on/off, and "
            "for what is shown - an open menu's items too - where it stands: x, y, width, height in the window's picture (the pixels view_screenshot window gives "
            "and ui_pointer space window takes): a hand finds it by its name, not by its looks; ui_trigger presses any of them by its text",
            "{}", [this](const QJsonObject&) {
        QJsonArray out;
        const auto entry = [](const QString& text, const QString& name, bool enabled, QJsonValue checked) {
            return QJsonObject{{"text", QString(text).remove('&')}, {"name", name}, {"enabled", enabled}, {"checked", checked}};
        };
        const auto placed = [this](QJsonObject e, QWidget* w, const QRect& r) {
            const QJsonObject at = placeIn(window_, w, r);
            for (auto it = at.begin(); it != at.end(); ++it) e.insert(it.key(), it.value());
            return e;
        };
        for (QAction* act : window_->findChildren<QAction*>()) {
            if (act->text().isEmpty() || act->isSeparator()) continue;
            QJsonObject e = entry(act->text(), act->objectName(), act->isEnabled(), act->isCheckable() ? QJsonValue(act->isChecked()) : QJsonValue());
            for (QObject* o : act->associatedObjects()) { // its button on a bar, when one shows - the bar's button, not the bar
                QWidget* w = qobject_cast<QWidget*>(o);
                if (auto* menu = qobject_cast<QMenu*>(o); menu && menu->isVisible() && menu != act->menu()) { // an item of an open menu (a submenu's too): where it is
                    const QPoint at = uiWindowOrigin(menu) - window_->mapToGlobal(QPoint()) + menu->actionGeometry(act).topLeft();
                    const double k = window_->devicePixelRatioF();
                    const QRect r = menu->actionGeometry(act);
                    for (const auto& [key, v] : {std::pair<const char*, double>{"x", at.x() * k}, {"y", at.y() * k}, {"width", r.width() * k}, {"height", r.height() * k}})
                        e.insert(key, v);
                    break;
                }
                if (auto* bar = qobject_cast<QMenuBar*>(o); bar && bar->isVisible() && bar->window() == window_) { // a menu's title: its own place
                    e = placed(e, bar, bar->actionGeometry(act));
                    break;
                }
                if (auto* bar = qobject_cast<QToolBar*>(o)) w = bar->widgetForAction(act);
                if (w && !qobject_cast<QMenu*>(w) && !qobject_cast<QToolBar*>(w) && w->isVisible() && w->window() == window_) {
                    e = placed(e, w, w->rect());
                    break;
                }
            }
            out.append(e);
        }
        for (QAbstractButton* b : window_->findChildren<QAbstractButton*>()) { // a panel's own (no action behind it), an open dialog's
            const auto* tool = qobject_cast<QToolButton*>(b);
            const bool mine = b->window() == window_ || qobject_cast<QDialog*>(b->window());
            if ((tool && tool->defaultAction()) || !b->isVisible() || !mine || (b->text().isEmpty() && b->toolTip().isEmpty())) continue;
            out.append(placed(entry(b->text().isEmpty() ? b->toolTip() : b->text(), b->objectName(), b->isEnabled(),
                                    b->isCheckable() ? QJsonValue(b->isChecked()) : QJsonValue()), b, b->rect()));
        }
        for (QTabBar* bar : window_->findChildren<QTabBar*>()) // the visible tabs: a panel's, the docks'
            for (int k = 0; bar->isVisible() && k < bar->count(); ++k)
                if (bar->isTabVisible(k))
                    out.append(placed(entry(bar->tabText(k), bar->objectName(), bar->isTabEnabled(k), QJsonValue(bar->currentIndex() == k)), bar, bar->tabRect(k)));
        return ok({{"actions", out}});
    });
    // A press that opens a dialog waiting for words (a name of a new script) answers at once with the dialog's question -
    // the caller types the answer (ui_type) and confirms it (ui_key Enter), as a person does; the press itself returns
    // only when the dialog closes. A tester waited on such a press for ever.
    add("ui_trigger", "Press a button or a menu item by its text or name (as ui_actions lists them), a plain panel button "
            "by its text or tooltip, or a visible tab by its text. A press that opens a dialog answers dialog {title, text}: "
            "type the answer with ui_type, confirm with ui_key Enter (Escape cancels)", "{text: str}",
        [this](const QJsonObject& a, const Reply& reply) {
        auto answered = std::make_shared<bool>(false);
        const auto answer = [reply, answered](const QJsonObject& r) {
            if (!std::exchange(*answered, true)) reply(r);
        };
        QPointer<QTimer> watch = new QTimer(window_);
        watch->setInterval(30);
        connect(watch, &QTimer::timeout, window_, [answer, watch] {
            auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            if (!dialog) return;
            QStringList words;
            for (const QLabel* l : dialog->findChildren<QLabel*>())
                if (l->isVisible() && !l->text().isEmpty()) words << l->text();
            answer(ok({{"dialog", QJsonObject{{"title", dialog->windowTitle()}, {"text", words.join(" ")}}}}));
            watch->deleteLater();
        });
        watch->start();
        const QJsonObject pressed = pressOrOpen(a.value("text").toString());
        if (watch) watch->deleteLater();
        answer(pressed);
    });
}

QJsonObject EditorOps::pressOrOpen(const QString& want) {
    if (want.isEmpty()) return error("text: the button's, item's or tab's words or name (ui_actions lists them)"); // "" begins every tooltip
    // A label such as Cylinder belongs to both Shape and Collider. The open menu owns the choice.
    if (auto* menu = qobject_cast<QMenu*>(QApplication::activePopupWidget())) {
        for (QAction* item : menu->actions())
            if (item->isEnabled() && !item->isSeparator() && !item->menu() &&
                (item->text().remove('&') == want || item->objectName() == want)) {
                menu->close();
                item->trigger();
                return ok();
            }
    }
    for (QAction* act : window_->findChildren<QAction*>())
        if (act->isEnabled() && (act->text().remove('&') == want || act->objectName() == want)) return act->trigger(), ok();
    for (QAbstractButton* b : window_->findChildren<QAbstractButton*>())
        if (b->isEnabled() && b->isVisible() && (b->text().remove('&') == want || b->objectName() == want || b->toolTip().startsWith(want))) {
            if (auto* tool = qobject_cast<QToolButton*>(b); tool && tool->menu() && tool->popupMode() == QToolButton::InstantPopup) {
                tool->menu()->popup(tool->mapToGlobal(QPoint(0, tool->height())));
                return ok();
            }
            return b->click(), ok();
        }
    return activateVisibleTab(window_, want);
}

// Bulk stepping is cancelled between frames by the runtime's independent atomic epoch.
void EditorOps::addStepOp() {
    addHost("sim_step", [this](const QJsonObject& a, const Reply& reply) {
        if (runtime_->stopping()) return reply(error("runtime is stopping"));
        if (builder_->editing() && !builder_->loadPaused()) return reply(error("the scene cannot be built"));
        if (builder_->mode() == SceneBuilder::Mode::Playing) builder_->pause();
        const int frames = framesArg(coreValue(a)); // 0: built, not stepped
        const bool state = coreValue(a)["state"].truth(true);
        const ke::Value until = coreValue(a)["until"];
        if (const std::string why = untilError(until); !why.empty()) return reply(error(QString::fromStdString(why)));
        const auto cancellation = runtime_->cancellationEpoch();
        const auto epoch = cancellation->load();
        // Through the simulation's loop, frame by frame: a plugin's on_tick answers each before the next (the lockstep);
        // `until` met before a frame ends the wait there, as a cancellation does.
        ctrl_->stepFrames(frames, [cancellation, epoch, until](const Simulation& s) { return cancellation->load() != epoch || untilMet(s, until); },
                          [this, reply, frames, state, until](Simulation& after, int completed) {
            QJsonObject answer = coreAnswerJson(stepAnswer(after, frames, completed, state));
            if (!until.isNull()) answer.insert("reached", untilMet(after, until));
            QMetaObject::invokeMethod(this, [this, reply, answer] {
                if (refresh_) refresh_();
                reply(answer);
            }, Qt::QueuedConnection);
        });
    });
}

void EditorOps::addStateOp() {
    addHost("sim_state",
        [this](const QJsonObject& a, const Reply& reply) {
        if (builder_->mode() == SceneBuilder::Mode::Edit) return reply(ok({{"mode", "edit"}}));
        Value ids = Value::list();
        for (const QJsonValue& v : a.value("ids").toArray()) ids.push(v.toInt());
        ctrl_->post([this, reply, ids](Simulation& s) {
            QJsonObject state = coreAnswerJson(liveState(s, ids));
            QMetaObject::invokeMethod(this, [this, reply, state]() mutable {
                state.insert("mode", modeWord(builder_->mode()));
                const auto t = ctrl_->timing();
                state.insert("frame_timing", QJsonObject{{"frames", t.frames}, {"frame_dt_ms", t.frameDtMs}, {"commands_ms", t.commandsMs},
                                                          {"controllers_ms", t.controllersMs},
                                                          {"controllers_late", ctrl_->late()}, // > 0: this run will not repeat itself
                                                          {"step_ms", t.stepMs}, {"step_max_ms", t.stepMaxMs}, {"publish_ms", t.publishMs},
                                                          {"commands_per_frame", t.commandsPerFrame}, {"slowest_command_ms", t.slowestCommandMs},
                                                          {"slowest_command", QString::fromStdString(t.slowestCommand)},
                                                          {"render_fps", double(view_->renderFps())}, {"physics_hz", view_->physicsHz()},
                                                          {"paint_ms", double(view_->paintMs())},
                                                          {"renderer", view_->renderer()}});
                reply(state);
            }, Qt::QueuedConnection);
        }, "sim_state");
    });
}
