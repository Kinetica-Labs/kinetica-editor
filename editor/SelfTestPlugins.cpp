// Plugins by hand (see SelfTest.h; the host: PluginHost.h, the Python side: clients/python/kinetica/plugin.py): a plugin.py in a
// folder of KE_PLUGINS starts and its commands come - a button of «Плагины» with its key; called, it lifts two selected
// cubes with two edits and one Ctrl+Z takes both back; its button opens the form of its field and runs with the value
// given; its panel - a tab of the inspector - runs it with the panel's field and shows the value it set; an error in a command answers with the author's file and line; the file saved, the plugin is back within a
// few seconds with its new words; a plugin that falls over at its line 3 says so on the status bar - and the editor goes on.
// A field that is an object of the scene - in a command's form, on a component's card -, and the controller's template.
// A plugin's panel - its charts, its words, a picture: SelfTestPluginPanels.cpp.
#include "CodeEditor.h"
#include "SelfTestSupport.h"

#include "EditorOps.h"
#include "MainWindow.h"
#include "PluginHost.h"
#include "Resources.h"
#include "PluginPanel.h"

#include <QAction>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonObject>
#include <QSettings>
#include <QJsonDocument>
#include <QApplication>
#include <QClipboard>
#include <QKeyEvent>
#include <QToolBar>
#include "scene/Assembly.h"
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPushButton>
#include <QTemporaryDir>
#include <QThread>
#include <QFileInfo>
#include <QInputDialog>
#include <QTimer>
#include <QToolButton>
#include <QTabWidget>
#include <QTreeWidget>

using namespace ke;
using namespace selftest;

namespace {

const char* kLifter = R"py(from kinetica.plugin import command, field, show, ui


@command(label="WORDS", key="Ctrl+Shift+U")
def lift(scene, height: float = field(0.1, unit="м", range=(-1.0, 1.0), label="На сколько")):
    ids = scene.ed.selection_get()["ids"]
    for i in ids:  # an edit an object: still one undo step
        scene.ed.scene_move(ids=[i], by=[0, height, 0])
    show(moved=len(ids))
    return {"moved": len(ids)}


@command(label="Ошибка")
def broken(scene):
    scene.ed.scene_add(shape="box")  # half built when it falls: the call taken back whole
    return 1 / 0


ui.panel("Подъём", ui.section("Выделенное", ui.number("height", 0.3, unit="м", range=(-1.0, 1.0), label="На сколько"),
                              ui.button(lift, "Поднять")), ui.value("moved", "Поднято", 0))
)py";



// A run's hooks (on_tick): a plugin that extends the physics holds a cube in the air - m g up over every frame -, a robot's
// controller turns a servo to 0.5 rad by robot_command's path; it ticks once a frame, before the next is stepped (the
// lockstep), sees its encoder's reading and no truth; the ticks are answered while the window's thread sleeps - the
// lockstep is the simulation's and the plugin's, over their own wire (RunHooks.h); Stop leaves the scene as authored and
// the journal without a line of what the ticks did.
void testRunHooks(Checker& c, SceneBuilder& b, EditorOps* ops, PluginHost* host, const QString& folder) {
    b.newScene();
    const auto id = [ops](const char* op, QJsonObject args) { return uint32_t(ops->runNow(op, args).value("id").toInt()); };
    const uint32_t cube = id("scene_add", {{"shape", "box"}, {"position", QJsonArray{2.0, 1.5, 0.0}}, {"size", QJsonArray{0.2, 0.2, 0.2}}, {"role", "rigid"}});
    const uint32_t drop = id("scene_add", {{"shape", "box"}, {"role", "rigid"}, {"position", QJsonArray{-0.8, 0.48, 0.0}},
                                           {"size", QJsonArray{0.2, 0.2, 0.2}}});
    const uint32_t platform = id("scene_add", {{"shape", "box"}, {"role", "collider"}, {"position", QJsonArray{-0.8, 0.15, 0.0}},
                                               {"size", QJsonArray{0.6, 0.3, 0.6}}});
    const uint32_t base = id("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.5, 0.0}}, {"size", QJsonArray{0.2, 0.2, 0.2}},
                                           {"role", "rigid"}, {"fixed", true}});
    const uint32_t arm = id("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.3, 0.5, 0.0}}, {"size", QJsonArray{0.4, 0.05, 0.05}}, {"role", "rigid"}});
    const uint32_t joint = id("assembly_actuator", {{"kind", "rotary"}, {"a", int(arm)}, {"b", int(base)}, {"axis", QJsonArray{0.0, 0.0, 1.0}}});
    ops->runNow("assembly_encoder", {{"joint", int(joint)}, {"reference", 0.0}});
    const float authored = float(findJoint(b.graph(), joint) ? findJoint(b.graph(), joint)->dof[DofRx].drive.target : -1);
    const QString file = folder + "/ticker/plugin.py";
    QDir().mkpath(folder + "/ticker");
    write(file, QString(R"py(import time

from kinetica.plugin import on_contact_begin, on_contact_stay, on_contact_end, on_play, on_stop, on_tick

phases = []
lifted = False


@on_contact_begin
@on_contact_stay
@on_contact_end
def floor_contact(scene, hit):
    global lifted
    if {DROP, PLATFORM} != {hit["a"], hit["b"]}:
        return
    phase = hit["phase"]
    assert scene.is_touching(hit["b"], hit["a"]) == (phase != "end")
    if not phases or phases[-1] != phase:
        phases.append(phase)
        if phase == "stay" and not lifted:
            lifted = True
            return {DROP: {"force": [0, 5000, 0]}}


ticks = 0
answered = []  # when each tick was answered, ms of the wall clock
frames = []  # the frame each tick's encoder reading is of (the frame the run starts from, none yet: its -1 ns rounds to 0)


@on_play
def start(scene):
    global ticks, lifted
    time.sleep(0.7)  # a slow start (imports, a model loaded): past the patience of a frame, not of the run's first
    ticks = 0
    answered.clear()
    lifted = False
    frames.clear()
    phases.clear()


turned = []


@on_tick(world=True)
def hold(scene, dt, bodies):
    turned.append(len(bodies[CUBE].get("rotation", [])) == 3)
    return {CUBE: {"force": [0, bodies[CUBE]["mass"] * 9.81, 0]}}


@on_tick
def control(scene, dt, sensors):
    global ticks
    ticks += 1
    answered.append(int(time.time() * 1000))
    frames.extend(round(s["sample_ns"] * 60e-9) for s in sensors.values() if s["kind"] == "encoder")
    if ticks == 5:
        kinds = sorted(s["kind"] for s in sensors.values())
        print("seen", kinds, "truth" in str(sensors))
    return {JOINT: {"target": 0.5}}


@on_stop
def stop(scene):
    print("phases", phases, "lifted", lifted)
    print("ticks", ticks)
    print("rotation", all(turned) and len(turned) > 0)
    print("frames", frames[:6], frames == list(range(len(frames))) and len(frames) > 10)
    print("answered", *answered)
)py").replace("CUBE", QString::number(cube)).replace("DROP", QString::number(drop)).replace("PLATFORM", QString::number(platform)).replace("JOINT", QString::number(joint)));
    QStringList printed;
    const auto heard = QObject::connect(host, &PluginHost::output, [&printed](const QString&, const QString& line) { printed << line; });
    host->start(true);
    waitUntil([&] { return host->ticking(); }, 10000);
    const auto journal = [ops] { return ops->runNow("journal_lines", {{"last", 500}}).value("lines").toArray(); };
    const QJsonArray journalWas = journal();
    const float y0 = findObject(b.graph(), cube)->position.y;
    QJsonObject stepped;
    ops->run("sim_step", {{"frames", 60}}, [&stepped](const QJsonObject& r) { stepped = r; }, "ui");
    QThread::msleep(1500); // the window's thread asleep, as in a paint that waits for the screen: the frames go on without it
    const qint64 awake = QDateTime::currentMSecsSinceEpoch();
    waitUntil([&] { return !stepped.isEmpty(); }, 20000);
    QJsonObject state;
    ops->run("sim_state", {}, [&state](const QJsonObject& r) { state = r; }, "ui");
    waitUntil([&] { return !state.isEmpty(); }, 5000);
    float y = 0, angle = 0;
    for (const QJsonValue& v : state.value("shapes").toArray())
        if (uint32_t(v.toObject().value("id").toInt()) == cube) y = float(v.toObject().value("position").toArray().at(1).toDouble());
    for (const QJsonValue& v : state.value("joints").toArray())
        if (uint32_t(v.toObject().value("id").toInt()) == joint) angle = float(v.toObject().value("angle").toDouble());
    b.stop();
    const bool told = waitUntil([&] { return printed.filter("answered ").size() > 0; }, 5000);
    QObject::disconnect(heard);
    const QString seen = printed.filter("seen").value(0), counted = printed.filter("ticks").value(0), frames = printed.filter("frames").value(0);
    // Ticks answered while the window's thread slept: a lockstep through that thread would answer one at most (the
    // first, posted before it fell asleep); a loaded machine answers fewer than all sixty, never none.
    int asleep = 0;
    for (const QString& t : printed.filter("answered ").value(0).split(' ', Qt::SkipEmptyParts).mid(1)) asleep += t.toLongLong() <= awake;
    // The lines the run added - those after the last one seen before it (the journal shows its last 500, so their
    // number says nothing once it is full): the run's own time, the window's selection and the journal's own snapshot
    // after a stop - nothing of the ticks.
    const QJsonArray journalNow = journal();
    qsizetype from = journalWas.isEmpty() ? 0 : journalNow.size();
    while (from > 0 && journalNow.at(from - 1) != journalWas.last()) --from;
    QStringList added;
    for (qsizetype k = from; k < journalNow.size(); ++k) added << journalNow.at(k).toObject().value("op").toString();
    const bool lines = std::all_of(added.begin(), added.end(), [](const QString& op) { return op == "sim_step" || op == "sim_stop" || op.startsWith("selection_") || op.startsWith("journal_"); });
    const float after = float(findJoint(b.graph(), joint)->dof[DofRx].drive.target);
    std::printf("  60 frames with the run's hooks: the cube %.4f -> %.4f m (held), the joint at %.3f rad (commanded 0.5); %s; %s; "
                "%d ticks answered while the window's thread slept; the journal + %s; the servo's authored "
                "target %.3f -> %.3f\n", double(y0), double(y), double(angle), qPrintable(seen), qPrintable(counted),
                asleep, qPrintable(added.join(", ")), double(authored), double(after));
    c.check(std::fabs(y - y0) < 0.01f, "a physics plugin's on_tick(world=True) pushes a body every frame: m g up holds a cube in the air");
    c.check(printed.filter("rotation").value(0) == "rotation True", "...and sees each body's rotation, to push it along its own axes");
    c.check(std::fabs(angle - 0.5f) < 0.05f && seen.contains("encoder") && seen.endsWith("False"),
            "a controller's on_tick sees its encoder's reading, not the truth, and turns the servo by its command");
    const QString contactTrace = printed.filter("phases ").value(0);
    std::printf("  %s\n", qPrintable(contactTrace));
    c.check(contactTrace.contains("'begin', 'stay', 'end'") && contactTrace.endsWith("True"), "scene contact hooks see begin/stay/end and a returned force lifts the cube");
    c.check(told && counted == "ticks 61", "the lockstep: one tick a frame - the starting one too -, before the next is stepped");
    const int late = state.value("frame_timing").toObject().value("controllers_late").toInt(-1);
    std::printf("  a start() of 0.7 s: frames gone on without the controllers' answer %d\n", late);
    c.check(late == 0, "a slow start() is waited for: the run's first frame goes on with its answer (the run repeats itself)");
    c.check(frames.endsWith("True"), "sim_step's run: the ticks see the frame it starts from, then each frame once, in order");
    // ▶ as a person presses it: the same - the frame it starts from first, no frame twice, none passed (the lockstep is set
    // before the simulation's thread is let run: a run repeats exactly)
    printed.clear();
    const auto heardPlay = QObject::connect(host, &PluginHost::output, [&printed](const QString&, const QString& line) { printed << line; });
    b.play();
    pump(1300); // the plugin's start() takes 0.7 s, waited for
    b.stop();
    const bool toldPlay = waitUntil([&] { return printed.filter("frames").size() > 0; }, 5000);
    QObject::disconnect(heardPlay);
    std::printf("  ▶ with the run's hooks: %s\n", qPrintable(printed.filter("frames").value(0)));
    c.check(toldPlay && printed.filter("frames").value(0).endsWith("True"), "▶: the ticks see the frame the run starts from, then each frame once, in order");
    c.check(asleep >= 10, "the lockstep does not pass through the window's thread: the ticks are answered while it sleeps");
    c.check(lines && std::fabs(after - authored) < 1e-6f, "Stop: the scene as authored, no journal line of what the ticks did");
    QDir(folder + "/ticker").removeRecursively();
}

// A plugin's component as a built-in one: it comes in «+ Добавить компонент», is added with its
// defaults in one undo step, draws its card from the plugin's fields and shows its handled fields as orange points on the
// shape; the radius point dragged by the mouse to 2 m sets the value - one edit, one journal line; the plugin gone, the
// card says so and the scene keeps the component's words to the bit.
void testComponents(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, EditorOps* ops, PluginHost* host, const QString& folder) {
    QDir().mkpath(folder + "/turbines");
    write(folder + "/turbines/plugin.py", R"py(from kinetica.plugin import component, field


@component(label="Ветряк")
class Turbine:
    radius = field(1.0, unit="м", range=(0.1, 5.0), label="Радиус", handle="radius")
    hub = field((0.0, 0.5, 0.0), label="Ступица", handle="point")
    power = field(100.0, unit="Вт", range=(0.0, 1000.0), label="Мощность")
)py");
    host->start(true);
    const bool declared = waitUntil([&] { return !b.componentType("turbines.turbine").isEmpty(); }, 10000);
    b.newScene();
    const uint32_t cube = uint32_t(ops->runNow("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.5, 0.0}}}).value("id").toInt());
    b.select(cube);
    pump(50);
    QMenu menu;
    b.fillAddMenu(&menu);
    QAction* add = nullptr;
    for (QAction* a : menu.actions())
        if (a->text() == "Ветряк") add = a;
    const size_t steps = b.undoTaken();
    if (add) add->trigger();
    pump(100);
    const Entity* e = findEntity(b.graph(), cube);
    const bool added = add && e && e->components.size() == 1 && e->components[0].type == "turbines.turbine" && b.undoTaken() == steps + 1;
    auto* tabs = w.findChild<QTabWidget*>("inspectorTabs");
    b.select(cube);
    if (tabs) tabs->setCurrentIndex(1);
    const auto activeCard = [&w]() -> QWidget* {
        for (auto* candidate : w.findChildren<QWidget*>("pluginComponent:turbines.turbine"))
            if (!candidate->isHidden()) return candidate;
        return nullptr;
    };
    std::vector<ShapeHandle> points = v->shapeHandles();
    int radius = -1;
    for (size_t i = 0; i < points.size(); ++i)
        if (points[i].plugin && points[i].label == "Радиус") radius = int(i);
    c.check(declared && added && points.size() == 2 && radius >= 0,
            "a plugin's component is added from «+ Добавить компонент» in one undo step and shows its handles");
    auto* tree = w.findChild<QTreeWidget*>("sceneList");
    const auto componentRows = tree ? tree->findItems("Ветряк (plugin.py)", Qt::MatchExactly | Qt::MatchRecursive)
                                    : QList<QTreeWidgetItem*>();
    c.check(componentRows.size() == 1 && componentRows.front()->parent() &&
                componentRows.front()->parent()->data(0, Qt::UserRole).toUInt() == cube &&

                !componentRows.front()->data(0, Qt::UserRole).isValid(),
            "the Scene tree shows the plugin component under its owner, its file at its name, without a scene object id");
    if (tabs && componentRows.size() == 1) {
        QSettings settings;
        const QVariant previous = settings.value("tools/codeEditor");
        settings.setValue("tools/codeEditor", folder + "/uninstalled-editor");
        b.refreshCodeEditorShortcuts();
        QTreeWidgetItem* row = componentRows.front();
        c.check(row->icon(1).isNull() && !row->icon(0).isNull() && row->toolTip(0).contains("uninstalled-editor"),
                "the Scene tree's component row has one icon - the file with its editor's mark - and names the configured editor");
        b.select(0);
        tabs->setCurrentIndex(0);
        tree->itemClicked(row, 1); // a missing editor fails without starting a process
        c.check(tabs->currentIndex() == 0 && b.selectedId() == 0,
                "the source shortcut leaves the Scene tab and object selection alone");
        tree->customContextMenuRequested(tree->visualItemRect(row).center());
        auto* menu = tree->findChild<QMenu*>("componentContextMenu");
        auto* launch = menu ? menu->findChild<QAction*>("componentContextOpenSource") : nullptr;
        auto* copy = menu ? menu->findChild<QAction*>("componentContextCopyPath") : nullptr;
        auto* properties = menu ? menu->findChild<QAction*>("componentContextProperties") : nullptr;
        c.check(menu && menu->isVisible() && launch && launch->text().contains("uninstalled-editor") &&
                    copy && properties && tabs->currentIndex() == 0 && b.selectedId() == 0,
                "a component menu names the editor and leaves the Scene tab and selection alone");
        if (copy) copy->trigger();
        c.check(QApplication::clipboard()->text() == folder + "/turbines/plugin.py",
                "the component menu copies the Python source path");
        if (properties) properties->trigger();
        pump(30); // the card moves under the tree of «Сцена» after the press
        c.check((tabs->currentIndex() == 1 || tabs->currentIndex() == 0) && b.inspectorPanel()->isVisible() && b.selectedId() == cube && activeCard(),
                "the Properties action opens the owner's component card");
        auto* card = activeCard();
        auto* open = card ? card->findChild<QPushButton*>("componentOpenSource") : nullptr;
        c.check(open && open->toolTip() == folder + "/turbines/plugin.py" &&
                    b.componentType("turbines.turbine").value("source_line").toInt() > 0,
                "the component inspector exposes the Python source file and line");
        if (menu) menu->hide();
        // «Настройки → Редактор кода…» offers the editors this computer has; a typed path the person set stays shown as typed.
        QStringList listed;
        QString shown;
        QTimer::singleShot(0, [&] {
            auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            auto* choice = dialog ? dialog->findChild<QComboBox*>("codeEditorChoice") : nullptr;
            for (int i = 0; choice && i < choice->count(); ++i) listed << choice->itemData(i).toString();
            if (choice) shown = choice->currentText();
            if (dialog) dialog->reject();
        });
        const bool changed = configureCodeEditor(&w);
        c.check(!changed && listed == installedCodeEditors() && shown == folder + "/uninstalled-editor",
                QString("the code editor dialog lists the %1 editors found (%2) and keeps the typed one; Cancel changes nothing")
                    .arg(listed.size()).arg(listed.join(", ")).toUtf8().constData());
        if (previous.isValid()) settings.setValue("tools/codeEditor", previous);
        else settings.remove("tools/codeEditor");
        b.refreshCodeEditorShortcuts();
        b.select(cube);
    }
    if (radius < 0) return;
    v->setFocusBox(AABB(Vector3(-3, -1, -3), Vector3(3, 2, 3)));
    v->frameScene();
    pump(100);
    points = v->shapeHandles();
    const ShapeHandle h = points[size_t(radius)];
    const QPointF from = v->pixelOf(h.centre + h.axis * h.reach), to = v->pixelOf(h.centre + h.axis * 2.0f);
    const size_t before = b.undoTaken();
    const auto setLines = [ops] {
        int n = 0;
        for (const QJsonValue& l : ops->runNow("journal_lines", {{"last", 500}}).value("lines").toArray()) n += l.toObject().value("op").toString() == "component_set";
        return n;
    };
    const int lines0 = setLines();
    sendMouse(v, QEvent::MouseMove, from, Qt::NoButton, Qt::NoButton);
    sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
    for (int i = 1; i <= 12; ++i) sendMouse(v, QEvent::MouseMove, from + (to - from) * (i / 12.0), Qt::NoButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
    pump(100);
    const int lines = setLines() - lines0;
    const QJsonObject listed = ops->runNow("component_list", {{"type", "turbines.turbine"}});
    const double now = listed.value("components").toArray().at(0).toObject().value("values").toObject().value("radius").toDouble();
    std::printf("  the orange radius point dragged to 2 m: radius %.3f m, %zu undo step(s), %d component_set line(s)\n", now,
                b.undoTaken() - before, lines);
    c.check(std::fabs(now - 2.0) < 0.03 && b.undoTaken() == before + 1 && lines == 1,
            "an orange point dragged sets its field: one edit, one undo step, one journal line");
    QDir(folder + "/turbines").removeRecursively();
    waitUntil([&] { return b.componentType("turbines.turbine").isEmpty(); }, 5000);
    b.select(0), b.select(cube);
    pump(100);
    QString note;
    if (auto* gone = activeCard())
        for (QLabel* l : gone->findChildren<QLabel*>()) note += l->text();
    const std::string text = b.graph().save();
    ke::SceneGraph back;
    std::string error;
    const size_t line = text.find("component turbines.turbine ");
    // Its line as written, the radius the mouse set (to the pixel it was dragged to), and the scene read back the same.
    const std::string words = line == std::string::npos ? std::string() : text.substr(line, text.find('\n', line) - line);
    const size_t at = words.find(" radius ");
    const double written = at == std::string::npos ? 0 : QByteArray::fromStdString(words.substr(at + 8)).split(' ').first().toDouble();
    const bool kept = std::fabs(written - 2.0) < 0.03 && back.load(text, error) && back.save() == text;
    std::printf("  the plugin gone: «%s»; the scene keeps its words %s: «%s»\n", qPrintable(note.left(80)), kept ? "yes" : "no", words.c_str());
    const auto unavailable = tree ? tree->findItems("turbines.turbine", Qt::MatchStartsWith | Qt::MatchRecursive)
                                  : QList<QTreeWidgetItem*>();
    c.check(note.contains("не запущен") && kept && unavailable.size() == 1,
            "its plugin gone, the card and the tree say so and the scene keeps the component to the bit");
}

// A plugin's tool and its pictures: «@command(tool=True)» is an orange button on the shelf; pressed, a click on the cube's
// top calls it with the point, the face's normal and the cube's id - its sphere stands 0.1 m over the face, one undo step;
// what it drew stays over the view, Esc leaves the tool. What on_tick draws is there while the scene plays, gone at Stop.
void testDrawAndTool(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, EditorOps* ops, PluginHost* host, const QString& folder) {
    QDir().mkpath(folder + "/marks");
    write(folder + "/marks/plugin.py", R"py(from kinetica.plugin import command, draw, field, on_tick


@command(label="Флажок", tool=True)
def flag(scene, point, normal, object, height=field(0.1, unit="м")):
    top = [point[i] + normal[i] * height for i in range(3)]
    scene.ed.scene_add(shape="sphere", name=f"флажок {object}", position=top, size=[0.05, 0.05, 0.05], role="collider")
    draw.line("флажок", [point, top])
    draw.label("где", top, f"объект {object}")


@on_tick
def mark(scene, dt, sensors):
    draw.points("такт", [(0, 2, 0)], size=10)
)py");
    host->start(true);
    QAction* tool = nullptr;
    waitUntil([&] { return (tool = w.findChild<QAction*>("plugin:marks_flag")) != nullptr; }, 10000);
    auto* shelf = w.findChild<QToolBar*>("toolShelf");
    const QList<QAction*> shelved = shelf ? shelf->actions() : QList<QAction*>();
    const qsizetype line = std::find_if(shelved.begin(), shelved.end(), [](QAction* a) { return a->objectName() == "pluginToolsLine"; }) - shelved.begin();
    const bool onShelf = tool && shelved.contains(tool) && !tool->icon().isNull() && line + 1 < shelved.size() && shelved[line]->isSeparator() &&
                         shelved[line + 1]->objectName().startsWith("plugin:") && shelved.indexOf(tool) > line; // a line parts them from the gizmo's tools
    b.newScene();
    const uint32_t cube = uint32_t(ops->runNow("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.5, 0.0}}, {"size", QJsonArray{1.0, 1.0, 1.0}}, {"role", "collider"}}).value("id").toInt());
    b.select(0);
    v->setFocusBox(AABB(Vector3(-2, 0, -2), Vector3(2, 2, 2)));
    v->frameScene();
    pump(100);
    if (tool) tool->trigger();
    pump(50);
    const bool taken = v->pluginTool() == "marks_flag" && tool && tool->isChecked();
    const size_t steps = b.undoTaken();
    const QPointF top = v->pixelOf(Vector3(0.1f, 1.0f, 0.1f));
    sendMouse(v, QEvent::MouseMove, top, Qt::NoButton, Qt::NoButton);
    sendMouse(v, QEvent::MouseButtonPress, top, Qt::LeftButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, top, Qt::LeftButton, Qt::NoButton);
    const Entity* sphere = nullptr;
    waitUntil([&] {
        for (const Entity& e : b.graph().entities)
            if (e.name.rfind("флажок", 0) == 0) sphere = &e;
        return sphere != nullptr;
    }, 10000);
    pump(100);
    const SceneObject* placed = sphere ? findObject(b.graph(), sphere->id) : nullptr;
    const Vector3 at = placed ? placed->position : Vector3(0.0f);
    const bool clicked = placed && std::fabs(at.y - 1.1f) < 0.01f && std::fabs(at.x - 0.1f) < 0.03f && sphere->name == "флажок " + std::to_string(cube) &&
                         b.undoTaken() == steps + 1;
    const bool drawn = v->hasDrawing("marks/флажок") && v->hasDrawing("marks/где");
    QKeyEvent esc(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(v, &esc);
    const bool left = v->pluginTool().isEmpty() && !tool->isChecked();
    std::printf("  the tool: on the shelf %s, taken %s; a click on the cube's top -> «%s» at %.3f %.3f %.3f (%zu undo step); drawn %s; "
                "Esc leaves it %s\n", onShelf ? "yes" : "no", taken ? "yes" : "no", sphere ? sphere->name.c_str() : "-", double(at.x),
                double(at.y), double(at.z), b.undoTaken() - steps, drawn ? "yes" : "no", left ? "yes" : "no");
    c.check(onShelf && taken && clicked && drawn && left, "a plugin's tool: an orange button on the shelf under a line, a click gives it the point, "
                                                          "the face's normal and the object - one undo step; its picture stays; Esc leaves it");
    waitUntil([&] { return host->ticking(); }, 5000);
    ops->runNow("view_draw", {{"key", "правка/метка"}, {"points", QJsonArray{QJsonArray{0, 1, 0}}}}); // a picture begun in the edit
    QJsonObject stepped;
    ops->run("sim_step", {{"frames", 5}}, [&stepped](const QJsonObject& r) { stepped = r; }, "ui");
    waitUntil([&] { return !stepped.isEmpty(); }, 20000);
    pump(50);
    const bool ticking = v->hasDrawing("marks/такт");
    ops->runNow("view_draw", {{"key", "правка/метка"}, {"points", QJsonArray{QJsonArray{0, 2, 0}}}}); // drawn anew while the run goes
    b.stop();
    pump(100);
    const bool kept = v->hasDrawing("правка/метка"); // begun in the edit: it stays the edit's
    ops->runNow("view_draw", {{"clear", true}, {"key", "правка/"}});
    const bool gone = !v->hasDrawing("marks/такт") && v->hasDrawing("marks/флажок");
    const QJsonObject agent = ops->runNow("view_draw", {{"key", "агент/путь"}, {"line", QJsonArray{QJsonArray{0, 0, 0}, QJsonArray{1, 1, 1}}}});
    const QJsonObject odd = ops->runNow("view_draw", {{"key", "агент/пары"}, {"segments", QJsonArray{QJsonArray{0, 0, 0}}}});
    // A ring and a box's edges are worked out by the operation itself - any client gets them, a plugin's draw.circle only
    // passes the words on: 48 sides closed at 2 m about y at the centre's height; twelve edges, a pair of points each.
    ops->runNow("view_draw", {{"key", "агент/кольцо"}, {"circle", QJsonObject{{"centre", QJsonArray{0, 1, 0}}, {"radius", 2.0}}}});
    ops->runNow("view_draw", {{"key", "агент/габарит"}, {"box", QJsonObject{{"centre", QJsonArray{0, 0.5, 0}}, {"size", QJsonArray{1, 1, 2}}}}});
    const Viewport::Drawing* ring = v->drawing("агент/кольцо");
    const Viewport::Drawing* edges = v->drawing("агент/габарит");
    bool round = ring && ring->strip.size() == 49 * 4;
    for (size_t k = 0; round && k < ring->strip.size(); k += 4)
        round = std::fabs(ring->strip[k + 1] - 1.0f) < 1e-5f && std::fabs(std::hypot(ring->strip[k], ring->strip[k + 2]) - 2.0f) < 1e-4f;
    bool boxed = edges && edges->segments.size() == 24 * 4;
    for (size_t k = 0; boxed && k < edges->segments.size(); k += 4)
        boxed = std::fabs(std::fabs(edges->segments[k]) - 0.5f) < 1e-6f && std::fabs(std::fabs(edges->segments[k + 1] - 0.5f) - 0.5f) < 1e-6f &&
                std::fabs(std::fabs(edges->segments[k + 2]) - 1.0f) < 1e-6f;
    const bool flat = !ops->runNow("view_draw", {{"key", "агент/ноль"}, {"circle", QJsonObject{{"centre", QJsonArray{0, 0, 0}}, {"radius", 0.0}}}}).value("ok").toBool();
    c.check(round && boxed && flat, "view_draw works out a ring (circle) and a box's twelve edges itself; a circle of no radius is refused");
    // A callout, as a drawing labels a part (ISO 128-22, ГОСТ 2.316): words hung from the cube with a leader line to a point
    // of it, in its own frame, ending in an arrow; a leader with no words or picture to start from, or an unknown end, refused.
    ops->runNow("view_draw", {{"key", "выноска/куб"}, {"text", "куб"}, {"object", int(cube)}, {"at", QJsonArray{0.6, 0.5, 0}},
                              {"leader", QJsonObject{{"point", QJsonArray{0, 0.1, 0}}, {"end", "arrow"}}}});
    const Viewport::Drawing* note = v->drawing("выноска/куб");
    const bool leader = note && note->leader && note->leaderEnd == Viewport::Drawing::End::Arrow && std::fabs(note->leaderPoint.y - 0.1f) < 1e-6f &&
                        !ops->runNow("view_draw", {{"key", "выноска/пусто"}, {"points", QJsonArray{QJsonArray{0, 0, 0}}}, {"leader", QJsonObject{}}}).value("ok").toBool() &&
                        !ops->runNow("view_draw", {{"key", "выноска/куда"}, {"text", "x"}, {"leader", QJsonObject{{"end", "крюк"}}}}).value("ok").toBool() &&
                        !ops->runNow("view_draw", {{"key", "выноска/где"}, {"text", "x"}, {"leader", QJsonObject{{"place", "наугад"}}}}).value("ok").toBool();
    ops->runNow("view_draw", {{"clear", true}, {"key", "выноска/"}});
    c.check(leader, "view_draw's leader: words with a line to a point of their object, ending in an arrow; refused without words or an unknown end");
    // The filmed agent's means: the part itself glows (a drawing of only an object and glow), words stand in the frame on a
    // plate as subtitles do; an object with nothing to draw and no glow, or a plate with no words, refused. console_type
    // types a call into the console's line and answers when it is typed.
    ops->runNow("view_draw", {{"key", "свет/куб"}, {"object", int(cube)}, {"glow", 0.8}});
    ops->runNow("view_draw", {{"key", "свет/строка"}, {"text", "Ставлю куб"}, {"space", "screen"}, {"place", QJsonArray{0.03, 0.95}},
                              {"background", QJsonArray{0, 0, 0, 0.7}}, {"glow", 0.5}, {"title", "Шаг 1"}, {"stroke", QJsonArray{0.3, 0.8, 1}}});
    const Viewport::Drawing* lit = v->drawing("свет/куб");
    const Viewport::Drawing* said = v->drawing("свет/строка");
    const bool glow = lit && lit->objectOnly() && std::fabs(lit->glow - 0.8f) < 1e-6f && said && said->space == Viewport::Drawing::Space::Screen &&
                      std::fabs(said->background.alphaF() - 0.7) < 0.01 && std::fabs(said->glow - 0.5f) < 1e-6f && said->title == "Шаг 1" &&
                      said->stroke.isValid() && !ops->runNow("view_draw", {{"key", "свет/заголовок"}, {"points", QJsonArray{QJsonArray{0, 0, 0}}}, {"title", "x"}}).value("ok").toBool() &&
                      !ops->runNow("view_draw", {{"key", "свет/ничего"}, {"object", int(cube)}}).value("ok").toBool() &&
                      !ops->runNow("view_draw", {{"key", "свет/подложка"}, {"points", QJsonArray{QJsonArray{0, 0, 0}}}, {"background", QJsonArray{0, 0, 0, 1}}}).value("ok").toBool();
    ops->runNow("view_draw", {{"clear", true}, {"key", "свет/"}});
    QJsonObject typedAnswer;
    QElapsedTimer typing;
    typing.start();
    ops->run("console_type", {{"op", "scene_list"}, {"args", QJsonObject{{"kind", "light"}}}}, [&](const QJsonObject& r) { typedAnswer = r; });
    const bool typed = waitUntil([&] { return !typedAnswer.isEmpty(); }, 3000) && typedAnswer.value("typed").toBool() && typing.elapsed() < 2000;
    c.check(glow && typed, "view_draw's glow lights an object itself and words, a plate stands behind words in the frame, a card's title and "
                           "edge over it (refused without anything to draw or without words); console_type types a call into the console and answers when typed");
    const bool api = agent.value("ok").toBool() && !odd.value("ok").toBool() && ops->runNow("view_draw", {{"clear", true}, {"key", "агент/"}}).value("cleared").toInt() == 3;
    QDir(folder + "/marks").removeRecursively();
    const bool withPlugin = waitUntil([&] { return !v->hasDrawing("marks/флажок"); }, 5000);
    std::printf("  on_tick's picture while playing %s, gone at Stop %s (the tool's stays; one begun in the edit, drawn anew in the run, "
                "stays %s); view_draw from the API %s; the plugin gone, its pictures too %s\n", ticking ? "yes" : "no", gone ? "yes" : "no",
                kept ? "yes" : "no", api ? "yes" : "no", withPlugin ? "yes" : "no");
    c.check(ticking && gone && kept && api && withPlugin, "on_tick draws while the scene plays, gone at Stop (a picture begun in the edit stays); view_draw for any client; a plugin's "
                                                  "pictures go with it");
}

// Where an object is in the world, its groups composed (worldPose).
Vector3 worldPosition(const SceneGraph& g, uint32_t id) {
    for (const Entity& e : g.entities)
        if (e.id == id) {
            Vector3 p;
            Quaternion q;
            worldPose(g, e, p, q);
            return p;
        }
    return Vector3(0.0f);
}

// A robot from URDF (plugins/io_formats, the editor's own plugin; examples/models/robot-arm/robot-arm.urdf): «Импорт…» lists the format, the
// import is one undo step - six links in a group, five joints, the root fixed, z up turned to y up (the upper arm's centre
// 0.4 m over the floor), the shoulder's limit written; Play, and the motors hold the arm up. A mesh found by package://
// stands where URDF puts its points: a 0.1 m cube from 0 to 0.1 on each axis has its centre at 0.05, 0.05, -0.05.
void testUrdf(Checker& c, QMainWindow& w, SceneBuilder& b, EditorOps* ops, PluginHost* host, const QString& folder) {
    QDir().mkpath(folder + "/io_formats");
    const QDir formats(resourceDir("plugins") + "/io_formats"); // every format's file: a new one (collada.py) needs no line here
    for (const QString& file : formats.entryList({"*.py"}, QDir::Files)) QFile::copy(formats.filePath(file), folder + "/io_formats/" + file);
    QDir().mkpath(folder + "/urdf"); // the old name, obsolete: it answers, it is no format and no button
    QFile::copy(resourceDir("plugins") + "/urdf/plugin.py", folder + "/urdf/plugin.py");
    QDir().mkpath(folder + "/kpkg/meshes");
    { // a binary STL: a cube from 0 to 0.1 m, twelve triangles
        QFile f(folder + "/kpkg/meshes/block.stl");
        f.open(QIODevice::WriteOnly);
        QByteArray head(80, 0);
        f.write(head);
        const int corner[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
        const int faces[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {2, 3, 7}, {2, 7, 6}, {1, 2, 6}, {1, 6, 5}, {0, 4, 7}, {0, 7, 3}};
        const quint32 n = 12;
        f.write(reinterpret_cast<const char*>(&n), 4);
        for (const auto& t : faces) {
            float v[12] = {0};
            for (int i = 0; i < 3; ++i)
                for (int k = 0; k < 3; ++k) v[3 + 3 * i + k] = 0.1f * float(corner[t[i]][k]);
            f.write(reinterpret_cast<const char*>(v), 48);
            f.write("\0\0", 2);
        }
    }
    write(folder + "/kpkg/block.urdf", R"(<robot name="block"><link name="block"><visual><geometry><mesh filename="package://kpkg/meshes/block.stl"/></geometry></visual><inertial><mass value="1"/></inertial></link></robot>)");
    host->start(true);
    waitUntil([&] { return !host->openerFor("x.urdf").isEmpty(); }, 10000);
    const bool listed = host->formats().contains("URDF — робот (*.urdf)") && host->openerFor("/a/B.URDF") == "io_formats_urdf_load" &&
                        host->formats().count("URDF — робот (*.urdf)") == 1;
    b.newScene();
    const size_t steps = b.undoTaken();
    const auto load = [&](const QString& path) { // a plugin's command answers when the plugin has
        QJsonObject answer;
        ops->run("io_formats_urdf_load", {{"path", path}}, [&answer](const QJsonObject& r) { answer = r; }, "ui");
        waitUntil([&] { return !answer.isEmpty(); }, 20000);
        return answer;
    };
    const QJsonObject made = load(resourceDir("examples") + "/models/robot-arm/robot-arm.urdf");
    const auto named = [&](const char* n) -> const Entity* {
        for (const Entity& e : b.graph().entities)
            if (e.name == n) return &e;
        return nullptr;
    };
    const Entity *base = named("base_link"), *upper = named("upper_arm"), *forearm = named("forearm");
    const SceneObject* up = upper ? findObject(b.graph(), upper->id) : nullptr;
    const Vector3 at = up ? up->position : Vector3(-9.0f);
    QString limits;
    for (const QString& line : ops->runNow("scene_get", {}).value("text").toString().split('\n'))
        if (line.contains("limit ")) limits += line.trimmed() + "; ";
    const bool built = made.value("links").toInt() == 6 && made.value("joints").toInt() == 5 && b.undoTaken() == steps + 1 && base &&
                       base->rigid.fixed && forearm && !forearm->rigid.fixed && std::fabs(at.y - 0.4f) < 1e-3f && std::fabs(at.x) < 1e-3f &&
                       std::fabs(at.z) < 1e-3f && limits.contains("limit rx lower -1.5 upper 1.5") && limits.contains("limit tx lower 0 upper 0.03");
    std::printf("  URDF: %s; listed %s; %d links, %d joints, %zu undo step; the upper arm at %.3f %.3f %.3f; %s\n",
                qPrintable(made.value("note").toString(made.value("error").toString())), listed ? "yes" : "no", made.value("links").toInt(),
                made.value("joints").toInt(), b.undoTaken() - steps, double(at.x), double(at.y), double(at.z), qPrintable(limits));
    c.check(listed && built, "a URDF arm: «Импорт…» lists the format; one undo step - six links in a group, five joints, the root fixed, "
                             "z up turned to y up, the limits written");
    QJsonObject stepped;
    ops->run("sim_step", {{"frames", 120}}, [&stepped](const QJsonObject& r) { stepped = r; }, "ui");
    waitUntil([&] { return !stepped.isEmpty(); }, 30000);
    QJsonObject state;
    ops->run("sim_state", {}, [&state](const QJsonObject& r) { state = r; }, "ui");
    waitUntil([&] { return !state.isEmpty(); }, 5000);
    float held = -1;
    for (const QJsonValue& v : state.value("shapes").toArray())
        if (forearm && uint32_t(v.toObject().value("id").toInt()) == forearm->id) held = float(v.toObject().value("position").toArray().at(1).toDouble());
    b.stop();
    pump(100);
    std::printf("  2 s of Play: the forearm's centre %.3f m (made at 0.750)\n", double(held));
    c.check(std::fabs(held - 0.75f) < 0.02f, "the imported arm holds itself up: its motors keep the pose it was made in");
    b.newScene();
    const QJsonObject block = load(folder + "/kpkg/block.urdf");
    const Entity* cube = named("block");
    const SceneObject* o = cube ? findObject(b.graph(), cube->id) : nullptr;
    const Vector3 p = o ? o->position : Vector3(-9.0f);
    std::printf("  a mesh by package://: %s; its centre %.3f %.3f %.3f, size %.3f\n", qPrintable(block.value("note").toString(block.value("error").toString())),
                double(p.x), double(p.y), double(p.z), cube ? double(cube->size.x) : -1.0);
    c.check(o && std::fabs(p.x - 0.05f) < 1e-3f && std::fabs(p.y - 0.05f) < 1e-3f && std::fabs(p.z + 0.05f) < 1e-3f && std::fabs(cube->size.x - 0.1f) < 1e-3f,
            "a URDF mesh (package://, binary STL) stands where its points are, at its own size");
    // Out and in again - a metamorphic check of the pair: the arm written to URDF and read back is the same arm, link by
    // link (the place of each, its joints and limits); «Экспорт…» lists the format; the scene is not changed by writing.
    {
        b.newScene();
        load(resourceDir("examples") + "/models/robot-arm/robot-arm.urdf");
        std::map<std::string, Vector3> first;
        for (const Entity& e : b.graph().entities)
            if (e.rigid.enabled) first[e.name] = worldPosition(b.graph(), e.id);
        const size_t stepsBefore = b.undoTaken();
        const QString out = folder + "/out/arm.urdf";
        QDir().mkpath(folder + "/out");
        QJsonObject saved;
        ops->run("io_formats_urdf_save", {{"path", out}}, [&saved](const QJsonObject& r) { saved = r; }, "ui");
        waitUntil([&] { return !saved.isEmpty(); }, 20000);
        const bool untouched = b.undoTaken() == stepsBefore;
        b.newScene();
        const QJsonObject again = load(out);
        double worst = 0;
        int matched = 0;
        for (const Entity& e : b.graph().entities)
            if (const auto it = first.find(e.name); e.rigid.enabled && it != first.end())
                worst = std::max(worst, double(length(worldPosition(b.graph(), e.id) - it->second))), ++matched;
        std::printf("  URDF out and in: %s; again %d links, %d joints; %d links matched, the worst place %.2g m; listed for «Экспорт…» %s\n",
                    qPrintable(saved.value("note").toString()), again.value("links").toInt(), again.value("joints").toInt(), matched, worst,
                    host->formats(true).contains("URDF — робот (*.urdf)") ? "yes" : "no");
        c.check(saved.value("ok").toBool() && untouched && host->formats(true).contains("URDF — робот (*.urdf)") &&
                    host->openerFor("x.URDF", true) == "io_formats_urdf_save",
                "«Экспорт…» lists URDF; writing it changes nothing in the scene");
        c.check(again.value("links").toInt() == 6 && again.value("joints").toInt() == 5 && matched == 6 && worst < 1e-3,
                "URDF out and in again is the same arm: six links each where it was (under 1 mm), five joints");
    }

    // A package out and in: the UR5e with its models in one .kpkg, opened from it - the same objects, every model found.
    {
        QJsonObject opened, packed, unpacked;
        ops->run("scene_open", {{"file", resourceDir("examples") + "/scenes/ur5e.kscene"}}, [&opened](const QJsonObject& r) { opened = r; }, "ui");
        waitUntil([&] { return !opened.isEmpty(); }, 20000);
        const size_t objects = b.graph().entities.size();
        const QString package = folder + "/out/ur5e.kpkg";
        ops->run("io_formats_kpkg_save", {{"path", package}}, [&packed](const QJsonObject& r) { packed = r; }, "ui");
        waitUntil([&] { return !packed.isEmpty(); }, 20000);
        b.newScene();
        ops->run("io_formats_kpkg_load", {{"path", package}}, [&unpacked](const QJsonObject& r) { unpacked = r; }, "ui");
        waitUntil([&] { return !unpacked.isEmpty(); }, 20000);
        int models = 0, found = 0;
        for (const Entity& e : b.graph().entities)
            if (e.shape == ShapeKind::Mesh) ++models, found += !entityLocalMesh(e, b.graph().baseDirectory).triangles.empty();
        std::printf("  package: %s; %s; %zu objects (were %zu), %d of %d models found\n", qPrintable(packed.value("note").toString()),
                    qPrintable(unpacked.value("note").toString()), b.graph().entities.size(), objects, found, models);
        c.check(packed.value("files").toInt() == models && host->formats(true).contains("Пакет Kinetica (*.kpkg)") &&
                    b.graph().entities.size() == objects && models >= 6 && found == models, // the UR5e: one model file a link
                "a .kpkg holds the scene and its models: out and in, the same objects, every model found from the package's folder");
        b.newScene();
    }

    // The old name still answers - forwarded, the same robot -, and it is no menu item.
    b.newScene();
    QJsonObject old;
    ops->run("urdf_load", {{"path", resourceDir("examples") + "/models/robot-arm/robot-arm.urdf"}}, [&old](const QJsonObject& r) { old = r; }, "ui");
    waitUntil([&] { return !old.isEmpty(); }, 20000);
    std::printf("  the obsolete urdf_load answered: %s\n", QJsonDocument(old).toJson(QJsonDocument::Compact).left(300).constData());
    c.check(old.value("links").toInt() == 6 && !action(w, "plugin:urdf_load"), "the obsolete urdf_load still answers, forwarding to io_formats; no button");
    QDir(folder + "/urdf").removeRecursively();
    QDir(folder + "/io_formats").removeRecursively();
}

} // namespace

// A field that is an object of the scene (field(ref="joint")): the tool an agent gets says the kind and that the field must
// be said; a call without it, or with an object of another kind, is refused - the second naming the joints there are;
// with a joint's id the command gets the joint itself; the button's form offers the scene's joints by name. On a
// component such a field is a list on its card: the encoder chosen there is kept as its id, one undo step.
// And «Контроллер робота» as «Новый плагин…» gives it: a servo with an encoder follows its wave by what the encoder reads.
void testSceneFields(Checker& c, QMainWindow& w, SceneBuilder& b, EditorOps* ops, PluginHost* host, const QString& folder) {
    b.newScene();
    const auto id = [ops](const char* op, QJsonObject args) { return uint32_t(ops->runNow(op, args).value("id").toInt()); };
    const uint32_t base = id("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.5, 0.0}}, {"size", QJsonArray{0.2, 0.2, 0.2}},
                                           {"role", "rigid"}, {"fixed", true}});
    const uint32_t arm = id("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.3, 0.5, 0.0}}, {"size", QJsonArray{0.4, 0.05, 0.05}}, {"role", "rigid"}});
    const uint32_t joint = id("assembly_actuator", {{"kind", "rotary"}, {"a", int(arm)}, {"b", int(base)}, {"axis", QJsonArray{0.0, 0.0, 1.0}}});
    const uint32_t encoder = id("assembly_encoder", {{"joint", int(joint)}, {"reference", 0.0}});
    const QString jointName = QString::fromStdString(findJoint(b.graph(), joint)->name);
    QDir().mkpath(folder + "/picker");
    write(folder + "/picker/plugin.py", R"py(from kinetica.plugin import command, component, field


@command(label="Чей сустав")
def whose(scene, joint=field(ref="joint", label="Сустав"), by: float = field(0.2, unit="рад")):
    """Says what it was given."""
    return {"given": type(joint).__name__, "id": joint.id, "servo": joint.servo}


@component(label="Следит")
class Watcher:
    encoder = field(ref="encoder", label="Энкодер")
    thrust = field(ref="force", label="Тяга 1")
)py");
    host->start(true);
    const bool came = waitUntil([&] { return action(w, "plugin:picker_whose") != nullptr && !b.componentType("picker.watcher").isEmpty(); }, 10000);
    QJsonObject schema;
    for (const QJsonValue& o : ops->runNow("ops_list", {}).value("ops").toArray())
        if (o.toObject().value("name") == "picker_whose") schema = o.toObject().value("schema").toObject();
    const QJsonObject said = schema.value("properties").toObject().value("joint").toObject();
    const bool told = said.value("type") == "integer" && !said.contains("default") && said.value("description").toString().contains("kind joint") &&
                      schema.value("required").toArray().contains("joint");
    const auto call = [&](const QJsonObject& args) {
        QJsonObject r;
        ops->run("picker_whose", args, [&r](const QJsonObject& a) { r = a; }, "ui");
        waitUntil([&] { return !r.isEmpty(); }, 5000);
        return r;
    };
    const QString none = call({}).value("error").toString(), other = call({{"joint", int(arm)}}).value("error").toString();
    const QJsonObject right = call({{"joint", int(joint)}});
    QString offered;
    int chosen = 0;
    QTimer::singleShot(400, [&w, &offered, &chosen] {
        for (QDialog* d : w.findChildren<QDialog*>("pluginForm")) {
            if (auto* box = d->findChild<QComboBox*>("pluginField_joint")) offered = QString("%1 of %2").arg(box->currentText()).arg(box->count()), chosen = box->currentData().toInt();
            d->reject();
        }
    });
    if (QAction* button = action(w, "plugin:picker_whose")) button->trigger();
    std::printf("  a field of a scene object: the tool says «%s», required %s; no joint: %s; a body for a joint: %s; the joint: %s %d; "
                "the form offers «%s»\n", qPrintable(said.value("description").toString()), told ? "yes" : "no", qPrintable(none), qPrintable(other),
                qPrintable(right.value("given").toString()), right.value("id").toInt(), qPrintable(offered));
    c.check(came && told && none.contains("joint") && other.contains("не «joint»") && other.contains(jointName) && right.value("ok").toBool() &&
            right.value("given").toString() == "Joint" && right.value("id").toInt() == int(joint) && right.value("servo").toBool(),
            "a field of a scene object: its kind in the tool's schema, a call without it or with another kind refused naming the joints, the command gets the joint itself");
    c.check(offered == jointName + " of 1" && chosen == int(joint), "its form offers the scene's joints by name and sends the chosen one's id");

    // On a component: a list on the card, «—» until one is chosen; the encoder chosen is kept as its id. «Заполнить по
    // именам» offers what the scene answers for sure - the force named as the field «Тяга 1" - not the encoder (on the joint,
    // not this body, its name not the field's), one undo step.
    const uint32_t thrust = id("scene_add_force", {{"shape", "directional"}, {"mode", "constant"}, {"body", int(arm)}});
    b.select(arm);
    ops->runNow("component_set", {{"id", int(arm)}, {"type", "picker.watcher"}});
    auto* view = w.findChild<Viewport*>();
    const QString refsKey = "status:refs " + QString::number(arm);
    const bool saidBefore = waitUntil([&] { return view && view->hasDrawing(refsKey); }, 2000); // over the arm, before ▶
    b.select(arm);
    pump(100);
    const QJsonObject played = ops->runNow("sim_play", {}); // Play with the two fields unchosen: it runs, and says what is missing
    const QJsonArray unset = played.value("unset").toArray();
    b.stop();
    b.select(arm);
    pump(100);
    std::printf("  Play with nothing chosen: %s\n", qPrintable(QJsonDocument(unset).toJson(QJsonDocument::Compact)));
    c.check(unset.size() == 2 && unset.at(0).toString().contains("«Энкодер»") && unset.at(1).toString().contains("«Тяга 1»"),
            "Play says which object fields a component must have chosen and has not (sim_play's unset)");
    auto* fill = w.findChild<QPushButton*>("componentFillByNames");
    const QString fillText = fill ? fill->text() : QString("no button");
    const size_t before = b.undoTaken();
    if (fill) fill->click();
    pump(150);
    const QJsonObject filled = ops->runNow("component_list", {{"type", "picker.watcher"}}).value("components").toArray().at(0).toObject().value("values").toObject();
    std::printf("  «%s» (the force «%s» %u): thrust %d, encoder %d, %zu undo step(s)\n", qPrintable(fillText),
                findObject(b.graph(), thrust) ? findObject(b.graph(), thrust)->name.c_str() : "-", thrust, filled.value("thrust").toInt(),
                filled.value("encoder").toInt(), b.undoTaken() - before);
    c.check(fill && fillText.endsWith(": 1") && filled.value("thrust").toInt() == int(thrust) && filled.value("encoder").toInt() == 0 &&
                b.undoTaken() == before + 1,
            "«Заполнить по именам» fills the object field the scene answers for sure (the force named as it), not a guess, one undo step");
    b.select(arm);
    pump(100);
    auto* card = w.findChild<QWidget*>("pluginComponent:picker.watcher");
    auto* list = card ? card->findChild<QComboBox*>() : nullptr;
    const QString items = list ? QString("%1 | %2").arg(list->itemText(0), list->count() > 1 ? list->itemText(1) : QString()) : QString("no list");
    const size_t steps = b.undoTaken();
    if (list && list->count() > 1) list->setCurrentIndex(1);
    pump(150);
    const QJsonObject kept = ops->runNow("component_list", {{"type", "picker.watcher"}}).value("components").toArray().at(0).toObject().value("values").toObject();
    std::printf("  on a component's card: «%s»; chosen: encoder %d kept (the scene's is %u), %zu undo step(s)\n", qPrintable(items),
                kept.value("encoder").toInt(), encoder, b.undoTaken() - steps);
    c.check(list && list->count() == 2 && list->itemText(0) == "—" && kept.value("encoder").toInt() == int(encoder) && b.undoTaken() == steps + 1,
            "a component's field of a scene object is a list of them on its card; the one chosen is kept as its id, one undo step");
    const bool goneAfter = waitUntil([&] { return view && !view->hasDrawing(refsKey); }, 2000);
    c.check(saidBefore && goneAfter, "a component's unchosen object fields are said in red over its object before ▶, and go when chosen");
    // A moving body with no joints and a controller (a drone): its card offers a goal; the cube made is its goal, at its
    // place, and the cube's card has the path by clicks.
    const uint32_t drone = id("scene_add", {{"shape", "box"}, {"position", QJsonArray{1.0, 0.6, 0.0}}, {"size", QJsonArray{0.2, 0.03, 0.2}}, {"role", "rigid"}});
    ops->runNow("component_set", {{"id", int(drone)}, {"type", "picker.watcher"}});
    b.select(drone);
    pump(100);
    auto* offer = w.findChild<QPushButton*>("addGoal");
    const bool goalOffered = offer && offer->isVisibleTo(&w) && offer->text().startsWith("Цель — куб");
    if (offer) offer->click();
    pump(100);
    const Entity* cube = entity(b, b.selectedId());
    auto* pathClicks = w.findChild<QPushButton*>("goalPathClicks");
    std::printf("  a drone-like body: the goal offered %s; the cube %u leads %u, %.3f m from it; the path by clicks shown %s\n", goalOffered ? "yes" : "no",
                cube ? cube->id : 0u, cube ? cube->goalOf : 0u, cube && entity(b, drone) ? double(length(cube->position - entity(b, drone)->position)) : -1.0,
                pathClicks && pathClicks->isVisibleTo(&w) ? "yes" : "no");
    c.check(goalOffered && cube && cube->goalOf == drone && length(cube->position - entity(b, drone)->position) < 1e-4f && pathClicks && pathClicks->isVisibleTo(&w),
            "a moving body with a controller and no joints is goalOffered a goal: the cube at its place leads it, its card has the path by clicks");
    QDir(folder + "/picker").removeRecursively();

    // The controller's template, as plugin_new writes it: the joint follows 0.3 sin(t) by its encoder.
    QFile source(resourceDir("clients/python") + "/kinetica/plugin_template_controller.py");
    source.open(QIODevice::ReadOnly);
    QDir().mkpath(folder + "/wave");
    write(folder + "/wave/plugin.py", QString::fromUtf8(source.readAll()).replace("PLUGIN_NAME", "wave"));
    host->start(true);
    const bool ticks = waitUntil([&] { return host->ticking(); }, 10000);
    QJsonObject stepped;
    ops->run("sim_step", {{"frames", 180}}, [&stepped](const QJsonObject& r) { stepped = r; }, "ui");
    waitUntil([&] { return !stepped.isEmpty(); }, 20000);
    double angle = 0;
    for (const QJsonValue& j : stepped.value("joints").toArray())
        if (uint32_t(j.toObject().value("id").toInt()) == joint) angle = j.toObject().value("angle").toDouble();
    const double wave = 0.3 * std::sin(stepped.value("time").toDouble());
    b.stop();
    std::printf("  the controller's template, 3 s: the joint at %.3f rad, its wave at %.3f\n", angle, wave);
    c.check(ticks && std::fabs(angle - wave) < 0.05, "«Контроллер робота» as it is made: a servo with an encoder follows its wave by what the encoder reads");
    QDir(folder + "/wave").removeRecursively();
    host->start(true);

    // «Скрипт» on the top bar for the arm, as a person makes it: a name; the file kachanie.py with its class,
    // plugin.py importing it, the component on the arm, its row «Качание (kachanie.py)»; at ▶ its template swings the joint
    // under the arm 0.5 sin(2π t / 2) - start, tick and stop as a game engine's script.
    QTimer::singleShot(300, [] {
        if (auto* d = qobject_cast<QInputDialog*>(QApplication::activeModalWidget())) d->setTextValue("Качание"), d->accept();
    });
    b.select(arm);
    pump(60);
    auto* addScript = w.findChild<QToolButton*>("scriptButton");
    if (auto* python = w.findChild<QAction*>("script_python")) python->trigger(); // «Скрипт ▾ → Python» on the top bar, in sight whatever tab shows
    const QString script = host->sceneScripts() + "/kachanie/kachanie.py"; // beside the scene: an unsaved one's folder
    const bool put = waitUntil([&] {
        const Entity* e = entity(b, arm);
        return e && !b.componentType("kachanie.kachanie").isEmpty() &&
               std::any_of(e->components.begin(), e->components.end(), [](const PluginComponent& k) { return k.type == "kachanie.kachanie"; });
    }, 15000);
    auto* tree = w.findChild<QTreeWidget*>("sceneList");
    const bool row = tree && !tree->findItems("Качание (kachanie.py)", Qt::MatchExactly | Qt::MatchRecursive).isEmpty();
    std::vector<std::pair<double, double>> track; // (time, the joint's angle) every 5 frames over 5 s
    for (int k = 0; k < 60; ++k) {
        QJsonObject swung;
        ops->run("sim_step", {{"frames", 5}}, [&swung](const QJsonObject& r) { swung = r; }, "ui");
        waitUntil([&] { return !swung.isEmpty(); }, 20000);
        for (const QJsonValue& j : swung.value("joints").toArray())
            if (uint32_t(j.toObject().value("id").toInt()) == joint) track.emplace_back(swung.value("time").toDouble(), j.toObject().value("angle").toDouble());
    }
    b.stop();
    std::vector<double> ups; // the times it crosses zero going up: one period apart
    double most = 0;
    for (size_t k = 1; k < track.size(); ++k) {
        most = std::max(most, std::fabs(track[k].second));
        if (track[k - 1].second < 0 && track[k].second >= 0)
            ups.push_back(track[k - 1].first + (track[k].first - track[k - 1].first) * -track[k - 1].second / (track[k].second - track[k - 1].second));
    }
    const double period = ups.size() >= 2 ? (ups.back() - ups.front()) / double(ups.size() - 1) : 0;
    const double at = period, swing = most;
    std::printf("  «Новый скрипт…»: %s %s, on the arm %s, its row %s; 5 s: the joint swings with a period of %.3f s (the field: 2), up to %.3f rad (0.5)\n",
                qPrintable(script), QFileInfo::exists(script) ? "made" : "missing", put ? "yes" : "no", row ? "yes" : "no", at, swing);
    c.check(addScript && addScript->isVisibleTo(&w) && addScript->menu() && QFileInfo::exists(script) && put && row && std::fabs(at - 2.0) < 0.1 && std::fabs(swing - 0.5) < 0.1,
            "«Скрипт ▾ → Python» on the top bar: kachanie.py made in the run's own folder, the component on the arm and named with its file, its template swings the joint at ▶");
    // A script's @button: a button on its object's card and an operation - pressed by a hand or a call alike, on the object.
    b.select(arm);
    pump(30);
    auto* press = w.findChild<QPushButton*>("componentButton:kachanie_kachanie_which");
    QJsonObject pressed;
    ops->run("kachanie_kachanie_which", {{"object", int(arm)}}, [&pressed](const QJsonObject& r) { pressed = r; }, "ui");
    waitUntil([&] { return !pressed.isEmpty(); }, 15000);
    c.check(press && press->text() == "Какой сустав?" && pressed.value("ok").toBool(),
            QString("a script's @button is a button on its object's card (%1) and an operation: %2")
                .arg(press ? press->text() : "none", QString::fromUtf8(QJsonDocument(pressed).toJson(QJsonDocument::Compact))).toUtf8().constData());
    // A script is the scene's, not an extension of the editor: no «Плагины» entry; saved, it goes beside the scene's file
    // (<scene>.scripts/) and runs from there - the component on the arm keeps its type.
    QString error;
    const QString saved = QFileInfo(host->userFolder()).absolutePath() + "/script-scene/Качели.kscene";
    QDir().mkpath(QFileInfo(saved).absolutePath());
    const bool listed = w.findChild<QMenu*>("pluginMenu:kachanie") != nullptr;
    const bool wrote = b.saveFile(saved, error);
    const QString moved = QFileInfo(saved).absolutePath() + "/Качели.scripts/kachanie/kachanie.py";
    const bool runs = waitUntil([&] { return !b.componentType("kachanie.kachanie").isEmpty() && host->sceneScripts().endsWith("Качели.scripts"); }, 15000);
    c.check(!listed && wrote && QFileInfo::exists(moved) && !QFileInfo::exists(script) && runs,
            QString("a scene's script has no «Плагины» entry (%1); saved, it moves beside the scene - %2 %3 - and runs from there (%4)")
                .arg(listed ? "listed" : "none", moved, QFileInfo::exists(moved) ? "there" : "missing", runs ? "yes" : "no").toUtf8().constData());
    b.newScene();
    QDir(QFileInfo(saved).absolutePath()).removeRecursively();
}

// A plugin's folder made while the editor runs is not seen by itself: plugin_scan starts it. With a folder - a plugins'
// repository - that folder is added to the ones looked through and remembered (the test puts the settings back);
// a folder there is not is refused. plugin_list says where plugins are looked for.
// A filled picture (view_draw's fill), a component's typed line and @on_change, as a plugin of signs or of formulas uses
// them. The picture belongs to its object: painted over it at its place, moved with it, and a click on it takes the
// object; one lies in the world in the view's perspective, one stands in the frame. A line typed in the component's card
// is one edit, and the plugin, told that its components changed, draws anew - as it does after an undo and when the
// component is taken off.
void testFillAndChange(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, EditorOps* ops, PluginHost* host, const QString& folder) {
    QDir().mkpath(folder + "/signs");
    write(folder + "/signs/plugin.py", R"py(from kinetica.plugin import component, draw, field, on_change

drawn = set()


@component(label="Знак")
class Sign:
    word = field("a", label="Слово")
    size = field(5.0, unit="%", range=(1.0, 50.0), label="Размер")


@on_change
def redraw(scene):
    keys = set()
    for id, values in Sign.instances(scene):
        key = f"{id}/{values['word']}"
        draw.fill(key, ["M -1 -0.5 L 1 -0.5 L 1 0.5 L -1 0.5 Z"], object=id, at=(0, 0.5, 0), space="label", scale=values["size"] / 100)
        keys.add(key)
    for gone in drawn - keys:
        draw.clear(gone)
    drawn.clear()
    drawn.update(keys)
)py");
    host->start(true);
    const bool declared = waitUntil([&] { return !b.componentType("signs.sign").isEmpty(); }, 10000);
    b.newScene();
    const uint32_t cube = uint32_t(ops->runNow("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.5, 0.0}}}).value("id").toInt());
    v->setFocusBox(AABB(Vector3(-3, -1, -3), Vector3(3, 2, 3)));
    v->frameScene();
    b.select(0);
    pump(100);
    const QJsonArray plate{"M -1 -0.5 L 1 -0.5 C 1 0 1 0 1 0.5 L -1 0.5 Z"}; // two units wide, one high
    const auto centre = [](const QPolygonF& box) { return box.boundingRect().center(); };
    const auto near = [](const QPointF& a, const QPointF& b, double px = 1.5) { return std::hypot(a.x() - b.x(), a.y() - b.y()) < px; };
    const bool put = ops->runNow("view_draw", {{"key", "агент/знак"}, {"fill", plate}, {"object", int(cube)}, {"at", QJsonArray{0, 0.5, 0}}, {"space", "label"}, {"scale", 0.05}})
                         .value("ok").toBool();
    pump(100);
    const QPolygonF label = v->fillBox("агент/знак");
    const bool over = put && !label.isEmpty() && near(centre(label), v->pixelOf(Vector3(0, 1.0f, 0))) &&
                      std::fabs(label.boundingRect().height() - 0.05 * v->height()) < 1.5 && std::fabs(label.boundingRect().width() - 0.1 * v->height()) < 1.5;
    ops->runNow("scene_move", {{"ids", QJsonArray{int(cube)}}, {"by", QJsonArray{0.5, 0.0, 0.0}}});
    pump(100);
    const QPolygonF moved = v->fillBox("агент/знак");
    const bool went = !moved.isEmpty() && near(centre(moved), v->pixelOf(Vector3(0.5f, 1.0f, 0)));
    sendMouse(v, QEvent::MouseButtonPress, centre(moved), Qt::LeftButton, Qt::LeftButton);
    sendMouse(v, QEvent::MouseButtonRelease, centre(moved), Qt::LeftButton, Qt::NoButton);
    pump(100);
    const bool taken = b.selectedId() == cube;
    std::printf("  a label two units wide at 5 %% of a view %d px high: %.0f x %.0f px over its cube %s; the cube moved, it went along %s; a click on it took the cube %s\n",
                v->height(), label.boundingRect().width(), label.boundingRect().height(), over ? "yes" : "NO", went ? "yes" : "NO", taken ? "yes" : "NO");
    c.check(over && went && taken, "a filled picture that belongs to an object: painted over it at its size of the view, moved with it, and a click on it takes the object");

    ops->runNow("view_draw", {{"key", "агент/мир"}, {"fill", plate}, {"at", QJsonArray{0, 1.5, 0}}, {"scale", 0.5}});
    ops->runNow("view_draw", {{"key", "агент/кадр"}, {"fill", plate}, {"space", "screen"}, {"place", QJsonArray{0.25, 0.75}}, {"scale", 0.1}});
    pump(100);
    const QPolygonF world = v->fillBox("агент/мир"), frame = v->fillBox("агент/кадр");
    // In the world a unit is 0.5 m: its box's corners are where the view sees the plane's own, from its left top round.
    const bool lies = world.size() == 4 && near(world[0], v->pixelOf(Vector3(-0.5f, 1.75f, 0))) && near(world[1], v->pixelOf(Vector3(0.5f, 1.75f, 0))) &&
                      near(world[2], v->pixelOf(Vector3(0.5f, 1.25f, 0))) && near(world[3], v->pixelOf(Vector3(-0.5f, 1.25f, 0)));
    const bool stands = !frame.isEmpty() && near(centre(frame), QPointF(0.25 * v->width(), 0.75 * v->height())) && std::fabs(frame.boundingRect().height() - 0.1 * v->height()) < 1.5;
    const auto refused = [&](QJsonObject call) {
        call.insert("key", "агент/нет");
        return !ops->runNow("view_draw", call).value("ok").toBool();
    };
    const bool words = refused({{"fill", QJsonArray{"L 0 0 Z"}}}) && refused({{"fill", plate}, {"space", "sky"}}) && refused({{"fill", plate}, {"object", 99999}}) &&
                       refused({{"fill", plate}, {"scale", 0}}) && !v->hasDrawing("агент/нет");
    // An edge: the same plate in the frame, white, with a red edge a fifth of its unit wide - 0.02 of the view's height
    // outside it, where there was only the scene before.
    ops->runNow("view_draw", {{"key", "агент/кадр"}, {"fill", plate}, {"space", "screen"}, {"place", QJsonArray{0.25, 0.75}}, {"scale", 0.1},
                              {"colour", QJsonArray{1, 1, 1}}, {"stroke", QJsonArray{1, 0, 0}}, {"stroke_width", 0.2}});
    pump(100);
    const QImage edged = v->grabFramebuffer();
    const QRectF plateBox = v->fillBox("агент/кадр").boundingRect();
    const QColor outside = edged.pixelColor(QPointF(plateBox.center().x(), plateBox.top() - 0.01 * v->height()).toPoint()),
                 inside = edged.pixelColor(plateBox.center().toPoint());
    const bool edge = outside.red() > 200 && outside.green() < 60 && inside.green() > 200;
    const bool cleared = ops->runNow("view_draw", {{"clear", true}, {"key", "агент/"}}).value("cleared").toInt() == 3;
    pump(60);
    c.check(lies && stands && words && cleared && v->fillBox("агент/мир").isEmpty(),
            "one in the world lies on its plane in the view's perspective, one on the screen stands at its place of the frame; a row that is no outline, a space "
            "that is none, an object that is not there and a scale of 0 are refused");
    c.check(edge, "a stroke is an edge of its colour round the outline, as wide as asked, under the fill");

    ops->runNow("component_set", {{"id", int(cube)}, {"type", "signs.sign"}});
    const QString first = QString("signs/%1/a").arg(cube), second = QString("signs/%1/bc").arg(cube);
    const bool drew = declared && waitUntil([&] { return v->hasDrawing(first); }, 6000);
    b.select(0), b.select(cube);
    pump(150);
    auto* line = w.findChild<QLineEdit*>("pluginField:word");
    const size_t steps = b.undoTaken();
    if (line) {
        line->setText("bc");
        line->setModified(true); // as typed
        emit line->editingFinished();
    }
    const bool typed = line && waitUntil([&] { return v->hasDrawing(second) && !v->hasDrawing(first); }, 6000);
    const bool one = b.undoTaken() == steps + 1 && ops->runNow("component_list", {{"type", "signs.sign"}}).value("components").toArray().at(0).toObject()
                                                           .value("values").toObject().value("word").toString() == "bc";
    b.undoAction()->trigger();
    const bool undone = waitUntil([&] { return v->hasDrawing(first) && !v->hasDrawing(second); }, 6000);
    ops->runNow("component_remove", {{"id", int(cube)}, {"type", "signs.sign"}});
    const bool off = waitUntil([&] { return !v->hasDrawing(first); }, 6000);
    std::printf("  @on_change: drawn at its start %s; a line typed in the card - redrawn %s, one edit %s; after an undo %s; the component off, its picture off %s\n",
                drew ? "yes" : "NO", typed ? "yes" : "NO", one ? "yes" : "NO", undone ? "yes" : "NO", off ? "yes" : "NO");
    c.check(drew && typed && one && undone && off, "a line typed in a plugin component's card is one edit, and the plugin's @on_change draws anew after it, "
                                                   "after an undo and when the component is taken off");
    QDir(folder + "/signs").removeRecursively();
    waitUntil([&] { return b.componentType("signs.sign").isEmpty(); }, 5000);
}

// A plugin's process isolation (ProcessGroup.h): what a plugin starts ends with it - a child beating a file every 0.1 s stops
// beating once its plugin is restarted, as a Nav2 must once its window goes; and a run nobody watches is a ROS 2 network of
// its own (main.cpp: ROS_DOMAIN_ID), so its plugins' topics never reach a window a person works in.
void testProcessIsolation(Checker& c, EditorOps* ops, const QString& folder) {
    QDir().mkpath(folder + "/spawner");
    write(folder + "/spawner/plugin.py", R"py(import os, subprocess, sys
from kinetica.plugin import command

here = os.path.dirname(os.path.abspath(__file__))
beat = "import os, sys, time\nwhile True:\n    open(sys.argv[1], 'w').write(str(time.time()))\n    time.sleep(0.1)\n"
child = subprocess.Popen([sys.executable, "-c", beat, os.path.join(here, f"beat-{os.getpid()}.txt")])


@command(label="Где я")
def where(scene):
    return {"domain": os.environ.get("ROS_DOMAIN_ID", ""), "beat": os.path.join(here, f"beat-{os.getpid()}.txt")}
)py");
    ops->runNow("plugin_scan", {});
    const auto ask = [ops] { // a plugin's command answers later: through run()
        auto got = std::make_shared<QJsonObject>();
        ops->run("spawner_where", {}, [got](const QJsonObject& r) { *got = r; }, "ui");
        waitUntil([got] { return !got->isEmpty(); }, 5000);
        return *got;
    };
    QJsonObject first;
    waitUntil([&] { first = ask(); return first.value("ok").toBool(); }, 15000);
    const QString beat = first.value("beat").toString(), domain = first.value("domain").toString();
    const auto stamp = [](const QString& f) { return QFileInfo(f).lastModified(); };
    const bool beating = waitUntil([&] { return QFileInfo::exists(beat); }, 5000) && [&] { const QDateTime a = stamp(beat); pump(400); return stamp(beat) > a; }();
    const auto running = [&] {
        for (const QJsonValue& v : ops->runNow("plugin_list", {}).value("plugins").toArray())
            if (v.toObject().value("name").toString() == "spawner") return v.toObject().value("state").toString() == "работает";
        return false;
    };
    ops->runNow("plugin_reload", {{"name", "spawner"}});
    pump(300);
    waitUntil(running, 10000); // up again: no call is sent to the one ending
    pump(1200);
    const QDateTime after = stamp(beat);
    pump(800);
    const bool stopped = stamp(beat) == after; // the old child: no beat since its plugin was restarted
    const bool separate = !domain.isEmpty() && domain != "0";
    std::printf("  a plugin's child: beating %s, after the plugin's restart still %s; this run's ROS domain: %s%s\n", beating ? "yes" : "no",
                stopped ? "no" : "yes", domain.isEmpty() ? "(none)" : qPrintable(domain),
                first.value("ok").toBool() ? "" : qPrintable(" - its command: " + first.value("error").toString()));
    c.check(beating && stopped, "what a plugin starts ends with it: its child is gone once the plugin restarts");
    c.check(separate, "a run nobody watches is a ROS 2 network of its own: its plugins see a ROS_DOMAIN_ID other than 0");
    QDir(folder + "/spawner").removeRecursively();
}

void testScan(Checker& c, QMainWindow& w, EditorOps* ops, PluginHost* host, const QString& folder) {
    const char* hello = "from kinetica.plugin import command\n\n\n@command(label=\"Привет\")\ndef hello(scene):\n    return {\"said\": True}\n";
    QDir().mkpath(folder + "/late");
    write(folder + "/late/plugin.py", hello);
    pump(600);
    const bool unseen = action(w, "plugin:late_hello") == nullptr;
    const QJsonObject looked = ops->runNow("plugin_scan", {});
    const bool came = waitUntil([&] { return action(w, "plugin:late_hello") != nullptr; }, 10000);
    QTemporaryDir repository;
    QDir().mkpath(repository.path() + "/extra");
    write(repository.path() + "/extra/plugin.py", hello);
    const QVariant remembered = QSettings().value("plugins/folders");
    const QJsonObject added = ops->runNow("plugin_scan", {{"folder", repository.path()}});
    pump(800);
    const bool waits = action(w, "plugin:extra_hello") == nullptr && host->library().contains("extra"); // an added folder's: not the scene's yet
    const QString hint = ops->runNow("extra_hello", {}).value("error").toString();
    ops->runNow("world_set", {{"line", "plugins"}, {"values", QJsonArray{"extra"}}});
    const bool extra = waitUntil([&] { return action(w, "plugin:extra_hello") != nullptr; }, 10000);
    ops->runNow("world_set", {{"line", "plugins"}, {"values", QJsonArray{}}});
    const bool stopped = waitUntil([&] { return action(w, "plugin:extra_hello") == nullptr; }, 10000);
    const bool kept = host->folders().contains(repository.path());
    if (remembered.isValid()) QSettings().setValue("plugins/folders", remembered); // the person's own folders, as they were
    else QSettings().remove("plugins/folders");
    const QString none = ops->runNow("plugin_scan", {{"folder", repository.path() + "/нет"}}).value("error").toString();
    const QJsonArray where = ops->runNow("plugin_list", {}).value("folders").toArray();
    std::printf("  a folder made while running: seen by itself %s; plugin_scan started %s; a repository added: started %s, remembered %s; "
                "no such folder: %s; looked through: %lld folder(s)\n", unseen ? "no" : "yes",
                qPrintable(QJsonDocument(looked.value("started").toArray()).toJson(QJsonDocument::Compact)),
                qPrintable(QJsonDocument(added.value("started").toArray()).toJson(QJsonDocument::Compact)), kept ? "yes" : "no", qPrintable(none),
                static_cast<long long>(where.size()));
    c.check(unseen && came && looked.value("started").toArray().contains("late"), "plugin_scan starts a plugin whose folder was made while the editor runs");
    c.check(extra && kept && !added.value("started").toArray().contains("extra") && none.contains("нет папки") && where.contains(folder),
            "plugin_scan with a folder adds a plugins' repository and remembers it; a folder there is not is refused; plugin_list says where plugins are looked for");
    c.check(waits && hint.contains("plugins") && extra && stopped,
            "an added folder's plugin waits until the scene names it (its command says how), starts when named and stops when dropped");
    QDir(folder + "/late").removeRecursively();
}

// A plugin's gizmos: a component's angle is an orange point on a circle around the shape
// (a dial), its size three points on the shape's faces (a box) - each dragged sets its field, one undo step; a tool whose
// command takes `to` is dragged from a point to a point and gets both.
void testGizmos(Checker& c, QMainWindow& w, SceneBuilder& b, Viewport* v, EditorOps* ops, PluginHost* host, const QString& folder) {
    QDir().mkpath(folder + "/gizmos");
    write(folder + "/gizmos/plugin.py", R"py(from kinetica.plugin import command, component, field


@component(label="Заслонка")
class Flap:
    angle = field(30.0, unit="°", range=(0.0, 360.0), label="Угол", handle="dial")
    size = field((0.4, 0.2, 0.6), label="Габарит", handle="box")


@command(label="Отрезок", tool=True)
def span(scene, point, to, object, to_object):
    """A bar from the point pressed to the point the drag is let go at."""
    length = sum((b - a) ** 2 for a, b in zip(point, to)) ** 0.5
    middle = [(a + b) / 2 for a, b in zip(point, to)]
    scene.add("box", name=f"отрезок {object}-{to_object}", position=middle, size=(max(length, 0.01), 0.02, 0.02))
    return {"length": length}
)py");
    host->start(true);
    const bool came = waitUntil([&] { return action(w, "plugin:gizmos_span") != nullptr && !b.componentType("gizmos.flap").isEmpty(); }, 10000);
    b.newScene();
    const uint32_t cube = uint32_t(ops->runNow("scene_add", {{"shape", "box"}, {"position", QJsonArray{0.0, 0.5, 0.0}}, {"size", QJsonArray{0.4, 0.4, 0.4}}}).value("id").toInt());
    ops->runNow("component_set", {{"id", int(cube)}, {"type", "gizmos.flap"}});
    b.select(cube);
    v->setFocusBox(AABB(Vector3(-2, -1, -2), Vector3(2, 2, 2)));
    v->frameScene();
    pump(150);
    const auto kept = [&](const char* field) {
        return ops->runNow("component_list", {{"type", "gizmos.flap"}}).value("components").toArray().at(0).toObject().value("values").toObject().value(field);
    };
    const auto drag = [&](const QPointF& from, const QPointF& to) {
        sendMouse(v, QEvent::MouseMove, from, Qt::NoButton, Qt::NoButton);
        sendMouse(v, QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
        for (int i = 1; i <= 12; ++i) sendMouse(v, QEvent::MouseMove, from + (to - from) * (i / 12.0), Qt::NoButton, Qt::LeftButton);
        sendMouse(v, QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
        pump(120);
    };
    std::vector<ShapeHandle> points = v->shapeHandles();
    const size_t shown = points.size();
    size_t steps = b.undoTaken();
    double angle = 0, wide = 0;
    size_t dialSteps = 0, boxSteps = 0;
    if (shown == 4 && points[0].guide.size() == 49) {
        drag(v->pixelOf(points[0].centre), v->pixelOf(points[0].guide[12])); // a quarter of its circle on: 90 degrees
        angle = kept("angle").toDouble(), dialSteps = b.undoTaken() - steps, steps = b.undoTaken();
        points = v->shapeHandles();
        const ShapeHandle& face = points[1]; // the size's x
        drag(v->pixelOf(face.centre + face.axis * face.reach), v->pixelOf(face.centre + face.axis * 0.5f));
        wide = kept("size").toArray().at(0).toDouble(), boxSteps = b.undoTaken() - steps;
    }
    const QJsonArray size = kept("size").toArray();
    std::printf("  a component's gizmos: %zu orange points (a dial and a box's three); the dial dragged a quarter round: %.1f deg, %zu undo "
                "step(s); the box's x face dragged to 0.5 m: size %.3f %.3f %.3f, %zu undo step(s)\n", shown, angle, dialSteps, wide,
                size.at(1).toDouble(), size.at(2).toDouble(), boxSteps);
    c.check(came && shown == 4 && std::fabs(angle - 90.0) < 2.0 && dialSteps == 1,
            "a dial: a component's angle is an orange point on a circle around the shape; dragged round, it sets the field in the field's degrees - one undo step");
    c.check(std::fabs(wide - 1.0) < 0.03 && std::fabs(size.at(1).toDouble() - 0.2) < 1e-6 && std::fabs(size.at(2).toDouble() - 0.6) < 1e-6 && boxSteps == 1,
            "a box: a component's size is a point on each face; one dragged sets that size, the other two stay - one undo step");

    // The tool: pressed on the floor at one point, let go at another - a bar between them, as long as the drag.
    b.select(0);
    QAction* tool = action(w, "plugin:gizmos_span");
    if (tool) tool->trigger();
    pump(50);
    const bool drags = v->pluginTool() == "gizmos_span" && v->pluginToolDrags();
    steps = b.undoTaken();
    drag(v->pixelOf(Vector3(1.0f, 0.0f, 1.0f)), v->pixelOf(Vector3(1.6f, 0.0f, 1.0f)));
    const Entity* bar = nullptr;
    waitUntil([&] {
        for (const Entity& e : b.graph().entities)
            if (e.name.rfind("отрезок", 0) == 0) bar = &e;
        return bar != nullptr;
    }, 10000);
    pump(100);
    const SceneObject* placed = bar ? findObject(b.graph(), bar->id) : nullptr;
    const float length = bar ? resolveInstance(b.graph(), *bar).size.x : 0;
    std::printf("  a drag tool: taken %s; dragged 0.6 m over the floor -> «%s», %.3f m long, its middle at x %.3f (%zu undo step)\n", drags ? "yes" : "no",
                bar ? bar->name.c_str() : "-", double(length), placed ? double(placed->position.x) : 0.0, b.undoTaken() - steps);
    c.check(drags && bar && bar->name == "отрезок 0-0" && std::fabs(length - 0.6f) < 0.02f && placed && std::fabs(placed->position.x - 1.3f) < 0.02f &&
            b.undoTaken() == steps + 1,
            "a plugin's tool with `to` is dragged: the point pressed and the point let go both reach its command - one undo step");
    QKeyEvent esc(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(v, &esc);
    QDir(folder + "/gizmos").removeRecursively();
}

// «Файл → Подключить ИИ-ассистентов…» on a table of one assistant of its own (KE_ASSISTANTS): an app whose config file
// holds a server and a setting of its own. assistant_list finds it, not connected; its button in the dialog writes
// Kinetica's server under mcpServers (this Python, tools/ke_editor_mcp.py, the port), the rest of the file kept, and
// the row says connected; pressed again, the server goes and the rest stays. An app not in the table: refused by name.
void testAssistants(Checker& c, QMainWindow& w, EditorOps* ops, const QString& folder) {
    QDir().mkpath(folder + "/probe-app");
    const QString config = folder + "/probe-app/config.json", table = folder + "/assistants.json";
    write(config, R"({"mcpServers": {"other": {"command": "other"}}, "theme": "dark"})");
    write(table, QString(R"({"assistants": [{"app": "probe", "name": "Проба", "about": "ассистент теста", "how": "json", "file": "%1"}]})").arg(config));
    qputenv("KE_ASSISTANTS", table.toUtf8());
    const auto servers = [&config] {
        QFile f(config);
        f.open(QIODevice::ReadOnly);
        return QJsonDocument::fromJson(f.readAll()).object();
    };
    const QJsonObject first = ops->runNow("assistant_list", {}).value("assistants").toArray().at(0).toObject();
    const bool listed = first.value("app").toString() == "probe" && first.value("found").toBool() && !first.value("connected").toBool();
    if (QAction* open = action(w, "fileAssistants")) open->trigger();
    pump(100);
    auto* dialog = w.findChild<QDialog*>("assistantsDialog");
    auto* button = dialog ? dialog->findChild<QPushButton*>("assistant_probe") : nullptr;
    if (button) button->click();
    const bool written = waitUntil([&] { return servers().value("mcpServers").toObject().contains("ke-editor"); }, 5000);
    const QJsonObject server = servers().value("mcpServers").toObject().value("ke-editor").toObject();
    const bool kept = servers().value("mcpServers").toObject().contains("other") && servers().value("theme").toString() == "dark";
    const bool told = waitUntil([&] { auto* b = dialog ? dialog->findChild<QPushButton*>("assistant_probe") : nullptr; return b && b->isEnabled(); }, 3000);
    auto* again = dialog ? dialog->findChild<QPushButton*>("assistant_probe") : nullptr;
    const QString againText = again ? again->text() : QString();
    if (again) again->click();
    const bool gone = waitUntil([&] { return !servers().value("mcpServers").toObject().contains("ke-editor"); }, 5000) &&
                      servers().value("mcpServers").toObject().contains("other");
    const QString refused = ops->runNow("assistant_connect", {{"app", "nobody"}}).value("error").toString();
    std::printf("  assistants: listed %s; the dialog's button wrote ke-editor %s (%s %s), the rest kept %s, the row then «%s»; "
                "pressed again gone %s; an unknown app: %s\n", listed ? "yes" : "no", written ? "yes" : "no",
                qPrintable(server.value("command").toString()), qPrintable(server.value("args").toArray().at(0).toString()), kept ? "yes" : "no",
                qPrintable(againText), gone ? "yes" : "no", qPrintable(refused));
    c.check(listed && written && server.value("args").toArray().at(0).toString().endsWith("ke_editor_mcp.py") &&
                server.value("env").toObject().value("KE_EDITOR_PORT").toString() == "47801" && kept && told && gone &&
                refused.contains("probe"),
            "«Подключить ИИ-ассистентов»: an assistant of the table found, Kinetica's server written into its config by the "
            "dialog's button and taken out again, the rest of its settings kept; an unknown one refused by name");
    if (dialog) dialog->close();
    qunsetenv("KE_ASSISTANTS");
}

// Observability (constitution, article 2): the X500's controller flies by its sensors, not the engine's truth. Its cube
// followed for 8 s with its GNSS (RTK, 7 Hz), then again with the GNSS blinded - its first fix only after 1000 s: a
// controller that read the true pose would fly the same both times; this one loses its cube.
void testObservability(Checker& c, SceneBuilder& b, EditorOps* ops, PluginHost* host) {
    const QString scene = resourceDir("examples") + "/scenes/X500 — полёт за кубом.kscene";
    host->start(false); // the examples' plugins too, as a person's window has them: the scene names quad_attitude
    const auto flight = [&](bool blind) {
        QJsonObject opened;
        ops->run("scene_open", {{"file", scene}}, [&opened](const QJsonObject& r) { opened = r; }, "ui");
        waitUntil([&] { return !opened.isEmpty(); }, 20000);
        waitUntil([&] { return host->ticking(); }, 15000);
        if (blind) ops->runNow("scene_set", {{"id", 32}, {"line", "spec"}, {"key", "ttff_s"}, {"values", QJsonArray{1000}}});
        double sum = 0, worst = 0;
        int counted = 0;
        for (int k = 0; k < 16; ++k) {
            QJsonObject state;
            ops->run("sim_step", {{"frames", 30}}, [&state](const QJsonObject& r) { state = r; }, "ui");
            waitUntil([&] { return !state.isEmpty(); }, 30000);
            QJsonArray at, goal = state.value("goals").toObject().value("30").toObject().value("position").toArray();
            for (const QJsonValue& v : state.value("shapes").toArray())
                if (v.toObject().value("id").toInt() == 3) at = v.toObject().value("position").toArray();
            if (k < 6 || at.size() != 3 || goal.size() != 3) continue; // the first 3 s: the IMU calibrates, the GNSS's first fix
            const double d = std::hypot(at[0].toDouble() - goal[0].toDouble(), at[1].toDouble() - goal[1].toDouble(), at[2].toDouble() - goal[2].toDouble());
            sum += d, worst = std::max(worst, d), ++counted;
        }
        b.stop();
        pump(50);
        return std::pair<double, double>(counted ? sum / counted : 1e9, worst);
    };
    const auto [seen, seenWorst] = flight(false);
    const auto [blind, blindWorst] = flight(true);
    std::printf("  X500 after its cube, 3..8 s: by its GNSS mean %.3f m, worst %.3f m; the GNSS blinded mean %.3f m, worst %.3f m\n", seen, seenWorst,
                blind, blindWorst);
    c.check(seen < 0.2 && seenWorst < 0.3, "the X500 follows its cube by its own sensors - the GNSS's fix and the IMU -, within 20 cm");
    c.check(blind > 3 * seen && blindWorst > 0.5, "...and its GNSS blinded, it loses the cube: the controller reads its sensors, never the truth");
    b.newScene();
    host->start(true);
}

int runPluginTests(QMainWindow& w, SceneBuilder& b, Viewport* v, const QString&) {
    Checker c;
    auto* host = w.findChild<PluginHost*>();
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    QTemporaryDir dir;
    if (!host || !ops || !dir.isValid()) return c.check(false, "the window hosts plugins"), c.failures;
    QDir().mkpath(dir.path() + "/lifter");
    const QString file = dir.path() + "/lifter/plugin.py";
    write(file, QString(kLifter).replace("WORDS", "Поднять"));
    qputenv("KE_PLUGINS", dir.path().toUtf8());
    QElapsedTimer clock;
    clock.start();
    host->start(true);
    const bool came = waitUntil([&] { return action(w, "plugin:lifter_lift") != nullptr; }, 10000);
    const qint64 startMs = clock.elapsed();
    QAction* lift = action(w, "plugin:lifter_lift");
    std::printf("  a plugin.py started: its command in %lld ms, the button «%s» %s\n", static_cast<long long>(startMs),
                lift ? qPrintable(lift->text()) : "-", lift ? qPrintable(lift->shortcut().toString()) : "");
    c.check(came && lift->shortcut().toString() == "Ctrl+Shift+U", "a plugin's command comes as a button of «Плагины» with its key");
    if (!came) return qunsetenv("KE_PLUGINS"), c.failures;

    // Called: two cubes up by its default, two edits - one Ctrl+Z.
    b.newScene();
    const uint32_t a = made(b, b.createActions()[0]), bb = made(b, b.createActions()[0]);
    b.selectMany({a, bb});
    const auto y = [&b](uint32_t id) { return findObject(b.graph(), id)->position.y; };
    const float a0 = y(a), b0 = y(bb);
    QJsonObject answer;
    ops->run("lifter_lift", {}, [&answer](const QJsonObject& r) { answer = r; }, "ui");
    waitUntil([&] { return !answer.isEmpty(); }, 5000);
    const float a1 = y(a), b1 = y(bb);
    b.undoAction()->trigger();
    pump(50);
    std::printf("  lifter_lift: %s, the cubes up %.3f and %.3f m; one Ctrl+Z: %.3f and %.3f m\n", answer.value("ok").toBool() ? "ok" : "failed",
                double(a1 - a0), double(b1 - b0), double(y(a) - a0), double(y(bb) - b0));
    c.check(std::fabs(a1 - a0 - 0.1f) < 1e-4f && std::fabs(b1 - b0 - 0.1f) < 1e-4f && y(a) == a0 && y(bb) == b0,
            "the command lifts both cubes; its two edits are one undo step");

    // Its button: the form of its field, a value typed, the call with it.
    QTimer::singleShot(400, [&w] {
        for (QDialog* d : w.findChildren<QDialog*>("pluginForm")) {
            if (auto* box = d->findChild<QDoubleSpinBox*>("pluginField_height")) box->setValue(0.25);
            d->accept();
        }
    });
    lift->trigger();
    waitUntil([&] { return std::fabs(y(a) - a0 - 0.25f) < 1e-4f; }, 5000);
    c.check(std::fabs(y(a) - a0 - 0.25f) < 1e-4f, "its button opens the form of its field and runs with the value given");

    // Its panel: a tab of the inspector; its field's 0.3, its button: the cubes up by that; the value it shows set.
    QWidget* panel = nullptr;
    for (QWidget* x : w.findChildren<QWidget*>("pluginPanel")) panel = x;
    auto* press = panel ? panel->findChild<QPushButton*>("pluginButton_lift") : nullptr;
    const float before = y(a);
    if (press) press->click();
    waitUntil([&] { return std::fabs(y(a) - before - 0.3f) < 1e-4f; }, 5000);
    auto* shown = panel ? panel->findChild<QLabel*>("pluginValue_moved") : nullptr;
    waitUntil([&] { return shown && shown->text() == "Поднято: 2"; }, 3000);
    std::printf("  its panel: %s; «Поднять» - the cube up %.3f m (its field 0.3); the value says «%s»\n", panel ? "a tab" : "none",
                double(y(a) - before), shown ? qPrintable(shown->text()) : "-");
    c.check(press && std::fabs(y(a) - before - 0.3f) < 1e-4f && shown && shown->text() == "Поднято: 2",
            "a plugin's panel: its button runs the command with the panel's field, its value shows what the plugin said");

    // An error in a command: the author's file and line in the answer, and what it had built taken back.
    const size_t objects = b.graph().entities.size();
    QJsonObject failed;
    ops->run("lifter_broken", {}, [&failed](const QJsonObject& r) { failed = r; }, "ui");
    waitUntil([&] { return !failed.isEmpty(); }, 5000);
    const QString why = failed.value("error").toString();
    std::printf("  lifter_broken: %s\n", qPrintable(why));
    c.check(!failed.value("ok").toBool() && why.contains("plugin.py:16") && why.contains("ZeroDivisionError"),
            "an error in a command answers with the author's file and line");
    c.check(b.graph().entities.size() == objects && why.contains("отменены"),
            "a command that fails changes nothing: the cube it had added is taken back, and the answer says so");

    // A second plugin in a folder named in Russian: its name spelt in Latin (it was «___»); its print() in the console as it
    // comes (it was seen only after a fall); a worker thread of it falling said on the status bar while it lives on; its
    // folder deleted - the editor forgets it (it stayed «запускается» for ever).
    QStringList printed;
    const auto heard = QObject::connect(host, &PluginHost::output, [&printed](const QString& p, const QString& line) { printed << p + ": " + line; });
    const QString second = dir.path() + "/Мой плагин";
    QDir().mkpath(second);
    write(second + "/plugin.py", "import sys\nimport threading\nfrom kinetica.plugin import command\n\nprint('привет из плагина')\n"
                                 "sys.stdout.write('строка Windows\\r\\n')\n\n\n"
                                 "@command(label='Ничего')\ndef nothing(scene):\n    return {}\n\n\n"
                                 "def worker():\n    raise KeyError('нет такого')\n\n\nthreading.Timer(0.5, worker).start()\n");
    host->start(true);
    const bool named = waitUntil([&] { return action(w, "plugin:moy_plagin_nothing") != nullptr; }, 10000);
    const bool heardIt = waitUntil([&] { return printed.contains("moy_plagin: привет из плагина") && printed.contains("moy_plagin: строка Windows"); }, 3000);
    QString background;
    waitUntil([&] {
        if (auto* x = w.findChild<QLabel*>("pluginNoticeText"); x && x->isVisible() && x->text().contains("в фоне")) background = x->text();
        return !background.isEmpty();
    }, 6000);
    QDir(second).removeRecursively();
    const bool forgotten = waitUntil([&] { return !host->names().contains("moy_plagin"); }, 5000);
    QObject::disconnect(heard);
    std::printf("  «Мой плагин»: %s; its print heard %s; a worker falling: «%s»; its folder deleted, forgotten %s\n",
                named ? "moy_plagin_nothing" : "not named", heardIt ? "yes" : "no", qPrintable(background), forgotten ? "yes" : "no");
    c.check(named && heardIt, "a plugin in a folder named in Russian is moy_plagin; its print() reaches the API console as it comes");
    c.check(background.contains("KeyError") && forgotten, "a worker thread falling is said on the status bar; its folder deleted, the editor forgets the plugin");

    // Saved: back with its new words - they come from a module of it, words.py; saved there, it is back with those.
    clock.restart();
    const QString module = QFileInfo(file).absolutePath() + "/words.py";
    write(module, "WORDS = 'Поднять выше'\n");
    write(file, "import words\n" + QString(kLifter).replace("\"WORDS\"", "words.WORDS"));
    const bool reloaded = waitUntil([&] { QAction* x = action(w, "plugin:lifter_lift"); return x && x->text().startsWith("Поднять выше"); }, 8000);
    const qint64 reloadMs = clock.elapsed();
    write(module, "WORDS = 'Поднять ещё'\n");
    const bool moduleReloaded = waitUntil([&] { QAction* x = action(w, "plugin:lifter_lift"); return x && x->text().startsWith("Поднять ещё"); }, 8000);
    std::printf("  saved: the button «Поднять выше…» back in %lld ms; its module saved: «Поднять ещё…» %s\n", static_cast<long long>(reloadMs),
                moduleReloaded ? "back" : "not back");
    c.check(reloaded, "a saved plugin.py restarts its plugin with the new words");
    c.check(moduleReloaded, "a saved module beside plugin.py restarts its plugin too");

    // Fallen over at its line 3: a banner says where; the editor goes on.
    write(file, "from kinetica.plugin import command\n\nraise RuntimeError(\"сломано\")\n");
    QString banner;
    const bool said = waitUntil([&] {
        if (auto* x = w.findChild<QLabel*>("pluginNoticeText"); x && x->isVisible() && x->text().contains("plugin.py:3")) banner = x->text();
        return !banner.isEmpty();
    }, 8000);
    std::printf("  fallen: «%s»; the lifter's button gone %s\n", qPrintable(banner), action(w, "plugin:lifter_lift") ? "no" : "yes");
    c.check(said && banner.contains("сломано") && !action(w, "plugin:lifter_lift"), "a plugin that falls over says its file and line on the status bar");
    const QString gone = ops->runNow("lifter_lift", {}).value("error").toString();
    std::printf("  its command called now: %s\n", qPrintable(gone));
    c.check(gone.contains("упал") && gone.contains("plugin.py:3"), "a fallen plugin's command, called, says the plugin fell and where - not «no operation»");
    testRunHooks(c, b, ops, host, dir.path());
    testComponents(c, w, b, v, ops, host, dir.path());
    testDrawAndTool(c, w, b, v, ops, host, dir.path());
    testPluginPanels(c, w, b, ops, host, dir.path());
    testUrdf(c, w, b, ops, host, dir.path());
    testSceneFields(c, w, b, ops, host, dir.path());
    testGizmos(c, w, b, v, ops, host, dir.path());
    testFillAndChange(c, w, b, v, ops, host, dir.path());
    testScan(c, w, ops, host, dir.path());
    testProcessIsolation(c, ops, dir.path());
    testAssistants(c, w, ops, dir.path());
    testObservability(c, b, ops, host);
    { // A script being built says so in its card's place, not «не запущен»; the words go when it is up
        b.newScene();
        const uint32_t cube = uint32_t(ops->runNow("scene_add", {{"shape", "box"}}).value("id").toInt()); // not the bar's «Куб»: a mode left on draws
        b.select(cube);
        ops->runNow("component_set", {{"id", int(cube)}, {"type", "building.script"}});
        b.setPluginNote("building", "Скрипт на Rust собирается");
        const auto said = [&](const QString& words) {
            for (const QLabel* l : b.inspectorPanel()->findChildren<QLabel*>())
                if (l->isVisibleTo(b.inspectorPanel()) && l->text().contains(words)) return true;
            return false;
        };
        // the cards it replaced go at a later turn of the loop: waited for, not a fixed pause (30 ms once was not enough)
        const bool building = waitUntil([&] { return said("собирается") && !said("» не запущен"); }, 2000);
        b.setPluginNote("building", {});
        const bool after = waitUntil([&] { return said("» не запущен") && !said("собирается"); }, 2000);
        c.check(building && after, "a script's card says it is being built while it is, «не запущен» only after");
    }
    { // VS Code opens a script's folder: a Rust one with its library and rust-analyzer, a Python one with the SDK and Pylance
        QDir(dir.path()).mkpath("ws_rust"), QDir(dir.path()).mkpath("ws_python");
        QFile(dir.path() + "/ws_rust/Cargo.toml").open(QIODevice::WriteOnly);
        QFile(dir.path() + "/ws_python/plugin.py").open(QIODevice::WriteOnly);
        const auto read = [](const QString& folder) {
            QFile f(workspaceFor(folder));
            return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()) : QString();
        };
        const QString rust = read(dir.path() + "/ws_rust"), python = read(dir.path() + "/ws_python");
        c.check(rust.contains("rust-lang.rust-analyzer") && rust.contains("rust/kinetica") && !rust.contains("pylance") &&
                    python.contains("vscode-pylance") && python.contains("extraPaths"),
                "a Rust script opens in VS Code with its library and rust-analyzer, a Python one with the SDK and Pylance");
    }
    qunsetenv("KE_PLUGINS");
    return c.failures;
}
