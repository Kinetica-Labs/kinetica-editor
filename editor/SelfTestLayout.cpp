// Self-test of the window's layout buttons (MainWindowLayout.cpp, see SelfTest.h): each area closes
// and opens with what was open in it, an empty area opens its main panel, a panel closed by its own
// ✕ unchecks its area, the layout menu lists every panel, and "only the 3D view" comes back as it was; the tool shelf's
// eye hides and shows the pictures plugins and agents draw over the view; a panel torn off can be maximized.
#include "SelfTestSupport.h"
#include <QJsonArray>
#include <QJsonDocument>
#include "Viewport.h"
#include "MainWindow.h"
#include "EditorOps.h"
#include "ApiConsole.h"
#include "NodeGraph.h"
#include "Gamepad.h"
#include "NodeGraphPreview.h"
#include "NetworkView.h"
#include <QLabel>
#include "PluginPanel.h"
#include "GraphOverlay.h"
#include "SensorGlyphs.h"
#include "scene/Assembly.h"
#include "sim/Simulation.h"
#include "UiLanguage.h"

#include <QAction>
#include <QGraphicsView>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QApplication>
#include <QDialog>
#include <QPlainTextEdit>
#include <QTextBlock>
#include <QTextLayout>
#include <QTabBar>
#include <QPushButton>
#include <QListWidget>
#include <QTimer>
#include <QDockWidget>
#include <QRegularExpression>
#include <QFile>
#include <QMenu>
#include <QStatusBar>
#include <QToolBar>
#include <QToolButton>
#include <QComboBox>

#include <cstdio>
#include <cmath>
#include <initializer_list>
#include <vector>

using namespace selftest;

namespace {

QColor codeColor(QPlainTextEdit* view, const QString& token) {
    const auto cursor = view->document()->find(token, 0, QTextDocument::FindCaseSensitively);
    if (cursor.isNull()) return {};
    const auto block = cursor.block();
    const int offset = cursor.selectionStart() - block.position();
    for (const auto& range : block.layout()->formats())
        if (range.start <= offset && offset < range.start + range.length)
            return range.format.foreground().color();
    return {};
}

bool open(QMainWindow& w, const char* dock) {
    auto* d = w.findChild<QDockWidget*>(dock);
    return d && !d->isHidden();
}

void testAreas(Checker& c, QMainWindow& w) {
    QAction *left = action(w, "actionLeftBar"), *bottom = action(w, "actionBottomPanel"), *right = action(w, "actionRightBar");
    c.check(left && bottom && right, "the three layout buttons exist (left panel, bottom panel, right panel)");
    if (!left || !bottom || !right) return;
    w.findChild<QDockWidget*>("inspectorDock")->show();
    pump(150);
    c.check(right->isChecked(), "the inspector open: the right-panel button is on");
    right->trigger();
    pump(150);
    c.check(!open(w, "inspectorDock") && !right->isChecked(), "Ctrl+Alt+B closes the right panel with the inspector");
    right->trigger();
    pump(150);
    c.check(open(w, "inspectorDock") && right->isChecked(), "pressed again, the inspector comes back");
    auto* console = w.findChild<QDockWidget*>("consoleDock"); // tabs of the bottom panel beside the graphs: put away for this check
    auto* sequencer = w.findChild<QDockWidget*>("sequencerDock");
    if (console) console->hide();
    if (sequencer) sequencer->hide();
    pump(100);
    const bool graphsBefore = open(w, "resultsDock");
    if (graphsBefore) bottom->trigger(), pump(150);
    bottom->trigger();
    pump(150);
    QAction* graphs = action(w, "actionGraphs");
    c.check(open(w, "resultsDock") && graphs && graphs->isChecked(), "an empty bottom panel opens the graphs (and F9 shows them on)");
    if (console) console->show();
    if (sequencer) sequencer->show(), sequencer->raise();
    pump(100);
    bottom->trigger();
    pump(150);
    c.check(!open(w, "resultsDock") && !graphs->isChecked(), "closed again, the graphs close and F9 is off");
    left->trigger();
    pump(150);
    c.check(open(w, "labDock") && left->isChecked(), "an empty left panel opens the Laboratory");
    left->trigger();
    pump(150);
    c.check(!open(w, "labDock") && !left->isChecked(), "Ctrl+B closes it");
    w.findChild<QDockWidget*>("inspectorDock")->hide(); // as its ✕ does
    pump(150);
    c.check(!right->isChecked(), "a panel closed by its own ✕ unchecks its area's button");
    w.findChild<QDockWidget*>("inspectorDock")->show();
    if (graphsBefore) bottom->trigger();
    pump(150);
}

void testMenuAndOnlyView(Checker& c, QMainWindow& w, const QString& dir) {
    auto* menu = w.findChild<QMenu*>("layoutMenu");
    if (menu) emit menu->aboutToShow(); // as opening it does
    QStringList items;
    if (menu) for (QAction* a : menu->actions()) if (!a->isSeparator()) items << a->text();
    std::printf("  layout menu: %s\n", qPrintable(items.join(" | ")));
    c.check(items.contains("Инспектор") && items.contains("Лаборатория") && items.contains("Графики") && items.contains("Полка инструментов") && items.contains("Только 3D-вид"),
            "the layout menu lists the panels one by one and the 3D-only mode");
    c.check(items.contains("Нижняя панель во всю ширину"), "the layout menu has the bottom panel in the window's whole width");
    QAction* only = action(w, "actionOnlyViewport");
    if (!only) return;
    auto* shelf = w.findChild<QToolBar*>("toolShelf");
    const bool shelfBefore = shelf && !shelf->isHidden(), statusBefore = !w.statusBar()->isHidden();
    only->trigger();
    pump(200);
    if (!dir.isEmpty()) w.grab().save(dir + "/layout-only-view.png");
    int openDocks = 0;
    for (QDockWidget* d : w.findChildren<QDockWidget*>()) openDocks += !d->isFloating() && !d->isHidden();
    c.check(openDocks == 0 && (!shelf || shelf->isHidden()) && w.statusBar()->isHidden(),
            "only the 3D view: no panel, no tool shelf, no status line");
    only->trigger();
    pump(200);
    c.check(open(w, "inspectorDock") && (!shelf || shelf->isHidden() != shelfBefore) && w.statusBar()->isHidden() != statusBefore,
            "pressed again, the window is laid out as before");
    if (!dir.isEmpty()) w.grab().save(dir + "/layout-restored.png");
}

// The shelf's three eyes (view_show): the cards in the frame, the labels in the scene and the editor's own marks hidden
// each by its own, the editor's ruler kept; view_show shows them again.
void testDrawingsEye(Checker& c, QMainWindow& w, Viewport* v) {
    QAction *cards = action(w, "toolDrawings"), *labels = action(w, "toolLabels");
    EditorOps* ops = dynamic_cast<MainWindow&>(w).operators();
    if (!cards || !labels) return c.check(false, "the shelf's eyes exist");
    ops->runNow("view_draw", {{"key", "агент/карточка"}, {"text", "шаг"}, {"space", "screen"}, {"place", QJsonArray{0.1, 0.9}}});
    ops->runNow("view_draw", {{"key", "агент/формула"}, {"text", "F = ma"}, {"space", "label"}, {"at", QJsonArray{0, 1, 0}}});
    cards->trigger(); // off
    pump(50);
    const bool cardsOff = !v->shown("агент/карточка") && v->shown("агент/формула") && v->shown("editor/ruler") && !cards->isChecked();
    labels->trigger(); // off too
    pump(50);
    const bool labelsOff = !v->shown("агент/формула") && !labels->isChecked() && !ops->runNow("view_show", {}).value("drawings").toBool();
    ops->runNow("view_show", {{"drawings", true}});
    const bool back = v->shown("агент/карточка") && v->shown("агент/формула") && cards->isChecked() && labels->isChecked();
    QAction* marks = action(w, "toolMarks"); // the third: the editor's own marks, a picture with them not undoing the switch
    if (marks) marks->trigger();
    ops->runNow("view_screenshot", {{"marks", false}});
    const bool marksOff = marks && !v->marksVisible() && !marks->isChecked() && !ops->runNow("view_show", {}).value("marks").toBool();
    ops->runNow("view_show", {{"marks", true}});
    const bool marksBack = v->marksVisible() && marks && marks->isChecked();
    ops->runNow("view_draw", {{"clear", true}, {"key", "агент/"}});
    c.check(cardsOff && labelsOff && back && marksOff && marksBack,
            "the shelf's three eyes hide the cards in the frame, the labels in the scene and the editor's own marks each by its own "
            "(the editor's ruler kept; a picture without marks leaves the switch as it was); view_show shows them again");
}

// A panel torn off is a framed window that can be maximized (a second screen); its ✕ puts it back in its place.
void testTornOff(Checker& c, QMainWindow& w) {
    auto* d = w.findChild<QDockWidget*>("consoleDock");
    if (!d) return c.check(false, "the console's panel exists");
    d->show();
    d->setFloating(true);
    const bool framed = waitUntil([&] { return bool(d->windowFlags() & Qt::WindowMaximizeButtonHint); }, 2000);
    d->close(); // its ✕: back in its place, shown
    pump(50);
    const bool home = !d->isFloating() && d->isVisible();
    std::printf("  torn off: framed %s, back home %s (floating %s, visible %s)\n", framed ? "yes" : "no", home ? "yes" : "no",
                d->isFloating() ? "yes" : "no", d->isVisible() ? "yes" : "no");
    c.check(framed && home, "a panel torn off is a framed window with a maximize button; its ✕ puts it back in its place, shown");
}

// «Файл → Примеры…», pressed as a person presses it: the gallery shows the example scenes - a tile each -, closed again.
void testGallery(Checker& c, QMainWindow& w) {
    QAction* button = w.findChild<QAction*>("actionExamples");
    if (!button) return c.check(false, "«Файл» has «Примеры…»");
    int tiles = -1;
    QTimer::singleShot(400, &w, [&] { // the gallery runs its own loop: looked at from inside it, then closed
        if (auto* list = w.findChild<QListWidget*>("galleryList")) tiles = list->count();
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) dialog->reject();
    });
    button->trigger();
    std::printf("  «Примеры»: %d scenes in the gallery\n", tiles);
    c.check(tiles >= 3, "«Примеры» shows the example scenes (examples/scenes), a tile each");
}

void testStartCard(Checker& c, QMainWindow& w, const QString& shotsDir) {
    auto* ops = dynamic_cast<MainWindow&>(w).operators();
    ops->runNow("scene_new", {});
    auto* card = w.findChild<QWidget*>("startCard");
    auto* play = w.findChild<QWidget*>("playCard");
    if (!card || !play) return c.check(false, "the two start cards exist");
    // Opening the canvas transfers focus to it. Idle Esc still belongs to the window.
    auto* graph = action(w, "actionGraph");
    if (!graph) return c.check(false, "graph action exists");
    graph->trigger();
    pump(100);
    auto* types = w.findChild<QComboBox*>("graphType");
    bool icons = types && types->count() >= 16 && types->findData("gamepad") >= 0;
    if (types) for (int i = 0; i < types->count(); ++i)
        icons = icons && !types->itemIcon(i).pixmap(20).isNull();
    c.check(icons, "all graph node types have an icon");
    {
        graphui::Document doc;
        auto& camera = doc.nodes[1];
        camera.id = 1;
        camera.setType("stereo");
        camera.object = 42;
        auto& code = doc.nodes[2];
        code.id = 2;
        code.setType("code");
        code.code.channels[0] = "camera";
        auto& scope = doc.nodes[3];
        scope.id = 3;
        scope.setType("scope");
        ke::SceneGraph scene;
        auto& sensor = scene.sensors.emplace_back();
        sensor.id = 42;
        sensor.kind = ke::SensorKind::Stereo;
        doc.refresh(scene);
        graphui::Preview preview;
        preview.sync(doc);
        const auto values = preview.snapshot(doc)["nodes"].toArray().first().toObject()["values"].toObject();
        c.check(types && types->findData("stereo") >= 0 && values["camera"].toObject()["sensor"].toInt() == 42 &&
                doc.candidates(1,true,0) == QSet<graphui::Endpoint>{{2,0}},
                "stereo camera sends its device handle only to a matching typed input");
        sensor.kind = ke::SensorKind::Camera;
        doc.refresh(scene);
        c.check(!doc.nodes.value(1).available(true,0), "a mono camera cannot supply a stereo pair");
    }
    auto* canvas = w.findChild<QGraphicsView*>("graphCanvas");
    if (canvas) {
        auto* area = canvas->viewport();
        const QPointF at(area->width()*.84,area->height()*.24);
        const auto anchor = canvas->viewportTransform().inverted().map(at);
        const auto initial = canvas->transform().m11();
        auto roll = [&](int delta) {
            QWheelEvent wheel(at,area->mapToGlobal(at),{},QPoint(0,delta),Qt::NoButton,Qt::NoModifier,
                              Qt::NoScrollPhase,false);
            QApplication::sendEvent(area,&wheel);
            return QLineF(at,canvas->viewportTransform().map(anchor)).length();
        };
        double drift = roll(120);
        const bool enlarged = canvas->transform().m11() > initial;
        for (int i = 0; i < 12; ++i) {
            drift = std::max(drift,roll(-120));
            drift = std::max(drift,roll(120));
        }
        drift = std::max(drift,roll(-120));
        std::printf("  Graph wheel drift %.9f px\n",drift);
        c.check(enlarged && drift < .01 && std::abs(canvas->transform().m11()-initial) < 1e-6,
                "zoom stays on a fractional off-center cursor through repeated wheel events");
        const auto add = ops->runNow("graph_edit",{{"action","add"},{"x",650},{"y",-450}});
        QKeyEvent focus(QEvent::KeyPress,Qt::Key_F,Qt::NoModifier);
        QApplication::sendEvent(canvas,&focus);
        const QPoint center = canvas->mapFromScene(QPointF(746,-416));
        c.check(add["ok"].toBool() && (area->rect().center()-center).manhattanLength() < 4 &&
                canvas->transform().m11() > initial, "F frames the selected node");
        auto* toggle = w.findChild<QToolButton*>("graphInspectorToggle");
        auto* pane = w.findChild<QWidget*>("graphInspector");
        c.check(toggle && pane, "graph has a properties pane and a reachable toggle");
        if (toggle && pane) {
            auto inspector = [&](bool on) {
                return ops->runNow("graph_edit",{{"action","inspector"},{"on",on}})["ok"].toBool();
            };
            auto state = [&] { return ops->runNow("graph_get",{}); };
            const bool wasOpen = state()["inspector"].toBool();
            c.check(inspector(true), "show node properties through the API");
            pump(40);
            const int original = area->width();
            const int panelWidth = pane->width();
            const double scale = canvas->transform().m11();
            const auto selected = state().value("selection");
            if (!shotsDir.isEmpty()) canvas->parentWidget()->grab().save(shotsDir + "/graph-inspector-open.png");
            toggle->click();
            pump(40);
            if (!shotsDir.isEmpty()) canvas->parentWidget()->grab().save(shotsDir + "/graph-inspector-closed.png");
            c.check(pane->isHidden() && toggle->isVisible() && toggle->arrowType() == Qt::LeftArrow &&
                    area->width() >= original + panelWidth && state()["inspector"] == QJsonValue(false) &&
                    state()["selection"] == selected && canvas->transform().m11() == scale,
                    "collapse expands the graph and keeps zoom and selection");
            c.check(!ops->runNow("graph_edit",{{"action","inspector"}})["ok"].toBool() && pane->isHidden(),
                    "inspector requires an explicit bool");
            QKeyEvent showPane(QEvent::KeyPress,Qt::Key_N,Qt::NoModifier);
            QApplication::sendEvent(canvas,&showPane);
            pump(40);
            c.check(pane->isVisible() && toggle->arrowType() == Qt::RightArrow &&
                    area->width() == original && pane->width() == panelWidth &&
                    state()["inspector"].toBool() && state()["selection"] == selected,
                    "N restores the same node properties and width");
            c.check(inspector(wasOpen), "restore the original node properties preference");
        }
        ops->runNow("graph_edit",{{"action","undo"}});
        c.check(ops->runNow("graph_get",{})["selected"].toInt() != add["selected"].toInt(),
                "toggling the inspector leaves graph undo history intact");
        auto edit = [&](QJsonObject a) { return ops->runNow("graph_edit",a)["selected"].toInt(); };
        auto wires = [&] { return ops->runNow("graph_get",{})["wires"].toArray(); };
        const int gen = edit({{"action","add"},{"x",0},{"y",0}});
        edit({{"action","type"},{"id",gen},{"type","generator"}});
        const int sink = edit({{"action","add"},{"x",540},{"y",21}});
        edit({{"action","type"},{"id",sink},{"type","scope"}});
        edit({{"action","connect"},{"from",gen},{"to",sink}});
        edit({{"action","frame"}});
        const auto before = wires();
        const QPointF middle = canvas->mapFromScene(QPointF(407,47));
        QMouseEvent click(QEvent::MouseButtonDblClick,middle,area->mapToGlobal(middle),
                          Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(area,&click);
        const auto inserted = wires();
        QKeyEvent remove(QEvent::KeyPress,Qt::Key_Delete,Qt::NoModifier);
        QApplication::sendEvent(canvas,&remove);
        c.check(inserted.size() == before.size()+1 && wires() == before,
                "double-click a wire, then Delete the scope to restore the original route");
        edit({{"action","undo"}});
        c.check(wires() == inserted, "one undo restores the inline scope and both wires");
        for (int i = 0; i < 6; ++i) edit({{"action","undo"}});
        edit({{"action","clear"}});
        const int a = edit({{"action","add"},{"x",20},{"y",10}});
        const int b = edit({{"action","add"},{"x",370},{"y",10}});
        const int d = edit({{"action","add"},{"x",720},{"y",10}});
        edit({{"action","connect"},{"from",a},{"to",b}});
        edit({{"action","connect"},{"from",b},{"to",d}});
        const auto links = wires();
        auto* pages = w.findChild<QTabBar*>("graphInspectorPages");
        auto* preview = w.findChild<QPlainTextEdit*>("graphCodePreview");
        c.check(pages && preview && preview->isReadOnly(), "graph source preview is read-only");
        if (pages && preview) {
            const auto prior = ops->runNow("graph_get", {});
            const auto assembly = ops->runNow("graph_compile", {});
            edit({{"action","select"},{"id",b}});
            edit({{"action","inspector"},{"on",true},{"page","node"}});
            c.check(pages->currentIndex() == 1 && preview->toPlainText().startsWith("node = {") &&
                    preview->toPlainText().count("\"from\"") == 2, "the middle card shows both incident wires");
            pages->setCurrentIndex(2);
            c.check(ops->runNow("graph_get", {})["inspector_page"] == "graph" &&
                    preview->toPlainText() == assembly["python"].toString() &&
                    preview->extraSelections().size() == 3, "graph page follows the API and highlights card and wires");
            const auto field = codeColor(preview, "\"nodes\"");
            c.check(field.isValid() && codeColor(preview,"graph_compile").isValid() &&
                    field != codeColor(preview,"graph_compile"), "graph syntax survives card and wire highlights");
            edit({{"action","select"},{"id",a}});
            c.check(preview->extraSelections().size() == 2 && preview->textCursor().blockNumber() == 2,
                    "changing cards follows the selected declaration");
            c.check(!ops->runNow("graph_edit",{{"action","inspector"},{"on",false},{"page","invalid"}})["ok"].toBool() &&
                    pages->currentIndex() == 2 && !pane->isHidden(), "bad page cannot change visibility");
            edit({{"action","inspector"},{"on",prior["inspector"]},{"page","properties"}});
            edit({{"action","select"},{"id",prior["selected"]}});
            pump(40);
            c.check(ops->runNow("graph_compile", {}) == assembly, "source navigation never changes graph revision");
        }
        edit({{"action","frame"}});
        auto mouse = [&](QEvent::Type event,int x,int y) {
            const QPointF point = canvas->mapFromScene(QPointF(x,y));
            QMouseEvent input(event,point,area->mapToGlobal(point),event == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton,
                              event == QEvent::MouseButtonRelease ? Qt::NoButton : Qt::LeftButton,Qt::NoModifier);
            QApplication::sendEvent(area,&input);
        };
        mouse(QEvent::MouseButtonPress,-5,-10);
        mouse(QEvent::MouseMove,615,120);
        mouse(QEvent::MouseButtonRelease,615,120);
        const auto members = ops->runNow("graph_get",{})["selection"].toArray();
        c.check(members == QJsonArray{a,b},"left marquee selects two nodes");
        QKeyEvent group(QEvent::KeyPress,Qt::Key_G,Qt::ControlModifier);
        QApplication::sendEvent(canvas,&group);
        auto get = [&]{ return ops->runNow("graph_get",{}); };
        const int folder = get()["selected"].toInt();
        const auto card = get()["nodes"].toArray().last().toObject();
        c.check(folder > d && card["members"].toArray() == members && card["collapsed"].toBool() && wires() == links,
                "group keeps both crossing and internal wires");
        edit({{"action","move"},{"id",folder},{"x",70},{"y",10}});
        mouse(QEvent::MouseButtonDblClick,125,25);
        auto cards = get()["nodes"].toArray();
        c.check(!cards.last().toObject()["collapsed"].toBool() && cards.first().toObject()["x"].toInt() == 70 &&
                cards.at(1).toObject()["x"].toInt() == 420 && wires() == links,"move a group, double click to unfold");
        const int outer = edit({{"action","group"},{"ids",QJsonArray{folder,d}}});
        graphui::Document saved, replay;
        int selected = 0;
        bool ok = outer > folder && saved.load(get());
        for (const auto& cmd : saved.commands()) ok &= replay.apply(cmd,selected).isEmpty();
        c.check(ok && saved.json() == replay.json(),"nested groups replay through graph commands");
        const auto original = ops->runNow("graph_compile",{});
        auto* openCode = w.findChild<QPushButton*>("graphCommands");
        if (openCode) openCode->click();
        auto* source = w.findChild<QPlainTextEdit*>("graphSource");
        auto* check = w.findChild<QPushButton*>("graphCheck");
        auto* commit = w.findChild<QPushButton*>("graphApply");
        c.check(source && check && commit && !source->isReadOnly() && !commit->isEnabled(),
                "assembly opens editable with apply disabled");
        if (source && check && commit) {
            const auto code = source->toPlainText();
            const QString example = "class Stick(NamedTuple):\n    turn: Angle\n"
                                    "def compute(scan: LidarScan) -> Stick:\n"
                                    "    '''first\n    # not a comment'''\n"
                                    "    return Stick(1e-3)  # note\n"
                                    "KINETICA_LABEL = \"escaped \\\"# text\"";
            source->setPlainText(example);
            const auto color = [source](const QString& word) { return codeColor(source, word); };
            c.check(source->toPlainText() == example && color("Stick").isValid() &&
                    color("Stick") == color("LidarScan") && color("Stick") == color("Angle") &&
                    color("def").isValid() && color("def") == color("return") &&
                    color("compute").isValid() && color("compute") != color("def") &&
                    color("KINETICA_LABEL").isValid() && color("KINETICA_LABEL") != color("1e-3"),
                    "Python and Kinetica symbols have syntax colors without modifying the source");
            c.check(color("first").isValid() && color("first") == color("# not") &&
                    color("first") == color("# text") && color("# note").isValid() &&
                    color("first") != color("# note"), "triple quotes and escaped quotes protect embedded hashes");
            source->setPlainText("ed.graph_edit(action='clear')");
            check->click();
            c.check(!commit->isEnabled() && ops->runNow("graph_compile",{}) == original,
                    "reject other Python calls without changing the graph");
            auto modified = code;
            modified.replace("\"x\": 70,", "\"x\": 71,");
            source->setPlainText(modified);
            check->click();
            c.check(commit->isEnabled() && ops->runNow("graph_compile",{}) == original,
                    "checking the edited source does not change a nested group");
            source->appendPlainText("# edit");
            c.check(!commit->isEnabled(),"a new edit needs a new check");
            check->click();
            commit->click();
            c.check(ops->runNow("graph_compile",{})["python"] == modified && wires() == links,
                    "the dialog applies the same assembly as the API");
            edit({{"action","undo"}});
            c.check(ops->runNow("graph_compile",{}) == original, "one undo restores the exact graph");
        }
        edit({{"action","ungroup"},{"id",outer}});
        edit({{"action","ungroup"},{"id",folder}});
        c.check(get()["nodes"].toArray().size() == 3 && wires() == links,"ungroup preserves connections");
        edit({{"action","clear"}});
        const int fusion = edit({{"action","add"},{"x",0},{"y",0}});
        edit({{"action","type"},{"id",fusion},{"type","sensorFusion"}});
        edit({{"action","frame"}});
        mouse(QEvent::MouseButtonPress,145,130);
        auto* combo = canvas->findChild<QComboBox*>("graphFusionMethod");
        if (combo) {
            combo->setCurrentIndex(1);
            combo->activated(1);
            combo->hidePopup();
        }
        auto method = [&]{return get()["nodes"].toArray().first().toObject()["algorithm"].toString();};
        c.check(combo && method() == "complementary","inline selector commits the fusion method");
        edit({{"action","undo"}});
        c.check(method() == "kalman" && ops->runNow("graph_edit",{{"action","sensorFusion"},{"id",fusion},
                {"algorithm","unknown"}}).contains("error"),"undo restores the filter, unknown algorithms are rejected");
        auto eye = [&] {return get()["overlays"].toArray().first().toObject();};
        const bool previewed = eye()["visible"].toBool() && !eye()["pinned"].toBool();
        mouse(QEvent::MouseButtonPress,240,15);
        mouse(QEvent::MouseButtonRelease,240,15);
        edit({{"action","select"},{"id",0}});
        c.check(previewed && eye()["pinned"].toBool() && eye()["visible"].toBool(),
                "click the eye to keep an overlay after deselection");
        graphui::Document pinned, restored;
        int active = 0;
        bool replayed = pinned.load(get());
        for (const auto& cmd : pinned.commands()) replayed &= restored.apply(cmd,active).isEmpty();
        c.check(replayed && restored.nodes.value(fusion).pinned, "pin survives save and command replay");
        edit({{"action","select"},{"id",fusion}});
        edit({{"action","pin"},{"id",fusion},{"on",false}});
        c.check(!eye()["visible"].toBool() && !eye()["pinned"].toBool(),"unpin hides the selected layer");
        edit({{"action","undo"}});
        c.check(eye()["pinned"].toBool(),"undo restores pinned overlay");
        edit({{"action","clear"}});
        const int laser = edit({{"action","add"},{"x",0},{"y",0}});
        edit({{"action","type"},{"id",laser},{"type","lidar"}});
        edit({{"action","frame"}});
        auto rayMode = [&]{return get()["nodes"].toArray().first().toObject()["ray_mode"].toString();};
        c.check(rayMode() == "live","lidar display defaults to Live");
        mouse(QEvent::MouseButtonPress,160,72);
        auto* rayChoice = canvas->findChild<QComboBox*>("graphLidarRayMode");
        if (rayChoice) {
            rayChoice->setCurrentIndex(1);
            rayChoice->activated(1);
            rayChoice->hidePopup();
        }
        graphui::Document raw, fromCommands;
        bool valid = raw.load(get());
        for (const auto& cmd : raw.commands()) valid &= fromCommands.apply(cmd,active).isEmpty();
        c.check(rayChoice && rayMode() == "raw" && valid && raw.json() == fromCommands.json(),
                "lidar selector, save and command replay preserve Raw");
        edit({{"action","undo"}});
        c.check(rayMode() == "live" && ops->runNow("graph_edit",{{"action","lidar"},{"id",laser},
                {"ray_mode","other"}}).contains("error"),"undo restores Live and invalid modes are rejected");
        edit({{"action","type"},{"id",laser},{"type","stereo"}});
        edit({{"action","frame"}});
        auto depthPreview = [&]{return get()["nodes"].toArray().first().toObject()["depth_preview"].toBool();};
        const bool off = !depthPreview();
        mouse(QEvent::MouseButtonPress,205,73);
        mouse(QEvent::MouseButtonRelease,205,73);
        graphui::Document stereo, copy;
        bool restoredPreview = stereo.load(get());
        for (const auto& cmd : stereo.commands()) restoredPreview &= copy.apply(cmd,active).isEmpty();
        c.check(off && depthPreview() && restoredPreview && stereo.json() == copy.json(),
                "stereo depth thumbnail toggles on the card and survives command replay");
        edit({{"action","undo"}});
        c.check(!depthPreview(), "undo hides the depth thumbnail");
        edit({{"action","clear"}});
    } else c.check(false,"graph canvas exists");
    c.check(card->isVisible(), "a blank scene offers the examples");
    const auto key = ops->runNow("ui_key", {{"key", "Escape"}, {"window", true}});
    pump(50);
    std::printf("  Esc focus: %s, start %d, play %d\n", qPrintable(key["focus"].toString()), card->isVisible(), play->isVisible());
    c.check(!card->isVisible() && !play->isVisible(), "Esc dismisses the empty scene card without exposing Play");
    ops->runNow("scene_new", {});
    pump(50);
    c.check(!card->isVisible() && !play->isVisible(), "a new blank scene respects the dismissal");
    if (auto* dock = w.findChild<QDockWidget*>("actionGraphDock")) dock->hide();
}

void testNetworkMap(Checker& c) {
    graphui::NetworkView network(nullptr);
    network.inspect(17,"pilot",{2,2});
    const QJsonObject sample{{"layers",QJsonArray{QJsonArray{0.,1.},QJsonArray{1.,0.}}},
                             {"stages",QJsonArray{QJsonArray{"Conv1D",QJsonArray{QJsonArray{.1,.25}}}}}};
    network.sample(sample,{});
    auto* canvas = network.findChild<QWidget*>("networkMap");
    auto* value = network.findChild<QLabel*>("networkValue");
    c.check(canvas && value,"the neural map and selection are available");
    if (!canvas || !value) return;
    canvas->resize(500,400);
    const QPointF at(370,25);
    QWheelEvent wheel(at,canvas->mapToGlobal(at),{},QPoint(0,480),Qt::NoButton,Qt::NoModifier,
                      Qt::NoScrollPhase,false);
    QApplication::sendEvent(canvas,&wheel);
    const auto zoomed = network.configure({});
    auto pan = [](const QJsonObject& r) { return QPointF(r["pan_x"].toDouble(),r["pan_y"].toDouble()); };
    const double scale = zoomed["zoom"].toDouble();
    c.check(scale>2 && QLineF(at,pan(zoomed)+at*scale).length()<.01,"wheel zoom pins the cell under the pointer");
    auto mouse = [&](QEvent::Type type, QPointF pos) {
        QMouseEvent event(type,pos,canvas->mapToGlobal(pos),type==QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton,
                          type==QEvent::MouseButtonRelease ? Qt::NoButton : Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(canvas,&event);
    };
    const QPointF moved(409,76);
    mouse(QEvent::MouseButtonPress,at);
    mouse(QEvent::MouseMove,moved);
    mouse(QEvent::MouseButtonRelease,moved);
    network.sample(sample,{});
    c.check(QLineF(pan(network.configure({}))-pan(zoomed),moved-at).length()<.01,
            "pan survives incoming frames");
    mouse(QEvent::MouseButtonPress,moved);
    mouse(QEvent::MouseButtonRelease,moved);
    c.check(value->text().contains("Conv1D") && value->text().contains("0.25"),
            "zoomed activation lookup uses inverse pan and scale");
    mouse(QEvent::MouseButtonDblClick,moved);
    const auto fit = network.configure({});
    c.check(fit["zoom"].toDouble()==1 && pan(fit).isNull(),"double click fits the full network");
}

// The contract's table of names (docs/contracts/ui.md, «Путь для руки»): every element it names - the last cell of a row - is in the window, so the document and the window
// cannot part.
void testContractNames(Checker& c, QMainWindow& w) {
    // Self-tests skip external plugins. Construct the native network control
    // through the usual plugin panel factory so its public names are tested too.
    PluginPanel network({{"children",QJsonArray{QJsonObject{{"kind","network"}}}}}, {}, &w);
    QFile doc(QStringLiteral(KE_SOURCE_DIR) + "/docs/contracts/ui.md");
    QStringList missing;
    int names = 0;
    if (doc.open(QIODevice::ReadOnly)) {
        const QString text = QString::fromUtf8(doc.readAll());
        const int from = text.indexOf("<!-- ui-names -->"), to = text.indexOf("<!-- /ui-names -->");
        static const QRegularExpression cell("`([A-Za-z][A-Za-z0-9_]*)`");
        for (const QString& row : (from >= 0 && to > from ? text.mid(from, to - from) : QString()).split('\n')) {
            if (!row.startsWith("| ")) continue;
            for (QRegularExpressionMatchIterator m = cell.globalMatch(row.section('|', -2, -2)); m.hasNext();) {
                const QString name = m.next().captured(1);
                ++names;
                if (!w.findChild<QObject*>(name)) missing << name;
            }
        }
    }
    std::printf("  the contract's table names %d elements of the window; missing: %s\n", names, missing.isEmpty() ? "none" : qPrintable(missing.join(' ')));
    c.check(names > 15 && missing.isEmpty(), "every element the UI contract's table names is in the window");
}

} // namespace

int runLayoutTests(QMainWindow& w, SceneBuilder& b, Viewport* v, const QString& shotsDir) {
    Checker c;
    (void)b;
    testAreas(c, w);
    testMenuAndOnlyView(c, w, shotsDir);
    testDrawingsEye(c, w, v);
    testTornOff(c, w);
    testGallery(c, w);
    testStartCard(c, w, shotsDir);
    testSignalGraphs(c);
    testNetworkMap(c);
    testContractNames(c, w);
    return c.failures;
}
