// Live signal graph checks, called from the layout self-test.
#include "SelfTestSupport.h"
#include "MainWindow.h"
#include "ApiConsole.h"
#include "NodeGraphPreview.h"
#include "Gamepad.h"
#include "GraphOverlay.h"
#include "SensorGlyphs.h"
#include "scene/Assembly.h"
#include "sim/Simulation.h"
#include "UiLanguage.h"
#include <QFile>
#include <QJsonDocument>
#include <QRegularExpression>
#include <cmath>

using namespace selftest;
namespace {
void testGraphPreview(Checker& c) {
    {
        graphui::Document paths, restored;
        int current = 0;
        QJsonObject spec{{"names", QJsonArray{"speed"}}, {"channels", QJsonArray{"value"}},
                         {"output","value"}, {"paths",true}};
        c.check(paths.apply({{"action","add"},{"x",0},{"y",0}},current).isEmpty() &&
                paths.apply({{"action","type"},{"id",1},{"type","code"},{"file","pilot.py"}},current).isEmpty() &&
                paths.updateCode(1,spec).isEmpty() &&
                paths.apply({{"action","pin"},{"id",1},{"on",true}},current).isEmpty() &&
                restored.load(paths.json()) && restored.nodes.value(1).pinned &&
                !restored.nodes.value(1).code.enabled, "a path preview survives reload without granting execution");
        spec.remove("paths");
        c.check(restored.updateCode(1,spec).isEmpty() && !restored.nodes.value(1).spatial() &&
                !restored.nodes.value(1).pinned, "removing path diagnostics clears the preview eye");
    }
    graphui::Document doc;
    int selected = 0;
    auto edit = [&](QJsonObject a) { return doc.apply(a, selected).isEmpty(); };
    for (int i = 1; i <= 3; ++i) {
        c.check(edit({{"action","add"}, {"x",i*300}, {"y",0}}) &&
                edit({{"action","type"}, {"id",i}, {"type",i == 1 ? "imu" : "cube"}}), "create a typed node");
    }
    c.check(doc.nodes[1].outputs == QStringList{"orientation","accel","gyro","bodyOrientation"} &&
            !doc.nodes[1].shows(true,3) && doc.nodes[2].inputs == QStringList{"orientation","position"} &&
            doc.nodes[2].outputs == QStringList{"position"}, "the type supplies all ports");
    c.check(!edit({{"action","connect"},{"from",1},{"out",1},{"to",2}}), "accel cannot drive orientation");
    c.check(edit({{"action","connect"},{"from",1},{"to",2}}) && edit({{"action","connect"},{"from",1},{"to",3}}),
            "one output drives two cubes");
    graphui::Document copy;
    c.check(copy.load(doc.json()) && copy.json() == doc.json(), "typed links survive reloading");
    c.check(!edit({{"action","type"},{"id",1},{"type","cube"}}) && doc.json() == copy.json(), "a type change preserves incompatible wiring on failure");
    graphui::Preview live;
    live.sync(doc);
    live.advance(120);
    const auto* source = live.reading(1);
    c.check(source && source->oriented && source->orientation.angle() > .05 &&
            source == live.reading(2) && source == live.reading(3), "both cube previews share one moving IMU sample");
    c.check(edit({{"action","disconnect"},{"from",1},{"to",2}}), "disconnect one cube");
    live.sync(doc);
    c.check(!live.reading(2) && live.reading(3) && live.reading(3) == live.reading(1), "the second cube keeps its signal");
    c.check(edit({{"action","port"},{"id",1},{"side","out"},{"index",1},{"visible",false}}) &&
            !doc.nodes[1].shows(true,1) && doc.nodes[1].shows(true,2) &&
            edit({{"action","port"},{"id",1},{"side","out"},{"index",0},{"visible",false}}) &&
            !doc.connected(1, true, 0) && doc.wires.isEmpty(),
            "switching off an IMU port removes the wire");
    c.check(copy.load(doc.json()) && copy.json() == doc.json(), "port visibility survives reload");
    live.sync(copy);
    c.check(!live.reading(3) && edit({{"action","port"},{"id",1},{"side","out"},{"index",0},{"visible",true}}),
            "disabled IMU output does not reach the cube");
    c.check(edit({{"action","add"},{"x",100},{"y",120}}) &&
            edit({{"action","type"},{"id",4},{"type","scope"}}) &&
            edit({{"action","connect"},{"from",1},{"out",1},{"to",4}}) && doc.nodes[1].shows(true,1),
            "connecting an accelerometer to a scope reveals its port");
    live.sync(doc);
    for (int i = 0; i < 630; ++i) live.advance(1);
    c.check(live.traces().size() == 1 && live.traces().at(4).pending.size() == 600 &&
            live.traces().at(4).pending.back().values[2] == live.reading(1)->a.z, "only scopes buffer samples, with a fixed cap");
    c.check(edit({{"action","disconnect"},{"from",1},{"out",1},{"to",4}}) &&
            edit({{"action","connect"},{"from",1},{"to",4}}) &&
            edit({{"action","bind"},{"id",2},{"object",31}}) && edit({{"action","bind"},{"id",3},{"object",32}}) &&
            edit({{"action","connect"},{"from",2},{"to",3},{"in",1},{"offset",QJsonArray{1,0,0}}}) &&
            !edit({{"action","connect"},{"from",3},{"to",2},{"in",1}}), "position with offset is independent of orientation, cycles rejected");
    c.check(!doc.candidates(3,true,0).contains({2,1}) && !doc.candidates(2,false,1).contains({3,0}),
            "dragging from either end excludes a property cycle");
    c.check(edit({{"action","add"},{"x",300},{"y",320}}) && edit({{"action","type"},{"id",5},{"type","body"}}) &&
            edit({{"action","bind"},{"id",5},{"object",33}}) &&
            edit({{"action","connect"},{"from",5},{"to",2},{"in",1}}), "a physical body feeds a chain of visual cubes");
    ke::SceneGraph scene;
    for (int id : {31,32,33}) {
        ke::Entity e;
        e.id = id;
        e.position = {0,2,0};
        e.rigid.enabled = id == 33;
        scene.entities.push_back(e);
    }
    ke::Simulation sim;
    sim.load(scene);
    live.sync(doc);
    sim.stepFrame();
    live.step(*sim.robot(), *sim.physics());
    const auto* p = live.position(5);
    const auto* a = live.position(2);
    const auto* b = live.position(3);
    c.check(p && a && b && p->y < 2 && p->y == a->y && b->y == a->y && b->x-a->x == 1 &&
            !sim.robot()->setVisualPose(33, b, nullptr), "the falling body is read only, both visual positions follow");
    c.check(live.reading(5) && live.reading(5)->oriented && live.traces().at(4).pending.size() == 1 &&
            live.traces().at(4).pending.front().ns == sim.robot()->clockNs(), "body orientation and simulator-clock scope sample");
    {
        graphui::Preview source, viewer;
        source.sync(doc);
        viewer.sync(doc);
        graphui::GraphOverlay overlay;
        auto trailLines = [&]() {
            viewer.copySamples(source,{5});
            for (const auto& layer : overlay.build(doc,viewer,{5},nullptr))
                if (layer.vertexOpacity) return layer.lines;
            return std::vector<float>{};
        };
        source.readPositions(scene);
        source.advance(1);
        scene.entities.back().position.x = 1;
        source.readPositions(scene);
        constexpr int half = int(graphui::Preview::trailDurationNs / 2'000'000);
        source.advance(half);
        const auto fresh = trailLines();
        c.check(fresh.size() == 8 && fresh[3] == .5f && fresh[7] == 1.f && trailLines() == fresh,
                "trail opacity follows simulation time at each endpoint and freezes on pause");
        source.advance(half);
        const auto fading = trailLines();
        c.check(fading.size() == 8 && fading[3] == 0.f && fading[7] == .5f,
                "a stationary body fades without adding points");
        viewer.copySamples(source,{});
        source.advance(half);
        c.check(trailLines().empty() && viewer.trail(5) && viewer.trail(5)->size() == 2,
                "showing a hidden trail never revives expired segments or erases measurements");
        auto paired = doc;
        paired.nodes[6] = paired.nodes[5];
        paired.nodes[6].id = 6;
        paired.nodes[6].object = 34;
        auto track = scene;
        auto second = track.entities.back();
        second.id = 34;
        second.color = {1,.35f,.03f};
        track.entities.back().color = {.05f,.65f,.7f};
        track.entities.push_back(second);
        graphui::Preview race;
        race.sync(paired);
        race.readPositions(track);
        race.advance(10);
        for (auto& body : track.entities) body.position.x += 1;
        race.readPositions(track);
        race.advance(10);
        std::vector<LineLayer> trails;
        for (auto& layer : overlay.build(paired,race,{6,5},nullptr,&track))
            if (layer.vertexOpacity) trails.push_back(layer);
        c.check(trails.size()==2 && trails[0].colour.z()>trails[0].colour.x() &&
                trails[1].colour.x()>trails[1].colour.z() && trails[0].pixels>trails[1].pixels &&
                trails[0].lines==trails[1].lines, "overlapping trails retain both body colours on the original path");
        race.sync(paired);
        c.check(!race.trail(5) && !race.trail(6), "a fresh run starts with no previous trails");
    }
    c.check(edit({{"action","delete"},{"id",5}}) && ke::findEntity(sim.robot()->live(),33) &&
            edit({{"action","delete"},{"id",4}}), "deleting a reader does not remove its object");
    live.sync(doc);
    c.check(live.traces().empty(), "removing the scope stops capture");
}

void testGraphProperties(Checker& c) {
    ke::SceneGraph scene;
    for (int i = 0; i < 4; ++i) {
        ke::Entity e;
        e.id = i+1;
        e.position = {ke::Real(i),2,0};
        e.rigid.enabled = i == 3;
        if (!i) {
            e.color = {1,0,0};
            e.texture.kind = ke::TextureKind::Checker;
            e.texture.repeats = 13;
            e.opacity = ke::Real(.65);
            e.emission.enabled = true;
        }
        scene.entities.push_back(e);
    }
    graphui::Document doc;
    int selected = 0;
    auto edit = [&](QJsonObject args) { return doc.apply(args, selected).isEmpty(); };
    for (int i = 1; i <= 5; ++i) {
        c.check(edit({{"action","add"},{"x",i*100},{"y",0}}) &&
                edit({{"action","type"},{"id",i},{"type",i == 5 ? "scope" : i == 4 ? "body" : "cube"}}) &&
                (i == 5 || edit({{"action","bind"},{"id",i},{"object",i}})), "create a property node");
    }
    c.check(doc.refresh(scene) && !doc.refresh(scene) && doc.nodes[1].outputs.contains("intensity") &&
            !doc.nodes[2].outputs.contains("intensity") && doc.nodes[4].outputs.contains("density") &&
            doc.nodes[4].inputs.isEmpty(), "ports reflect the actual components and write policy");
    c.check(doc.nodes[1].matchPort(false, "color") == doc.nodes[1].inputs.indexOf("color") &&
            doc.nodes[1].matchPort(false, "value") == -1 &&
            doc.nodes[2].matchPort(false, "value") == doc.nodes[2].inputs.indexOf("opacity") &&
            doc.nodes[2].matchPort(false, "density") == -1, "header matching uses exact keys, types and units without guessing");
    auto link = [&](int from, int to, const char* key) {
        return edit({{"action","connect"},{"from",from},{"to",to},{"name",key}});
    };
    c.check(!link(1,5,"texture") && !link(1,4,"color") &&
            !edit({{"action","connect"},{"from",1},{"name","color"},{"to",2},{"in",1}}) &&
            !edit({{"action","connect"},{"from",1},{"name","size"},{"to",2},{"in",1}}),
            "texture is not numeric, physical readers cannot be driven, RGB and size are not positions");
    c.check(link(2,3,"color") && link(1,2,"color") && link(2,1,"position") &&
            link(1,2,"texture") && link(1,2,"opacity") && link(2,5,"color") &&
            !link(3,1,"color") && !link(1,3,"color"), "acyclic dependencies per property, including reverse routes and fan-out");
    c.check(edit({{"action","port"},{"id",2},{"side","out"},{"name","texture"},{"visible",true}}),
            "named ports switch independently");
    graphui::Document copy;
    c.check(copy.load(doc.json()) && copy.json() == doc.json(), "property slots survive a reload");
    ke::Simulation sim;
    sim.load(scene);
    sim.stepFrame();
    ke::Frame before;
    sim.fill(before);
    graphui::Preview live;
    live.sync(doc);
    live.step(*sim.robot(), *sim.physics());
    const auto& graph = sim.robot()->live();
    const auto* target = ke::findEntity(graph, 2);
    c.check(target && target->color.y == 0 && target->texture == scene.entities[0].texture &&
            target->opacity == scene.entities[0].opacity && ke::findEntity(graph, 3)->color.y == 0 &&
            live.position(1)->x == 1 && scene.entities[1].color.y != 0, "same-step propagation and authored scene isolation");
    ke::Frame after;
    sim.fill(after);
    const auto drawn = std::find_if(after.bodies.begin(), after.bodies.end(), [](const auto& b) { return b.object == 2; });
    c.check(drawn != after.bodies.end() && drawn->color.y == 0 && drawn->texture.repeats == 13 &&
            drawn->opacity == target->opacity, "the cached render frame follows material wires");
    const auto nodes = live.snapshot(doc)["nodes"].toArray();
    c.check(nodes[1].toObject()["values"].toObject()["texture"].toObject()["kind"].toString() == "checker" &&
            live.traces().at(5).pending.back().values[0] == 1, "the graph API and plot see the material");
    auto colorPort = [&](int id, const char* side, bool on) {
        return edit({{"action","port"},{"id",id},{"side",side},{"name","color"},{"visible",on}});
    };
    const auto wired = doc;
    c.check(colorPort(2, "in", false) && copy.load(doc.json()) && copy.json() == doc.json() &&
            copy.wires.size() == wired.wires.size()-1 && !copy.connected(2,false,2) && copy.connected(2,true,2),
            "disabling one input removes only its incoming wire, including after reload");
    live.sync(copy);
    live.step(*sim.robot(), *sim.physics());
    c.check(target->color.y == scene.entities[1].color.y && target->texture.repeats == 13 &&
            ke::findEntity(graph, 3)->color.y == target->color.y,
            "releasing color restores its own value and leaves the texture active");
    c.check(colorPort(2, "in", true) && !doc.connected(2,false,2) && link(4,2,"color"),
            "an enabled input is free to take another source");
    doc = wired;
    c.check(colorPort(2, "out", false) && doc.wires.size() == wired.wires.size()-2 &&
            doc.connected(2,false,2) && !doc.connected(2,true,2), "cut both branches of one output only");
    live.sync(doc);
    live.step(*sim.robot(), *sim.physics());
    c.check(target->color.y == 0 && ke::findEntity(graph, 3)->color.y != 0 && live.traces().empty(),
            "both destinations released, input still driving the color");
    c.check(colorPort(2, "out", true) && !doc.connected(2,true,2), "re-enabling alone never resurrects wires");
    doc = wired;
    live.sync(doc);
    live.step(*sim.robot(), *sim.physics());
    c.check(ke::findEntity(graph, 3)->color.y == 0 && live.traces().at(5).pending.back().values[0] == 1,
            "restoring the saved document brings all the branches back");
    c.check(link(1,2,"orientation") && !link(1,5,"intensity"), "occupied scope stays connected");
    c.check(edit({{"action","disconnect"},{"from",2},{"to",5},{"name","color"}}) &&
            link(1,5,"intensity"), "a component feeds the freed scope");
    const auto index = doc.nodes[1].outputs.indexOf("intensity");
    scene.entities[0].emission.enabled = false;
    c.check(doc.refresh(scene) && !doc.nodes[1].available(true,index) && doc.connected(1,true,index),
            "removed component reserves its wired slot");
    live.sync(doc);
    live.step(*sim.robot(), *sim.physics());
    c.check(live.traces().at(5).pending.empty(), "an unavailable output does not emit zero or stale data");
    scene.entities[0].emission.enabled = true;
    c.check(doc.refresh(scene) && doc.nodes[1].available(true,index), "component restored at the same slot");
    live.sync(doc);
    live.step(*sim.robot(), *sim.physics());
    c.check(live.traces().at(5).pending.size() == 1, "restored property resumes its own wire");
}

void testGraphWheels(Checker& c) {
    const auto file = MainWindow::scenesDir() + "/depz/depz_two_wheels.kscene";
    QFile sceneFile(file), graphFile(file + ".graph.json");
    ke::SceneGraph scene;
    std::string error;
    graphui::Document doc;
    const bool loaded = sceneFile.open(QIODevice::ReadOnly) && graphFile.open(QIODevice::ReadOnly) &&
        scene.load(sceneFile.readAll().toStdString(), error) &&
        doc.load(QJsonDocument::fromJson(graphFile.readAll()).object());
    c.check(loaded, "load the two-wheel scene and its portable graph");
    if (!loaded) return;
    doc.refresh(scene);
    int selected = 0;
    auto edit = [&](QJsonObject args) { return doc.apply(args, selected).isEmpty(); };
    c.check(doc.wires.size() == 4 && doc.nodes[1].available(false, 0) && doc.nodes[5].available(true, 0) &&
            !edit({{"action","bind"},{"id",2},{"object",5}}) &&
            !edit({{"action","generator"},{"id",3},{"signal","value"}}), "one writer per hinge and angular speed only");
    const auto saved = doc.json();
    const auto leftEncoder = doc.focus(scene,4), rightEncoder = doc.focus(scene,5);
    const auto bothMounts = [](const graphui::Focus& view) {
        return view.mounts.size() == 2 && view.mounts[0].parent == 1 && view.mounts[0].child == 4 &&
               view.mounts[1].parent == 2 && view.mounts[1].child == 5;
    };
    c.check(bothMounts(doc.focus(scene,0)) && bothMounts(leftEncoder) && bothMounts(rightEncoder) &&
            bothMounts(doc.focus(scene,3)) && bothMounts(doc.focus(scene,2)),
            "both wheel mounts remain visible with either branch, an unrelated node or nothing selected");
    auto detached = doc;
    detached.nodes[4].object = 0;
    const auto remaining = detached.focus(scene,1);
    c.check(remaining.related.empty() && remaining.mounts.size() == 1 &&
            remaining.mounts.first().parent == 2 && remaining.mounts.first().child == 5,
            "detaching one encoder removes only its mount");
    c.check(doc.canMount(scene,4,2) && doc.canMount(scene,5,1) &&
            !doc.canMount(scene,4,3) && !doc.canMount(scene,4,5) && !doc.canMount(scene,1,4) &&
            !detached.canMount(scene,4,2), "mount gesture requires a bound device and a suitable host");
    scene.sensors[0].parent = 6;
    const auto transferred = doc.focus(scene,4);
    c.check(transferred.joint == 6 && transferred.body == 4 && transferred.related == QList<int>{2} &&
            doc.focus(scene,2).related == QList<int>{4,5} && doc.json() == saved,
            "two encoders can share a hinge without rewiring their outputs");
    scene.sensors[0].parent = 5;
    c.check(leftEncoder.body == 3 && leftEncoder.joint == 5 && leftEncoder.related == QList<int>{1} &&
            rightEncoder.body == 4 && rightEncoder.joint == 6 && rightEncoder.related == QList<int>{2} &&
            doc.focus(scene,1).related == QList<int>{4} && !doc.focus(scene,3).body && !doc.focus(scene,0).body,
            "a device and its own hinge share a wheel, without a signal wire");
    const auto view = doc.connectedView();
    c.check(view[4].shows(true,0) && !view[4].shows(true,1) && view[1].shows(false,0) &&
            doc.nodes[4].shows(true,1) && doc.json() == saved, "filtering leaves the authored graph intact");
    auto unplugged = doc;
    c.check(doc.candidates(3,true,0).isEmpty() &&
            unplugged.apply({{"action","disconnect"},{"from",3},{"to",1}}, selected).isEmpty() &&
            bothMounts(unplugged.focus(scene,0)) &&
            unplugged.candidates(3,true,0) == QSet<graphui::Endpoint>{{1,0}} &&
            unplugged.candidates(1,false,0) == QSet<graphui::Endpoint>{{3,0}} &&
            unplugged.candidates(4,true,0).isEmpty(), "highlight only compatible unoccupied ports in either direction");
    ke::Simulation sim;
    sim.load(scene);
    graphui::Preview live;
    live.sync(doc);
    auto advance = [&](int frames) {
        while (frames-- > 0) {
            sim.stepFrame();
            live.step(*sim.robot(), *sim.physics());
        }
    };
    advance(75);
    const auto links = live.snapshot(doc)["wires"].toArray();
    c.check(links.size() == 4 && links[0].toObject()["unit"] == "rad/s" &&
            links[0].toObject()["state"] == "sampled" && links[0].toObject()["to_port"] == "angularSpeed" &&
            links[2].toObject()["from_port"] == "count" && links[2].toObject().contains("sample_ns") &&
            std::abs(links[0].toObject()["value"].toDouble()-1.4) < .001 &&
            links[2].toObject()["unit"] == "ticks" && live.reading(4) &&
            links[2].toObject()["value"].toDouble() == live.reading(4)->count,
            "wire samples distinguish the drive command from the encoder measurement");
    for (int i : {0,1}) {
        const auto* s = sim.robot()->sensor(7 + i);
        const auto* j = ke::findJoint(sim.robot()->live(), 5 + i);
        const auto* read = live.reading(4 + i);
        const auto& samples = live.traces()[6 + i].pending;
        c.check(j && std::abs(j->dof[ke::DofRx].drive.targetVelocity - 1.4) < .001 &&
                s && read && read->count > 0 && read->count == s->reading().count &&
                read->sampleNs == s->reading().sampleNs && read->value == s->reading().value &&
                !samples.empty() && samples.back().values[0] == read->count, "wheel drive, device, node and scope agree");
    }
    const auto count = live.reading(4) ? live.reading(4)->count : 0;
    live.sync(unplugged, true);
    c.check(live.reading(4) && live.reading(4)->count == count, "rewiring a drive on pause preserves the encoder sample");
    unplugged.nodes[4].object = 8;
    live.sync(unplugged, true);
    c.check(!live.reading(4) && live.reading(5), "rebinding cannot inherit the previous encoder sample");
    live.sync(doc, true);
    advance(150);
    const auto* other = ke::findJoint(sim.robot()->live(), 6);
    c.check(other && other->dof[ke::DofRx].drive.targetVelocity < -1.39, "waveform reverses both drives");
    c.check(edit({{"action","port"},{"id",1},{"side","in"},{"name","angularSpeed"},{"visible",false}}),
            "unplug one wheel by disabling the port");
    live.sync(doc);
    advance(1);
    const auto* left = ke::findJoint(sim.robot()->live(), 5);
    const auto* right = ke::findJoint(sim.robot()->live(), 6);
    c.check(left && right && left->dof[ke::DofRx].drive.targetVelocity == 0 &&
            right->dof[ke::DofRx].drive.targetVelocity < -1 && scene.joints[1].dof[ke::DofRx].drive.targetVelocity == 0,
            "disconnect restores authored speed, leaves the other branch running and preserves the scene");
    scene.joints[1].dof[ke::DofRx].drive.enabled = false;
    c.check(doc.refresh(scene) && !doc.nodes[2].available(false, 0), "a passive hinge has no speed input");
}

void testGraphChassisImu(Checker& c) {
    const auto file = MainWindow::scenesDir() + "/depz/depz_two_wheels_imu.kscene";
    QFile sceneFile(file), graphFile(file + ".graph.json");
    ke::SceneGraph scene;
    std::string error;
    graphui::Document doc;
    const bool loaded = sceneFile.open(QIODevice::ReadOnly) && graphFile.open(QIODevice::ReadOnly) &&
        scene.load(sceneFile.readAll().toStdString(), error) &&
        doc.load(QJsonDocument::fromJson(graphFile.readAll()).object());
    c.check(loaded, "load the chassis IMU example");
    if (!loaded) return;
    doc.refresh(scene);
    const auto mount = doc.focus(scene,8);
    auto withBody = doc;
    withBody.nodes[10] = graphui::Node{10, "Body", {}, {}, {}, {}};
    withBody.nodes[10].setType("body");
    withBody.nodes[10].object = 2;
    c.check(withBody.canMount(scene,8,10) && !withBody.canMount(scene,8,1) &&
            !withBody.canMount(scene,4,10) && withBody.focus(scene,8).related == QList<int>{10},
            "a chassis card exposes the IMU mount without an extra signal wire");
    auto generator = doc.nodes[3].generator;
    c.check(mount.body == 2 && !mount.joint && doc.nodes[8].object == 9 &&
            generator.delay == 1.5 && !generator.configure({{"delay_s",-1}}).isEmpty(),
            "IMU belongs to the chassis and the motor generator waits for calibration");
    ke::Simulation sim;
    sim.load(scene);
    graphui::Preview graph;
    graph.sync(doc);
    auto advance = [&](int frames) {
        while (frames-- > 0) {
            sim.stepFrame();
            graph.step(*sim.robot(), *sim.physics());
        }
    };
    advance(60);
    c.check(graph.reading(8) && !graph.reading(8)->oriented && graph.traces()[9].pending.empty(),
            "no fake quaternion during calibration");
    graphui::GraphOverlay overlay;
    ke::Frame view;
    sim.fill(view);
    c.check(overlay.build(doc,graph,{8},&view,&scene).empty(),"wait for the IMU before drawing its estimate");
    advance(25);
    c.check(graph.reading(8) && graph.reading(8)->oriented && graph.reading(3) && graph.reading(3)->value == 0,
            "the orientation estimate is ready before the motors start");
    advance(80);
    const auto* device = sim.robot()->sensor(9);
    const auto* sample = graph.reading(8);
    const auto& points = graph.traces()[9].pending;
    const auto q = device ? device->reading().orientation : ke::Quaternion{};
    c.check(device && sample && device->reading().oriented && sample->sampleNs == device->reading().sampleNs &&
            !points.empty() && points.back().values == std::array<double,4>{q.w,q.x,q.y,q.z} &&
            graph.reading(3) && std::abs(graph.reading(3)->value - 1.4) < .001,
            "the scope receives the simulated chassis quaternion in wxyz order during motion");
    sim.fill(view);
    const auto attitude = graph.value(8,"bodyOrientation");
    const auto* body = std::get_if<ke::Quaternion>(&attitude);
    const auto sensor = std::find_if(view.sensors.begin(),view.sensors.end(),[](const auto& s){return s.id == 9;});
    if (!body || !device || sensor == view.sensors.end()) return c.check(false,"mounted IMU snapshot");
    // Alter the displayed pose independently. The estimated axes must still come from the IMU.
    sensor->rotation = {};
    const auto layers = overlay.build(doc,graph,{8},&view,&scene);
    const auto expected = *body * ke::objectRotation(device->spec());
    bool basis = layers.size() == 4 && layers.front().lines.size() == 8*8;
    for (int i = 0; basis && i < 4; ++i) {
        const auto& lines = layers[i].lines;
        if (lines.size() < 8) { basis = false; break; }
        const ke::Vector3 origin(lines[0],lines[1],lines[2]), tip(lines[4],lines[5],lines[6]);
        ke::Vector3 axis(0);
        if (i) axis[i-1] = 1;
        basis &= ke::length(origin-sensor->position) < 1e-5 &&
                 ke::length(ke::normalize(tip-origin)-(i ? expected.rotate(axis) : ke::Vector3(0,1,0))) < 1e-4;
    }
    c.check(basis,"IMU overlay at the mounting point shows sensor axes and a fixed up reference");
}

void testGraphFeedback(Checker& c) {
    graphui::Document doc;
    ke::SceneGraph scene;
    auto loadExample = [&](const QString& file) {
        const auto path = MainWindow::scenesDir() + "/" + file + ".kscene";
        QFile physical(path), graph(path + ".graph.json");
        std::string error;
        if (!physical.open(QIODevice::ReadOnly) || !graph.open(QIODevice::ReadOnly) ||
            !scene.load(physical.readAll().toStdString(), error) ||
            !doc.load(QJsonDocument::fromJson(graph.readAll()).object())) return false;
        doc.refresh(scene);
        return true;
    };
    if (!loadExample("sensor_fusion")) return c.check(false,"load standalone sensor fusion scene");
    {
        graphui::Preview preview;
        preview.sync(doc);
        ke::Simulation world;
        world.load(scene);
        for (int i = 0; i < 135; ++i) {
            world.stepFrame();
            preview.step(*world.robot(),*world.physics());
        }
        graphui::GraphOverlay layers;
        const auto before = preview.snapshot(doc);
        const auto fix = layers.build(doc,preview,{1},nullptr);
        const auto both = layers.build(doc,preview,{1,3},nullptr);
        c.check(!fix.empty() && !fix.front().lines.empty() && both.size() > fix.size() &&
                layers.build(doc,preview,{},nullptr).empty() && preview.snapshot(doc) == before,
                "draw a fix and estimate independently without changing graph values");
        const auto* estimate = preview.position(3);
        c.check(estimate && std::abs(estimate->y - .19) < .10 &&
                std::holds_alternative<ke::Vector3>(preview.value(3,"velocity")),
                "standalone GNSS and IMU produce an estimate without a script or ROS");
    }
    auto load = [&](const QString& name) { return loadExample("depz/depz_two_wheels_" + name); };
    const bool loaded = load("balance");
    c.check(loaded, "load the balance mechanism and control graph");
    if (!loaded) return;
    graphui::Document saved;
    int selected = 0;
    c.check(saved.load(doc.json()) && saved.json() == doc.json() &&
            !doc.apply({{"action","feedback"},{"id",6},{"smoothing",0}},selected).isEmpty() &&
            doc.json() == saved.json(), "feedback gains persist and invalid tuning leaves the graph intact");
    ke::Simulation sim;
    sim.load(scene);
    graphui::Preview live;
    live.sync(doc);
    auto advance = [&](int count) {
        while (count-- > 0) {
            sim.stepFrame();
            live.step(*sim.robot(), *sim.physics());
        }
    };
    auto rotation = [&] {
        return ke::eulerDegrees(sim.physics()->state(sim.robot()->bodyOf(2)).rotation);
    };
    auto speed = [&](int id) {
        return ke::findJoint(sim.robot()->live(), id)->dof[ke::DofRx].drive.targetVelocity;
    };
    advance(60);
    c.check(!live.reading(4) && speed(5) == 0 && speed(6) == 0, "calibration holds both drives still");
    advance(90);
    double peak = 0, peakSpeed = 0;
    bool common = true;
    for (int i = 0; i < 240; ++i) {
        advance(1);
        peak = std::max(peak, std::abs(double(rotation().z)));
        peakSpeed = std::max(peakSpeed, std::abs(double(speed(5))));
        common = common && speed(5) == speed(6);
    }
    c.check(peak > .2 && peak < 15 && common && peakSpeed > .1 && peakSpeed <= 5 &&
            std::abs(rotation().z) < 2, "balance responds to a physical push with common wheel speed and recovers");
    advance(420);
    c.check(std::abs(rotation().z) < 2 && live.reading(2) && live.reading(3) && live.reading(5) &&
            std::abs(live.reading(5)->value - (live.reading(2)->value + live.reading(3)->value)*.5) < 1e-5,
            "opposite push recovers with both measured encoder angles");
    auto broken = doc;
    c.check(broken.apply({{"action","disconnect"},{"from",2},{"out",1},{"to",5}},selected).isEmpty(),
            "unplug one encoder");
    live.sync(broken,true);
    advance(1);
    c.check(!live.reading(5) && speed(5) == 0 && speed(6) == 0, "missing encoder zeroes both drive commands");
    broken.apply({{"action","add"},{"x",1},{"y",2}},selected);
    broken.apply({{"action","type"},{"id",12},{"type","meanAngle"}},selected);
    c.check(broken.apply({{"action","connect"},{"from",5},{"to",12}},selected).isEmpty() &&
            !broken.candidates(12,true,0).contains({5,0}) &&
            !broken.apply({{"action","connect"},{"from",12},{"to",5}},selected).isEmpty(),
            "averaging nodes cannot close a same-frame loop");
    const bool code = load("code");
    c.check(code && doc.nodes.value(5).type == "code" && !doc.nodes.value(5).code.enabled,
            "file-backed graph loads without granting permission");
    if (code) {
        graphui::Document replay;
        bool valid = true;
        for (const auto& command : doc.commands()) {
            QString name, error;
            QJsonObject args;
            valid = valid && ApiConsole::parseCall(ApiConsole::pythonCall("graph_edit",command),name,args,error)
                && name == "graph_edit" && args == command && replay.apply(args,selected).isEmpty();
            replay.refresh(scene);
        }
        c.check(valid && doc.json() == replay.json(), "assembly commands replay the code graph through the API console");
        const auto changed = graphui::inspectCode("raise Exception()\ndef compute(right: Angle, left: Angle) -> Angle: return 0");
        c.check(doc.updateCode(5,changed).isEmpty() &&
                std::any_of(doc.wires.cbegin(),doc.wires.cend(),[](auto w){ return w.from == 2 && w.to == 5 && w.in == 1; }),
                "inspection never executes top-level code and reorders wires by argument name");
        const auto before = doc.json();
        c.check(!doc.updateCode(5,graphui::inspectCode("def compute() -> float: return 0")).isEmpty() &&
                before == doc.json() && !graphui::codeFileName("../outside.py"), "incompatible signature keeps connected ports");
        c.check(doc.updateCode(5,graphui::inspectCode(graphui::codeTemplate())).isEmpty(), "restore template signature");
        doc.nodes[5].code.source = graphui::codeTemplate();
        doc.nodes[5].code.path = "mean.py";
        doc.nodes[5].code.enabled = true;
        auto counter = doc.nodes[5];
        counter.id = 50;
        counter.code.path = counter.code.file = "ticks_seen.py";
        counter.code.source = "ticks = 0\ndef compute() -> Angle:\n    global ticks\n    ticks += 1\n    return ticks";
        doc.nodes.insert(counter.id, counter);
        c.check(doc.updateCode(50,graphui::inspectCode(counter.code.source)).isEmpty(),
                "independent stateful node for source reload");
        live.sync(doc,true);
        advance(2);
        c.check(live.reading(2) && live.reading(3) && live.reading(5) &&
                std::abs(live.reading(5)->value - (live.reading(2)->value + live.reading(3)->value)*.5) < 1e-5,
                "Python compute averages real encoder angles");
        doc.nodes[5].code.source = "def compute(left: Angle, right: Angle) -> Angle: return 1/0";
        c.check(live.reloadCode(5,doc.nodes[5].code) && !live.reading(5) && !live.reloadCode(2,doc.nodes[5].code),
                "source reload clears the old sample and only targets script nodes");
        advance(1);
        c.check(live.codeError(5).contains("ZeroDivisionError") && !live.reading(5) && !speed(5) && !speed(6),
                "a Python exception stops both motors without keeping the previous sample");
        doc.nodes[5].code.source = graphui::codeTemplate();
        live.reloadCode(5,doc.nodes[5].code);
        advance(1);
        c.check(live.codeError(5).isEmpty() && live.reading(5) && live.reading(50) && live.reading(50)->value == 4,
                "reloading one script recovers from an error and preserves another interpreter's state");
        live.sync(doc,true);
        advance(1);
        c.check(live.reading(50) && live.reading(50)->value == 5,
                "rewiring without changing a program or its inputs preserves its state");
        live.sync(doc);
        advance(1);
        c.check(live.reading(50) && live.reading(50)->value == 1,
                "a fresh run starts a new interpreter");
    }
    for (const QString& model : {QString("controller"), QString("ticks")}) {
        const bool pins = model == "ticks";
        const bool loaded = load(model);
        c.check(loaded && doc.nodes.size() == (pins ? 8 : 6) && doc.wires.size() == (pins ? 8 : 5),
                "one control node between sensors and wheel drives");
        if (!loaded) continue;
        // Exercise only our checked-in examples, never an arbitrary draft or user script.
        const auto path = MainWindow::scenesDir() + "/depz/depz_two_wheels_" + model + ".kscene.graph/balance.py";
        QFile script(path);
        if (!script.open(QIODevice::ReadOnly)) return c.check(false,"balance.py exists");
        const auto text = QString::fromUtf8(script.readAll());
        c.check(doc.updateCode(4,graphui::inspectCode(text)).isEmpty(),"controller ports match the Python signature");
        auto& spec = doc.nodes[4].code;
        spec.source = text;
        spec.path = path;
        spec.enabled = true;
        ke::Simulation robot;
        robot.load(scene);
        graphui::Preview loop;
        loop.sync(doc);
        double low = 0, high = 0;
        bool tracks = true, counted = false;
        for (int i = 0; i < 900; ++i) {
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
            const double angle = ke::eulerDegrees(robot.physics()->state(robot.robot()->bodyOf(2)).rotation).z;
            low = std::min(low,angle);
            high = std::max(high,angle);
            if (i == 419 || i == 899) {
                qInfo("balance %s frame %d range %.3f..%.3f end %.3f", qPrintable(model), i+1, low, high, angle);
                tracks = tracks && std::abs(angle) < 2;
            }
            if (pins) for (int wheel : {2, 3}) {
                const auto* sensor = loop.reading(wheel);
                const auto* counter = loop.reading(wheel + 5);
                tracks = tracks && sensor && counter && sensor->count == counter->count;
                counted = counted || (counter && counter->count != 0);
            }
            if (i > 120) tracks = tracks && loop.reading(4) && loop.reading(5) && loop.reading(6) &&
                loop.reading(4)->value == loop.reading(5)->value && loop.reading(4)->value == loop.reading(6)->value;
        }
        c.check(tracks && (!pins || counted) && low < -.2 && high > .2 && low > -15 && high < 15,
                "one Python node reacts to both pushes, drives both wheels and recovers");
    }
    struct Joystick : Gamepad {
        bool read() override { return true; }
        void move(double throttle, double turn) {
            name_ = "Virtual test joystick";
            state_ = {{"left_y",throttle},{"right_x",turn}};
        }
    };
    if (!load("teleop")) return c.check(false,"load the joystick graph");
    {
        Joystick pad;
        const auto path = MainWindow::scenesDir() + "/depz/depz_two_wheels_teleop.kscene.graph/balance.py";
        QFile script(path);
        if (!script.open(QIODevice::ReadOnly)) return c.check(false,"teleop controller source");
        const auto source = QString::fromUtf8(script.readAll());
        if (!doc.updateCode(4,graphui::inspectCode(source)).isEmpty())
            return c.check(false,"NamedTuple drive outputs");
        auto& spec = doc.nodes[4].code;
        spec.path = path;
        spec.source = source;
        spec.enabled = true;
        int observer = 0;
        if (!doc.apply({{"action","insert_scope"},{"from",2},{"out",2},{"to",7},{"in",0},
                        {"x",320},{"y",100}},observer).isEmpty())
            return c.check(false,"observe the quadrature wire");
        ke::Simulation robot;
        robot.load(scene);
        graphui::Preview loop;
        loop.sync(doc);
        bool pass = true, differential = false;
        double firstSecond = 0, travel = 0, reversing = 0, returned = 0, yaw = 0, peak = 0;
        for (int i = 0; i < 900; ++i) {
            const double throttle = (i >= 120 && i < 300) - int(i >= 420 && i < 600);
            const double turn = i >= 660 && i < 780;
            pad.move(throttle,turn);
            loop.setGamepad(i < 780 ? &pad : nullptr);
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
            const auto a = loop.value(4,"left_speed"), b = loop.value(4,"right_speed");
            const auto* left = std::get_if<ke::Real>(&a);
            const auto* right = std::get_if<ke::Real>(&b);
            pass = pass && left && right && loop.reading(5) && loop.reading(6) &&
                *left == loop.reading(5)->value && *right == loop.reading(6)->value &&
                std::get<ke::Real>(loop.value(10,"signal")) == throttle &&
                std::get<ke::Real>(loop.value(11,"signal")) == turn &&
                loop.traces().at(10).pending.back().values[0] == throttle &&
                loop.traces().at(11).pending.back().values[0] == turn;
            if (left && right && turn && *left * *right < 0) differential = true;
            const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
            if (i == 179) firstSecond = body.position.x;
            if (i == 419) travel = body.position.x;
            if (i == 599) reversing = body.position.x;
            if (i == 659) returned = body.position.x;
            const auto f = body.rotation.rotate({1,0,0});
            yaw = std::atan2(f.z,f.x)*180/ke::kPi;
            peak = std::max(peak, std::acos(std::clamp(double(body.rotation.rotate({0,1,0}).y),-1.,1.))*180/ke::kPi);
        }
        qInfo("teleop first second %.3f m forward %.3f m reversing %.3f m back %.3f m yaw %.2f deg max tilt %.2f deg",
              firstSecond, travel, reversing, returned, yaw, peak);
        c.check(loop.traces().count(observer) && !loop.traces().at(observer).pending.empty(),
                "scope samples ABZ levels while the wheel counter still receives all transitions");
        c.check(firstSecond > .09 && travel > 1.2 && travel - reversing > 1.,
                "the chassis responds within a second and travels both ways on left stick commands");
        c.check(pass && differential && std::abs(returned) < .2 && yaw > 45 && yaw < 115 && peak < 25,
                "two inline scopes, both signed motor outputs, drive, reverse, steer, unplug and balance");
    }
    if (!load("lqr")) return c.check(false,"load LQR ground filter graph");
    {
        graphui::Document replay;
        c.check(replay.load(doc.json()) && replay.json() == doc.json() &&
                !doc.apply({{"action","groundFilter"},{"id",13},{"tolerance_m",-1}},selected).isEmpty(),
                "ground filter calibration persists and rejects a negative tolerance");
        struct Stick : Gamepad {
            bool read() override { return true; }
            void move(double value) { name_ = "Test"; state_ = {{"left_y",value}}; }
        } stick;
        QFile script(MainWindow::scenesDir() + "/depz/depz_two_wheels_lqr.kscene.graph/balance.py");
        if (!script.open(QIODevice::ReadOnly)) return c.check(false,"LQR source");
        const auto source = QString::fromUtf8(script.readAll());
        if (!doc.updateCode(4,graphui::inspectCode(source)).isEmpty()) return c.check(false,"LQR signature");
        auto& spec = doc.nodes[4].code;
        spec.path = script.fileName();
        spec.source = source;
        spec.enabled = true;
        graphui::Preview loop;
        loop.sync(doc);
        ke::Simulation robot;
        robot.load(scene);
        bool aligned = true, visible = false, calibrated = false;
        int floorHits = 0, scans = 0;
        int64_t last = -1;
        for (int i = 0; i < 250; ++i) {
            stick.move(i >= 120 ? 1 : 0);
            loop.setGamepad(&stick);
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
            const auto* split = loop.scan(13);
            if (i < 70 && split) aligned = false;
            if (!split || last == split->sampleNs) continue;
            const auto& raw = robot.robot()->sensor(10)->reading();
            last = split->sampleNs;
            ++scans;
            const auto orientation = loop.value(1,"bodyOrientation");
            if (const auto* q = std::get_if<ke::Quaternion>(&orientation)) {
                const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
                const auto tilt = q->rotate({1,0,0}).y;
                if (tilt < -.09 && std::abs(tilt - body.rotation.rotate({1,0,0}).y) < .012) calibrated = true;
            }
            if (raw.sampleNs != last || raw.ranges.size() != 360 || split->ground.size() != 360 ||
                split->obstacles.size() != 360) { aligned = false; break; }
            for (size_t j = 0; j < 360; ++j) {
                const auto a = split->ground[j], b = split->obstacles[j];
                if ((a > 0 && b > 0) || std::max(a,b) != raw.ranges[j]) aligned = false;
            }
            floorHits += split->groundHits;
            if (split->groundHits > 30 && split->obstacleHits > 10) {
                ke::Frame view;
                robot.fill(view);
                graphui::GraphOverlay layers;
                const auto filtered = layers.build(doc,loop,{13},&view);
                const auto full = layers.build(doc,loop,{12},&view);
                const auto together = layers.build(doc,loop,{12,13},&view);
                const size_t obstacleVertices = size_t(split->obstacleHits) * 8;
                aligned &= together.size() == 2 &&
                           together[0].lines.size() == obstacleVertices &&
                           together[1].lines.size() == obstacleVertices;
                aligned &= filtered.size() == 2 && full.size() == 2 &&
                           !filtered.front().lines.empty() && !full.front().lines.empty();
                loop.displayScans(*robot.robot(),view);
                for (auto& v : view.sensors) if (v.id == 10) {
                    visible = v.ranges == split->obstacles && raw.ranges != v.ranges;
                    SensorGlyphLines before, after, rawBefore, rawAfter;
                    appendSensorGlyph(before,v);
                    appendSensorGlyph(rawBefore,v,false,true);
                    v.position.y += 1;
                    v.rotation = ke::Quaternion::fromAxisAngle({0,0,1},ke::Real(.5));
                    appendSensorGlyph(after,v);
                    appendSensorGlyph(rawAfter,v,false,true);
                    const auto moved = layers.build(doc,loop,{12,13},&view);
                    auto frozen = doc;
                    frozen.nodes[12].rayMode = "raw";
                    const auto measured = layers.build(frozen,loop,{12,13},&view);
                    aligned &= v.hasScanPose && !before.hits.empty() && before.hits == after.hits &&
                               before.ray != after.ray && before.chip != after.chip &&
                               rawBefore.ray == rawAfter.ray && rawAfter.hits == after.hits &&
                               moved.size() == 2 && measured.size() == 2 && moved[1].lines == measured[1].lines &&
                               moved[0].lines.size() == obstacleVertices && measured[0].lines.size() == obstacleVertices;
                    if (aligned) {
                        auto held = measured[0], live = together[0];
                        live.followLidar(view);
                        held.followLidar(view);
                        aligned &= live.lines == moved[0].lines && held.lines == measured[0].lines;
                        for (size_t j = 0; j < obstacleVertices; j += 8)
                            aligned &= live.lines[j+1] == float(v.position.y) && held.lines[j+1] == float(v.scanPosition.y) &&
                                       std::equal(live.lines.begin()+j+4,live.lines.begin()+j+8,held.lines.begin()+j+4);
                    }
                }
            }
        }
        qInfo("LQR lidar scans %d, ground hits %d",scans,floorHits);
        c.check(aligned && calibrated && scans >= 12 && floorHits > 150 && visible,
                "IMU body quaternion, scan alignment, floor mask in the view and original readings");
    }
    if (!load("gnss")) return c.check(false,"load dual GNSS graph");
    {
        for (int id : {4,17}) {
            QFile script(MainWindow::scenesDir() + "/depz/depz_two_wheels_gnss.kscene.graph/" + doc.nodes[id].code.file);
            if (!script.open(QIODevice::ReadOnly)) return c.check(false,"GNSS control source");
            const auto source = QString::fromUtf8(script.readAll());
            if (!doc.updateCode(id,graphui::inspectCode(source)).isEmpty()) return c.check(false,"GNSS control signature");
            auto& spec = doc.nodes[id].code;
            spec.path = script.fileName();
            spec.source = source;
            spec.enabled = true;
        }
        Joystick pad;
        {
            int selected = 0;
            const auto action = [&](QJsonObject cmd) { return doc.apply(cmd,selected).isEmpty(); };
            if (!action({{"action","add"},{"x",900},{"y",500}})) return c.check(false,"create fusion node");
            const int id = selected;
            bool valid = action({{"action","type"},{"id",id},{"type","sensorFusion"}});
            for (int i = 0; i < 3; ++i)
                valid &= action({{"action","connect"},{"from",i == 0 ? 14 : 1},{"out",i == 2 ? 3 : i},{"to",id},{"in",i}});
            graphui::Preview fusion;
            fusion.sync(doc);
            ke::Simulation world;
            world.load(scene);
            int produced = 0;
            double maxDistance[2] = {};
            for (int i = 0; i < 180; ++i) {
                if (i == 120) {
                    valid &= action({{"action","sensorFusion"},{"id",id},{"algorithm","complementary"}});
                    fusion.syncAlgorithms(doc);
                }
                world.stepFrame();
                fusion.step(*world.robot(),*world.physics());
                if (i < 70) valid &= !fusion.position(id);
                if (i > 90) {
                    const auto* p = fusion.position(id);
                    const auto velocity = fusion.value(id,"velocity");
                    const auto body = world.physics()->state(world.robot()->bodyOf(2));
                    const auto truth = body.position + body.rotation.rotate(world.robot()->sensor(9)->spec().position);
                    valid &= p && std::holds_alternative<ke::Vector3>(velocity);
                    if (p) {
                        const double distance = ke::length(*p-truth);
                        valid &= std::isfinite(distance);
                        auto& peak = maxDistance[i >= 120];
                        peak = std::max(peak,distance);
                        ++produced;
                    }
                }
            }
            qInfo("Fusion %d samples, peak position error %.5f and %.5f m",produced,maxDistance[0],maxDistance[1]);
            c.check(valid && produced == 89 && maxDistance[0] < .04 && maxDistance[1] < .04,"Kalman and complementary filters locate the IMU from an offset GNSS after calibration");
            action({{"action","delete"},{"id",id}});
        }
        for (bool manual : {false,true}) {
            graphui::Preview loop;
            loop.sync(doc);
            ke::Simulation robot;
            robot.load(scene);
            double peak = 0, error = 0, turned = 0, yaw = 0, hold = 0;
            bool fixes = true, awaitingFix = false;
            for (int i = 0; i < 720; ++i) {
                pad.move(manual && i >= 5 && i < 530,manual && i >= 240 && i < 410);
                loop.setGamepad(manual ? &pad : nullptr);
                robot.stepFrame();
                loop.step(*robot.robot(),*robot.physics());
                const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
                const auto f = body.rotation.rotate({1,0,0});
                const auto up = body.rotation.rotate({0,1,0});
                const auto axle = body.position - up * ke::Real(.36);
                yaw = std::atan2(f.z,f.x)*180/ke::kPi;
                if (i == 409) turned = yaw;
                if (i == 640) hold = yaw;
                peak = std::max(peak,std::acos(std::clamp(double(up.y),-1.,1.))*180/ke::kPi);
                error = std::hypot(axle.x-1.72,axle.z-.52);
                for (int node : {14,15}) {
                    const auto& fix = robot.robot()->sensor(node+3)->reading();
                    const auto* position = loop.position(node);
                    if (fix.count == 0) {
                        awaitingFix = true;
                        fixes &= !position && !loop.reading(node);
                        continue;
                    }
                    fixes &= position && loop.reading(node) && loop.reading(node)->sampleNs == fix.sampleNs &&
                             position->x == fix.a.x && position->z == fix.a.z;
                }
            }
            qInfo("GNSS manual %d target error %.4f turn %.1f yaw %.1f hold %.1f tilt %.1f",manual,error,turned,yaw,hold,peak);
            c.check(awaitingFix && fixes && peak < 22 && (manual ? turned > 35 && yaw > 45 && std::abs(hold-yaw) < 3 : error < .07),
                    manual ? "hold the new heading after steering at full throttle" : "two GNSS fixes guide the balancing robot to its goal");
        }
    }
    auto loadController = [&](const QString& file, std::initializer_list<int> ids) {
        if (!loadExample(file)) return false;
        for (int id : ids) {
            QFile script(MainWindow::scenesDir() + "/" + file + ".kscene.graph/" + doc.nodes.value(id).code.file);
            if (!script.open(QIODevice::ReadOnly)) return false;
            const auto source = QString::fromUtf8(script.readAll());
            if (!doc.updateCode(id,graphui::inspectCode(source)).isEmpty()) return false;
            auto& code = doc.nodes[id].code;
            code.path = script.fileName();
            code.source = source;
            code.enabled = true;
        }
        return true;
    };
    if (!loadController("depz/depz_two_wheels_stereo_sprint",{4,22})) return c.check(false,"load Sprint feedback");
    {
        // Replay an identical stick sequence in place of asynchronous vision. Each controller has its own
        // simulated robot and noisy IMU. The physical pose is only read by the referee.
        auto& pilot = doc.nodes[17].code;
        pilot.source = QStringLiteral(R"PY(from typing import NamedTuple
class Stick(NamedTuple):
    throttle: float
    turn: float
tick = 0
def compute(camera: StereoCamera) -> Stick:
    global tick
    tick += 1
    return Stick(.22 if 135 < tick <= 255 else 0., .38 if 165 < tick <= 225 else 0.)
)PY");
        pilot.enabled = true;
        struct Frame { ke::Vector3 position; double yaw, left, right; };
        std::vector<Frame> reference;
        double distance = 0, angle = 0, positionError = 0, yawError = 0, wheelError = 0;
        for (bool native : {false,true}) {
            auto replay = doc;
            for (int id : {4,22}) {
                auto& code = replay.nodes[id].code.source;
                if (native) {
                    code.prepend("import os\nos.environ.pop('KE_STEERING_PYTHON', None)\n"
                                 "os.environ.pop('KE_SPRINT_PYTHON', None)\n");
                    code.append(id == 4 ? "\nassert type(steering).__name__ == 'HeadingControl'\n"
                                          "assert type(compute_wheel_rates).__name__ == 'BalanceControl'\n"
                                        : "\nassert type(observer).__name__ == 'AxleObserver'\n");
                } else code.prepend("KINETICA_LIBRARY = None\n");
            }
            ke::Simulation robot;
            robot.load(scene);
            graphui::Preview loop;
            loop.sync(replay);
            for (int i = 0; i < 330; ++i) {
                robot.stepFrame();
                loop.step(*robot.robot(),*robot.physics());
                if (!loop.reading(5) || !loop.reading(6) || !loop.reading(17) || !loop.reading(22)) {
                    for (int id : {4,17,22}) qWarning() << id << loop.codeError(id);
                    return c.check(false,"Sprint feedback has all samples");
                }
                const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
                const auto f = body.rotation.rotate({1,0,0});
                const Frame now{body.position, std::atan2(f.z,f.x), loop.reading(5)->value, loop.reading(6)->value};
                if (!native) { reference.push_back(now); continue; }
                const auto& old = reference[i];
                distance = std::max(distance, double(ke::length(now.position - reference.front().position)));
                angle = std::max(angle, std::abs(now.yaw - reference.front().yaw));
                positionError = std::max(positionError, double(ke::length(now.position - old.position)));
                yawError = std::max(yawError, std::abs(now.yaw - old.yaw));
                wheelError = std::max({wheelError, std::abs(now.left-old.left), std::abs(now.right-old.right)});
            }
        }
        qInfo("Sprint IMU + steering + balance motion %.4f m %.4f rad, max deltas %.4g m %.4g rad %.4g rad/s",
              distance, angle, positionError, yawError, wheelError);
        c.check(distance > .2 && angle > .1 && positionError < 1e-4 && yawError < 1e-4 && wheelError < 1e-3,
                "Sprint native and Python control agree in closed loop");
    }
    if (!loadController("two_wheels_yaw",{4,17,18})) return c.check(false,"load IMU turn example");
    {
        const auto* imu = ke::findObject(scene,doc.nodes.value(1).object);
        const auto* chassis = ke::findEntity(scene,2);
        c.check(imu && chassis && imu->parent == chassis->id &&
                ke::length(imu->position-ke::Vector3(0,chassis->size.y/2,0)) < 1e-6,
                "yaw example mounts the IMU at the centre of the top face");
        auto pinned = doc;
        int selected = 0;
        bool valid = !pinned.nodes.value(7).spatial() && !pinned.nodes.value(17).spatial();
        for (int id : {2,3,5,6})
            valid &= pinned.apply({{"action","pin"},{"id",id},{"on",true}},selected).isEmpty();
        graphui::Document restored;
        valid &= restored.load(pinned.json());
        for (int id : {2,3,5,6}) valid &= restored.nodes.value(id).pinned;
        c.check(valid && restored.json()["wires"] == doc.json()["wires"],
                "both encoders and velocity hinges pin independently without changing the wiring");
    }
    // Only the observer sees the two antennas. Switching it off must leave the drive unchanged.
    std::vector<double> yawTrace;
    for (bool observe : {true,false}) {
        doc.nodes[18].code.enabled = observe;
        graphui::Preview loop;
        loop.sync(doc);
        ke::Simulation robot;
        robot.load(scene);
        double peak = 0, drift = 0, difference = 0;
        bool valid = true;
        bool forward = false, reverse = false;
        for (int frame = 1; frame <= 720; ++frame) {
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
            const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
            const auto up = body.rotation.rotate({0,1,0});
            const auto f = body.rotation.rotate({1,0,0});
            const auto axle = body.position - up * ke::Real(.36);
            const double yaw = std::atan2(f.z,f.x)*180/ke::kPi;
            valid &= std::isfinite(yaw) && std::isfinite(up.y) && std::isfinite(axle.x) && std::isfinite(axle.z);
            peak = std::max(peak,std::acos(std::clamp(double(up.y),-1.,1.))*180/ke::kPi);
            drift = std::max(drift,double(std::hypot(axle.x,axle.z)));
            if (observe) yawTrace.push_back(yaw);
            else difference = std::max(difference,std::abs(yaw-yawTrace[frame-1]));
            if (observe) {
                const int left = loop.encoderDirection(2), right = loop.encoderDirection(3);
                forward |= left < 0 && right > 0;
                reverse |= left > 0 && right < 0;
                if (frame == 240 || frame == 480) {
                    ke::Frame view;
                    robot.fill(view);
                    graphui::GraphOverlay layers;
                    const auto before = loop.snapshot(doc);
                    const auto dial = layers.build(doc,loop,{2},&view,&scene);
                    const auto hinge = layers.build(doc,loop,{5},&view,&scene);
                    const auto both = layers.build(doc,loop,{2,5},&view,&scene);
                    valid &= dial.size() == 3 && !dial.back().lines.empty() && !hinge.empty() &&
                             both.size() == dial.size()+hinge.size() && loop.snapshot(doc) == before &&
                             layers.build(doc,loop,{2,5},nullptr,&scene).empty();
                }
            }
            if (frame != 420 && frame != 720) continue;
            const double goal = frame == 420 ? 90 : 0;
            const auto imu = loop.value(17,"measured"), ref = loop.value(18,"angle"), target = loop.value(17,"target");
            const auto* estimate = std::get_if<ke::Real>(&imu);
            const auto* check = std::get_if<ke::Real>(&ref);
            const auto* command = std::get_if<ke::Real>(&target);
            valid &= estimate && command && std::abs(*command*180/ke::kPi-goal) < .01 &&
                     std::abs(*estimate*180/ke::kPi-goal) < 1 && std::abs(yaw-goal) < 3 &&
                     (observe ? check && std::abs(*check*180/ke::kPi-yaw) < .5 : !check);
            if (estimate)
                qInfo("IMU turn t=%d target=%.1f imu=%.3f reference=%s truth=%.3f peak tilt=%.2f axle=%.4f",
                      frame/60,goal,*estimate*180/ke::kPi,check ? qPrintable(QString::number(*check*180/ke::kPi,'f',3)) : "off",
                      yaw,peak,drift);
        }
        if (observe) c.check(forward && reverse,"encoder dials detect both directions of a wheel reversal");
        for (int id : {19,20,21})
            valid &= loop.traces().count(id) && (!loop.traces().at(id).pending.empty() == (observe || id != 21));
        c.check(valid && peak < 10 && drift < .10 && difference < .01,
                "IMU quarter turn and return balance in place independently of GNSS observer");
    }
    if (!loadController("two_wheels_joystick",{4,17,18,22})) return c.check(false,"load roof IMU joystick example");
    {
        graphui::Preview loop;
        loop.sync(doc);
        ke::Simulation robot;
        robot.load(scene);
        for (int i = 0; i < 180; ++i) {
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
        }
        const auto* scan = loop.scan(24);
        c.check(scan && scan->obstacles.size() == 360 && scan->obstacleHits > 180 &&
                std::abs(scan->obstacles[90]-2.27) < .08 && std::abs(scan->obstacles[270]-2.27) < .08 &&
                scan->obstacles[0] < 0 && scan->obstacles[180] < 0,
                "roof lidar preserves both corridor walls and the open driving lane");
        int patterns = 0;
        for (const auto& entry : loop.snapshot(doc)["nodes"].toArray()) {
            const auto node = entry.toObject();
            const int id = node["id"].toInt();
            if (id != 23 && id != 24) continue;
            const auto packet = node["values"].toObject()[id == 23 ? "scan" : "obstacles"].toObject();
            if (packet["rays_h"].toInt() == 360 && packet["fov_h_deg"].toDouble() == 360.) ++patterns;
        }
        c.check(patterns == 2,"lidar and floor filter publish the same scan geometry");
    }
    // Measure false positives separately on the same floor without the course.
    auto& entities = scene.entities;
    entities.erase(std::remove_if(entities.begin(),entities.end(),[](const auto& e) {
        return std::find(e.tags.begin(),e.tags.end(),"lidar-course") != e.tags.end();
    }),entities.end());
    // Run the shipped graph with a virtual pad. The chassis pose is test instrumentation only.
    for (const auto* method : {"complementary","kalman","ekf"}) {
        auto trial = doc;
        trial.nodes[22].code.source += QString("\nMETHOD = '%1'\n").arg(method);
        graphui::Preview loop;
        loop.sync(trial);
        Joystick pad;
        ke::Simulation robot;
        robot.load(scene);
        double error2 = 0, peak = 0, yaw = 0, arc = 0, reverse = 0;
        int ground = 0, other = 0;
        int64_t lastScan = -1;
        bool valid = true;
        ke::Vector3 previous(0);
        for (int i = 1; i <= 1200; ++i) {
            pad.move(i <= 180 ? 0 : i <= 660 ? 1 : -1,
                     i > 420 && i <= 540 ? 1 : i > 660 && i <= 840 ? -1 : 0);
            loop.setGamepad(i <= 960 ? &pad : nullptr);
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
            if (i <= 180) continue;
            if (const auto* split = loop.scan(24); split && split->sampleNs != lastScan) {
                const auto* raw = loop.scan(23);
                valid &= raw && raw->sampleNs == split->sampleNs && raw->obstacles.size() == 360 &&
                         raw->obstacleHits == split->groundHits + split->obstacleHits;
                lastScan = split->sampleNs;
                ground += split->groundHits;
                other += split->obstacleHits;
            }
            const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
            const auto up = body.rotation.rotate({0,1,0});
            const auto f = body.rotation.rotate({1,0,0});
            const auto axle = body.position - up * ke::Real(.36);
            const auto reading = loop.value(22,"pitch");
            const auto* estimate = std::get_if<ke::Real>(&reading);
            if (!estimate || !loop.reading(4)) { valid = false; break; }
            const double error = (*estimate - std::asin(std::clamp(double(f.y),-1.,1.))) * 180/ke::kPi;
            error2 += error * error;
            peak = std::max(peak,std::acos(std::clamp(double(up.y),-1.,1.))*180/ke::kPi);
            const double heading = std::atan2(f.z,f.x);
            const double ds = (axle.x-previous.x)*std::cos(heading) + (axle.z-previous.z)*std::sin(heading);
            if (i == 420) yaw = -heading;
            if (i == 540) yaw += heading;
            if (i > 480 && i <= 540) arc += ds;
            if (i > 900 && i <= 960) reverse += ds;
            if (i > 960) {
                for (auto key : {"throttle","turn"}) {
                    const auto value = loop.value(17,key);
                    const auto* command = std::get_if<ke::Real>(&value);
                    valid &= command && *command == 0;
                }
            }
            previous = axle;
        }
        const double rms = std::sqrt(error2/1020);
        qInfo("Roof IMU %s pitch RMS %.3f deg, peak %.2f deg, turn %.1f deg, arc %.3f m/s, reverse %.3f m/s",
              method,rms,peak,yaw*180/ke::kPi,arc,reverse);
        qInfo("Roof lidar %s ground %d, remaining %d",method,ground,other);
        c.check(ground > 150 && 100*other < ground + other,
                "roof lidar rejects over 99 percent of floor hits during a turn and reversal on the empty course");
        c.check(valid && rms < 4 && peak < 30 && yaw > .7 && arc > .7 && reverse < -.65,
                "roof IMU balances through a fast turn, reversal and gamepad disconnect");
    }
    if (!loadController("two_wheels_target",{4,17,22})) return c.check(false,"load movable cube example");
    {
        graphui::Preview loop;
        loop.sync(doc);
        ke::Simulation robot;
        robot.load(scene);
        const auto* initial = ke::findEntity(scene,16);
        if (!initial) return c.check(false,"target cube exists");
        auto goal = *initial;
        for (int leg = 0; leg < 2; ++leg) {
            if (leg) {
                goal.position = ke::Vector3(1,1.5,-.8);
                robot.robot()->setGoals({goal});
            }
            double peak = 0, worst = 0, error = 0;
            int arrival = -1;
            for (int i = 0; i < 900; ++i) {
                robot.stepFrame();
                loop.step(*robot.robot(),*robot.physics());
                const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
                const auto up = body.rotation.rotate({0,1,0});
                const auto axle = body.position - up * ke::Real(.36);
                peak = std::max(peak,std::acos(std::clamp(double(up.y),-1.,1.))*180/ke::kPi);
                error = std::hypot(axle.x-goal.position.x,axle.z-goal.position.z);
                if (error < .05 && arrival < 0) arrival = i;
                if (i >= 780) worst = std::max(worst,error);
            }
            qInfo("Roof target leg %d arrival %.2f tilt %.1f end %.4f hold %.4f",leg,arrival/60.,peak,error,worst);
            c.check(arrival >= 0 && peak < 25 && worst < .05,
                    "axle reaches the movable cube and holds its XZ position for two seconds");
        }
    }
    if (!loadController("two_wheels_avoid",{4,17})) return c.check(false,"load lidar avoidance example");
    // The graph sees only sensor observations. Independently measure the axle in physics.
    for (double z : {-.12,.12}) {
        for (auto& entity : scene.entities) if (entity.id == 11) entity.position.z = ke::Real(z);
        graphui::Preview loop;
        loop.sync(doc);
        ke::Simulation robot;
        robot.load(scene);
        double minRange = 100, side = 0, peak = 0, lastError = 0, worst = 0;
        int arrived = -1;
        for (int i = 0; i < 1350; ++i) {
            robot.stepFrame();
            loop.step(*robot.robot(),*robot.physics());
            const auto body = robot.physics()->state(robot.robot()->bodyOf(2));
            const auto up = body.rotation.rotate({0,1,0});
            const auto axle = body.position - up * ke::Real(.36);
            const double dx = std::max(0.,std::abs(axle.x-1.7)-.22);
            const double dz = std::max(0.,std::abs(axle.z-z)-.30);
            minRange = std::min(minRange,std::hypot(dx,dz));
            if (std::abs(axle.x-1.7) < .05) side = axle.z;
            peak = std::max(peak,std::acos(std::clamp(double(up.y),-1.,1.))*180/ke::kPi);
            lastError = std::hypot(axle.x-3.5,axle.z);
            if (lastError < .055 && arrived < 0) arrived = i;
            if (arrived >= 0) worst = std::max(worst,lastError);
        }
        graphui::Preview monitor;
        monitor.sync(doc);
        monitor.copySamples(loop,{18});
        const auto* original = monitor.trail(18);
        const size_t count = original ? original->size() : 0;
        monitor.copySamples(loop,{});
        const bool hidden = !monitor.trail(18);
        monitor.copySamples(loop,{18});
        c.check(hidden && count > 180 && monitor.trail(18) && monitor.trail(18)->size() == count &&
                monitor.trail(18)->front().position.x < .1 && monitor.trail(18)->back().position.x > 3.35,
                "the full travelled path recorded without a viewer survives hiding and showing");
        qInfo("Lidar detour z=%.2f side=%.3f axle to barrier=%.3f tilt=%.1f arrival=%.2f drift=%.3f end=%.3f",
              z,side,minRange,peak,arrived/60.,worst,lastError);
        c.check(z*side < 0 && minRange > .46 && peak < 22 && arrived >= 0 && worst < .10 && lastError < .06,
                "filtered lidar steers around either side and holds the target");
    }
    const bool heading = load("heading");
    c.check(heading, "load the heading graph");
    if (!heading) return;
    ke::Simulation turn;
    turn.load(scene);
    graphui::Preview controller;
    controller.sync(doc);
    for (int frame = 1; frame <= 565; ++frame) {
        turn.stepFrame();
        controller.step(*turn.robot(), *turn.physics());
        if (frame != 325 && frame != 565) continue;
        const auto actual = ke::eulerDegrees(turn.physics()->state(turn.robot()->bodyOf(2)).rotation).y;
        c.check(std::abs(actual - (frame == 325 ? 45 : -45)) < 4 && controller.reading(10) &&
                std::abs(controller.reading(10)->value) < .04, "turn by IMU with opposite gains and verify body yaw");
    }
}

void testGraphGamepad(Checker& c) {
    struct Pad : Gamepad {
        bool read() override { return true; }
        Pad() {
            name_ = "Test pad";
            state_ = {{"left_y", .75}, {"right_x", -.5}, {"a", 1}, {"left_trigger", .25}};
        }
    } pad;
    graphui::Document doc;
    int selected = 0;
    auto edit = [&](QJsonObject a) { return doc.apply(a, selected).isEmpty(); };
    for (const auto* type : {"gamepad", "scope", "scope", "joint"}) {
        if (!edit({{"action","add"},{"x",selected*300},{"y",0}}) ||
            !edit({{"action","type"},{"id",selected},{"type",type}})) return c.check(false,"create gamepad test nodes");
    }
    c.check(!doc.nodes[1].shows(true,4) && !edit({{"action","bind"},{"id",1},{"object",2}}) &&
            !edit({{"action","connect"},{"from",1},{"name","left_y"},{"to",4}}) &&
            edit({{"action","port"},{"id",1},{"side","out"},{"name","a"},{"visible",true}}),
            "gamepad has optional outputs, no body and no implicit conversion to rad/s");
    if (!edit({{"action","connect"},{"from",1},{"name","left_y"},{"to",2}}) ||
        !edit({{"action","connect"},{"from",1},{"name","right_x"},{"to",3}}))
        return c.check(false,"connect two gamepad channels");
    graphui::Document loaded, replay;
    bool valid = true;
    for (const auto& cmd : doc.commands()) valid = valid && replay.apply(cmd,selected).isEmpty();
    c.check(loaded.load(doc.json()) && loaded.json() == doc.json() && valid && replay.json() == doc.json(),
            "gamepad port visibility and wires survive save and API replay");
    c.check(!edit({{"action","connect"},{"from",2},{"to",4}}) &&
            !edit({{"action","connect"},{"from",2},{"to",3}}),
            "an inline scope carries the original units and cannot replace a connected input");
    graphui::Document chain;
    int chosen = 0;
    auto change = [&](QJsonObject a) { return chain.apply(a,chosen).isEmpty(); };
    for (int i = 1; i <= 2; ++i) {
        change({{"action","add"},{"x",i*320},{"y",0}});
        change({{"action","type"},{"id",i},{"type","scope"}});
    }
    c.check(change({{"action","connect"},{"from",1},{"to",2}}) &&
            !change({{"action","connect"},{"from",2},{"to",1}}), "inline scopes reject a signal cycle");
    c.check(change({{"action","delete"},{"id",1}}) && chain.wires.isEmpty(),
            "deleting an unconnected source scope leaves no dangling wire");
    graphui::Document branch = doc;
    auto branchEdit = [&](QJsonObject a) { return branch.apply(a,chosen).isEmpty(); };
    for (int id : {5,6,7}) {
        branchEdit({{"action","add"},{"x",id*300},{"y",0}});
        branchEdit({{"action","type"},{"id",id},{"type","scope"}});
        branchEdit({{"action","connect"},{"from",id == 5 ? 2 : 5},{"to",id}});
    }
    auto feeds = [&](int from, int out, int to) {
        return std::any_of(branch.wires.cbegin(), branch.wires.cend(), [=](const graphui::Wire& w) {
            return w.from == from && w.out == out && w.to == to && w.in == 0;
        });
    };
    c.check(branchEdit({{"action","delete"},{"id",5}}) && feeds(2,0,6) && feeds(2,0,7) &&
            branchEdit({{"action","delete"},{"id",2}}) && feeds(1,1,6) && feeds(1,1,7) && feeds(1,2,3) &&
            branch.wires.size() == 3 && chain.load(branch.json()) && chain.json() == branch.json(),
            "scope deletion splices every branch and preserves the adjacent scope and gamepad output");
    c.check(branchEdit({{"action","delete"},{"id",1}}) && branch.wires.isEmpty(),
            "deleting the gamepad itself disconnects its consumers");
    branch = doc;
    const QJsonObject insert{{"action","insert_scope"},{"from",1},{"out",1},{"to",2},{"in",0},{"x",170},{"y",20}};
    c.check(branchEdit(insert) && chosen == 5 && feeds(1,1,5) && feeds(5,0,2) && !branchEdit(insert) &&
            chain.load(branch.json()) && chain.json() == branch.json() &&
            branchEdit({{"action","delete"},{"id",5}}) && branch.json() == doc.json(),
            "inserting and removing a scope preserves wire order, selection and the original document");
    graphui::Preview preview;
    preview.sync(doc);
    preview.setGamepad(&pad);
    preview.advance(20);
    auto sample = [&](int id) { return preview.traces().at(id).pending.back().values[0]; };
    auto value = [&](const char* key) { return std::get<ke::Real>(preview.value(1,key)); };
    c.check(preview.active() && sample(2) == .75 && sample(3) == -.5 && value("a") == 1 &&
            value("connected") == 1 && value("left_trigger") == .25, "sticks reach independent scopes");
    preview.setGamepad(nullptr);
    preview.advance(20);
    c.check(sample(2) == 0 && sample(3) == 0 && value("a") == 0 && value("connected") == 0 &&
            value("left_trigger") == 0, "unplugging clears all gamepad signals");
    c.check(edit({{"action","port"},{"id",1},{"side","out"},{"name","left_y"},{"visible",false}}) &&
            doc.wires.size() == 1 && doc.wires.front().to == 3, "disabling an axis only removes its own wire");
}

void testGraphGenerator(Checker& c) {
    graphui::Document doc;
    int selected = 0;
    auto edit = [&](QJsonObject a) { return doc.apply(a, selected).isEmpty(); };
    for (const auto* type : {"generator", "scope", "cube"}) {
        c.check(edit({{"action","add"},{"x",selected*300},{"y",0}}) &&
                edit({{"action","type"},{"id",selected},{"type",type}}), "create generator test node");
    }
    c.check(edit({{"action","connect"},{"from",1},{"to",2}}) &&
            !edit({{"action","connect"},{"from",1},{"to",3}}), "a scalar feeds a scope but cannot turn a cube");
    graphui::Preview preview;
    preview.sync(doc);
    const auto zero = preview.wireSample(doc,doc.wires.first());
    c.check(zero["state"] == "sampled" && zero["value"] == QJsonValue(0.0),
            "wire debugger distinguishes a sampled zero from a missing value");
    preview.advance(250);
    c.check(std::abs(preview.traces().at(2).pending.back().values[0]-1.) < 1e-6, "one Hz sine reaches its peak at 250 ms");
    c.check(edit({{"action","generator"},{"id",1},{"signal","orientation"},{"axis","z"},{"amplitude",90}}) &&
            edit({{"action","connect"},{"from",1},{"to",3}}), "orientation generator fans out to a cube and a scope");
    preview.sync(doc);
    const auto* s = preview.reading(3);
    c.check(s && s->oriented && std::abs(s->orientation.rotate({1,0,0}).y - 1) < 1e-5,
            "the commanded quarter turn about Z maps X to Y");
    graphui::Document loaded;
    c.check(loaded.load(doc.json()) && !edit({{"action","generator"},{"id",1},{"signal","gyro"}}) &&
            !edit({{"action","generator"},{"id",1},{"frequency_hz",-1}}) &&
            doc.json() == loaded.json(), "invalid settings or an incompatible port leave the saved generator intact");
    c.check(edit({{"action","disconnect"},{"from",1},{"to",3}}) &&
            edit({{"action","generator"},{"id",1},{"wave","constant"},{"signal","position"},{"axis","y"},{"amplitude",2}}) &&
            edit({{"action","bind"},{"id",3},{"object",8}}) && edit({{"action","connect"},{"from",1},{"to",3},{"in",1}}),
            "a position generator can drive a scene cube");
    ke::Entity cube;
    cube.id = 8;
    ke::SceneGraph scene;
    scene.entities.push_back(cube);
    ke::Simulation sim;
    sim.load(scene);
    sim.stepFrame();
    preview.sync(doc);
    preview.step(*sim.robot(), *sim.physics());
    const auto* at = preview.position(3);
    c.check(at && at->x == 0 && at->y == 2 && at->z == 0 &&
            preview.traces().at(2).pending.back().values[1] == at->y, "generator, scene and scope agree");
    c.check(edit({{"action","disconnect"},{"from",1},{"to",3},{"in",1}}), "detach the visual target");
    for (const auto* channel : {"gyro", "accel"}) {
        c.check(edit({{"action","generator"},{"id",1},{"signal",channel}}), "change the generated vector");
        preview.sync(doc);
        preview.advance(1);
        const auto snapshot = preview.snapshot(doc)["nodes"].toArray()[0].toObject()["values"].toObject();
        c.check(snapshot.size() == 1 && snapshot[channel].toArray() == QJsonArray{0,2,0} &&
                preview.traces().at(2).pending.back().values[1] == 2, "the scope sees just the selected vector");
    }
    graphui::Generator signal;
    c.check(signal.configure({{"wave","square"},{"phase_deg",-90},{"amplitude",3},{"bias",1}}).isEmpty() &&
            signal.at(0) == -2 && signal.at(.5) == 4, "square wave, negative phase, amplitude and bias");
    signal.wave = "triangle";
    c.check(signal.at(.75) == 4 && signal.at(.25) == -2, "triangle extrema");
    signal.wave = "saw";
    c.check(signal.at(.75) == 1 && signal.at(.25) == -2, "saw midpoint and reset");
}

} // namespace

void testSignalGraphs(Checker& c) {
    testGraphPreview(c);
    testGraphProperties(c);
    testGraphGamepad(c);
    testGraphGenerator(c);
    testGraphWheels(c);
    testGraphChassisImu(c);
    testGraphFeedback(c);
}
