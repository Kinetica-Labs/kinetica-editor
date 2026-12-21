// Run one trusted slalom example. Only the offline referee can see ground truth.
#include "NodeGraphPreview.h"
#include "sim/RobotWorld.h"
#include "sim/Simulation.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace {
using Scripts = QMap<int, QString>;

bool prepare(ke::SceneGraph& scene, graphui::Document& doc, const QByteArray& weights,
             const Scripts& scripts, const QString& scenePath, const QString& course, bool grid,
             bool teacherDrive, bool geometric, bool staticOnly, bool duelGeometry = false) {
    // A course supplies geometry only. Never run Python from its directory.
    QFile physical(course.isEmpty() ? scenePath : course), graph(scenePath + ".graph.json");
    std::string error;
    if (!physical.open(QIODevice::ReadOnly) || !graph.open(QIODevice::ReadOnly) ||
        !scene.load(physical.readAll().toStdString(), error) ||
        !doc.load(QJsonDocument::fromJson(graph.readAll()).object())) {
        qWarning() << "Cannot load" << physical.fileName() << graph.fileName() << error.c_str();
        return false;
    }
    doc.refresh(scene);
    for (const auto& [id, name] : scripts.asKeyValueRange()) {
        QFile file(duelGeometry && id == 17
            ? QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_duel.kscene.graph/geometry.py")
            : scenePath + ".graph/" + name);
        if (doc.nodes.value(id).code.file != name || !file.open(QIODevice::ReadOnly)) return false;
        auto source = QString::fromUtf8(file.readAll());
        if (name == "frontier.py" && geometric)
            source.prepend("GEOMETRIC_ONLY = True\n");
        if (name == "mppi.py" && staticOnly)
            source.prepend("STATIC_ONLY = True\n");
        if (name == "brain.py" && !weights.isEmpty())
            source.prepend("LIDAR_HISTORY = " + QString::fromUtf8(weights) + "\n");
        if (name == "brain.py" && teacherDrive) {
            QFile teacher(QStringLiteral(KE_SOURCE_DIR "/tools/slalom_teacher.py"));
            if (!teacher.open(QIODevice::ReadOnly)) return false;
            source.prepend(QString::fromUtf8(teacher.readAll()) + "\nDRIVE_POLICY = teacher_drive\n");
        }
        if (id == 25 && !weights.isEmpty()) source += "\nWEIGHTS = " + QString::fromUtf8(weights) + "\n";
        if (name == "student.py" && !weights.isEmpty())
            source += "\nNETWORK = check_network(" + QString::fromUtf8(weights) + ")\n";
        if (grid && name == "student.py") {
            // Replace only the scorer. Load scientific packages before the first timed tick.
            QFile planner(QStringLiteral(KE_SOURCE_DIR "/tools/slalom_grid.py"));
            if (!planner.open(QIODevice::ReadOnly)) return false;
            source += "\n" + QString::fromUtf8(planner.readAll()) +
                      "\nimport numpy as np\nfrom scipy.ndimage import distance_transform_edt\n"
                      "from skimage.graph import MCP_Geometric\n"
                      "NETWORK = (DIRECT, np.asarray(VECTORS))\ndirection_scores = target_values\n";
        }
        const auto problem = doc.updateCode(id, graphui::inspectCode(source));
        if (!problem.isEmpty()) {
            qWarning() << name << problem;
            return false;
        }
        auto& code = doc.nodes[id].code;
        code.path = file.fileName();
        code.source = source;
        code.enabled = true;
    }
    return true;
}

// Record only sensor channels and graph commands, never the pose used by the referee.
void record(const graphui::Preview& graph, int frame, qint64& stamp, bool local, bool frontier) {
    const auto* fix = graph.position(14);
    const auto* goal = graph.position(16);
    const auto* scan = graph.scan(24);
    const auto attitude = graph.value(1, "bodyOrientation");
    const auto* q = std::get_if<ke::Quaternion>(&attitude);
    const auto drive = graph.value(17, local ? "linear_mps" : "throttle");
    const auto turn = graph.value(17, local ? "yaw_rate" : "turn");
    if (!fix || !goal || !scan || !q || !std::holds_alternative<ke::Real>(drive) ||
        !std::holds_alternative<ke::Real>(turn)) return;
    QJsonObject row{{"frame", frame}, {"fix", QJsonArray{fix->x, fix->y, fix->z}},
                    {"goal", QJsonArray{goal->x, goal->y, goal->z}},
                    {"attitude", QJsonArray{q->w, q->x, q->y, q->z}},
                    {local ? "velocity_command" : "command",
                     QJsonArray{std::get<ke::Real>(drive), std::get<ke::Real>(turn)}}};
    for (const auto& [id, channel] : {std::pair{22, "wheel"}, {22, "pitch"}, {22, "speed_mps"},
                                      {26, "pos_x"}, {26, "pos_z"}, {26, "yaw_bias"}}) {
        const auto v = graph.value(id, channel);
        if (const auto* scalar = std::get_if<ke::Real>(&v)) row.insert(channel, *scalar);
    }
    if (frontier) {
        for (const auto* key : {"probe_x", "probe_z", "p_open", "choices", "remaining_m", "detour_m"}) {
            const auto v = graph.value(27, key);
            if (const auto* scalar = std::get_if<ke::Real>(&v)) row.insert(key, *scalar);
        }
    }
    if (scan->sampleNs != stamp) {
        stamp = scan->sampleNs;
        QJsonArray ranges;
        for (auto r : scan->obstacles) ranges.append(r);
        row.insert("scan", QJsonObject{{"sample_ns", stamp}, {"ranges", ranges}});
    }
    puts(QJsonDocument(row).toJson(QJsonDocument::Compact).constData());
}
// The route referee sees the physical axle. The pilot sees only graph observations.
int routeTrial(QStringList args, bool corridor, bool tunnel = false) {
    const bool teacher = tunnel && args.removeOne("--teacher");
    const bool samples = tunnel && args.removeOne("--samples");
    const bool geometry = tunnel && args.removeOne("--geometry");
    const bool singleScan = tunnel && args.removeOne("--single-scan");
    const bool switchbacks = tunnel && args.removeOne("--switchbacks");
    const bool brakeOnly = tunnel && args.removeOne("--brake-only");
    if (args.size() != 5 || (geometry && teacher) ||
        ((switchbacks || brakeOnly) && (geometry || teacher || singleScan || samples)) ||
        (switchbacks && brakeOnly) ||
        ((geometry || teacher) && (singleScan || samples || args[3] != "trained"))) {
        qWarning() << "Usage: ke_slalom_eval --route|--corridor|--tunnel [--teacher|--geometry|--single-scan|--switchbacks|--brake-only] [--samples] seed course.kscene seconds trained|zero|random lateral_mps";
        return 1;
    }
    bool ok = false;
    const auto seed = args[0].toUInt(&ok);
    if (!ok) return 1;
    const int seconds = args[2].toInt(&ok);
    if (!ok || seconds < 1 || seconds > 180) return 1;
    const double shove = args[4].toDouble(&ok);
    if (!ok || !std::isfinite(shove) || std::abs(shove)>4. ||
        !QStringList{"trained","zero","random"}.contains(args[3])) return 1;
    Scripts files = {{4,"balance.py"},{17,"pilot.py"},{22,"fusion.py"}};
    if (!corridor) files.insert(26,"localize.py");
    ke::SceneGraph scene;
    graphui::Document doc;
    const auto trusted = switchbacks ? QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_switchbacks.kscene")
        : tunnel ? QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_tunnel.kscene")
        : corridor ? QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_corridor.kscene")
                   : QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_route.kscene");
    if (!prepare(scene,doc,{},files,trusted,args[1],false,false,false,false,geometry)) return 2;
    if (brakeOnly) {
        // Ablate steering during roll-out, retaining the same braking onset.
        doc.nodes[17].code.source += "\ndef coast_turn(*args):\n    return 0.\n";
    }
    if (singleScan) {
        // Keep the learned GRU and odometry. Only the input window changes.
        doc.nodes[17].code.source += "\nfrom collections import deque\nencoder.history = deque(maxlen=1)\n";
    }
    if (teacher) {
        // Keep the sensor pipeline, the actuator cascade and their timings identical.
        QFile planner(QStringLiteral(KE_SOURCE_DIR "/tools/tunnel_mppi.py"));
        if (!planner.open(QIODevice::ReadOnly)) return 2;
        doc.nodes[17].code.source += "\n" + QString::fromUtf8(planner.readAll())
            + "\ndef decide(d, a, k, speed_mps, yaw_rate):\n"
              "    return tunnel_command(d, a, k, speed_mps, yaw_rate), None\n";
    }
    // Inject scan loss only in the offline lidar benchmark, before the real estimator.
    if (corridor && qEnvironmentVariableIsSet("KE_ROUTE_SCAN_FAULT")) {
        QFile filter(QStringLiteral(KE_SOURCE_DIR "/tools/route_scan_fault.py"));
        if (!filter.open(QIODevice::ReadOnly)) return 2;
        doc.nodes[17].code.source += "\n" + QString::fromUtf8(filter.readAll())
            + "\ncompute = mask_scans(compute)\n";
    }
    doc.nodes[17].code.weightMode = args[3];
    for (auto& sensor : scene.sensors)
        if (sensor.noise) sensor.seed = seed;
    graphui::Preview graph;
    graph.sync(doc);
    ke::Simulation sim;
    sim.load(scene);
    if (!sim.loaded() || scene.joints.size() != 2) return 3;
    const auto axle = (scene.joints[0].anchorB + scene.joints[1].anchorB)*ke::Real(.5);
    const int body = sim.robot()->bodyOf(2);
    const int left = sim.robot()->bodyOf(3), right = sim.robot()->bodyOf(4);
    const int floor = sim.robot()->bodyOf(1);
    if (floor < 0 || body < 0 || left < 0 || right < 0) return 3;
    const auto robot = [&](int id) { return id == body || id == left || id == right; };
    const auto ground = [&](int id) { return id == 0 || id == floor; };
    bool collision = false;
    const auto scriptIds = files.keys();
    const int hz = int(std::lround(1.0/sim.frameDt));
    QJsonArray rows, observations;
    double peak = 0;
    for (int frame = 0; frame <= seconds*hz; ++frame) {
        if (frame) {
            sim.stepFrame();
            graph.step(*sim.robot(), *sim.physics());
            for (const auto& contact : sim.physics()->contacts())
                if (!ground(contact.a) && !ground(contact.b) && robot(contact.a) != robot(contact.b)
                    && contact.normalImpulse > 0) collision = true;
            for (int id : scriptIds) {
                if (graph.codeError(id).isEmpty()) continue;
                qWarning() << frame << id << graph.codeError(id);
                return 4;
            }
        }
        const auto state = sim.physics()->state(body);
        const auto centre = state.position + state.rotation.rotate(axle);
        const auto nose = state.rotation.rotate({1,0,0});
        const auto up = state.rotation.rotate({0,1,0});
        peak = std::max(peak, std::acos(std::clamp(double(up.y),-1.,1.)));
        if (frame % 6 == 0) {
            QJsonArray row{frame*double(sim.frameDt),centre.x,centre.z,std::atan2(nose.z,nose.x)};
            for (const auto& [id,key] : {std::pair{17,"throttle"},{17,"turn"},{26,"pos_x"},{26,"pos_z"}}) {
                if (corridor && id == 26) continue;
                const auto v = graph.value(id,key);
                const auto* value = std::get_if<ke::Real>(&v);
                row.append(value ? QJsonValue(*value) : QJsonValue(QJsonValue::Null));
            }
            if (samples && frame) {
                const auto layers = graph.networkFrame(17).value("layers").toArray();
                if (!layers.isEmpty()) {
                    const auto features = layers.first().toArray();
                    if (features.size() != 7) return 4;
                    observations.append(QJsonArray{rows.size(),features});
                }
            }
            rows.append(row);
        }
        if (frame == 10*hz && shove != 0.) {
            // A common sideways impulse at the centres, without changing poses or joint commands.
            const ke::Vector3 dv{-nose.z*ke::Real(shove),0,nose.x*ke::Real(shove)};
            for (int index : {body,left,right}) {
                const auto part = sim.physics()->state(index);
                sim.physics()->applyImpulse(index,dv*part.mass,part.centre);
            }
        }
        if (peak > .85) break;
    }
    QJsonObject result{{"track",rows},{"peak_tilt",peak},{"seed",int(seed)},{"mode",args[3]},
                       {"shove",shove},{"collision",collision}};
    if (tunnel) {
        result.insert("controller",geometry ? "geometry" : teacher ? "mppi" : "mlp");
        if (!geometry) result.insert("history",singleScan ? 1 : 5);
        if (brakeOnly) result.insert("brake_only",true);
        if (switchbacks) result.insert("physical_grid",true);
    }
    if (samples) result.insert("observations",observations);
    if (corridor && qEnvironmentVariableIsSet("KE_ROUTE_SCAN_FAULT"))
        result.insert("scan_fault", QJsonDocument::fromJson(qgetenv("KE_ROUTE_SCAN_FAULT")).object());
    puts(QJsonDocument(result).toJson(QJsonDocument::Compact).constData());
    return 0;
}
// Two independent sensor-to-wheel chains in one world. Neither receives the referee data.
int duelTrial(const QStringList& args) {
    if (args.size()!=2 || args[1].toInt()<1 || args[1].toInt()>180) return 1;
    const auto source = QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_duel.kscene");
    const Scripts files = {{4,"balance.py"},{17,"pilot.py"},{22,"fusion.py"},
                           {104,"balance.py"},{117,"geometry.py"},{122,"fusion.py"}};
    ke::SceneGraph scene;
    graphui::Document doc;
    if (!prepare(scene,doc,{},files,source,args[0],false,false,false,false)) return 2;
    graphui::Preview graph;
    graph.sync(doc);
    ke::Simulation sim;
    sim.load(scene);
    if (!sim.loaded() || scene.joints.size()!=4 || scene.sensors.empty()) return 3;
    const int floor = sim.robot()->bodyOf(1);
    QMap<int,int> owners;
    int body[2];
    for (int i=0;i<2;++i) {
        for (int id : {2,3,4}) {
            const int b = sim.robot()->bodyOf(id+i*50);
            if (b<0 || owners.contains(b)) return 3;
            owners.insert(b,i);
            if (id==2) body[i] = b;
        }
    }
    // From each chassis, shoot through the other chassis to the far wall at the start.
    bool clear = true, crossContact = false, collision[2]{};
    QJsonArray tracks[2];
    double peak[2]{}, separation = 1e6;
    for (int i=0;i<2;++i) {
        const auto p = sim.physics()->state(body[i]).position;
        const auto q = sim.physics()->state(body[1-i]).position;
        ke::BodyHit hit;
        clear &= sim.physics()->castRay(p,p+(q-p)*ke::Real(6),hit,body[i]) &&
                 !owners.contains(hit.body) && hit.body!=floor && hit.distance>length(q-p);
    }
    const int hz = int(std::lround(1./sim.frameDt));
    for (int frame=0;frame<=args[1].toInt()*hz;++frame) {
        if (frame) {
            sim.stepFrame();
            graph.step(*sim.robot(),*sim.physics());
            for (auto id : files.keys()) if (!graph.codeError(id).isEmpty()) {
                qWarning() << frame << id << graph.codeError(id);
                return 4;
            }
            for (const auto& c : sim.physics()->contacts()) {
                int a = owners.value(c.a,-1), b = owners.value(c.b,-1);
                if (a>=0 && b>=0 && a!=b) crossContact = true;
                if (c.normalImpulse<=0 || c.a==floor || c.b==floor || c.a==0 || c.b==0) continue;
                if (a>=0 && b<0) collision[a] = true;
                if (b>=0 && a<0) collision[b] = true;
            }
        }
        separation = std::min(separation,double(length(sim.physics()->state(body[0]).position-
                                                        sim.physics()->state(body[1]).position)));
        for (int i=0;i<2;++i) {
            const auto state = sim.physics()->state(body[i]);
            const auto up = state.rotation.rotate({0,1,0});
            peak[i] = std::max(peak[i],std::acos(std::clamp(double(up.y),-1.,1.)));
            if (frame%6) continue;
            const auto axle = (scene.joints[2*i].anchorB+scene.joints[2*i+1].anchorB)*ke::Real(.5);
            const auto p = state.position+state.rotation.rotate(axle);
            const auto dir = state.rotation.rotate({1,0,0});
            tracks[i].append(QJsonArray{frame*double(sim.frameDt),p.x,p.z,std::atan2(dir.z,dir.x)});
        }
    }
    QJsonObject result{{"rays_clear",clear},{"cross_contacts",crossContact},{"min_distance_m",separation}};
    for (int i=0;i<2;++i)
        result.insert(i?"geometry":"neural",QJsonObject{{"track",tracks[i]},{"collision",collision[i]},
            {"seed",int(scene.sensors.back().seed)},{"mode",i?"geometry":"neural"},{"shove",0},{"peak_tilt",peak[i]}});
    puts(QJsonDocument(result).toJson(QJsonDocument::Compact).constData());
    return 0;
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    auto args = app.arguments().mid(1);
    if (args.removeOne("--route")) return routeTrial(args, false);
    if (args.removeOne("--corridor")) return routeTrial(args, true);
    if (args.removeOne("--tunnel")) return routeTrial(args, true, true);
    if (args.removeOne("--duel")) return duelTrial(args);
    const bool trace = args.removeOne("--trace");
    const bool track = args.removeOne("--track");
    const bool motion = args.removeOne("--motion");
    const bool metrics = args.removeOne("--metrics");
    const bool dagger = args.removeOne("--dagger");
    const bool grid = args.removeOne("--grid");
    const bool brain = args.removeOne("--brain");
    const bool mppi = args.removeOne("--mppi");
    const bool staticOnly = args.removeOne("--static-only");
    const bool frontier = args.removeOne("--frontier");
    const bool geometric = args.removeOne("--geometric");
    const bool teacherDrive = args.removeOne("--teacher-drive");
    const bool goalOnly = args.removeOne("--goal-only") || frontier || mppi;
    const bool recovery = args.removeOne("--recovery") || grid;
    const bool memory = args.removeOne("--memory");
    const bool plainLocal = args.removeOne("--local");
    const bool local = brain || recovery || memory || plainLocal || frontier || mppi;
    const bool fused = args.removeOne("--fused");
    const bool distilled = args.removeOne("--student");
    if (int(distilled) + int(dagger) + int(fused) + int(plainLocal) + int(memory) + int(recovery) + int(brain) + int(frontier) + int(mppi) > 1) return 1;
    const bool localized = fused || local;
    const bool student = distilled || dagger || localized;
    QString course;
    const int courseIndex = args.indexOf("--course");
    if (courseIndex >= 0) {
        args.removeAt(courseIndex);
        if (courseIndex >= args.size()) return 1;
        course = args.takeAt(courseIndex);
        if (course.isEmpty()) return 1;
    }
    if (int(trace) + int(track) + int(motion) > 1 || (motion && !recovery) || (teacherDrive && !brain) ||
        (staticOnly && !mppi) || (geometric && !frontier) || (args.size() != 1 && (args.size() != 2 || grid || frontier || mppi))) {
        qWarning() << "Usage: ke_slalom_eval seed [--student | --dagger | --fused | --local | --memory | --recovery | --grid | --brain [--teacher-drive] | --mppi [--static-only] | --frontier [--geometric]] [model.json | JSON array of 26 weights] [--course file.kscene] [--trace | --track | --motion] [--metrics] [--goal-only]";
        return 1;
    }
    Scripts scripts = {{4, "balance.py"}, {17, student ? "student.py" : "navigate.py"}, {22, "fusion.py"}};
    if (mppi) scripts[17] = "mppi.py";
    if (brain) scripts[17] = "brain.py";
    if (frontier) {
        scripts[17] = "track.py";
        scripts[27] = "frontier.py";
    }
    if (!student) scripts.insert(25, "policy.py");
    if (localized) scripts.insert(26, "localize.py");
    const auto scenePath = QStringLiteral(KE_SOURCE_DIR "/examples/scenes/two_wheels_") +
                           (mppi ? "mppi.kscene" : frontier ? "frontier.kscene" : brain ? "brain.kscene" : recovery ? "recovery.kscene" : memory ? "memory.kscene" :
                            local ? "local.kscene" : fused ? "fused.kscene" :
                            dagger ? "dagger.kscene" :
                            student ? "distilled.kscene" : "evolution.kscene");
    bool valid = false;
    const auto seed = args[0].toUInt(&valid);
    if (!valid) return 1;
    QByteArray weights;
    if (args.size() == 2 && student) {
        QFile model(args[1]);
        if (!model.open(QIODevice::ReadOnly) || model.size() > 60000) return 1;
        const auto net = QJsonDocument::fromJson(model.readAll());
        if (brain) {
            // The optional brain argument is numeric lidar preprocessing data only.
            const auto config = net.object();
            const int width = config.value("width").toInt();
            const auto coeff = config.value("weights").toArray();
            if ((width != 1 && width != 6) || coeff.size() != 10) return 1;
            for (const auto& value : coeff)
                if (!value.isDouble() || std::abs(value.toDouble()) > 100) return 1;
            if (config.contains("guard") && !config.value("guard").isBool()) return 1;
            weights = QJsonDocument(QJsonArray{width,coeff,int(config.value("guard").toBool())})
                          .toJson(QJsonDocument::Compact);
        } else {
            if (!net.isArray() || net.array().isEmpty()) return 1;
            weights = net.toJson(QJsonDocument::Compact);
        }
        const QByteArray numbers("0123456789+-.eE,[]");
        for (char c : weights)
            if (!numbers.contains(c)) return 1;
    } else if (args.size() == 2) {
        const auto values = QJsonDocument::fromJson(args[1].toUtf8()).array();
        if (values.size() != 26) return 1;
        for (const auto v : values)
            if (!v.isDouble() || !std::isfinite(v.toDouble()) || std::abs(v.toDouble()) > 4) return 1;
        weights = QJsonDocument(values).toJson(QJsonDocument::Compact);
    }
    ke::SceneGraph scene;
    graphui::Document doc;
    if (!prepare(scene, doc, weights, scripts, scenePath, course, grid, teacherDrive, geometric, staticOnly)) return 2;
    for (auto& sensor : scene.sensors)
        if (sensor.noise) sensor.seed = seed;
    graphui::Preview graph;
    graph.sync(doc);
    ke::Simulation sim;
    sim.load(scene);
    const auto goal = ke::findEntity(scene, 16);
    const auto axleMount = ke::findObject(scene, 17);
    const auto sideWall = ke::findEntity(scene, 44);
    const ke::Entity* walls[] = {ke::findEntity(scene, 63), ke::findEntity(scene, 66),
                                 ke::findEntity(scene, 69)};
    if (!sim.loaded() || !goal || !axleMount || !sideWall) return 3;
    for (const auto* wall : walls)
        if (!wall || sim.robot()->bodyOf(wall->id) < 0) return 3;
    const int floor = sim.robot()->bodyOf(1), body = sim.robot()->bodyOf(2);
    const int left = sim.robot()->bodyOf(3), right = sim.robot()->bodyOf(4);
    if (floor < 0 || body < 0 || left < 0 || right < 0) return 3;
    const auto robot = [&](int id) { return id == body || id == left || id == right; };
    // RobotWorld creates a ground slab (body 0) in addition to the scene's floor.
    const auto ground = [&](int id) { return id == 0 || id == floor; };

    // Count only ordered passages on the open side of each alternating wall.
    const double corridor = sideWall->position.z - .5 * sideWall->size.z;
    int gates = 0, held = 0;
    int bestHold = 0;
    double closest = -1., path = 0., previousZ = 0.;
    double squaredError = 0., squaredFixError = 0.;
    int measurements = 0;
    qint64 stamp = -2;
    double distance = 0, peakTilt = 0, previousX = 0;
    QString status = "timeout";
    const int hz = int(std::lround(1.0 / sim.frameDt));
    // Referee-only replay. Never mix physics truth into a training trace or a node input.
    QJsonArray trackSamples;
    int lastFrame = -1;
    auto sample = [&](int frame) {
        if (!track || frame == lastFrame) return;
        const auto state = sim.physics()->state(body);
        const auto axle = state.position + state.rotation.rotate(axleMount->position);
        const auto nose = state.rotation.rotate({1, 0, 0});
        const auto up = state.rotation.rotate({0, 1, 0});
        trackSamples.append(QJsonArray{frame, qRound(1000*axle.x), qRound(1000*axle.z),
            qRound(1000*std::atan2(nose.z, nose.x)), qRound(1000*std::atan2(-nose.y, up.y))});
        lastFrame = frame;
    };
    sample(0);
    for (int frame = 1; frame <= 75 * hz; ++frame) {
        sim.stepFrame();
        graph.step(*sim.robot(), *sim.physics());
        if (trace) record(graph, frame, stamp, local && !brain && !frontier && !mppi, frontier);
        for (const auto& [id, name] : scripts.asKeyValueRange()) {
            const auto error = graph.codeError(id);
            if (!error.isEmpty()) {
                qWarning() << name << error;
                return 4;
            }
        }
        const auto state = sim.physics()->state(body);
        if (frame % std::max(1, hz / 5) == 0) sample(frame);
        const auto up = state.rotation.rotate({0, 1, 0});
        const auto axle = state.position + state.rotation.rotate(axleMount->position);
        // The graph waits for IMU calibration before exposing commands.
        if (motion && frame > 2 * hz) {
            // Two separate channels. A future pose is an offline label only.
            const auto attitude = graph.value(1, "bodyOrientation");
            const auto* q = std::get_if<ke::Quaternion>(&attitude);
            const auto* target = graph.position(16);
            const auto* fix = graph.position(14);
            if (!q || !target || !fix) return 7;
            QJsonArray inputs{q->w, q->x, q->y, q->z, target->x, target->z, fix->x, fix->z};
            for (const auto& [id, name] : {std::pair{22, "pitch"}, {22, "pitch_rate"},
                                          {22, "speed_mps"}, {22, "wheel"}, {26, "pos_x"},
                                          {26, "pos_z"}, {17, "linear_mps"}, {17, "yaw_rate"}}) {
                const auto value = graph.value(id, name);
                const auto* v = std::get_if<ke::Real>(&value);
                if (!v || !std::isfinite(*v)) return 7;
                inputs.append(*v);
            }
            const auto nose = state.rotation.rotate({1, 0, 0});
            const QJsonArray reference{axle.x, axle.z, std::atan2(nose.z, nose.x)};
            const QJsonObject row{{"frame", frame}, {"observed", inputs}, {"reference", reference}};
            puts(QJsonDocument(row).toJson(QJsonDocument::Compact).constData());
        }
        if (metrics && localized) {
            const auto x = graph.value(26, "pos_x"), z = graph.value(26, "pos_z");
            const auto* fix = graph.position(14);
            if (fix && std::holds_alternative<ke::Real>(x) && std::holds_alternative<ke::Real>(z)) {
                const auto dx = std::get<ke::Real>(x) - axle.x, dz = std::get<ke::Real>(z) - axle.z;
                const auto gx = fix->x - axle.x, gz = fix->z - axle.z;
                squaredError += dx*dx + dz*dz;
                squaredFixError += gx*gx + gz*gz;
                ++measurements;
            }
        }
        distance = std::hypot(axle.x - goal->position.x, axle.z - goal->position.z);
        const double tilt = std::acos(std::clamp(double(up.y), -1., 1.));
        if (!std::isfinite(distance) || !std::isfinite(tilt)) return 5;
        peakTilt = std::max(peakTilt, tilt);
        if (tilt > .85) {
            status = "fall";
            break;
        }
        for (const auto& c : sim.physics()->contacts())
            if (!ground(c.a) && !ground(c.b) && robot(c.a) != robot(c.b) && c.normalImpulse > 0)
                status = "collision";
        if (status == "collision") break;
        if (!frontier && !mppi && gates < 3) {
            const auto& wall = *walls[gates];
            // Each wall reaches in from one edge. Reflection reverses the open side.
            const double side = wall.position.z < 0 ? 1 : -1;
            if (previousX < wall.position.x && axle.x >= wall.position.x &&
                side * (axle.z - wall.position.z) > .5 * wall.size.z && std::abs(axle.z) < corridor)
                ++gates;
        }
        if (metrics && frame > 1) path += std::hypot(axle.x - previousX, axle.z - previousZ);
        previousX = axle.x;
        previousZ = axle.z;
        held = (goalOnly || gates == 3) && distance <= .05 ? held + 1 : 0;
        bestHold = std::max(bestHold, held);
        if ((goalOnly || gates == 3) && (closest < 0. || distance < closest)) closest = distance;
        if (held >= 2 * hz) {
            status = "finish";
            break;
        }
    }
    QJsonObject report{{"status", status}, {"gates", gates}, {"error_m", distance},
                       {"time_s", sim.frame() * double(sim.frameDt)}, {"peak_tilt_rad", peakTilt}};
    if (motion) report.insert("frame_dt", double(sim.frameDt));
    if (track) {
        sample(int(sim.frame()));
        report.insert("frame_dt", double(sim.frameDt));
        report.insert("track_frame_mm_mrad", trackSamples);
    }
    if (metrics) {
        if (localized && !measurements) return 6;
        if (measurements) {
            report.insert("position_rmse_m", std::sqrt(squaredError / measurements));
            report.insert("gnss_rmse_m", std::sqrt(squaredFixError / measurements));
        }
        report.insert("path_m", path);
        report.insert("best_hold_s", bestHold * double(sim.frameDt));
        if (closest >= 0.) report.insert(goalOnly ? "closest_m" : "closest_after_gates_m", closest);
    }
    puts(QJsonDocument(report).toJson(QJsonDocument::Compact).constData());
}
