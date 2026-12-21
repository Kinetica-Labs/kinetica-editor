// Validate and apply graph transactions shared by the API and canvas.
#include "GraphCanvas.h"
#include "scene/Assembly.h"
#include "GraphAssembly.h"
#include "GraphCodeView.h"
#include "CodeEditor.h"
#include "ControllerKeys.h"
#include "GraphScriptRows.h"
#include "EditorOps.h"
#include "NetworkView.h"
#include "SceneBuilder.h"
#include "SimController.h"
#include "StereoPanel.h"
#include "SignalPanel.h"
#include "UiLanguage.h"
#include <QComboBox>
#include <QCheckBox>
#include <QCryptographicHash>
#include <QDialog>
#include <QDir>
#include <QPlainTextEdit>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QPushButton>
#include <QSettings>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QTabBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace graphui {
void Canvas::command(QJsonObject a) {
    const auto reply = ops_->runNow("graph_edit", a);
    if (reply.contains("error")) {
        sync();
        hint_->setStyleSheet("color: #ffb578");
        hint_->setText(reply["error"].toString());
    }
}

QString Canvas::graphRevision() const {
    const auto bytes = sceneFile_.toUtf8() + '\0' + QByteArray::number(sceneEpoch_) + '\0'
                       + QJsonDocument(doc_.json()).toJson(QJsonDocument::Compact);
    return QString::fromLatin1(QCryptographicHash::hash(bytes,QCryptographicHash::Sha256).toHex());
}

void Canvas::commitGraph(Document draft, bool tracesOnly, int pinId, bool viewOnly) {
    undoStack_.append(HistoryEntry{doc_,tracesOnly,pinId,viewOnly});
    if (undoStack_.size() > 60) undoStack_.removeFirst();
    redoStack_.clear();
    doc_ = std::move(draft);
}

QJsonObject Canvas::compileGraph(const QJsonObject& args) {
    const bool apply = args["apply"].toBool();
    const bool text = args.contains("source"), data = args.contains("document");
    if ((text && data) || (apply && !text && !data)) return EditorOps::error("source / document");
    if (args.contains("revision") && args["revision"].toString() != graphRevision())
        return EditorOps::error(uiText("Kinetica","Граф изменился. Откройте код сборки заново."));
    if (apply && !scene_->editing())
        return EditorOps::error(uiText("Kinetica","Остановите симуляцию перед заменой графа."));
    Document draft;
    bool replaced = false;
    QJsonObject result;
    if (text || data) {
        auto input = args["document"].toObject();
        if (text) {
            const auto parsed = parseAssembly(args["source"].toString());
            if (parsed.contains("error")) return EditorOps::error(parsed["error"].toString());
            input = parsed["document"].toObject();
        }
        const auto error = assemble(input,draft,scene_->graph(),[this](Document& graph, int id) -> QString {
            const auto n = graph.nodes.value(id);
            if (n.object && !objects(n.type).contains(n.object))
                return QString(uiText("Kinetica","Объект #%1 отсутствует или не подходит.")).arg(n.object);
            if (n.type != "code") return {};
            const auto current = doc_.nodes.constFind(id);
            if (current != doc_.nodes.cend() && current->type == "code" && current->code.file == n.code.file &&
                current->code.error.isEmpty() && readCode(current->code.path) == current->code.source) {
                // Keep the existing session choices for unchanged files. A new binding gets none.
                auto& target = graph.nodes[id];
                target.code = current->code;
                target.inputs = current->inputs;
                target.outputs = current->outputs;
                return {};
            }
            const auto failure = loadCode(graph,id);
            if (!failure.isEmpty()) return failure;
            const auto& code = graph.nodes.constFind(id)->code;
            return code.error.isEmpty() ? QString() : code.file + " · " + code.error;
        });
        if (!error.isEmpty()) return EditorOps::error(error);
        const auto mechanics = ops_->runNow("assembly_check",{});
        if (!mechanics["ok"].toBool()) return mechanics;
        result.insert("mechanics",mechanics);
        if (apply && doc_.json() != draft.json()) {
            resetGesture();
            commitGraph(std::move(draft));
            selected_ = muted_ = 0;
            selection_.clear();
            syncRun();
            storeDraft();
            sync();
            frameOnShow_ = !isVisible();
            if (isVisible()) frame();
            replaced = true;
        }
    }
    const auto& output = (text || data) && !apply ? draft : doc_;
    result.insert("applied",replaced);
    result.insert("revision",graphRevision());
    result.insert("document",output.json());
    result.insert("python",assemblySource(output));
    return EditorOps::ok(result);
}

void Canvas::editAssembly() {
    const auto reply = ops_->runNow("graph_compile",{});
    auto* dialog = new QDialog(this,Qt::Window);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(uiText("Kinetica", "Код сборки графа · Python"));
    auto* layout = new QVBoxLayout(dialog);
    layout->addWidget(new QLabel(uiText("Kinetica","Измените узлы и провода. Проверка читает сигнатуры файлов без запуска скриптов.")));
    auto* commands = new GraphCodeView;
    commands->setPlainText(reply["python"].toString());
    commands->setObjectName("graphSource");
    commands->setLineWrapMode(QPlainTextEdit::NoWrap);
    layout->addWidget(commands,1);
    auto* status = new QLabel;
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(status);
    auto* row = new QHBoxLayout;
    layout->addLayout(row);
    auto* copy = new QPushButton(uiText("Kinetica", "Скопировать всё"));
    auto* check = new QPushButton(uiText("Kinetica","Проверить сборку"));
    auto* replace = new QPushButton(uiText("Kinetica","Применить граф"));
    copy->setObjectName("graphCopy");
    check->setObjectName("graphCheck");
    replace->setObjectName("graphApply");
    replace->setEnabled(false);
    row->addWidget(copy);
    row->addStretch();
    row->addWidget(check);
    row->addWidget(replace);
    connect(copy,&QPushButton::clicked,commands,[commands] { commands->selectAll(); commands->copy(); });
    connect(commands,&QPlainTextEdit::textChanged,dialog,[=] { status->clear(); replace->setEnabled(false); });
    const auto run = [=](bool commit) {
        const auto answer = ops_->runNow("graph_compile",{{"source",commands->toPlainText()},
            {"revision",reply["revision"]},{"apply",commit}});
        replace->setEnabled(false);
        if (!answer["ok"].toBool()) {
            status->setText(answer["error"].toString());
            return;
        }
        if (commit) return dialog->accept();
        const auto document = answer["document"].toObject();
        const auto problems = answer["mechanics"].toObject()["problems"].toArray();
        QString summary = QString(uiText("Kinetica","Узлов %1 · проводов %2 · замечаний к механике %3"))
            .arg(document["nodes"].toArray().size()).arg(document["wires"].toArray().size()).arg(problems.size());
        if (!problems.isEmpty()) summary += "\n" + problems.first().toObject()["text"].toString();
        if (!scene_->editing()) summary += QStringLiteral("\n") + uiText("Kinetica","Остановите симуляцию перед заменой графа.");
        status->setText(summary);
        replace->setEnabled(scene_->editing() && document != reply["document"].toObject());
    };
    connect(check,&QPushButton::clicked,dialog,[run] { run(false); });
    connect(replace,&QPushButton::clicked,dialog,[run] { run(true); });
    dialog->resize(940,560);
    dialog->show();
}

QJsonObject Canvas::apply(const QJsonObject& a) {
    const auto op = a["action"].toString();
    if (op == "inspector") {
        if (!a["on"].isBool()) return EditorOps::error("on");
        const bool on = a["on"].toBool();
        const int page = a.contains("page") ? int(pageNames_.indexOf(a["page"].toString())) : pageBar_->currentIndex();
        if (page < 0) return EditorOps::error("page");
        const QSignalBlocker block(pageBar_);
        pageBar_->setCurrentIndex(page);
        properties_->setVisible(page == 0);
        sourceTitle_->setVisible(page != 0);
        sourceView_->setVisible(page != 0);
        inspector_->setMaximumWidth(page ? 610 : 308);
        setInspectorVisible(on);
        syncSource();
        QSettings().setValue(inspectorKey, on);
        return EditorOps::ok({{"inspector",on},{"inspector_page",pageNames_.at(page)},{"selected",selected_}});
    }
    if (op == "frame") {
        const int id = a["id"].toInt();
        if (id && !doc_.nodes.contains(id)) return EditorOps::error("id");
        frame(id);
        return EditorOps::ok({{"scale",transform().m11()}});
    }
    if (op == "zoom") {
        const double factor = a["factor"].toDouble();
        const QPointF pixel(a["x"].toDouble(viewport()->width() * .5),a["y"].toDouble(viewport()->height() * .5));
        if (!std::isfinite(factor) || factor <= 0 || !QRectF(viewport()->rect()).contains(pixel))
            return EditorOps::error("factor, x, y");
        fitOnResize_ = false;
        const auto scale = transform().m11();
        const auto next = std::clamp(scale * factor,.05,4.);
        // The custom mouse handler bypasses QGraphicsView's cached mouse position.
        // Keep the event's scene point fixed, including the fractional pixel remainder.
        const auto anchor = viewportTransform().inverted().map(pixel);
        if (scale != next) {
            const auto shift = anchor * (scale - next);
            setTransform(QTransform(next,0,0,next,transform().dx()+shift.x(),transform().dy()+shift.y()));
        }
        return EditorOps::ok({{"scale",next}});
    }
    resetGesture();
    if (op == "network") {
        const int id = a["id"].toInt();
        const auto node = doc_.nodes.value(id);
        if (node.type != "code" || node.code.layers.isEmpty()) return EditorOps::error("KINETICA_LAYERS");
        const auto side = a["side"].toString();
        if (a.contains("side") && side!="left" && side!="right") return EditorOps::error("side");
        for (auto key : {"all_links","slow_replay","freeze_view","fit"})
            if (a.contains(key) && !a[key].isBool()) return EditorOps::error(key);
        for (auto key : {"factor","x","y","pan_x","pan_y"})
            if (a.contains(key) && (!a[key].isDouble() || std::abs(a[key].toDouble()) > 1e6))
                return EditorOps::error(key);
        if (a.contains("factor") && a["factor"].toDouble() <= 0) return EditorOps::error("factor");
        const auto mode = a["weight_mode"].toString();
        if (a.contains("weight_mode") && (!node.code.weightTest || !a["on"].toBool(true)
            || (mode!="trained" && mode!="random" && mode!="zero"))) return EditorOps::error("weight_mode");
        QJsonObject result;
        if (!a["on"].toBool(true)) {
            if (network_ && network_->node() == id) hideNetwork();
        } else {
            if (!showNetwork(node,side)) return EditorOps::error("network plugin");
            if (!mode.isEmpty()) {
                doc_.nodes[id].code.weightMode = mode;
                // Restart only this interpreter. The controller and the physics clock keep running.
                network_->inspect(id,node.name,node.code.layers);
                syncRun(id);
                updateNetwork();
            }
            result = network_->configure(a);
            if (node.code.weightTest) result.insert("weight_mode",doc_.nodes.value(id).code.weightMode);
        }
        result.insert("id",id);
        result.insert("layers",node.code.layers);
        return EditorOps::ok(result);
    }
    if (op == "code_open" || op == "code_reload" || op == "code_enable") {
        const int id = a["id"].toInt();
        const auto node = doc_.nodes.value(id);
        if (node.type != "code") return EditorOps::error("id");
        if (op == "code_open") {
            selected_ = id;
            sync();
            if (readCode(node.code.path).isNull()) return EditorOps::error("file");
            const auto error = openCodeSource(node.code.path,node.code.line);
            if (!error.isEmpty()) return EditorOps::error(error);
        } else {
            if (op == "code_enable") {
                if (!a["on"].isBool()) return EditorOps::error("on");
                permission_.insert(id,{node.code.path,a["on"].toBool()});
            }
            const auto before = doc_.json();
            loadCode(doc_,id);
            // Signature changes may reorder wires, requiring a new execution plan.
            syncRun(doc_.json() == before ? id : 0);
            storeDraft();
            sync();
            if (!doc_.nodes[id].code.error.isEmpty()) return EditorOps::error(doc_.nodes[id].code.error);
        }
        return EditorOps::ok({{"path",node.code.path},{"enabled",doc_.nodes[id].code.enabled}});
    }
    if (op == "mount") {
        const int child = a["id"].toInt(), parent = a["parent"].toInt();
        if (!scene_->editing()) return EditorOps::error(uiText("Kinetica", "Остановите симуляцию, чтобы изменить крепление."));
        if (!doc_.canMount(scene_->graph(), child, parent))
            return EditorOps::error(uiText("Kinetica", "Для энкодера нужен шарнир с подходящей осью, для IMU и лидара — тело."));
        const auto device = uint32_t(doc_.nodes.value(child).object);
        const auto host = uint32_t(doc_.nodes.value(parent).object);
        const auto* sensor = ke::findObject(scene_->graph(), device);
        if (!sensor) return EditorOps::error("id");
        if (sensor->parent != host) {
            // A mount transfer preserves the sensor's local pose. Scene undo owns the edit.
            std::string why;
            if (!scene_->transact([=](ke::SceneGraph& g, std::string& error) {
                for (auto& s : g.sensors) if (s.id == device) {
                    s.parent = host;
                    return true;
                }
                error = "missing sensor";
                return false;
            }, why)) return EditorOps::error(QString::fromStdString(why));
        }
        selected_ = child;
        sync();
        hint_->setText(uiText("Kinetica", "Датчик закреплён. Для отмены используйте «Отменить» на верхней панели сцены."));
        return EditorOps::ok({{"selected",child},{"parent",parent}});
    }
    if (op == "select" || op == "compact") {
        if (op == "select") {
            QSet<int> members;
            for (auto entry : a["ids"].toArray()) {
                if (!doc_.nodes.contains(entry.toInt())) return EditorOps::error("ids");
                members.insert(entry.toInt());
            }
            const int id = a["id"].toInt(a.contains("ids") ? (members.isEmpty() ? 0 : a["ids"].toArray().first().toInt()) : -1);
            if (id != 0 && !doc_.nodes.contains(id)) return EditorOps::error("id");
            if (id) members.insert(id);
            if (!id && !members.isEmpty()) return EditorOps::error("id");
            selection_ = members;
            selected_ = id;
            const auto node = doc_.nodes.value(id);
            if (node.type == "code" && !node.code.layers.isEmpty() && members.size() <= 1)
                showNetwork(node);
        } else {
            if (!a["on"].isBool()) return EditorOps::error("on");
            compact_->setChecked(a["on"].toBool());
        }
        sync();
        return EditorOps::ok({{"selected",selected_},{"compact",compact_->isChecked()}});
    }
    int pinId = op == "pin" ? a["id"].toInt() : 0;
    bool viewOnly = op == "pin" || op == "lidar" || op == "depth_preview";
    bool tracesOnly = op == "insert_scope" || op == "sensorFusion" || op == "group" ||
                      op == "fold" || op == "ungroup" || op == "move" || op == "rename" ||
                      (op == "delete" && doc_.nodes.value(a["id"].toInt()).type == "group") ||
                      (op == "delete" && doc_.nodes.value(a["id"].toInt()).type == "scope");
    if (op == "undo" || op == "redo") {
        auto& source = op == "undo" ? undoStack_ : redoStack_;
        auto& target = op == "undo" ? redoStack_ : undoStack_;
        if (source.isEmpty()) return EditorOps::error("empty history");
        auto entry = source.takeLast();
        tracesOnly = entry.tracesOnly;
        pinId = entry.pinId;
        viewOnly = entry.viewOnly;
        target.append(HistoryEntry{doc_,tracesOnly,pinId,viewOnly});
        doc_ = std::move(entry.doc);
        if (!viewOnly) {
            refreshCode();
            doc_.refresh(scene_->graph());
        }
    } else {
        Document draft = doc_;
        int next = selected_;
        if (op == "bind" && a["object"].toInt() > 0) {
            const int id = a["id"].toInt(), object = a["object"].toInt();
            if (!draft.nodes.contains(id)) return EditorOps::error("id");
            auto& n = draft.nodes[id];
            if (n.type == "node") {
                const auto& scene = scene_->graph();
                const auto* entity = ke::findEntity(scene, object);
                const bool driven = std::any_of(doc_.nodes.cbegin(), doc_.nodes.cend(), [object](const Node& other) {
                    return other.type == "cube" && other.object == object;
                });
                const QString kind = ke::findJoint(scene, object) ? "joint" : objects("encoder").contains(object) ? "encoder" :
                                     objects("gnss").contains(object) ? "gnss" : objects("lidar").contains(object) ? "lidar" :
                                     objects("stereo").contains(object) ? "stereo" : !entity ? "imu" : !driven && ke::visualTarget(scene, *entity) ? "cube" : "body";
                const auto error = draft.apply({{"action","type"}, {"id",id}, {"type",kind}}, next);
                if (!error.isEmpty()) return EditorOps::error(error);
                const auto title = objects(kind).value(object);
                if (!title.isEmpty() && n.name == QString(uiText("Kinetica", "Узел %1")).arg(id)) n.name = title;
            }
            if (!objects(n.type).contains(object))
                return EditorOps::error(n.type == "joint" ? uiText("Kinetica", "Выберите шарнир с мотором по скорости.") :
                                        uiText("Kinetica", "Объект не подходит этому узлу."));
        }
        QJsonObject edit = a;
        QString initial;
        if (a.contains("plugin")) {
            const auto file = a["file"].toString();
            if (op != "add" || !codeFileName(file)) return EditorOps::error("plugin, file");
            const auto list = ops_->runNow("plugin_list", {})["plugins"].toArray();
            for (const auto item : list) {
                const auto p = item.toObject();
                if (p["name"] != a["plugin"] || p["state"] != "работает" || p["scene"].toBool()) continue;
                initial = readCode(QFileInfo(p["file"].toString()).dir().filePath("nodes/" + file));
                break;
            }
            if (initial.isEmpty() || inspectCode(initial)["names"].isUndefined()) return EditorOps::error("plugin, file");
            if (!a.contains("x") && !a.contains("y")) {
                const auto pos = nextNodePosition();
                edit.insert("x",pos.x());
                edit.insert("y",pos.y());
            }
        }
        QString error = draft.apply(edit, next);
        if (error.isEmpty() && !initial.isEmpty())
            error = draft.apply({{"action","type"},{"id",next},{"type","code"}}, next);
        if (!error.isEmpty()) return EditorOps::error(error);
        if (!initial.isEmpty() || (op == "type" && a["type"] == "code" && doc_.nodes.value(next).type != "code")) {
            if (!initial.isEmpty() || !a.contains("file")) {
                auto& name = draft.nodes[next].code.file;
                const QDir dir(codeDirectory(sceneFile_));
                for (int i = 2; dir.exists(name); ++i) name = QString("node_%1_%2.py").arg(next).arg(i);
            }
            const auto failure = loadCode(draft,next,true,initial);
            if (!failure.isEmpty()) return EditorOps::error(failure);
            if (!initial.isEmpty()) {
                permission_[next] = {draft.nodes[next].code.path, false};
                draft.nodes[next].code.enabled = false;
            }
        }
        if (op == "bind" || op == "type") draft.refresh(scene_->graph());
        if (doc_.json() != draft.json()) commitGraph(std::move(draft),tracesOnly,pinId,viewOnly);
        selected_ = next;
    }
    if (viewOnly) {
        if (pinId && pinId == selected_) muted_ = doc_.nodes.value(pinId).pinned ? 0 : pinId;
    } else if (tracesOnly) {
        readSamples();
        signals_.syncAlgorithms(doc_);
        signals_.syncTraces(doc_);
        if (run_) {
            std::lock_guard<std::mutex> lock(run_->mutex);
            run_->graph.syncAlgorithms(doc_);
            run_->graph.syncTraces(doc_);
        }
        syncPlots();
        updateTimer();
    } else if (op == "rename") syncPlots();
    else if (op != "move" && op != "property") syncRun();
    if (op == "rename" || (tracesOnly && (op == "undo" || op == "redo"))) refreshNetwork();
    storeDraft();
    if (numberEdit_) viewport()->update();
    else sync();
    return EditorOps::ok({{"selected", selected_}});
}

QPoint Canvas::nextNodePosition() const {
    const auto center = mapToScene(viewport()->rect().center());
    auto pos = center.toPoint() - QPoint(96, 34);
    if (!doc_.nodes.isEmpty()) {
        auto anchor = doc_.nodes.value(selected_ ? selected_ : doc_.nodes.lastKey());
        pos = anchor.pos + QPoint(int(box(anchor).width()) + 88, 0);
        while (std::any_of(doc_.nodes.cbegin(), doc_.nodes.cend(), [pos](const Node& other) {
            return box(other).adjusted(-18, -10, 18, 10).intersects(QRectF(pos, QSizeF(widthNode, 68)));
        })) pos.ry() += 96;
    }
    return pos;
}

void Canvas::addNode() {
    addAt(nextNodePosition());
    if (!viewport()->rect().contains(mapFromScene(box(doc_.nodes.value(selected_))).boundingRect())) frame();
}

void Canvas::addAt(QPoint pos) {
    command({{"action","add"},{"x",pos.x()},{"y",pos.y()}});
    setFocus();
}

void Canvas::deleteNode() {
    if (selected_) command({{"action","delete"},{"id",selected_}});
}

} // namespace graphui
