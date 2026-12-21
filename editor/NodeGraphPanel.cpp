// Graph dock, node inspector and synchronization with the live simulation.
#include "GraphCanvas.h"
#include "GraphOverlay.h"
#include "GraphAssembly.h"
#include "GraphCodeView.h"
#include <QPointer>

#include "CodeEditor.h"
#include "ControllerKeys.h"
#include "Gamepad.h"
#include "GraphScriptRows.h"
#include "ApiConsole.h"
#include "EditorOps.h"
#include "Icons.h"
#include "NodeGraph.h"
#include "NetworkView.h"
#include "scene/PhysicsSettings.h"
#include "NodeGraphPreview.h"
#include "PlotPanel.h"
#include "SceneBuilder.h"
#include "SimController.h"
#include "StereoPanel.h"
#include "SignalPanel.h"
#include "scene/Assembly.h"
#include "scene/EntityChannels.h"
#include "UiLanguage.h"

#include <QComboBox>
#include <QCheckBox>
#include <QCryptographicHash>
#include <QDockWidget>
#include <QDialog>
#include <QDir>
#include <QPlainTextEdit>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QGraphicsView>
#include <QHeaderView>
#include <QHelpEvent>
#include <QJsonArray>
#include <QJsonDocument>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QQuaternion>
#include <QRegion>
#include <QSettings>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QTabBar>
#include <QTabWidget>
#include <QTextBlock>
#include <QListWidget>
#include <QStackedWidget>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QToolTip>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace graphui {
constexpr auto draftKey = "nodeGraph/draft1";

// Recreate only graph edits. Physics, script files and permission belong to the host.
QString assemblyPython(const Document& doc) {
    QStringList lines{"# Use ed in the same scene with an empty graph and the original .py files.",
                      "if ed.graph_get()['nodes']:", "    raise RuntimeError('Graph must be empty')", ""};
    for (const auto& command : doc.commands()) lines << ApiConsole::pythonCall("graph_edit",command);
    return lines.join('\n') + '\n';
}

Canvas::Canvas(QMainWindow* owner, EditorOps* ops, QVBoxLayout* panel, SceneBuilder* scene, SimController* ctrl, PlotPanel* plots, ControllerKeys* keys, Viewport* view)
    : ops_(ops), scene_(scene), ctrl_(ctrl), plots_(plots), keys_(keys), view_(view) {
    main_ = owner;
    outputs_ = owner->findChild<SignalPanel*>();
    if (outputs_) {
        connect(outputs_, &SignalPanel::reading, this, [this] {
            // Read the visible ports in one batch. Never wait for a Python controller.
            if (!run_) return outputs_->sample(signals_);
            std::unique_lock<std::mutex> lock(run_->mutex, std::try_to_lock);
            if (lock.owns_lock()) outputs_->sample(run_->graph);
        });
        connect(outputs_, &SignalPanel::visibilityChanged, this, [this] { updateTimer(); });
    }
    connect(keys_, &ControllerKeys::padSampled, this, [this] {
        const auto* pad = keys_->currentPad();
        if (run_) {
            std::lock_guard<std::mutex> lock(run_->mutex);
            run_->graph.setGamepad(pad);
        } else {
            signals_.setGamepad(pad);
            if (isVisible()) viewport()->update();
        }
    });
    setObjectName("graphCanvas");
    scripts_ = scene_->sceneListPanel()->findChild<GraphScriptRows*>();
    connect(scripts_,&GraphScriptRows::requested,this,[this](int id,bool open) {
        if (open) return command({{"action","code_open"},{"id",id}});
        command({{"action","select"},{"id",id}});
        auto* dock = window()->findChild<QDockWidget*>("actionGraphDock");
        if (!dock) dock = qobject_cast<QDockWidget*>(window());
        if (dock) { dock->show(); dock->raise(); }
        QTimer::singleShot(0,this,[this,id] {
            if (selected_ == id) command({{"action","frame"},{"id",id}});
        });
    });
    connect(scripts_,&GraphScriptRows::editorChanged,this,[this] {
        type_->setItemIcon(type_->findData("code"),scripts_->icon());
        if (doc_.nodes.value(selected_).type == "code") {
            openCode_->setIcon(scripts_->icon());
            openCode_->setToolTip(codeEditorShortcut().label + " · " + doc_.nodes.value(selected_).code.path);
        }
        viewport()->update();
    });
    setScene(new QGraphicsScene(this));
    setSceneRect(-1010000, -1010000, 2020000, 2020000);
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setMinimumSize(280, 145);
    setFrameShape(QFrame::NoFrame);
    setTransformationAnchor(NoAnchor);
    setMouseTracking(true);
    auto* bar = new QHBoxLayout;
    panel->addLayout(bar);
    auto button = [&](const char* name, const QString& label, auto fn) {
        auto* b = new QPushButton(label);
        b->setObjectName(name);
        bar->addWidget(b);
        connect(b, &QPushButton::clicked, this, fn);
        return b;
    };
    button("graphAdd", uiText("Kinetica", "+ Узел"), [this] { addNode(); });
    group_ = button("graphGroup",uiText("Kinetica","Группа"),[this]{ groupSelection(); });
    group_->setToolTip(uiText("Kinetica","Ctrl+G — сгруппировать. Двойной щелчок — раскрыть. Ctrl+Shift+G — разгруппировать."));
    remove_ = button("graphRemove", uiText("Kinetica", "Удалить узел"), [this] { deleteNode(); });
    undo_ = button("graphUndo", uiText("Kinetica", "Отменить"), [this] { command({{"action","undo"}}); });
    redo_ = button("graphRedo", uiText("Kinetica", "Повторить"), [this] { command({{"action","redo"}}); });
    focusNode_ = button("graphFocus", uiText("Kinetica", "К узлу · F"), [this] {
        command({{"action","frame"},{"id",selected_}});
    });
    button("graphFrame", uiText("Kinetica", "Показать всё"), [this] { command({{"action","frame"}}); });
    compact_ = button("graphCompact", uiText("Kinetica", "Скрыть свободные порты"), [this] {
        command({{"action","compact"},{"on",compact_->isChecked()}});
    });
    compact_->setCheckable(true);
    button("graphCommands", uiText("Kinetica", "Код сборки"), [this] { editAssembly(); });
    bar->addWidget(mount_ = new QLabel);
    mount_->setTextFormat(Qt::PlainText);
    mount_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    mount_->setStyleSheet("color: #ffb45a; padding-left: 6px");
    bar->setStretchFactor(mount_, 1);
    auto* body = new QHBoxLayout;
    body->setSpacing(2);
    panel->addLayout(body, 1);
    body->addWidget(this, 1);
    inspectorToggle_ = new QToolButton;
    inspectorToggle_->setObjectName("graphInspectorToggle");
    inspectorToggle_->setFixedSize(18, 48);
    inspectorToggle_->setCursor(Qt::PointingHandCursor);
    inspectorToggle_->setFocusPolicy(Qt::StrongFocus);
    // The toolbar's normal horizontal padding would leave a two-pixel arrow.
    inspectorToggle_->setStyleSheet(
        "QToolButton#graphInspectorToggle { margin: 0; padding: 0; border-radius: 4px;"
        " border: 1px solid #49576a; background: #303a48; color: #dae8fa; }"
        "QToolButton#graphInspectorToggle:hover, QToolButton#graphInspectorToggle:focus {"
        " background: #2b578a; border-color: #79b8ff; }"
        "QToolButton#graphInspectorToggle:pressed { background: #224369; }");
    body->addWidget(inspectorToggle_, 0, Qt::AlignVCenter);
    inspector_ = new QWidget;
    inspector_->setObjectName("graphInspector");
    inspector_->setMinimumWidth(308);
    inspector_->setMaximumWidth(308);
    body->addWidget(inspector_, 1);
    setInspectorVisible(QSettings().value(inspectorKey, true).toBool());
    connect(inspectorToggle_, &QToolButton::clicked, this, [this] {
        command({{"action","inspector"},{"on",inspector_->isHidden()}});
        setFocus();
    });
    auto* pages = new QVBoxLayout(inspector_);
    pages->setContentsMargins(0, 0, 0, 0);
    pages->setSpacing(3);
    pages->addWidget(pageBar_ = new QTabBar);
    pageBar_->setObjectName("graphInspectorPages");
    pageBar_->addTab(uiText("Kinetica","Свойства"));
    pageBar_->addTab(uiText("Kinetica","Код узла"));
    pageBar_->addTab(uiText("Kinetica","Граф"));
    pageBar_->setTabToolTip(1,uiText("Kinetica","Скрипт Python или описание узла и его связей"));
    pageBar_->setTabToolTip(2,uiText("Kinetica","Код сборки с подсветкой выбранного узла и его связей"));
    connect(pageBar_, &QTabBar::currentChanged, this, [this](int index) {
        command({{"action","inspector"},{"on",true},{"page",pageNames_.at(index)}});
    });
    pages->addWidget(properties_ = new QWidget, 1);
    pages->addWidget(sourceTitle_ = new QLabel);
    sourceTitle_->setTextFormat(Qt::PlainText);
    sourceTitle_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    pages->addWidget(sourceView_ = new GraphCodeView, 1);
    sourceView_->setObjectName("graphCodePreview");
    sourceView_->setReadOnly(true);
    sourceView_->setPlaceholderText(uiText("Kinetica","Выберите узел"));
    sourceView_->hide();
    sourceTitle_->hide();
    auto* fields = new QVBoxLayout(properties_);
    fields->setContentsMargins(0, 0, 0, 0);
    fields->setSpacing(4);
    fields->addWidget(title_ = new QLineEdit);
    title_->setPlaceholderText(uiText("Kinetica", "Выберите узел"));
    title_->setObjectName("graphName");
    fields->addWidget(type_ = new QComboBox);
    type_->setObjectName("graphType");
    type_->addItem(uiText("Kinetica", "Свободный узел"), "node");
    type_->addItem(uiText("Kinetica", "Генератор"), "generator");
    type_->addItem(uiText("Kinetica", "Геймпад"), "gamepad");
    type_->addItem("Code · Python", "code");
    type_->addItem("IMU", "imu");
    type_->addItem("GNSS", "gnss");
    type_->addItem("Sensor Fusion", "sensorFusion");
    type_->addItem(uiText("Kinetica", "Лидар"), "lidar");
    type_->addItem(uiText("Kinetica", "Стереокамера"), "stereo");
    type_->addItem(uiText("Kinetica", "Фильтр пола"), "groundFilter");
    type_->addItem(uiText("Kinetica", "Наклон X"), "tiltX");
    type_->addItem(uiText("Kinetica", "Средний угол"), "meanAngle");
    type_->addItem(uiText("Kinetica", "Обратная связь"), "feedback");
    type_->addItem(uiText("Kinetica", "Ошибка курса"), "headingError");
    type_->addItem(uiText("Kinetica", "Угол → скорость"), "angularGain");
    type_->addItem(uiText("Kinetica", "Шарнир · мотор скорости"), "joint");
    type_->addItem(uiText("Kinetica", "Энкодер"), "encoder");
    type_->addItem(uiText("Kinetica", "Счётчик A/B ×4"), "counter");
    type_->addItem(uiText("Kinetica", "Геометрия"), "cube");
    type_->addItem(uiText("Kinetica", "Тело · чтение"), "body");
    type_->addItem(uiText("Kinetica", "Осциллограф"), "scope");
    type_->setIconSize(QSize(20,20));
    for (int i = 0; i < type_->count(); ++i)
        type_->setItemIcon(i,nodeIcon(type_->itemData(i).toString()));
    connect(type_, &QComboBox::activated, this, [this](int index) {
        if (selected_ && type_->itemData(index).toString() != doc_.nodes.value(selected_).type)
            command({{"action","type"}, {"id",selected_}, {"type",type_->itemData(index).toString()}});
    });
    fields->addWidget(openCode_ = new QPushButton);
    openCode_->setObjectName("graphCodeOpen");
    connect(openCode_, &QPushButton::clicked, this, [this] { command({{"action","code_open"},{"id",selected_}}); });
    fields->addWidget(networkButton_ = new QPushButton(uiText("Kinetica","Нейроны")));
    networkButton_->setObjectName("graphNetwork");
    connect(networkButton_, &QPushButton::clicked, this, [this] { command({{"action","network"},{"id",selected_}}); });
    fields->addWidget(enableCode_ = new QCheckBox(uiText("Kinetica", "Разрешить Python на этот сеанс")));
    enableCode_->setObjectName("graphCodeEnable");
    enableCode_->setToolTip(uiText("Kinetica", "Выполняйте только проверенный код. У Python есть доступ к файлам пользователя."));
    connect(enableCode_, &QCheckBox::clicked, this, [this](bool on) {
        command({{"action","code_enable"},{"id",selected_},{"on",on}});
    });
    fields->addWidget(reloadCode_ = new QPushButton(uiText("Kinetica", "Перечитать файл")));
    reloadCode_->setObjectName("graphCodeReload");
    connect(reloadCode_, &QPushButton::clicked, this, [this] { command({{"action","code_reload"},{"id",selected_}}); });
    fields->addWidget(object_ = new QComboBox);
    object_->setObjectName("graphObject");
    object_->setAccessibleName(uiText("Kinetica", "Объект сцены"));
    connect(object_, &QComboBox::activated, this, [this](int index) {
        if (selected_) command({{"action","bind"}, {"id",selected_}, {"object",object_->itemData(index).toInt()}});
    });
    fields->addWidget(offset_ = new QCheckBox(uiText("Kinetica", "Сохранить смещение")));
    offset_->setObjectName("graphKeepOffset");
    connect(offset_, &QCheckBox::clicked, this, [this](bool keep) {
        for (const auto& w : std::as_const(doc_.wires)) {
            if (w.to != selected_ || w.in != 1) continue;
            const auto delta = keep ? separation(w.from, w.to) : ke::Vector3(0);
            return command({{"action","offset"}, {"from",w.from}, {"to",w.to}, {"in",1},
                            {"offset",QJsonArray{delta.x,delta.y,delta.z}}});
        }
    });
    connect(title_, &QLineEdit::editingFinished, this, [this] {
        if (selected_ && title_->text() != doc_.nodes.value(selected_).name)
            command({{"action","rename"}, {"id",selected_}, {"name",title_->text()}});
    });
    auto* addFields = new QHBoxLayout;
    fields->addLayout(addFields);
    auto fieldButton = [&](const char* op, const char* label) {
        auto* b = new QPushButton(QString("+ ") + label);
        b->setObjectName(QString("graph_") + op);
        connect(b, &QPushButton::clicked, this, [this, op, label] { addField(op, label); });
        addFields->addWidget(b);
        fields_.append(b);
    };
    fieldButton("input", uiText("Kinetica", "Вход"));
    fieldButton("output", uiText("Kinetica", "Выход"));
    fieldButton("property", uiText("Kinetica", "Заметка"));
    fields_.last()->setToolTip(uiText("Kinetica", "Текст для человека. На вычисления не влияет."));
    allPorts_ = new QPushButton(uiText("Kinetica", "Показать все"));
    allPorts_->setObjectName("graphAllPorts");
    addFields->insertWidget(0, allPorts_);
    connect(allPorts_, &QPushButton::clicked, this, [this] {
        command({{"action","port"}, {"id",selected_}, {"side","all"}});
    });
    table_ = new QTableWidget(0, 3);
    table_->setObjectName("graphFields");
    table_->verticalHeader()->hide();
    table_->verticalHeader()->setDefaultSectionSize(26);
    table_->horizontalHeader()->hide();
    table_->horizontalHeader()->setMinimumSectionSize(22);
    table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table_->setColumnWidth(2, 25);
    table_->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed |
                            QAbstractItemView::SelectedClicked | QAbstractItemView::AnyKeyPressed);
    table_->setAlternatingRowColors(true);
    fields->addWidget(table_, 1);
    connect(table_, &QTableWidget::cellChanged, this, [this](int row, int) { changeField(row, false); });
    connect(table_, &QTableWidget::cellClicked, this, [this](int row, int col) {
        if (col == 2) changeField(row, true);
    });
    panel->addWidget(hint_ = new QLabel);
    hint_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);

    connect(scene_, &SceneBuilder::sceneFileChanged, this, [this](const QString& file) { openDraft(file); });
    connect(scene_, &SceneBuilder::sceneRowDrag, this, [this](uint32_t object, QPoint global, bool released) {
        const auto local = viewport()->mapFromGlobal(global);
        const int id = object && viewport()->visibleRegion().contains(local) ? hit(mapToScene(local)) : 0;
        if (drop_ != id) {
            if (!drop_) beforeDrag_ = hint_->text();
            drop_ = id;
            if (!id) hint_->setText(beforeDrag_);
            else {
                hint_->setText(uiText("Kinetica", "Отпустите строку на узле, чтобы привязать объект."));
            }
            viewport()->update();
        }
        if (released && id) {
            drop_ = 0;
            command({{"action","bind"}, {"id",id}, {"object",int(object)}});
        }
    });
    connect(scene_, &SceneBuilder::sceneSaved, this, [this](const QString& file) {
        sceneFile_ = file;
        storeDraft();
    });
    connect(scene_, &SceneBuilder::modeChanged, this, [this] {
        if (!scene_->editing() && run_) readSamples();
        else syncRun();
    });
    connect(scene_, &SceneBuilder::editSnapshot, this, [this] {
        if (scene_->editing()) {
            if (doc_.refresh(scene_->graph())) {
                syncRun();
                sync();
            } else {
                signals_.readPositions(scene_->graph());
                // Reparenting a sensor can change mounts without changing any ports.
                syncFocus();
                if (selected_ && isVisible() && !object_->view()->isVisible())
                    showObjects(doc_.nodes.value(selected_));
            }
        }
        viewport()->update();
    });
    connect(&timer_, &QTimer::timeout, this, [this] {
        if (run_) {
            readSamples();
            const auto error = signals_.codeError(selected_);
            if (!error.isEmpty()) hint_->setText(error);
        }
        else {
            signals_.advance(int(std::min<qint64>(100, clock_.restart())));
            flushPlots();
        }
        updateNetwork();
        drawSpatial();
        if (isVisible()) viewport()->update();
    });
    ops_->addHost("graph_compile",
                [this](const QJsonObject& args, const EditorOps::Reply& reply) { reply(compileGraph(args)); });
    ops_->addHost("graph_get",
                [this](const QJsonObject& a, const EditorOps::Reply& reply) {
                    readSamples();
                    auto result = signals_.snapshot(doc_);
                    QJsonArray views;
                    for (const auto& n : std::as_const(doc_.nodes))
                        if (n.spatial()) views.append(QJsonObject{{"id",n.id},{"pinned",n.pinned},{"visible",shown3D_.contains(n.id)}});
                    result.insert("overlays",views);
                    result.insert("selected", selected_);
                    result.insert("selection", selectionIds());
                    result.insert("compact", compact_->isChecked());
                    result.insert("inspector", !inspector_->isHidden());
                    result.insert("inspector_page", pageNames_.at(pageBar_->currentIndex()));
                    QJsonArray mounts;
                    for (const auto& m : focus_.mounts)
                        mounts.append(QJsonObject{{"parent",m.parent},{"child",m.child}});
                    result.insert("mounts", mounts);
                    QJsonArray related;
                    for (int id : focus_.related) related.append(id);
                    result.insert("focus", QJsonObject{{"body",int(focus_.body)},{"joint",int(focus_.joint)},{"related",related}});
                    if (a["python"].toBool()) result.insert("python",assemblyPython(doc_));
                    if (a.contains("id") || a.contains("side") || a.contains("index")) {
                        const int id = a["id"].toInt(), index = a["index"].toInt(-1);
                        const QString side = a["side"].toString();
                        const bool out = side == "out";
                        const auto n = shown(id);
                        if ((!out && side != "in") || !n.id || index < 0 || index >= (out ? n.outputs : n.inputs).size())
                            return reply(EditorOps::error("id, side, index"));
                        QJsonArray matches;
                        if (n.shows(out,index)) {
                            const auto allowed = doc_.candidates(id,out,index);
                            for (const auto& target : displayed()) {
                                const auto& labels = out ? target.inputs : target.outputs;
                                for (int i = 0; i < labels.size(); ++i)
                                    if (target.shows(!out,i) && allowed.contains({target.id,i}))
                                        matches.append(QJsonObject{{"id",target.id},{"side",out ? "in" : "out"},{"index",i},{"name",labels[i]}});
                            }
                        }
                        result.insert("compatible", matches);
                    }
                    reply(EditorOps::ok(result));
                });
    ops_->addOp("graph_edit", "Edit the graph. bind links a node to a scene ID (0 detaches), inferring a free node's type. "
                "body reads entity properties. cube controls visual geometry. offset sets a position wire's XYZ shift in metres. "
                "port takes side, name or index and visible, or side all. Turning a port off disconnects its wires. connect/disconnect by name match a property on both ends. "
                "insert_scope splits an existing from,out,to,in wire at x,y in one edit. scope plots and forwards the same typed sample. Deleting a scope reconnects its input to every consumer. gamepad publishes normalized sticks, triggers, buttons and connected. generator configures a typed waveform (Hz, degrees, SI), zero until delay_s. joint accepts angularSpeed (rad/s) on a velocity hinge. encoder sends abz to counter (signed x4 ticks). Legacy derived count and angle (rad) remain available. "
                "sensorFusion combines GNSS position with accel and bodyOrientation from a shared IMU. Set algorithm to kalman or complementary. select takes ids for multi-selection, group takes ids, fold takes id and on, ungroup keeps all wires. gnss publishes position in world metres after a fix. lidar publishes scan. stereo publishes a StereoCamera handle {sensor: id} on camera. Read sensor_frame asynchronously from code. depth_preview takes id and on for the stereo thumbnail. Set action lidar with ray_mode live (current origin) or raw (scan origin) for display only. groundFilter takes scan and IMU bodyOrientation (Y up, level start) on one body, outputs obstacles and ground (sample_ns and ranges in metres, -1 missing). pivot_height_m is IMU height, tolerance_m is the vertical band. "
                "headingError compares orientation and targetOrientation (Z up) to give angle (rad). angularGain maps angle to angularSpeed with signed gain (1/s) and limit (rad/s). "
                "tiltX reads IMU roll. meanAngle averages two angles. feedback maps two relative angles A,B and their filtered rates to angularSpeed (gain, derivative, gain_b, derivative_b, smoothing, limit). "
                "code supports scalar or NamedTuple outputs from compute in a sibling .kscene.graph/file.py. code_open opens it, code_reload updates ports, code_enable takes on for trusted Python in this session. "
                "add with plugin and file copies an installed plugin's nodes/file.py as an untrusted code node. "
                "network opens a node in the plugin inspector (side left/right, all_links, slow_replay, freeze_view, on:false clears selection). Zoom by factor at canvas x,y in pixels, pan by pan_x,pan_y pixels, or fit:true. weight_mode reloads an opted-in driver for this session. graph_get shows live activations. "
                "mount takes sensor node id and host node parent (encoder to hinge, IMU, GNSS, stereo or lidar to body), retaining local pose, undo with edit_undo. "
                "frame fits one node by id or the whole graph if omitted. zoom scales the view by factor around viewport pixels x,y (default center). "
                "inspector takes on to show or hide the panel and optional page properties, node (script or assembly fragment) or graph (assembly). graph_get reports inspector and inspector_page. "
                "pin takes id and on to keep a spatial overlay when selection changes. select takes id (0 clears), compact takes on to hide unused ports without editing. add/move take x,y. Port edits use index or append by name. "
                "type sets built-in ports. property adds a text note. connect/disconnect use from,out,to,in (ports default to 0).",
                "{action: 'add'|'move'|'type'|'bind'|'mount'|'port'|'offset'|'generator'|'angularGain'|'feedback'|'groundFilter'|'lidar'|'depth_preview'|'rename'|'input'|'output'|'property'|'delete'|'connect'|'insert_scope'|'disconnect'|'clear'|'undo'|'redo'|'select'|'group'|'fold'|'ungroup'|'sensorFusion'|'pin'|'compact'|'inspector'|'network'|'code_open'|'code_reload'|'code_enable'|'zoom'|'frame', factor?: number, plugin?: str, file?: str, parent?: int, on?: bool, "
                "type?: 'node'|'imu'|'gnss'|'sensorFusion'|'lidar'|'stereo'|'groundFilter'|'cube'|'body'|'scope'|'generator'|'joint'|'encoder'|'headingError'|'angularGain'|'tiltX'|'meanAngle'|'feedback'|'code'|'counter'|'gamepad', depth_preview?: bool, pivot_height_m?: number, tolerance_m?: number, derivative?: number, gain_b?: number, derivative_b?: number, smoothing?: number, gain?: number, limit?: number, object?: int, offset?: [x,y,z], side?: 'in'|'out'|'all'|'left'|'right', visible?: bool, "
                "page?: 'properties'|'node'|'graph', all_links?: bool, slow_replay?: bool, freeze_view?: bool, fit?: bool, pan_x?: number, pan_y?: number, weight_mode?: 'trained'|'random'|'zero', "
                "signal?: 'value'|'orientation'|'position'|'accel'|'gyro'|'angularSpeed', wave?: 'sine'|'triangle'|'square'|'saw'|'constant', "
                "axis?: 'x'|'y'|'z', frequency_hz?: number, amplitude?: number, bias?: number, phase_deg?: number, delay_s?: number, "
                "id?: int, ids?: [int], ray_mode?: 'live'|'raw', algorithm?: 'kalman'|'complementary', name?: str, x?: number, y?: number, index?: int, previous?: str, value?: str, remove?: bool, "
                "from?: int, out?: int, to?: int, in?: int}",
                [this](const QJsonObject& args, const EditorOps::Reply& reply) { reply(apply(args)); });
    connect(&codeTimer_, &QTimer::timeout, this, [this] {
        if (moving_ || dragging_.id) return;
        for (int id : doc_.nodes.keys()) {
            const auto& n = doc_.nodes.value(id);
            if (n.type != "code") continue;
            const auto text = readCode(n.code.path);
            if (text != n.code.source || text.isNull() != n.code.source.isNull())
                command({{"action","code_reload"},{"id",id}});
        }
    });
    openDraft({});
}

void Canvas::frame(int id) {
    fitOnResize_ = !id;
    QRectF bounds;
    if (id) bounds = box(shown(owner_.value(id,id)));
    else for (const auto& n : displayed()) bounds |= box(n);
    const qreal z = std::clamp(std::min(viewport()->width() / (bounds.width() + 84),
                                       viewport()->height() / (bounds.height() + 40)), .05, id ? 4. : 1.);
    setTransform(QTransform::fromScale(z, z));
    centerOn(bounds.center());
}

void Canvas::setInspectorVisible(bool on) {
    inspector_->setVisible(on);
    inspectorToggle_->setArrowType(on ? Qt::RightArrow : Qt::LeftArrow);
    const QString label = on ? uiText("Kinetica","Скрыть свойства узла")
                             : uiText("Kinetica","Показать свойства узла");
    inspectorToggle_->setAccessibleName(label);
    inspectorToggle_->setToolTip(label + " (N)");
}

void Canvas::syncSource() {
    const int page = pageBar_->currentIndex();
    if (!page || inspector_->isHidden()) return;
    const auto node = doc_.nodes.value(selected_);
    const bool script = page == 1 && node.type == "code";
    QString source, title;
    QList<int> marks;
    if (selected_) title = QString("#%1  %2").arg(selected_).arg(node.name);
    if (script) {
        title += "  ·  " + node.code.file;
        source = node.code.source;
        if (source.isNull()) source = node.code.error;
        else if (node.code.error.isEmpty()) marks << node.code.line - 1;
    } else if (page == 2 || selected_) {
        AssemblyFocus focus{selected_, {}, {}};
        source = assemblySource(doc_, &focus);
        if (page == 1) source = focus.snippet;
        else marks = focus.lines;
    }
    if (page == 2) title = "ed.graph_compile()  " + title;
    sourceTitle_->setText(title);
    sourceTitle_->setToolTip(title);
    // Selection and file reloads can change independently. Preserve the
    // user's scroll and text selection when an unrelated node changes.
    const bool changed = sourceView_->toPlainText() != source;
    if (changed) sourceView_->setPlainText(source);
    if (!changed && previewNode_ == selected_) return;
    previewNode_ = selected_;
    QList<QTextEdit::ExtraSelection> highlights;
    for (int line : marks) {
        const auto block = sourceView_->document()->findBlockByNumber(line);
        if (!block.isValid()) continue;
        QTextEdit::ExtraSelection h;
        h.cursor = QTextCursor(block);
        h.format.setProperty(QTextFormat::FullWidthSelection, true);
        h.format.setBackground(highlights.isEmpty() ? QColor("#294969") : QColor("#183d40"));
        highlights << h;
    }
    sourceView_->setExtraSelections(highlights);
    const auto cursor = highlights.isEmpty() ? QTextCursor(sourceView_->document()) : highlights.first().cursor;
    sourceView_->setTextCursor(cursor);
    sourceView_->centerCursor();
    sourceView_->horizontalScrollBar()->setValue(0);
}

QJsonArray Canvas::selectionIds() const {
    auto list = selection_.values();
    std::sort(list.begin(),list.end());
    QJsonArray result;
    for (int i : list) result.append(i);
    return result;
}

void Canvas::groupSelection() {
    if (selection_.size() > 1) command({{"action","group"},{"ids",selectionIds()}});
    else if (doc_.nodes.value(selected_).type == "group") command({{"action","ungroup"},{"id",selected_}});
    setFocus();
}

void Canvas::updateProjection() {
    filtered_ = compact_->isChecked() ? doc_.connectedView() : doc_.nodes;
    owner_.clear();
    inbound_.clear();
    outbound_.clear();
    // The outermost collapsed ancestor owns every visible cable endpoint.
    auto it = doc_.nodes.cend();
    while (it != doc_.nodes.cbegin()) {
        --it;
        const int owner = owner_.value(it.key(),it->collapsed ? it.key() : 0);
        if (owner) for (int member : it->members) {
            owner_.insert(member,owner);
            filtered_.remove(member);
        }
    }
    if (owner_.isEmpty()) return;
    for (const auto& w : doc_.wires) {
        const int from = owner_.value(w.from,w.from), to = owner_.value(w.to,w.to);
        if (from == to) continue;
        auto expose = [&](int group,int node,int index,bool output) {
            auto& map = output ? outbound_ : inbound_;
            if (group == node || map.contains({node,index})) return;
            auto& labels = output ? filtered_[group].outputs : filtered_[group].inputs;
            const auto& source = *doc_.nodes.constFind(node);
            map.insert({node,index},int(labels.size()));
            labels.append((output ? source.outputs : source.inputs).value(index));
        };
        expose(from,w.from,w.out,true);
        expose(to,w.to,w.in,false);
    }
}

void Canvas::bindNetwork(NetworkView* panel) {
    network_ = panel;
    connect(panel,&NetworkView::requested,this,[this](int id) {
        command({{"action","network"},{"id",id}});
    });
    connect(panel,&NetworkView::optionsRequested,this,[this,panel](QJsonObject args) {
        args.insert("action","network");
        args.insert("id",panel->node());
        command(args);
    });
    connect(panel,&NetworkView::visibleChanged,this,[this] {
        if (network_ && network_->isVisible()) refreshNetwork();
        updateTimer();
    });
    refreshNetwork();
}

void Canvas::hideNetwork() {
    if (network_) network_->inspect(0,{},{});
}

void Canvas::refreshNetwork() {
    if (!network_) return;
    QMap<int,QString> nodes;
    for (const auto& n : doc_.nodes)
        if (n.type == "code" && !n.code.layers.isEmpty())
            nodes.insert(n.id,QString("#%1   %2").arg(n.id).arg(n.name));
    network_->sources(nodes);
    int id = network_->node();
    if (!nodes.contains(id)) id = nodes.contains(selected_) ? selected_ : nodes.isEmpty() ? 0 : nodes.firstKey();
    if (!id) {
        hideNetwork();
        return;
    }
    const auto& n = doc_.nodes.constFind(id).value();
    if (network_->node() != id || network_->sizes() != n.code.layers)
        network_->inspect(id,n.name,n.code.layers);
    updateNetwork();
}

bool Canvas::showNetwork(const Node& node, const QString& side) {
    auto* tabs = main_->findChild<QTabWidget*>("inspectorTabs");
    auto* dock = main_->findChild<QDockWidget*>("inspectorDock");
    auto* plugins = main_->findChild<QWidget*>("pluginsTab");
    auto* list = main_->findChild<QListWidget*>("pluginList");
    auto* pages = main_->findChild<QStackedWidget*>("pluginPages");
    if (!network_ || !tabs || !dock || !plugins || !list || !pages) return false;
    int page = 0;
    while (page < pages->count() && !pages->widget(page)->isAncestorOf(network_)) ++page;
    if (page == pages->count()) return false;
    if (!side.isEmpty()) {
        const auto area = side == "left" ? Qt::LeftDockWidgetArea : Qt::RightDockWidgetArea;
        if (dock->isFloating()) dock->setFloating(false);
        if (side=="left" && !QSettings().value("layout/bottomWide",false).toBool())
            main_->setCorner(Qt::BottomLeftCorner,area);
        const int width = std::max(dock->width(),std::min(620,main_->width()/2));
        if (main_->dockWidgetArea(dock) != area) main_->addDockWidget(area,dock);
        main_->resizeDocks({dock},{width},Qt::Horizontal);
    }
    if (network_->node() != node.id || network_->sizes() != node.code.layers)
        network_->inspect(node.id,node.name,node.code.layers);
    list->setCurrentRow(page);
    tabs->setCurrentWidget(plugins);
    dock->show();
    dock->raise();
    updateTimer();
    updateNetwork();
    return true;
}

void Canvas::updateNetwork() {
    if (!network_ || !network_->isVisible() || !network_->node()) return;
    const auto it = doc_.nodes.constFind(network_->node());
    if (it == doc_.nodes.cend() || it->code.layers != network_->sizes()) {
        hideNetwork();
        return;
    }
    network_->setWeightMode(it->code.weightTest ? it->code.weightMode : QString{});
    auto state = signals_.codeError(it->id);
    if (!it->code.error.isEmpty()) state = it->code.error;
    else if (!it->code.enabled) state = uiText("Kinetica","Python выключен");
    else if (!run_) state = uiText("Kinetica","Нет сигнала");
    network_->sample(state.isEmpty() && run_ ? signals_.networkFrame(it->id) : QJsonObject{},state);
}

bool Canvas::bound() const {
    return std::any_of(doc_.nodes.cbegin(), doc_.nodes.cend(), [](const Node& n) { return n.object != 0; });
}

QString Canvas::sceneDraft() const {
    return "nodeGraph/scenes/" + QCryptographicHash::hash(sceneFile_.toUtf8(), QCryptographicHash::Sha256).toHex();
}

void Canvas::storeDraft() const {
    QSettings settings;
    if (!sceneFile_.isEmpty() && (bound() || codeTimer_.isActive() || settings.contains(sceneDraft()) || QFile::exists(sceneFile_ + ".graph.json"))) {
        settings.setValue(sceneDraft(), QJsonDocument(doc_.json()).toJson(QJsonDocument::Compact));
    } else {
        auto scratch = doc_;
        for (auto& n : scratch.nodes) n.object = 0; // local IDs cannot follow a user into another scene
        settings.setValue(draftKey, QJsonDocument(scratch.json()).toJson(QJsonDocument::Compact));
    }
}

QString Canvas::readCode(const QString& path) {
    const QFileInfo info(path);
    if (!info.isFile() || info.isSymLink() || QFileInfo(info.absolutePath()).isSymLink() ||
        info.size() > 65536) return {};
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return {};
    const auto bytes = file.read(65537);
    if (bytes.size() > 65536 || file.error() != QFile::NoError) return {};
    return bytes.isEmpty() ? QStringLiteral("") : QString::fromUtf8(bytes);
}

QString Canvas::loadCode(Document& draft, int id, bool create, const QString& initial) {
    const auto name = draft.nodes.value(id).code.file;
    if (!codeFileName(name)) return "file";
    const QDir dir(codeDirectory(sceneFile_));
    const auto path = dir.filePath(name);
    if (create && (!initial.isEmpty() || !QFileInfo::exists(path))) {
        QFile output(path);
        const auto bytes = (initial.isEmpty() ? codeTemplate() : initial).toUtf8();
        if (QFileInfo(dir.path()).isSymLink() || !dir.mkpath(".") || !output.open(QIODevice::NewOnly | QIODevice::WriteOnly)
            || output.write(bytes) != bytes.size() || !output.flush())
            return uiText("Kinetica", "Не удалось создать файл Python.");
    }
    const auto text = readCode(path);
    const auto error = text.isNull() ? uiText("Kinetica", "Нужен обычный файл Python до 64 КиБ.")
                                     : draft.updateCode(id, inspectCode(text));
    auto& code = draft.nodes[id].code;
    code.path = path;
    code.source = text;
    code.error = error;
    const auto permit = permission_.value(id);
    code.enabled = error.isEmpty() && (permit.first == path ? permit.second : text == codeTemplate());
    return {};
}

void Canvas::refreshCode() {
    for (int id : doc_.nodes.keys())
        if (doc_.nodes.value(id).type == "code") loadCode(doc_,id);
}

void Canvas::openDraft(const QString& file) {
    ++sceneEpoch_;
    hideNetwork();
    sceneFile_ = file;
    QSettings settings;
    doc_ = {};
    // Distributed examples can seed a local draft. Never overwrite an existing draft or the example.
    QFile seed(file + ".graph.json");
    QByteArray data;
    if (!file.isEmpty() && settings.contains(sceneDraft())) data = settings.value(sceneDraft()).toByteArray();
    else if (!file.isEmpty() && seed.open(QIODevice::ReadOnly)) data = seed.read(4 * 1024 * 1024);
    else data = settings.value(draftKey).toByteArray();
    doc_.load(QJsonDocument::fromJson(data).object());
    permission_.clear();
    refreshCode();
    frameOnShow_ = !doc_.nodes.isEmpty() && !isVisible();
    compact_->setChecked(false);
    updateProjection();
    if (!doc_.nodes.isEmpty() && isVisible()) frame();
    doc_.refresh(scene_->graph());
    selected_ = 0;
    selection_.clear();
    muted_ = 0;
    undoStack_.clear();
    redoStack_.clear();
    if (!scopes_.empty() && plots_) plots_->showPluginCharts("nodeGraph", {}, {});
    scopes_.clear();
    resetGesture();
    syncRun();
    sync();
}

QMap<int, QString> Canvas::objects(const QString& type) const {
    QMap<int, QString> choices;
    const auto& g = scene_->graph();
    if (type == "joint") {
        for (const auto& j : g.joints)
            if (graphui::velocityHinge(j)) choices.insert(int(j.id), QString::fromStdString(j.name));
    } else if (type == "cube" || type == "body") {
        for (const auto& e : g.entities)
            if (type == "body" || ke::visualTarget(g, e)) choices.insert(int(e.id), QString::fromStdString(e.name));
    } else {
        Node node;
        node.type = type;
        for (const auto& s : g.sensors)
            if ((s.visible || type == "encoder") && node.acceptsSensor(s))
                choices.insert(int(s.id), QString::fromStdString(s.name));
    }
    return choices;
}

void Canvas::showObjects(const Node& n) {
    object_->setVisible(n.takesObject());
    offset_->hide();
    if (!n.takesObject()) return;
    if (n.type == "cube") for (const auto& w : std::as_const(doc_.wires)) {
        if (w.to != n.id || w.in != 1) continue;
        offset_->setChecked(w.offset != std::array<double, 3>{});
        offset_->show();
    }
    const QSignalBlocker block(object_);
    object_->clear();
    object_->addItem(n.type == "imu" ? uiText("Kinetica", "IMU · демо") : uiText("Kinetica", "Без привязки"), 0);
    const auto choices = objects(n.type);
    for (auto it = choices.cbegin(); it != choices.cend(); ++it)
        object_->addItem(it.value() + "  #" + QString::number(it.key()), it.key());
    if (n.object && !choices.contains(n.object))
        object_->addItem(QString(uiText("Kinetica", "Объект #%1 недоступен")).arg(n.object), n.object);
    object_->setCurrentIndex(object_->findData(n.object));
}

void Canvas::readSamples() {
    if (!run_) return;
    {
        std::lock_guard<std::mutex> lock(run_->mutex);
        signals_.copySamples(run_->graph,shown3D_);
    }
    flushPlots();
}

ke::Vector3 Canvas::separation(int from, int to) const {
    const auto& g = scene_->graph();
    const auto* a = ke::findEntity(g, doc_.nodes.value(from).object);
    const auto* b = ke::findEntity(g, doc_.nodes.value(to).object);
    if ((!a && doc_.nodes.value(from).type != "generator") || !b) return ke::Vector3(0);
    ke::Vector3 first(0), second;
    ke::Quaternion rotation;
    if (a) ke::worldPose(g, *a, first, rotation);
    ke::worldPose(g, *b, second, rotation);
    return second - first;
}

// Use the normal Plots checklist and its bounded PlotSeries. No chart widgets on the canvas.
void Canvas::syncPlots() {
    if (!plots_) return;
    auto& traces = signals_.traces();
    bool changed = scopes_.size() != traces.size();
    std::vector<SharedChart> charts;
    std::map<int, Lines> current;
    for (const auto& [id, trace] : traces) {
        const auto& n = *doc_.nodes.constFind(id);
        const QString title = n.name + " #" + QString::number(id) + " · " + QString::fromStdString(trace.channel);
        const auto key = title + "/" + QString::fromStdString(trace.kind) + "/" + QString::number(trace.source) + "/" + QString::number(trace.object);
        auto& lines = current[id];
        const auto signal = signalType(QString::fromStdString(trace.kind));
        const auto axes = (signal.type == "Quaternion" || signal.type == "BodyQuaternion") ? QStringLiteral("wxyz") : (signal.type == "Scalar" || signal.type == "LidarScan") ? QStringLiteral("v") :
                          signal.type == "Quadrature" ? QStringLiteral("ABZ") :
                          signal.type == "RGB" ? QStringLiteral("rgb") : QStringLiteral("xyz");
        const auto unit = signal.unit;
        if (auto it = scopes_.find(id); it != scopes_.end() && it->second.key == key) lines = it->second;
        else {
            changed = true;
            lines.key = key;
            for (int i = 0; i < axes.size(); ++i) {
                auto line = std::make_shared<PlotSeries>();
                line->setKeep(true);
                lines.series.push_back(std::move(line));
            }
        }
        SharedChart chart{title, {}, {}, {}};
        for (int i = 0; i < axes.size(); ++i) {
            chart.tracks.push_back({("graph/" + QString::number(id) + "/" + axes[i]).toStdString(),
                                    QString(axes[i]), unit, plotSlotColor(i), plotSlotStyle(i), lines.series[i].get()});
            chart.keep.push_back(lines.series[i]);
        }
        charts.push_back(std::move(chart));
    }
    scopes_.swap(current);
    if (changed) plots_->showPluginCharts("nodeGraph", uiText("Kinetica", "Граф"), std::move(charts));
}

void Canvas::flushPlots() {
    for (auto& [id, trace] : signals_.traces()) {
        auto it = scopes_.find(id);
        if (it == scopes_.end()) continue;
        auto& lines = it->second.series;
        for (const auto& point : trace.pending) {
            const double t = point.ns * 1e-9;
            for (size_t i = 0; i < lines.size(); ++i) {
                auto& line = *lines[i];
                if (line.size() && line.time(line.size()-1) >= t) line.clear();
                line.add(t, point.values[i]);
            }
        }
        trace.pending.clear();
    }
}

void Canvas::syncRun(int reloadId) {
    if (std::any_of(doc_.nodes.cbegin(),doc_.nodes.cend(),[](const Node& n) { return n.type == "code"; }))
        codeTimer_.start(600);
    else codeTimer_.stop();
    readSamples();
    signals_.sync(doc_);
    keys_->watchGraphPad(signals_.usesGamepad());
    if (signals_.usesGamepad()) signals_.setGamepad(keys_->currentPad());
    signals_.readPositions(scene_->graph());
    syncPlots();
    if (!scene_->editing() && (signals_.active() || run_)) {
        const bool start = !run_;
        if (start) run_ = std::make_shared<Playback>();
        {
            std::lock_guard<std::mutex> lock(run_->mutex);
            if (!reloadId || start || !run_->graph.reloadCode(reloadId, doc_.nodes.value(reloadId).code))
                run_->graph.sync(doc_, true);
            if (signals_.usesGamepad()) run_->graph.setGamepad(keys_->currentPad());
            signals_.copySamples(run_->graph,shown3D_);
        }
        if (start) ctrl_->setGraphStep([run = run_](ke::Simulation& simulation) {
            if (auto* world = simulation.robot()) {
                std::lock_guard<std::mutex> lock(run->mutex);
                run->graph.step(*world, *simulation.physics());
            }
        }, [run = run_](ke::Simulation& simulation, ke::Frame& frame) {
            if (auto* world = simulation.robot()) {
                std::lock_guard<std::mutex> lock(run->mutex);
                run->graph.displayScans(*world, frame);
            }
        });
    } else if (run_) {
        ctrl_->setGraphStep({});
        run_.reset();
    }
    refreshNetwork();
    syncSpatial(isVisible());
    viewport()->update();
}

void Canvas::updateTimer() {
    if ((!isVisible() && scopes_.empty() && shown3D_.isEmpty() && !(network_ && network_->isVisible()) &&
         !(!run_ && outputs_ && outputs_->isVisible()))
        || !signals_.active() || (!run_ && bound())) timer_.stop();
    else if (!timer_.isActive()) {
        clock_.start();
        timer_.start(30);
    }
}

void Canvas::resizeEvent(QResizeEvent* event) {
    QGraphicsView::resizeEvent(event);
    // The inspector and the dock can finish laying out after the first frame.
    if (fitOnResize_ && !doc_.nodes.isEmpty()) frame();
}

void Canvas::showEvent(QShowEvent* event) {
    QGraphicsView::showEvent(event);
    if (!stereo_ && (stereo_ = main_->findChild<StereoPanel*>())) {
        connect(stereo_, &StereoPanel::graphDepthChanged, this, [this] {
            if (isVisible()) viewport()->update();
        });
    }
    syncFocus();
    if (frameOnShow_ && !doc_.nodes.isEmpty()) frame();
    frameOnShow_ = false;
    showObjects(doc_.nodes.value(selected_));
    updateTimer();
}

void Canvas::hideEvent(QHideEvent* event) {
    if (stereo_) stereo_->setGraphCameras({});
    scene_->setGraphFocus(0);
    resetGesture();
    QGraphicsView::hideEvent(event);
    syncSpatial(false);
}

void Canvas::resetGesture() {
    if (mountDrop_) hint_->setText(priorHint_);
    mountDrop_ = 0;
    mountAllowed_ = false;
    moving_ = panning_ = boxing_ = false;
    movingIds_.clear();
    dragging_ = hover_ = {};
    compatible_.clear();
    viewport()->unsetCursor();
}

void Canvas::parameterFields(const Node& n) {
    const auto& g = n.generator;
    auto field = [this](const QString& label, const QString& key, QWidget* control) {
        const int row = table_->rowCount();
        table_->insertRow(row);
        auto* item = new QTableWidgetItem(label);
        item->setFlags(Qt::ItemIsEnabled);
        table_->setItem(row, 0, item);
        control->setAccessibleName(label);
        control->setObjectName("graphGen_" + key);
        table_->setCellWidget(row, 1, control);
    };
    auto choice = [&](const QString& label, const QString& key, const QStringList& options, const QString& value) {
        auto* combo = new QComboBox;
        for (const auto& option : options)
            combo->addItem(key == "wave" ? waveTitle(option) : key == "axis" ? option.toUpper() :
                           option == "angularSpeed" ? fieldTitle(option) + " · rad/s" : option, option);
        combo->setCurrentIndex(combo->findData(value));
        field(label, key, combo);
        connect(combo, &QComboBox::activated, this, [this, id=n.id, key, combo](int i) {
            command({{"action","generator"},{"id",id},{key,combo->itemData(i).toString()}});
        });
    };
    auto number = [&](const QString& label, const QString& key, double value, const QString& suffix) {
        auto* spin = new QDoubleSpinBox;
        spin->setRange(key == "frequency_hz" || key == "delay_s" || key == "limit" ? 0 : -1e6,
                       key == "limit" ? ke::WorldLimits::speed : 1e6);
        const bool opIsMetres = key == "pivot_height_m" || key == "tolerance_m";
        spin->setDecimals(4);
        if (opIsMetres) spin->setMinimum(0);
        if (key == "smoothing") spin->setRange(.0001, 1);
        spin->setSingleStep(opIsMetres ? .005 : key == "phase_deg" ? 15 : key == "smoothing" ? .01 : .1);
        spin->setKeyboardTracking(false);
        if (!suffix.isEmpty()) spin->setSuffix(" " + suffix);
        spin->setValue(value);
        field(label, key, spin);
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, id=n.id, key, op=n.type](double v) {
            numberEdit_ = true; // Do not destroy a spin box while its arrow is held.
            command({{"action",op},{"id",id},{key,v}});
            numberEdit_ = false;
        });
    };
    if (n.type == "groundFilter") {
        number(uiText("Kinetica", "Высота IMU"), "pivot_height_m", n.pivotHeight, "m");
        number(uiText("Kinetica", "Допуск пола"), "tolerance_m", n.tolerance, "m");
        return;
    }
    if (n.type == "feedback") {
        const auto& g = n.angularGain;
        number("K · A", "gain", g.gain, "s⁻¹");
        number("D · A", "derivative", g.derivative, {});
        number("K · B", "gain_b", g.gainB, "s⁻¹");
        number("D · B", "derivative_b", g.derivativeB, {});
        number("α", "smoothing", g.smoothing, {});
        number(uiText("Kinetica", "Предел"), "limit", g.limit, "rad/s");
        return;
    }
    if (n.type == "angularGain") {
        number(uiText("Kinetica", "Усиление"), "gain", n.angularGain.gain, "s⁻¹");
        number(uiText("Kinetica", "Предел"), "limit", n.angularGain.limit, "rad/s");
        return;
    }
    choice(uiText("Kinetica", "Сигнал"), "signal", {"value","orientation","position","accel","gyro","angularSpeed"}, g.signal);
    choice(uiText("Kinetica", "Форма волны"), "wave", {"sine","triangle","square","saw","constant"}, g.wave);
    if (signalType(g.signal).type != "Scalar") choice(uiText("Kinetica", "Ось"), "axis", {"x","y","z"}, g.axis);
    const bool constant = g.wave == "constant";
    number(constant ? uiText("Kinetica", "Значение") : uiText("Kinetica", "Амплитуда"), "amplitude", g.amplitude, signalUnit(g.signal));
    number(uiText("Kinetica", "Задержка старта"), "delay_s", g.delay, "s");
    if (constant) return;
    number(uiText("Kinetica", "Частота"), "frequency_hz", g.frequency, "Hz");
    number(uiText("Kinetica", "Смещение"), "bias", g.bias, signalUnit(g.signal));
    number(uiText("Kinetica", "Фаза"), "phase_deg", g.phase, "°");
}

void Canvas::drawSpatial() {
    if (view_ && !shown3D_.isEmpty())
        view_->setGraphLayers(overlay_.build(doc_,signals_,shown3D_,view_->snapshot().get(),&scene_->graph()));
}

void Canvas::syncSpatial(bool preview) {
    if (!preview || muted_ != selected_) muted_ = 0;
    shown3D_.clear();
    std::set<uint32_t> rawLidars;
    for (const auto& n : std::as_const(doc_.nodes)) {
        if (n.pinned || (preview && selected_ == n.id && !muted_ && n.spatial())) shown3D_.insert(n.id);
        if (n.type == "lidar" && n.object && n.rayMode == "raw") rawLidars.insert(n.object);
    }
    if (view_) view_->setRawLidars(std::move(rawLidars));
    if (shown3D_.isEmpty()) {
        if (view_) view_->setGraphLayers({});
    } else {
        readSamples();
        drawSpatial();
    }
    updateTimer();
}

void Canvas::syncFocus() {
    syncSpatial(isVisible());
    const auto& scene = scene_->graph();
    focus_ = doc_.focus(scene, selected_);
    scene_->setGraphFocus(isVisible() ? focus_.body : 0);
    QStringList parts;
    if (const auto* body = ke::findEntity(scene, focus_.body)) parts << QString::fromStdString(body->name);
    if (const auto* joint = ke::findJoint(scene, focus_.joint)) parts << QString::fromStdString(joint->name);
    const auto n = doc_.nodes.value(selected_);
    if (n.isSensor()) {
        if (const auto* sensor = ke::findObject(scene, n.object)) parts << QString::fromStdString(sensor->name);
    }
    const auto path = parts.join("  ›  ");
    mount_->setToolTip(path);
    mount_->setText(path);
}

void Canvas::sync() {
    if (!doc_.nodes.contains(selected_)) selected_ = 0;
    updateProjection();
    if (!selection_.contains(selected_)) selection_.clear();
    if (selected_) selection_.insert(selected_);
    selection_.removeIf([this](int id){return !doc_.nodes.contains(id);});
    const bool oneGroup = selection_.size() == 1 && doc_.nodes.value(selected_).type == "group";
    group_->setEnabled(selection_.size() > 1 || oneGroup);
    group_->setText(oneGroup ? uiText("Kinetica","Разгруппировать") : uiText("Kinetica","Группа"));
    syncFocus();
    remove_->setEnabled(selected_);
    focusNode_->setEnabled(selected_);
    undo_->setEnabled(!undoStack_.empty());
    redo_->setEnabled(!redoStack_.empty());
    const Node n = doc_.nodes.value(selected_);
    syncSource();
    GraphScriptRows::Entries entries;
    for (const auto& node : std::as_const(doc_.nodes))
        if (node.type == "code") entries.insert(node.id,{node.name,node.code.path});
    scripts_->setEntries(entries);
    if (outputs_) outputs_->setGraph(doc_);
    for (auto* b : fields_) {
        b->setVisible(n.type == "node" || b == fields_.last());
        b->setEnabled(selected_);
    }
    allPorts_->setVisible(n.configurablePorts());
    allPorts_->setEnabled(std::any_of(n.hidden.cbegin(), n.hidden.cend(),
        [&](const QString& slot) { return !n.missing.contains(slot); }));
    type_->setEnabled(selected_ && n.type != "group");
    type_->setCurrentIndex(selected_ ? type_->findData(n.type) : -1);
    showObjects(n);
    const bool code = n.type == "code";
    openCode_->setVisible(code);
    networkButton_->setVisible(code && !n.code.layers.isEmpty());
    reloadCode_->setVisible(code);
    enableCode_->setVisible(code);
    if (code) {
        const auto editor = codeEditorShortcut();
        openCode_->setIcon(editor.icon);
        openCode_->setText(n.code.file + "  ↗");
        openCode_->setToolTip(editor.label + " · " + n.code.path);
        enableCode_->setChecked(n.code.enabled);
        enableCode_->setEnabled(n.code.error.isEmpty());
    }
    title_->setEnabled(selected_);
    hint_->setTextFormat(Qt::PlainText);
    hint_->setStyleSheet({});
    hint_->setText(n.type == "group" ? group_->toolTip() :
                   n.type == "sensorFusion" ? uiText("Kinetica","Положение GNSS, ускорение и поворот от одной IMU на том же теле. Начните без движения, оси корпуса совпадают с мировыми.") :
                   code ? (!n.code.error.isEmpty() ? n.code.error :
                   uiText("Kinetica", "Двойной щелчок открывает файл. Аргументы compute задают входы. Для нескольких выходов верните NamedTuple."))
                   : compact_->isChecked() ? uiText("Kinetica", "Свободные порты скрыты. Снимите фильтр, чтобы провести новый провод.")
                   : n.type == "groundFilter" ? uiText("Kinetica", "Скан и поворот корпуса от одного робота. IMU на оси колёс. Высота и допуск задаются в метрах.")
                   : n.type == "stereo" ? uiText("Kinetica", "Подключите выход camera ко входу StereoCamera узла Python. Кадры видны на панели «Стерео».")
                   : n.type == "lidar" ? uiText("Kinetica", "Скан без фильтрации. Осциллограф показывает ближайшее отражение.")
                   : n.type == "counter" ? uiText("Kinetica", "Считает оба фронта A и B со знаком. Индекс Z не сбрасывает счёт.")
                   : n.object && n.type == "encoder" ? uiText("Kinetica", "Соедините A/B/Z со счётчиком. Отсчёты и угол — вычисленные выходы для совместимости.")
                   : n.object && n.type == "imu" ? uiText("Kinetica", "orientation — поворот датчика. Корпус — поворот тела, Y вверх. Для калибровки держите корпус ровно 1,25 с.")
                   : n.type == "joint" ? uiText("Kinetica", "Вход задаёт скорость в рад/с. Привод ограничен моментом из настроек шарнира.")
                   : n.type == "tiltX" ? uiText("Kinetica", "Наклон вокруг оси X датчика. При установке направьте X вдоль оси колёс, Z вверх.")
                   : n.type == "meanAngle" ? uiText("Kinetica", "Среднее двух углов в радианах. Для колёс используйте непрерывные углы энкодеров.")
                   : n.type == "feedback" ? uiText("Kinetica", "A и B — углы от начала наблюдения. K умножает угол, D — скорость его изменения. Чем меньше α, тем сильнее сглаживание.")
                   : n.type == "headingError" ? uiText("Kinetica", "Текущий и целевой повороты в системе IMU (Z вверх). Выход — кратчайший угол до цели в радианах.")
                   : n.type == "angularGain" ? uiText("Kinetica", "Скорость равна углу, умноженному на усиление. Отрицательный коэффициент меняет направление. Без сигнала скорость равна нулю.")
                   : n.type == "gamepad" ? uiText("Kinetica", "Стики от −1 до +1, вверх и вправо положительные. Курки от 0 до 1. При отключении все выходы равны нулю.")
                   : n.type == "generator" ? uiText("Kinetica", "Подайте сигнал на осциллограф или совместимый вход. Каждый генератор задаёт один сигнал.")
                   : n.type == "scope" ? uiText("Kinetica", "Входной сигнал сразу доступен на выходе. Видимость графика (F9) не влияет на сигнал.")
                   : n.fieldRows() ? uiText("Kinetica", "Вход задаёт свойство. Выход читает его. Для соединения потяните от точки к точке или на заголовок узла.")
                   : n.type == "node" ? uiText("Kinetica", "Перетащите объект из «Сцены» на узел. Двойной щелчок по фону — новый узел.")
                   : bound() ? uiText("Kinetica", "Двойной щелчок по проводу — осциллограф. ПКМ — разрыв. Графики — F9.")
                           : uiText("Kinetica", "Двойной щелчок по фону — узел. Тяните за заголовок. Из одного выхода можно вести несколько проводов. ПКМ по проводу — разрыв."));
    const QSignalBlocker block(table_);
    const int scroll = table_->verticalScrollBar()->value();
    table_->setRowCount(0);
    const bool properties = n.fieldRows();
    auto* header = table_->horizontalHeader();
    header->setVisible(properties);
    header->setSectionResizeMode(1, properties ? QHeaderView::Fixed : QHeaderView::Stretch);
    if (properties) {
        table_->setHorizontalHeaderLabels({uiText("Kinetica","Свойство"), uiText("Kinetica","Вход"), uiText("Kinetica","Выход")});
        table_->setColumnWidth(1, 56);
    }
    table_->setColumnWidth(2, properties ? 62 : 25);
    title_->setText(n.name);
    auto row = [&](const QString& op, int index, const QString& key, const QString& value) {
        const int r = table_->rowCount();
        table_->insertRow(r);
        auto* first = new QTableWidgetItem(key);
        first->setData(Qt::UserRole, op);
        first->setData(Qt::UserRole + 1, index);
        first->setData(Qt::UserRole + 2, key);
        table_->setItem(r, 0, first);
        auto* second = new QTableWidgetItem(value);
        if (op != "property") {
            second->setFlags(Qt::ItemIsEnabled);
            second->setForeground(op == "input" ? blue : mint);
        }
        table_->setItem(r, 1, second);
        if (op != "property" && n.type != "node") {
            first->setFlags(Qt::ItemIsEnabled);
            const bool output = op == "output";
            first->setText((output ? "→ " : "← ") + key);
            if (!output && (n.type == "feedback" || n.type == "meanAngle"))
                first->setText(index ? "← B" : "← A");
            second->setText(n.type == "scope" ? (output ? uiText("Kinetica", "Выход") : uiText("Kinetica", "Вход")) : key == "position" ? "Vector3 · m" :
                            key == "orientation" ? "Quaternion" : key == "accel" ? "Vector3 · m/s²" : "Vector3 · rad/s");
            if (n.computes() || n.type == "lidar" || n.type == "stereo" || key == "bodyOrientation") {
                const auto t = signalType(n.channel(output,index));
                second->setText(t.unit.isEmpty() ? t.type : t.type + " · " + t.unit);
            }
            if (n.takesObject()) {
                const bool used = doc_.connected(n.id, output, index);
                auto* check = new QCheckBox;
                check->setObjectName("graphPort_" + Node::portKey(output, index));
                check->setAccessibleName(value + " " + key);
                check->setChecked(n.shows(output, index));
                if (key == "bodyOrientation" && !n.object) check->setEnabled(false);
                check->setToolTip(used ? uiText("Kinetica", "Снятие галочки удалит провода этого порта. «Отменить» восстановит их.") : value + " " + key);
                table_->setCellWidget(r, 2, check);
                connect(check, &QCheckBox::clicked, this, [this, output, index](bool visible) {
                    command({{"action","port"}, {"id",selected_}, {"side",output ? "out" : "in"},
                             {"index",index}, {"visible",visible}});
                });
            }
            return;
        }
        auto* remove = new QTableWidgetItem("×");
        remove->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
        remove->setTextAlignment(Qt::AlignCenter);
        table_->setItem(r, 2, remove);
    };
    if (properties) {
        QStringList keys = n.inputs + n.outputs;
        keys.removeDuplicates();
        for (const auto& key : keys) {
            const auto channel = signalType(key);
            const int in = n.inputs.indexOf(key), out = n.outputs.indexOf(key);
            if ((in < 0 || (!n.available(false,in) && !doc_.connected(n.id,false,in))) &&
                (out < 0 || (!n.available(true,out) && !doc_.connected(n.id,true,out)))) continue;
            const int r = table_->rowCount();
            table_->insertRow(r);
            auto* label = new QTableWidgetItem(fieldTitle(key));
            label->setFlags(Qt::ItemIsEnabled);
            const QString description = key + " · " + channel.type + " " + channel.unit;
            label->setToolTip(description);
            table_->setItem(r, 0, label);
            for (bool output : {false, true}) {
                const int index = output ? out : in;
                if (index < 0) continue;
                const bool available = n.available(output, index);
                const bool used = doc_.connected(n.id, output, index);
                if (!available && !used) continue;
                auto* check = new QCheckBox;
                check->setObjectName("graphPort_" + Node::portKey(output, index));
                check->setAccessibleName(fieldTitle(key) + " " + (output ? uiText("Kinetica", "Выход") : uiText("Kinetica", "Вход")));
                check->setChecked(n.shows(output, index));
                check->setEnabled(available || used);
                check->setToolTip(!available ? uiText("Kinetica", "Свойство недоступно у объекта.") :
                                  used ? uiText("Kinetica", "Снятие галочки удалит провода этого порта. «Отменить» восстановит их.") : description);
                auto* cell = new QWidget;
                auto* layout = new QHBoxLayout(cell);
                layout->setContentsMargins(0,0,0,0);
                layout->addWidget(check, 0, Qt::AlignCenter);
                table_->setCellWidget(r, output ? 2 : 1, cell);
                connect(check, &QCheckBox::clicked, this, [this, output, key](bool on) {
                    command({{"action","port"},{"id",selected_},{"side",output ? "out" : "in"},{"name",key},{"visible",on}});
                });
            }
        }
    } else {
        for (int i = 0; i < n.inputs.size(); ++i) row("input", i, n.inputs[i], uiText("Kinetica", "Вход"));
        if (n.type == "generator" || n.type == "angularGain" || n.type == "feedback" || n.type == "groundFilter") parameterFields(n);
        if (n.type != "generator") for (int i = 0; i < n.outputs.size(); ++i) row("output", i, n.outputs[i], uiText("Kinetica", "Выход"));
    }
    for (auto it = n.properties.begin(); it != n.properties.end(); ++it) row("property", 0, it.key(), it.value());
    if (properties && lastFields_ == selected_) table_->verticalScrollBar()->setValue(scroll);
    lastFields_ = selected_;
    viewport()->update();
}

void Canvas::changeField(int row, bool remove) {
    auto* cell = table_->item(row, 0);
    if (!cell || !selected_ || !table_->item(row, 2)) return;
    const auto op = cell->data(Qt::UserRole).toString();
    const auto old = cell->data(Qt::UserRole + 2).toString();
    QJsonObject a{{"action", op}, {"id", selected_}, {"name", remove ? old : cell->text()}, {"remove", remove}};
    if (op == "property") {
        a.insert("previous", old);
        a.insert("value", table_->item(row, 1)->text());
    } else a.insert("index", cell->data(Qt::UserRole + 1).toInt());
    // An editor is still closing inside cellChanged. Rebuild its table after it has returned.
    QTimer::singleShot(0, this, [this, a] { command(a); });
}

void Canvas::addField(const QString& op, const QString& label) {
    if (!selected_) return;
    const Node n = doc_.nodes.value(selected_);
    const auto used = op == "input" ? n.inputs : op == "output" ? n.outputs : n.properties.keys();
    QString name = label;
    for (int i = 2; used.contains(name); ++i) name = label + " " + QString::number(i);
    command({{"action",op},{"id",selected_},{"name",name}});
    for (int i = 0; i < table_->rowCount(); ++i) {
        auto* cell = table_->item(i, 0);
        if (cell->text() != name || cell->data(Qt::UserRole) != op) continue;
        table_->setCurrentCell(i, 0);
        table_->editItem(cell);
        break;
    }
}

} // namespace graphui

void bindNetworkPanel(QMainWindow* window, graphui::NetworkView* panel) {
    if (auto* canvas = dynamic_cast<graphui::Canvas*>(window->findChild<QGraphicsView*>("graphCanvas")))
        canvas->bindNetwork(panel);
}

QToolButton* addNodeGraph(QMainWindow* window, QToolBar* bar, EditorOps* ops, SceneBuilder* scene, SimController* ctrl, PlotPanel* plots, ControllerKeys* keys, Viewport* view) {
    auto* dock = new QDockWidget(uiText("Kinetica", "Редактор узлов"), window);
    dock->setObjectName("actionGraphDock");
    dock->setWindowIcon(svgIcon("tools/graph", 24));
    auto* contents = new QWidget;
    auto* layout = new QVBoxLayout(contents);
    layout->setContentsMargins(6,4,6,3);
    layout->setSpacing(4);
    auto* canvas = new graphui::Canvas(window, ops, layout, scene, ctrl, plots, keys, view);
    dock->setWidget(contents);
    window->addDockWidget(Qt::BottomDockWidgetArea, dock);
    if (auto* plots = window->findChild<QDockWidget*>("resultsDock")) window->tabifyDockWidget(plots, dock);
    dock->hide();
    auto* action = new QAction(svgIcon("tools/graph", 48), dock->windowTitle(), window);
    action->setObjectName("actionGraph");
    action->setShortcut(QKeySequence("Ctrl+Alt+G"));
    if (auto* menu = window->menuBar()->findChild<QMenu*>("viewMenu")) menu->addAction(action);
    else window->addAction(action);
    QObject::connect(action, &QAction::triggered, dock, [=] {
        dock->show();
        dock->raise();
        if (!dock->isFloating()) window->resizeDocks({dock}, {406}, Qt::Vertical);
        canvas->setFocus();
        QTimer::singleShot(0, canvas, [canvas] { canvas->frame(); });
    });
    auto* button = new QToolButton;
    button->setObjectName("actionGraphButton");
    button->setDefaultAction(action);
    button->setText(uiText("Kinetica", "Граф"));
    button->setToolTip(uiText("Kinetica", "Редактор узлов (Ctrl+Alt+G)"));
    button->setIconSize(bar->iconSize());
    button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    bar->addWidget(button);
    return button;
}
