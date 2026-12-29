#pragma once
// The scene builder ("Конструктор"): a scene made without code, in two modes: edit and play.
//   ПРАВКА (edit, the default) - a plain 3D editor. The big buttons create GEOMETRY ONLY: a shape
//     with no role that stands where it was put; nothing moves, nothing falls, nothing is simulated.
//     Objects are selected with the mouse (again on the same spot: the one behind), moved, turned
//     and scaled with the gizmo or the keyboard, and given components - a rigid body, a collider,
//     joints, drives, sensors. In edit mode a component only marks the object.
//   ▶ ПУСК (play) - the robot's world is built from the graph once and runs; ⏸ pauses it; ■ СТОП
//     throws it away and shows the scene exactly as it was before Play (the arm back in its pose,
//     the cube back in place). Edits made while playing are not kept after Stop.
//
// The scene has three layers: SOURCES (geometry: never destroyed by physics), OBJECTS (a source with
// a pose and roles - what the gizmo and the inspector edit) and META-OBJECTS (the bodies and joints
// of the physics engine a role makes when the scene plays, ke::RobotWorld). While the scene plays the
// inspector stays live where the running world can take an edit in place: every edit goes through
// applyEditDuringPlay(), which compares the graph with what the simulation was last given - a joint's
// drive (a servo's target, an IK goal dragged) goes to the running joints at once, the lights to the
// picture; anything else the world is built of (a body, a collider, the world itself) needs the
// scene built again: then the builder stops with the edit kept and says why. On pause the gizmo works
// on the object where it is now.
//
// The builder owns an ke::SceneGraph (saved as *.kscene) and shows two tabs, a hierarchy
// and an inspector: "Сцена" (what is there, the eye and the lock of each thing, and the world) and
// "Объект" shows the common object fields, then shape and appearance, then a card for each attached
// component. Collider adds contacts and rigid body adds dynamics. The collider is drawn over the
// geometry: always for the selected object, for all with "Коллайдеры".
//
// Many objects at once: the selection may hold several objects, and a thing in
// the scene is an ke::SceneObject - a shape (Entity), a group (Ctrl+G: its members move with it) or
// an array (one object standing for a row, a grid or a circle of copies of a template shape). An
// instance shares the geometry and components of its master: editing one edits all. Shift held
// when a gizmo drag starts clones the selection (SceneBuilderClone.cpp); the inspector edits every
// selected object at once, a number that differs between them showing "—" (SceneBuilderMulti.cpp).
//
// Lights and cameras (SceneBuilderLights.cpp) are objects too, with no geometry and no physics: the
// toolbar's "Свет ▾" (Солнце, Лампа, Прожектор) and "Камера" make them, the viewport draws them as
// wireframes (SceneMarkers.h) that the mouse picks and the gizmo moves and turns (a scale does
// nothing to them), the "Свет" and "Камера" cards edit them, and "Смотреть через камеру" makes the
// view that camera: moving the view then moves the camera.
#include "ColliderGuides.h"
#include "EditView.h"
#include "Gizmo.h"
#include "Icons.h"
#include "SceneMarkers.h"
#include "scene/Document.h"
#include "scene/Kinematics.h"
#include "scene/LiveEdit.h"
#include "SimController.h"
#include "scene/SceneGraph.h"

#include <QElapsedTimer>

#include <optional>
#include <QJsonArray>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QRectF>

#include <algorithm>
#include <functional>
#include <map>
#include <unordered_map>
#include <memory>
#include <string>
#include <vector>

class ComponentCard;
class EditorOps;
class GroupPanel;
class InlineBanner;
class ObjectInspector;
class QAction;
class IkSolverView;
class QCheckBox;
class TexturePanel;
class QComboBox;
class QDoubleSpinBox;
class QFormLayout;
class QFrame;
class QLabel;
class QTableWidget;
class QMenu;
class QPushButton;
class QSlider;
class QTimer;
class QToolButton;
class QTreeWidget;
class QTreeWidgetItem;
class QVBoxLayout;
class QWidget;
class Vec3Row;

// The collider kind's place among the inspector's tiles (SceneBuilderPanels.cpp: from the plainest to the truest).
int colliderTile(ke::ColliderKind k);

class SceneBuilder : public QObject {
    Q_OBJECT
public:
    using Mode = ke::PlayMode;
    // What a Shift + gizmo drag makes (the "Клонировать" popover): independent copies, instances of
    // the originals (one geometry, one set of components), or one array per original.
    enum class CloneKind { Copy, Instance, Array };

    explicit SceneBuilder(SimController* ctrl, QObject* parent = nullptr);

    QWidget* sceneListPanel() const { return listPanel_; }
    QWidget* inspectorPanel() const { return inspectorPanel_; }
    QWidget* worldPanel() const;
    const std::vector<QAction*>& createActions() const { return createActions_; } // Куб, Сфера ...
    QAction* undoAction() const { return undoAct_; }
    QAction* redoAction() const { return redoAct_; }

    // The window's actions as code (SceneBuilderCode.cpp), as the call a button
    // ran: an action as the one call of the object model that does it (scene.add("box"), a gizmo drag as
    // .move(...)), a click's selection and the tool shelf as editor.select(...) / editor.gizmo.tool, an
    // edit of a field a moment after it as the core edits it was (ke::diffEdits) - executable, replayed
    // they make the same scene - and play, stop, undo as the operations they are. The reporter
    // (MainWindow: EditorOps::report) puts them in the journal and the API console. An edit the API made
    // is already its own line: between apiCallStarted and apiCallFinished nothing is reported twice.
    void setCodeReporter(std::function<void(const QString& op, const QJsonObject& args)> report) { reportCode_ = std::move(report); }
    void apiCallStarted();
    void apiCallFinished();

    void newScene();                         // a floor and nothing else, in edit mode
    void assignImage(uint32_t id, const QString& file);
    bool openFile(const QString& path, QString& error);
    bool saveFile(const QString& path, QString& error); // sceneSaved: its scripts go beside it
    QString fileName() const { return fileName_; } // the open scene's file, its name alone (its folder: graph().baseDirectory); "" - a new one
    // The scene as a snapshot of the journal (EditorJournal.cpp): the scene file, its folder, the next id the builder gives out - all a replay needs to give the same ids; and back, as one
    // undo step (a restore can be undone).
    QString snapshotText() const;
    uint32_t nextIdToGive() const { return doc_.nextIdToGive(); }
    bool restoreSnapshot(const QString& text, const QString& baseDirectory, uint32_t nextId, QString& error);
    QJsonObject restartSnapshot();
    bool restoreRestartSnapshot(const QJsonObject& snapshot, QString& error);
    const ke::SceneGraph& graph() const { return graph_; }

    // Play / pause / stop / one step.
    Mode mode() const { return doc_.mode; }
    bool editing() const { return doc_.mode == Mode::Edit; }
    void watchHands(bool on) { handWatched_ = on; } // handPlaced is worked out only while someone asks for it
    ke::LiveEdit::Reload lastReload() const { return lastReload_; }
    bool gizmoAllowed() const { return doc_.mode != Mode::Playing; } // edit mode, or paused
    // IK goals alone are selected: handles - the simulation never moves them, so their
    // gizmo works while the scene plays too, and the arm follows by its motors (followGoals).
    bool goalSelected() const;
    bool gizmoOnSelection() const { return gizmoAllowed() || goalSelected(); }
    int bodyOfEntity(uint32_t id) const;   // the first drawn body of an object (-1: none)
    uint32_t entityOfBody(int body) const; // the drawn id of a body: an entity, an array's copy... (0: none)
    // Play mode: the simulation's newest picture (the live pose of the selected object on pause).
    void onSimulationSnapshot(const ke::Frame& s);
    void playRangeEnded(); // a take's run reached its end (playEnd): paused there, the take closed (EditorOps::closeTake)
    void setOperators(EditorOps* ops) { operators_ = ops; }

    // Where a take ends: the play range's end (world duration) or, none set, the limit of a take (EditorOps). Only a take's
    // run stops by itself: without one the world goes on past it - physics is not the animation (the sequence holds its
    // last keys there, or loops: scene/Animation.h).
    double playEnd() const { return graph_.world.duration > 0 ? double(graph_.world.duration) : takeEnd_; }
    void setTakeEnd(double seconds);
    void setTaking(bool on); // a take runs (EditorOps::setRecording): its end stops the run
    double runEnd() const { return taking_ ? playEnd() : 0.0; } // where the run stops itself (0: never)
    void say(const QString& text) { emit statusMessage(text); } // the status line, for the operations of the window
    void play();
    void pause();
    void stop();
    void step();
    // K in play or on pause (SceneBuilderKeep.cpp): the live poses
    // of the selected objects (all, if none is selected) stay after Stop; one undo step after Stop.
    void keepSimulationPoses();

    // Edit mode, from the viewport: what the mouse ray passes through, clicks, hover, the gizmo.
    // A hit's id is what a click there selects (clickTarget): the topmost group of the thing first;
    // with that group selected, the next level down, and so on to the thing itself.
    std::vector<PickHit> pickAll(const Ray& ray);
    bool objectPoseNow(uint32_t id, ke::Vector3& position, ke::Quaternion& rotation) const; // where it is now: for what the view draws on an object (view_draw's fill)
    uint32_t clickTarget(uint32_t drawnId) const;
    bool drawnSelected(uint32_t drawnId) const; // the thing, or a group or array it belongs to, is selected
    void onEntityClicked(uint32_t id);
    void onEntityHovered(uint32_t id);
    void setGraphFocus(uint32_t id); // temporary outline only; keeps selection and gizmo intact
    void onGizmoStarted();
    void onGizmoMoved(const GizmoPose& pose);
    // A controller of the scene by id (SceneBuilderControllers.cpp; null: none).
    const ke::ControllerObject* controllerById(uint32_t id) const;
    void onGizmoFinished();
    void onGizmoCancelled();
    // The collider mode (SceneBuilderColliders.cpp): the gizmo and the points
    // in the view hold the selected shape's collider, not the shape - its place, turn and size by its kind's own numbers,
    // each drag one undo step and one scene_collider line. Off: Esc, another selection, Пуск. A hull follows the geometry:
    // no mode, a word why.
    void setColliderEdit(bool on);
    bool colliderEditing() const { return colliderEdit_ != 0; }
    void onShapeHandle(int index, ke::Vector3 point, int phase); // a point dragged: 0 pressed, 1 moved, 2 released, 3 Esc
    // The plugins' components (SceneBuilderComponents.cpp): the types a running plugin declares ({name, label, help,
    // fields: {name: schema with handle?}, order}) - set again when it registers, emptied when it goes.
    void setPluginComponents(const QString& plugin, const QJsonArray& types);
    QJsonObject componentType(const std::string& type) const; // {} : no running plugin declares it
    // Why a plugin's components have no card yet, said in their place: «собирается…», «упал: …» (empty: nothing to say).
    void setPluginNote(const QString& plugin, const QString& words);
    // The components' object fields that must be said (a ref with no default) and are not: «Полёт к точке» на «Рама»:
    // «Куб назначения» - what Play warns of, sim_play's unset.
    QStringList unsetComponentFields() const;
    void refreshCodeEditorShortcuts(); // update the editor icons in the scene tree
    void setComponent(uint32_t id, const QString& type, const QJsonObject& values); // one component_set from the window
    void removeComponent(uint32_t id, const QString& type);
    // A line of the window said for what lives outside the builder (the tool shelf: the gizmo's tool).
    void sayAction(const QString& op, const QString& py, QJsonObject args = {}) { codeAction(op, py, std::move(args)); }
    void onCloneDragStarted(); // Shift was held when the drag began: the drag moves copies (SceneBuilderClone.cpp)
    void selectBody(int body); // play mode: a click on a simulated body selects its object

    // What the context menu does to the selected object.
    void removeSelected();
    void duplicateSelected();
    void toggleRole(RoleIcon role);
    void toggleVisible(uint32_t id);
    void toggleLocked(uint32_t id);
    void startRename(uint32_t id);             // its row's name edited in place (F2, the row's menu): Enter names it, Esc leaves it
    bool rename(uint32_t id, const QString& name); // one undo step; an empty or the same name changes nothing
    bool hangUnder(const std::vector<uint32_t>& ids, uint32_t parent); // scene_set_parent of the topmost: a drop in the list
    void frameSelected(); // the camera shows the selected objects (F); nothing selected: all
    void frameAll() { frameObjects(); } // Home
    // The collider wireframes of all objects (the toolbar's "Коллайдеры"); the selected one always.
    void setShowAllColliders(bool on);
    void setCaptureColliders(bool on, const ke::Frame* frame);
    // The first-minute hint and the like: one sentence and a button that fixes the cause.
    void showBanner(const QString& text, const QString& buttonText = {}, std::function<void()> fix = {});

    // The selection: one object is active (the inspector and the gizmo show it); Shift / Ctrl + click
    // and the selection box add more. Delete, duplicate, hide and the gizmo act on all of them
    // (SceneBuilderSelection.cpp).
    const std::vector<uint32_t>& selection() const { return selection_; }
    void refreshWorldPanel() { fillWorld(); } // the API changed the world's lines: the panel shows them (it read the scene only at a load)
    bool isSelected(uint32_t id) const;
    void toggleSelected(uint32_t id); // Shift / Ctrl + click
    void selectAll();                 // Ctrl+A: every visible, unlocked object
    void selectInRect(const QRectF& rect, const GizmoView& view, bool add, bool remove); // the box
    void hideSelected();              // H
    void unhideAll();                 // Alt+H
    void selectSimilar();             // "Выбрать все такие же": same shape and components, or the same master
    void selectWithRole(RoleIcon role); // "Выбрать все с компонентом"
    void invertSelection();           // "Инвертировать выбор"

    // Many objects at once (SceneBuilderObjects.cpp). Each is one undo step.
    void groupSelected();             // Ctrl+G: a group at the centre of the selection, poses kept in the world
    void ungroupSelected();           // Ctrl+Shift+G
    void setGlued(uint32_t groupId, bool glued); // "Склеить в одно тело": the members become one rigid body
    void makeArrayOfSelected();       // "Сделать массивом…": each selected shape becomes the template of a row of 5
    void explodeArray(uint32_t id);   // "Разобрать на объекты": every copy an object of its own
    void unlinkInstance(uint32_t id); // "Отвязать": the instance gets its own geometry and components
    const ke::SceneObject* object(uint32_t id) const { return ke::findObject(graph_, id); }
    QString objectTitle(uint32_t id) const; // "Куб 1", "Группа 1", "Массив: 5 × Куб 1"
    uint32_t masterOf(uint32_t entityId) const; // the entity whose geometry an instance shows (itself if none)

    // Shift + gizmo = clone (SceneBuilderClone.cpp). After the drag the copy stands where it was
    // dragged; the popover asks how many and of what kind, and then the originals stay where they
    // were and the copies repeat the same step: moved d -> d, 2d, 3d...; turned a -> a, 2a... about
    // the gizmo's centre; scaled s -> s, s², s³... The whole clone is one undo step.
    bool clonePending() const { return clonePending_; }
    bool cloneAllows(CloneKind kind) const; // an array or an instance cannot repeat a scale
    void finishClone(int copies, CloneKind kind);
    void cancelClone();

    // Lights and cameras (SceneBuilderLights.cpp). A new light or camera is one undo step.
    const std::vector<QAction*>& lightActions() const { return lightActions_; } // Солнце, Лампа, Прожектор
    QAction* cameraAction() const { return cameraAct_; }
    // «Приём ▾» of the top bar: the six kinds (ke::SensorKind order), each put on the selected shape or on the joint
    // it hangs on; updateSensorActions greys out what does not fit and says why.
    const std::vector<QAction*>& sensorActions();
    void updateSensorActions();
    // Where a sensor of this kind would go on the selected shape, before the click (what addSensor will do): its point and the
    // way it looks, in the world; false - nowhere (nothing selected, no joint for a joint's sensor).
    bool sensorPreview(ke::SensorKind kind, ke::Vector3& at, ke::Vector3& look);
    void fillAddMenu(QMenu* menu); // the components the selection does not have yet: «+ Добавить компонент», menu «Сцена»
    void showPlaceRows(uint32_t id); // «Где» and «Поворот» hidden where the place is another's (a sensor on a joint)
    // In the air over a free spot, named after its shape ("Куб 2"); `adjust` changes it before it joins.
    void addEntity(ke::ShapeKind shape, const std::function<void(ke::Entity&)>& adjust = {});
    void setRoleOfSelected(RoleIcon role, bool on); // set one component on the selected shapes
    // Inverse kinematics in the window (SceneBuilderSelection.cpp): «Цель IK» makes a goal cube at the selected
    // link (ke::addGoal); dragging a goal drives its arm (ke::reachGoal).
    void addGoalToSelected();
    void refreshIkView(); // an IK goal selected: its solver's last solve under its card, its gripper's button
    void toggleGrip();    // the selected goal's gripper closed or opened: assembly_grip
    void dragGoal(uint32_t id, ke::Vector3 position, ke::Quaternion turn, bool end); // the mouse drags a goal in play: assembly_goal_pose
    void refreshPaths();  // the goals' paths to the view
    void takeGoalFromPath(uint32_t id);
    // An operation moved goals (scene_move, scene_turn: the core solved them): the solve done again on the scene
    // before it, the goal at its new pose - the same bits, its rounds for the card.
    void noteGoalSolves(const ke::SceneGraph& before);
    IkSolverView* ikView_ = nullptr;
    QPushButton* grip_ = nullptr; // «Схват: сжать / разжать» under an IK goal whose hand has fingers
    // The selected goal's path in its card (SceneBuilderSelection.cpp): «Точки кликом» makes a click in the view its next
    // point at the goal's height; round again, a spline, facing its way - each an assembly_path call, one undo step.
    void addPathPoint(ke::Vector3 at);
    void setPathClicking(bool on); // the view's tool says whether it still takes the points
    void setGoalPath(std::vector<ke::Vector3> points, bool keepTurns);
    QWidget* pathBox_ = nullptr;
    QPushButton* pathClicks_ = nullptr;
    QCheckBox *pathLoop_ = nullptr, *pathSmooth_ = nullptr, *pathFace_ = nullptr;
    QPushButton* goalButton_ = nullptr; // «Цель IK» on an arm's link; «Рука — к этому предмету» on a thing, an arm in the scene
    uint32_t goalNear(uint32_t object) const; // the IK goal nearest the object (0: none in the scene)
    ke::IkResult lastIk_;      // the last solve a goal's drag made, of goal lastIkGoal_
    uint32_t lastIkGoal_ = 0;
    void followGoals(const std::vector<uint32_t>& moved);
    void addLight(ke::LightKind kind, const ke::Vector3* at = nullptr); // over `at`, else the selection or the scene's centre
    ke::Vector3 spawnTarget();          // the selection's place, else the centre of the shapes
    void addForce(ke::ForceShape shape, ke::ForceMode mode); // «Сила ▾»: at the selection or the scene's centre (SceneBuilderForces.cpp)
    void addCamera(const ke::Vector3* eye = nullptr); // at `eye`, else the editor's eye, looking at the scene's centre
    void setViewEye(std::function<ke::Vector3()> eye) { viewEye_ = std::move(eye); }
    void editLight(uint32_t id, const std::function<void(ke::Light&)>& change);
    void editCamera(uint32_t id, const std::function<void(ke::Camera&)>& change);
    // The view through a camera: it becomes the scene's active camera and the viewport shows what it
    // sees; 0 gives the editor's own view back. Not an undo step (the view is no edit of the scene).
    void lookThrough(uint32_t cameraId);
    void lookThroughActiveCamera(); // the active camera, else the first one (the command line's --camera)
    uint32_t lookingThrough() const { return throughId_; }
    // Looking through a camera the view moved: the camera goes where the view is now.
    void onViewMovedThroughCamera(const ke::Vector3& eye, const ke::Vector3& forward, const ke::Vector3& up);

    // The Sequencer's preview in edit mode (SceneBuilderSequence.cpp): the active sequence's poses at a time drawn while
    // the playhead is dragged or played, no edit yet; ending it puts the graph back - the panel then makes the one edit,
    // sequence_seek, an undo step and a line.
    // One undo step for many edits: a plugin's command, whatever it changes through the API (PluginHost). Nested. Ended
    // not kept (the call failed), the outermost group's edits are taken back: the scene as before it, no step left.
    // True: something was taken back.
    void beginUndoGroup();
    bool endUndoGroup(bool keep = true);
    void beginSequencePreview();
    void previewSequence(double time);
    void endSequencePreview();         // the graph as it was before the preview, the view with it
    bool previewing() const { return previewFrom_.has_value(); }
    // The selected object's keys as points on its motion path, a smooth key's two Bezier handles beside it (After
    // Effects' position path): published with the view's other points when they changed (the Sequencer asks after each
    // change of the scene).
    void refreshKeyPoints();

    // Scripted edits (the self-test, later a script console): one undo step each.
    bool pickingInList() const { return listPicking_; } // the selection changing now comes from a row of the scene list
    void select(uint32_t id) { setSelected(id); }
    // A joint put again at a world point about a world axis (the links stay where they stand) - one undo step, as the card's fields.
    bool placeJointAt(uint32_t joint, const ke::Vector3& at, const ke::Vector3& axis);
    void selectMany(const std::vector<uint32_t>& ids) { setSelection(ids, ids.empty() ? 0 : ids.back()); }
    std::vector<uint32_t> orderedSelection() const; // the selection with the active object last, as selectMany takes it
    uint32_t selectedId() const { return selectedId_; }
    void editEntity(uint32_t id, const std::function<void(ke::Entity&)>& change);
    // The API (EditorOps, SceneBuilderApi.cpp): an edit made of the core's edits (ke::SceneEdits) is one undo
    // step; when `change` fails the graph is put back as it was and no step is left.
    // A stereo camera on the selected body's face toward the view; with nothing selected, free, standing where the view is and looking at the scene's things.
    void addStereoCameraHere();
    void addCameraHere(ke::SensorKind kind); // free when nothing is selected, else on the selected body
    bool transact(const std::function<bool(ke::SceneGraph&, std::string&)>& change, std::string& error);
    // The shape under a ray as drawn (not its group: the magnet needs the shape itself), the point and the polygon hit.
    bool pickShape(const Ray& ray, PickHit& hit);
    // Edit mode: the simulation built from the graph and left on pause, not one frame stepped (the
    // API steps exact frame counts from there). False when it cannot be built.
    bool loadPaused();
    bool undoStep() { return doc_.history.steps() && (undo(), true); }
    bool redoStep() { return doc_.history.canRedo() && (redo(), true); }
    size_t undoSteps() const { return doc_.history.steps(); } // what Ctrl+Z can still take back
    // The steps taken so far, the forgotten oldest among them: what an action added is a difference of two of these.
    // (undoSteps() stands still once the history is full - "one step more" was never seen after a hundred edits.)
    size_t undoTaken() const { return doc_.history.steps() + doc_.history.forgotten(); }

signals:
    // The scene's file: opened (its path) or a new scene (""); saved as `file` - the scripts beside it (PluginHost).
    void sceneFileChanged(const QString& file);
    void sceneSaved(const QString& file);
    // A single outliner row dragged outside the tree. ID zero clears the drop preview.
    void sceneRowDrag(uint32_t id, QPoint global, bool released);
    void componentButtonPressed(const QString& op, uint32_t object); // a script's @button on its card: the window calls op
    void statusMessage(const QString& text);               // "Коллайдер добавлен: без него тело провалится"
    void pathClicksToggled(bool on);                       // «Точки кликом»: the view's click tool on or off
    void showStereoRequested();                            // the «Стерео» panel comes forward: a camera was made, or its card's button was pressed
    void modeChanged();                                    // edit / playing / paused
    void editSnapshot(std::shared_ptr<const ke::Frame> s); // edit mode: what to draw
    void highlightBodies(const std::vector<int>& bodies);  // the bodies of the selected thing
    void hoverBodies(const std::vector<int>& bodies);      // the body under the mouse
    void ghostBodies(const std::vector<int>& bodies);      // geometry without a role (edit mode)
    void unpickableBodies(const std::vector<char>& flags); // per body: locked, the mouse passes through
    void gizmoTarget(bool visible, ke::Vector3 position, ke::Quaternion rotation);
    void frameRequested(const ke::AABB& box);              // show these objects (after a load or an add)
    void selectionChanged(uint32_t id);                    // the "Объект" tab shows it (0: nothing selected)
    void sensorSignals(SensorSignals shown);               // the lidars' drawings, at every edit
    void colliderGuides(std::vector<float> lines);         // green wireframes: pairs of points, x y z 0 each
    void shapeHandles(std::vector<ShapeHandle> handles);   // the collider mode's points (none: the mode is off)
    void keysMoved();                                      // a key's point or handle dragged in the view: the path is drawn again
    void colliderEditChanged(bool on);
    // A hand edited the scene in edit mode: `ids` moved or turned, and whatever field it set besides - `before` is the scene
    // before the edit (the Sequencer's Auto Key keys them, a first key at 0 s from `before`).
    void handPlaced(const std::vector<uint32_t>& ids, const ke::SceneGraph& before);
    void pathLines(std::vector<float> lines);              // the IK goals' paths: segments and the waypoints' crosses
    void sceneMarkers(std::vector<SceneMarker> markers);   // the lights, cameras and forces to draw
    void fireForceRequested(uint32_t id);                  // «Сработать» on a force's card
    void pickJointRequested(uint32_t id);                  // «Указать в виде» on a joint's card: its place and axis by a click
    void newScriptRequested(uint32_t id, const QString& language = "python"); // «Скрипт ▾», «+ Добавить компонент → Новый скрипт…»: a component file of one's own on it
    // The view through a camera (on) or the editor's own view (off).
    void cameraView(bool on, ke::Vector3 eye, ke::Vector3 forward, ke::Vector3 up, float fovDeg, float nearClip, float farClip);

private:
    // Building the panels
    void buildActions();
    void buildSceneList();
    void buildWorldPanel();
    void buildInspector();
    void buildHeader(QVBoxLayout* col);
    void buildObjectCard(QVBoxLayout* col);        // what every thing has, and the size
    void buildGeometryCard(QVBoxLayout* col);      // what it looks like
    void buildTextureCard(QVBoxLayout* col);       // how its surface looks
    void buildMaterialCards(QVBoxLayout* col);     // rigid (+ the no-collider warning)
    void buildColliderCard(QVBoxLayout* col);
    void buildAddComponent(QVBoxLayout* col);      // "+ Добавить компонент" and its menu
    void buildManyCards(QVBoxLayout* col);         // "Группа", "Массив" and the instance's link
    ComponentCard* componentCard(QVBoxLayout* col, RoleIcon role);
    class FieldForm* shapeFields(ComponentCard* card, class FieldForm* SceneBuilder::*slot); // over the selected shapes' masters
    class FieldForm* arrayFields();
    Vec3Row* vectorField(QFormLayout* f, const QString& label, double min, double max, double step, int decimals);

    // Editing
    void applyEdit(uint32_t entityId);          // every edit calls this after: edit mode redraws, play mode updates
    void applyEditDuringPlay(uint32_t entityId); // an edit while the simulation runs (see the top)
    void reloadNeeded(ke::LiveEdit::Reload what);
    void onObjectEdited();
    void onDetailsEdited();
    void onWorldEdited(const ke::WorldSettings& settings);
    void onListClicked(QTreeWidgetItem* item, int column);
    void setSelected(uint32_t id);                              // just this one (0: nothing)
    void setSelection(std::vector<uint32_t> ids, uint32_t active); // every change of the selection goes here
    void syncListSelection();                                   // the scene list shows the selection

    // Graph <-> widgets
    void fillInspector();
    void fillManyCards(const ke::SceneObject& o); // the group, array and instance cards of the active object
    void fillDetails();
    void readDetails(ke::Entity& e) const;
    void fillWorld();
    void refreshList();
    void refreshHeader();
    void refreshSections();
    void refreshBanner();       // what does not work for the selected object, and the fix
    void showTransform(const ke::SceneObject& o); // the gizmo moved it: the numbers follow, not an edit

    // Several selected (SceneBuilderMulti.cpp): the widgets show the active object and "—" where
    // the selected differ; an edit is what differs from what the widgets showed, and goes to all.
    ke::Entity readWidgets() const;        // what the widgets show now, as an entity
    void markMixed();                      // "—" in every field whose value differs between the selected
    void applyWidgetEdit(bool details);    // the changed fields into every selected object
    std::vector<ke::Entity*> selectedEntities(); // the selected shapes (instances: their own objects)
    std::vector<RoleIcon> commonRoles() const;   // the components every selected shape has

    // Lights and cameras (SceneBuilderLights.cpp)
    void buildLightActions();
    void buildLightCards(QVBoxLayout* col);
    void fillLightCards(const ke::SceneObject& o);
    void aimSelectedCameras(); // the card's kind and target onto every selected camera: camera_aim, one undo step
    void addObjectDone(uint32_t id);            // select it, list it, show it
    void refreshLightsAndCameras();             // the wireframes and the view through a camera
    void refreshMarkers();
    void emitCameraView();
    std::vector<PickHit> pickMarkers(const Ray& ray) const;
    QIcon kindIcon(uint32_t id, int size) const; // a light's, a camera's or a force's icon (null: none of them)
    ke::Light* lightById(uint32_t id);
    ke::Force* forceById(uint32_t id);
    void buildForceCard(QVBoxLayout* col);      // SceneBuilderForces.cpp
    void fillForceCard(const ke::SceneObject& o);
    std::vector<ShapeHandle> forceHandles();                       // the selected force's orange points: its arrow's end, its radius
    void onForceHandle(int index, ke::Vector3 point, int phase);  // one dragged: the force turns to it, or its reach follows
    ke::Camera* cameraById(uint32_t id);

    // Sensors (SceneBuilderSensors.cpp): one put on the selected shape (an encoder on its joint, an IMU
    // flat on its top, a sonar out of the face toward the view), their card, and what they read while
    // the scene plays. The electrics (SceneBuilderDevices.cpp): batteries and their drivers as rows of
    // the scene list and their cards - a driver's duty set by hand while the car drives.
    void addSensor(ke::SensorKind kind);
    void fillSensorMenu(const ke::Entity& e, QMenu* menu); // the "Датчики" part of "+ Добавить компонент"
    void fillJointMenu(const ke::Entity& e, QMenu* menu);  // its «Сочленение с приводом» part (SceneBuilderActuators.cpp)
    void addActuator(uint32_t link, uint32_t other, bool rotary, int axis); // assembly_actuator about / along a world axis
    void buildSensorCard(QVBoxLayout* col);
    void fillSensorCard(const ke::SceneObject& o);
    // A card's draft, edited (FieldForm), goes into the scene as one undo step - a typed number joins the next one typed;
    // a click (a choice, a tick) fills the inspector again, where other fields may show now.
    template <class T> void commitDraft(const T* live, const T& draft, std::vector<T> ke::SceneGraph::*list, bool click) {
        if (filling_ || !live) return;
        ke::SceneGraph before, after;
        (before.*list).push_back(*live);
        (after.*list).push_back(draft);
        commitInspectorFields(before, after, click);
    }
    // A card over every selected thing of its kind (`find`: what an id stands for, else null): fill shows the active
    // one and "—" where they differ; an edit writes the one field into each of them, the rest of each stays its own.
    template <class Form, class T, class Find> void fillSelected(Form* form, T& draft, Find find) {
        std::vector<T*> all{find(selectedId_)};
        if (!all.front()) return;
        for (uint32_t id : selection_)
            if (T* x = find(id); x && id != selectedId_) all.push_back(x);
        form->fill(int(all.size()), [&](int i) { draft = *all[size_t(i)]; });
    }
    template <class Form, class T, class Find> void commitSelected(const Form* form, T& draft, Find find, std::vector<T> ke::SceneGraph::*list, bool click) {
        if (filling_ || !find(selectedId_)) return;
        ke::SceneGraph before, after;
        auto& originals = before.*list;
        for (uint32_t id : selection_) {
            const T* object = find(id);
            if (!object || std::any_of(originals.begin(), originals.end(), [object](const T& old) { return old.id == object->id; })) continue;
            originals.push_back(*object);
            draft = *object;
            form->repeat();
            (after.*list).push_back(draft);
        }
        commitInspectorFields(before, after, click);
        if (const T* active = find(selectedId_)) draft = *active;
    }
    void commitInspectorFields(const ke::SceneGraph& before, const ke::SceneGraph& after, bool click);
    EditorOps* operators_ = nullptr;
    std::optional<bool> inspectorClick_; // a card's edit keeps its typing group and its focused widget
    ke::Entity* masterById(uint32_t id); // the shape an id shows (an instance's master), else null
    void afterCardEdit(uint32_t id, bool click);
    void pollLive();                            // the selected sensor's, battery's or driver's readings
    ke::SensorObject* sensorById(uint32_t id);
    void loadSensorCatalog();                   // the tables of sensor models (scene/SensorSpec.h), read again on a change
    void addDeviceRows();                       // into the scene list: the batteries, their drivers under them
    bool isDevice(uint32_t id) const;           // a battery or a driver (no SceneObject)
    void buildDeviceCards(QVBoxLayout* col);
    void fillDeviceCards();
    // Joints as meta-objects (SceneBuilderJoints.cpp): rows in the list between the bodies they tie, a card of their own.
    ke::JointObject* jointById(uint32_t id);
    void linkRows(const std::map<uint32_t, class QTreeWidgetItem*>& rows, std::map<uint32_t, uint32_t>& under);
    void addJointRows(std::map<uint32_t, QTreeWidgetItem*>& rows, std::map<uint32_t, uint32_t>& under);
    void buildJointCard(QVBoxLayout* body);
    void fillJointCard();
    // The controller's card (SceneBuilderControllers.cpp): its actions with their speeds, its bindings with «Назначить» -
    // a press of the keys the binding is to take, as a game's settings rebind.
    struct BindCapture { uint32_t controller = 0; size_t action = 0, binding = 0; std::vector<std::string> got; QPushButton* button = nullptr; };
    BindCapture capture_;
    ComponentCard* controllerCard_ = nullptr;
    QLabel* controllerInfo_ = nullptr;
    QTableWidget *controllerActions_ = nullptr, *controllerBinds_ = nullptr;
    void buildControllerCard(QVBoxLayout* body);
    void fillControllerCard();
    void fillControllerBinds(const ke::ControllerObject& c);
    void onControllerSpeed(size_t action, double speed);
    void startCapture(size_t action, size_t binding, QPushButton* button);
    void captureControl(const std::string& control); // a key for the binding being set
    void finishCapture(bool keep);
    ke::ControllerObject* controllerIn(uint32_t id);
    bool eventFilter(QObject* watched, QEvent* event) override; // the keys while a binding is being set; the list's eye and lock
    // The Scene list's hand (SceneBuilderPanels.cpp): the eye and the lock switch at the press, F2 renames, a row dragged
    // past the drag distance hangs under the row it is dropped on - beside it at a row's edge, at the root below the rows.
    bool listEvent(QObject* watched, QEvent* event);
    uint32_t listDropParent(const QPoint& at, QRect& mark) const; // the parent a drop there gives, and where its mark is drawn
    void listDragTo(const QPoint& at); // the mark and the cursor say whether the dragged rows may go there
    void endListDrag();
    bool listPicking_ = false; // a row of the scene list is being picked (pickingInList)
    Qt::KeyboardModifiers listKeys_; // the keys the last press on the list carried (Ctrl, Shift: add to the selection)
    QPoint listPress_{-1, -1};          // where the left button went down on a row's name
    std::vector<uint32_t> listDragged_; // the rows being dragged (empty: no drag)
    QFrame* dropMark_ = nullptr;        // the row framed, or a line between rows, where the dragged ones would go
    uint32_t dropParent_ = UINT32_MAX;  // the parent the mark stands for now (its words go to the status line once)
    uint32_t renaming_ = 0;             // the object whose row's name is being edited

    // History: every change can be undone (Ctrl+Z) and redone (Ctrl+Shift+Z)
    void remember(bool mergeWithLast = false);
    void undo();
    void redo();
    ke::Document::Remember rememberer() { return [this] { remember(); return rememberedNow_; }; } // the window's decision, for the document
    void restore(); // the window after the graph was replaced by a step of history
    void updateHistoryActions();

    // What the viewport shows
    void setMode(Mode m, Mode was); // was: what the buttons last showed; the document is already in the new mode after beginPlay / endPlay
    void returnToEdit(bool keepEdits);
    QString stopNote(const ke::SceneGraph& ran) const; // what Stop took back, named // throw the simulation away, show the scene (as before Play unless kept)
    bool loadIntoSimulation();  // build the simulation from the graph (play, or a step from edit)
    void refreshView();         // edit mode: draw the graph as it is now
    std::string displayName() const;
    void frameObjects(); // asks the viewport to show the things of the scene, not the empty world
    void sendViewportFlags();
    void updateGizmoTarget();
    // The collider wireframes: from the graph in edit mode, at the bodies' poses while the scene plays.
    void refreshColliderGuides();
    void playColliderGuides(const ke::Frame& s);
    const ke::Frame::CameraPose* liveCamera(uint32_t id) const; // a camera's or a force's
    const ke::Frame::ForcePose* liveForce(uint32_t id) const;
    // The collider of an entity as the running world will build it (ke::colliderShapes), kept until its
    // geometry or collider changes; `key` gets what it depends on (the guides' cache key).
    const std::vector<ke::ShapeDesc>& colliderOf(const ke::Entity& e, std::string* key = nullptr);
    std::map<uint32_t, std::pair<std::string, std::vector<ke::ShapeDesc>>> colliders_;

    // Lookups (SceneBuilderObjects.cpp for the objects)
    int indexOf(uint32_t id) const;
    ke::Entity* selectedEntity();
    ke::SceneObject* selectedObject();
    ke::SceneObject* objectById(uint32_t id);
    ke::Entity* entityById(uint32_t id);
    ke::Group* groupById(uint32_t id);
    ke::ArrayObject* arrayById(uint32_t id);
    uint32_t ownerOf(uint32_t drawnId) const;        // an array's copy -> the array; anything else itself
    std::vector<uint32_t> chainOf(uint32_t id) const; // the object, its group, that group's group... to the top
    bool isInside(uint32_t id, uint32_t ancestor) const; // id is the ancestor or somewhere under it
    std::vector<uint32_t> childrenOf(uint32_t id) const;
    std::vector<uint32_t> selectionRoots() const;   // selected, unlocked, and no selected group above
    std::vector<uint32_t> topLevelObjects() const;  // visible, unlocked things not in a group
    bool isHiddenTemplate(const ke::Entity& e) const; // the hidden shape an array copies
    ke::AABB boundsOf(uint32_t id);                 // the world box of what an object draws
    ke::Vector3 worldPositionOf(uint32_t id) const;
    // A core action on the graph (ke::SceneActions): its new ids go on from the editor's, never one this
    // session gave out before (an undo may bring that object back).
    template <class F>
    auto coreEdit(F&& action) {
        graph_.idFloor = doc_.nextIdToGive();
        auto result = action(graph_);
        doc_.setNextId(std::max(doc_.nextIdToGive(), ke::nextId(graph_)));
        return result;
    }
    // A Shift + gizmo drag's copies (SceneBuilderClone.cpp): copy k of an original, moved and turned
    // k times by the drag's step (from0 -> to), scaled by the factors to the k-th power.
    struct CloneStep {
        ke::Vector3 from, to;
        ke::Quaternion fromRotation, toRotation;
        ke::Vector3 scale{1.0f};
        bool turns = false;
    };
    uint32_t placeClone(uint32_t original, const CloneStep& step, int k, bool instance, std::map<uint32_t, uint32_t>* copied);
    uint32_t cloneAsArray(uint32_t original, const CloneStep& step, int copies);
    void pruneSelection(); // drops what is no longer in the graph

    SimController* ctrl_;
    ke::Document doc_;             // the graph, its history and the ids: declared before graph_
    ke::SceneGraph& graph_ = doc_.graph;
    // K (SceneBuilderKeep.cpp): a live pose read on the simulation's thread, and the scene as it was
    // before the first K of this play - Stop puts it into the history as one undo step.
    struct KeptPose {
        uint32_t id = 0;
        ke::Vector3 position{0.0f};
        ke::Quaternion rotation;
    };
    void applyKeptPoses(const std::vector<KeptPose>& poses);
    ke::SceneGraph keptBefore_;
    bool hasKeptBefore_ = false;
    double takeEnd_ = 0; // the running take's limit with no play range, s of the world's time (0: no take)
    bool taking_ = false; // a take runs: the run stops at playEnd()
    ke::Vector3 liveTarget_{0.0f}; // on pause: where the selected object's body is now
    bool liveTargetValid_ = false;
    std::map<uint32_t, std::pair<ke::Vector3, ke::Quaternion>> goalLive_; // the goals on paths, where the scene has walked them
    EditView editView_;
    uint32_t selectedId_ = 0;      // 0: nothing selected
    uint32_t hoverId_ = 0;         // the object under the mouse (edit mode)
    uint32_t graphFocus_ = 0;
    QString fileName_;
    bool filling_ = false;         // widgets are being filled from the graph: not an edit
    std::vector<uint32_t> bodyEntity_; // drawn body -> id of its entity (edit view, or the simulation)

    QElapsedTimer lastRemember_;
    std::optional<ke::SceneGraph> previewFrom_; // the graph before a Sequencer preview
    int undoGroup_ = 0;          // open groups (beginUndoGroup)
    bool undoGroupTaken_ = false; // the group's one step is remembered
    bool rememberedNow_ = false;  // the last remember() made a step (a failed edit takes back only its own)
    bool goalDragging_ = false; // the mouse drags a goal (dragGoal): one undo step, its code said as it ends
    bool typing_ = false; // the last step was a typed number's: another typed within 0.7 s joins it, nothing else does

    ColliderGuides guides_;
    bool showAllColliders_ = false;
    bool captureColliders_ = false;
    // The collider mode: the shape whose collider the gizmo holds, and a drag of it under way - its numbers, the scene and
    // the points when it began.
    uint32_t colliderEdit_ = 0;
    bool colliderDrag_ = false;
    ke::ColliderRole colliderStart_;
    ke::SceneGraph colliderGraph_;
    std::vector<ShapeHandle> colliderHandles_;
    ke::Vector3 colliderBodyAt_;
    ke::Quaternion colliderBodyTurn_;
    ke::Entity* colliderEntity();                                  // its master: an instance collides as it (null: gone)
    ke::ColliderRole heldNow(const ke::Entity& e) const;           // as numbers (scene/Collider.h), the mesh read only to fit
    bool colliderBodyPose(ke::Vector3& p, ke::Quaternion& q) const; // where the shape stands in the world
    std::vector<ShapeHandle> handlesOf(const ke::ColliderRole& c) const;
    void emitShapeHandles();
    void beginColliderDrag();
    void showCollider(const ke::ColliderRole& c);                  // the numbers in, the wireframe and the points after them
    void finishColliderDrag(bool cancelled);
    QString colliderLine(QJsonObject& args) const;                 // ed.scene_collider(...) of what the drag made
    // The gizmo on a joint (SceneBuilderJoints.cpp): it stands on the joint's frame; a drag moves its point (Move) or turns its
    // axes (Rotate), the links where they stand; previewed live, one edit and one undo step on release, Esc puts it back.
    bool jointGizmoTarget();                                       // a joint selected in edit mode: the gizmo on its frame (true)
    bool beginJointDrag();                                         // false: no joint selected - the objects' drag
    void moveJoint(const GizmoPose& pose);
    void finishJointDrag(bool cancelled);
    uint32_t jointDrag_ = 0;                                       // the joint dragged (0: none)
    ke::JointObject jointStart_;                                   // as it was when the drag began
    std::map<QString, QJsonObject> componentTypes_;                // "<plugin>.<name>" -> its schema
    struct ComponentHandleField { QString type, field, kind; int part = 0; }; // part: which of a box's three sizes
    std::vector<ComponentHandleField> componentHandleFields_;      // what each orange point is (componentHandles' order)
    ke::SceneGraph componentGraph_;                                // the scene when an orange point was taken (Esc, and its one edit)
    bool componentDragging_ = false;
    QVBoxLayout* pluginCards_ = nullptr;                           // the cards of the shape's plugin components
    void fillPluginCards();
    void addPluginComponentsTo(QMenu* menu, const ke::Entity& e);
    std::vector<ShapeHandle> componentHandles();
    void onComponentHandle(int index, ke::Vector3 point, int phase);
    std::vector<ShapeHandle> keyHandles();                        // the key points and handles (SceneBuilderSequence.cpp)
    void onKeyHandle(int index, ke::Vector3 point, int phase);   // one dragged: live, then one sequence_key_set at the release
    struct KeyPoint {
        ke::Real time = 0;
        int side = 0;      // 0: the key's place; -1, +1: its handle toward the key before, after
        ke::Real gap = 0;  // the time to that neighbour, s
    };
    std::vector<KeyPoint> keyPoints_;   // what each key point of the view is
    size_t keyPointsFrom_ = 0;          // the first key point's index among the view's points
    std::vector<ke::Vector3> keyPointsShown_; // where they were last published

    // The gizmo: the active object it drags, every dragged object's world pose when the drag began,
    // and the whole graph then (Esc puts it back; a scale is always from the start sizes).
    struct GizmoStart {
        ke::Vector3 position;
        ke::Quaternion rotation;
    };
    uint32_t gizmoEntity_ = 0;
    std::map<uint32_t, GizmoStart> gizmoStarts_;
    GizmoStart gizmoFrom_;         // the active object's world pose when the drag began (the gizmo's own start)
    // A drag as the numbers of its line: a step in the world, a turn (a world axis named exactly when it is
    // one) in degrees, factors. The hand applies exactly these, so the line replays it to the bit.
    struct GizmoStep {
        GizmoMode mode = GizmoMode::Select;
        ke::Vector3 by{0.0f}, axis{0.0f, 1.0f, 0.0f}, scale{1.0f};
        float degrees = 0.0f;
    };
    GizmoStep gizmoStep_;
    GizmoStep stepOf(const GizmoPose& pose) const;
    void applyGizmo(const GizmoStep& step);
    std::vector<uint32_t> gizmoIds() const; // what the drag moves, the active object last
    QString gizmoLine(QString& op, QJsonObject& args) const; // the drag just done as the line of its operation
    ke::SceneGraph gizmoGraph_;
    ke::SceneGraph gizmoPoses_;    // the poses and sizes the drag starts from (a clone drag's copies among them)
    GizmoPose lastPose_;
    // A clone drag: each original and the copy of it the gizmo moves; after the drag, the popover.
    std::vector<std::pair<uint32_t, uint32_t>> cloneOf_;
    bool cloneDrag_ = false, clonePending_ = false;
    bool guidesDrawn_ = false;        // the collider wireframes of the running world are on the screen (playColliderGuides)
    std::vector<uint32_t> selection_; // every selected object, the active one (selectedId_) among them
    ke::Entity shown_;                // the widgets as they were filled: an edit is what differs from it

    std::vector<QAction*> createActions_;
    std::vector<QAction*> lightActions_;
    std::vector<QAction*> sensorActions_;
    QString sensorMisfit(ke::SensorKind kind) const; // why the selection takes no such sensor ("": it does)
    QAction* cameraAct_ = nullptr;
    std::function<ke::Vector3()> viewEye_; // where the editor's view is (a new camera stands there)
    uint32_t throughId_ = 0;               // the camera the view looks through (0: the editor's view)
    QAction *undoAct_ = nullptr, *redoAct_ = nullptr, *deselectAct_ = nullptr;

    // Scene list panel
    QWidget* listPanel_ = nullptr;
    QTreeWidget* list_ = nullptr;
    class QLineEdit* listFilter_ = nullptr; // «Найти по имени…» over the tree: rows whose name has it, with their parents
    class QAction* linksView_ = nullptr;    // «Связи»: the tree as a robot's links - body, its joint, the body it moves (URDF's)
    void applyListFilter();
    class WorldPanel* worldPanel_ = nullptr;

    // Inspector panel
    QWidget* inspectorPanel_ = nullptr;
    QWidget* inspectorBody_ = nullptr;
    QLabel* emptyHint_ = nullptr;
    QLabel* playHint_ = nullptr;     // "Остановите ■, чтобы править"
    InlineBanner* banner_ = nullptr; // why something does not work, and the fix
    ke::LiveEdit::Reload lastReload_ = ke::LiveEdit::Reload::None; // what the last edit that stopped the world could not be taken for
    bool stickyBanner_ = false;      // a message about the whole scene (a restart needed): kept until ▶
    QLabel* headerIcon_ = nullptr;
    QLabel* headerName_ = nullptr;
    QWidget* headerChips_ = nullptr; // small role icons next to the name
    ObjectInspector* object_ = nullptr;
    QComboBox* shape_ = nullptr;
    QLabel* modelFile_ = nullptr;
    TexturePanel* texture_ = nullptr;
    Vec3Row* size_ = nullptr;
    class QWidget* emissionRow_ = nullptr;
    class QPushButton* emissionColor_ = nullptr;
    class QDoubleSpinBox* emissionIntensity_ = nullptr;
    class QDoubleSpinBox* opacity_ = nullptr; // how solid the shape looks, 1 .. 0.05
    QCheckBox* cameraGhost_ = nullptr;
    ComponentCard* cards_[int(RoleIcon::Count)] = {};
    QWidget* shapePart_ = nullptr;   // "Геометрия", the components and "+ Добавить компонент"
    InlineBanner* instanceLink_ = nullptr; // "Экземпляр: связан с «Куб 1»" [Отвязать]
    QHash<QString, QString> pluginNotes_; // setPluginNote
    InlineBanner* looseBody_ = nullptr;    // the body card's "Без коллайдера…" [Добавить коллайдер]: a free body with nothing to touch
    ComponentCard *groupCard_ = nullptr, *arrayCard_ = nullptr;
    GroupPanel* groupPanel_ = nullptr;
    class FieldForm* arrayFields_ = nullptr;
    ke::ArrayObject arrayDraft_;
    QPushButton* addComponent_ = nullptr;
    QMenu* addMenu_ = nullptr;
    QPushButton* colliderEditButton_ = nullptr; // «Править коллайдер в виде» (setColliderEdit)
    QWidget* textureTitle_ = nullptr;           // «Текстура» over its panel: hidden with it on a goal's card
    QPushButton* ikMore_ = nullptr;             // «Подробно: решатель IK»: the solver's view folded under it
    class FieldForm *rigidFields_ = nullptr, *colliderFields_ = nullptr;
    ke::Entity shapeDraft_; // the active shape's master, the rigid and collider cards' edits written here first
    // The "Свет" and "Камера" cards over every selected light or camera
    ComponentCard *lightCard_ = nullptr, *cameraCard_ = nullptr;
    class FieldForm *lightFields_ = nullptr, *cameraFields_ = nullptr, *cameraAimFields_ = nullptr;
    std::pair<double, double> cameraAim_{0, 0}; // the card's kind (0 free, 1 target) and target (0: its own cube)
    std::unordered_map<uint32_t, ke::Vector3> liveObjectPositions_; // in play, for a target camera looked through: its target's pose
    std::vector<ke::Frame::CameraPose> liveCameras_;
    std::unordered_map<uint32_t, std::pair<ke::Vector3, ke::Quaternion>> liveSensors_; // in play, a camera sensor looked through: where its body carries it
    std::vector<ke::Frame::ForcePose> liveForces_;
    std::vector<uint32_t> firedForces_;                             // in play: the impulses that have fired (Frame::firedForces) - their arrows are not drawn
    ke::Light lightDraft_;
    // The "Сила" card over every selected force: its fields, the draft they edit, the tags «Действует на» lists
    ComponentCard* forceCard_ = nullptr;
    class FieldForm* forceFields_ = nullptr;
    QPushButton* forceFire_ = nullptr;
    QLabel* forceOwner_ = nullptr; // whose a directional force is: a body's own, or a field
    ke::Force forceDraft_;
    std::vector<std::string> forceTags_;
    ke::Camera cameraDraft_;
    QPushButton* throughButton_ = nullptr;
    // The "Датчик" card; the electrics' cards, shown instead of the object's when one is selected
    ComponentCard* sensorCard_ = nullptr;
    QLabel *sensorMount_ = nullptr, *sensorLive_ = nullptr;
    QPushButton* sensorDepth_ = nullptr; // a stereo camera's card: opens the «Стерео» panel on it
    QPushButton* sensorThrough_ = nullptr; // a camera sensor's card: the view becomes its eye
    class FieldForm* sensorFields_ = nullptr;
    ke::SensorObject sensorDraft_; // the sensor the card shows, its edits written here first
    class QFileSystemWatcher* catalogWatch_ = nullptr;
    QWidget* deviceBody_ = nullptr;
    ComponentCard *batteryCard_ = nullptr, *driverCard_ = nullptr;
    QLabel *batteryLive_ = nullptr, *driverMount_ = nullptr, *driverLive_ = nullptr;
    class FieldForm *batteryFields_ = nullptr, *driverFields_ = nullptr;
    ke::BatteryObject batteryDraft_; // the pack and the driver the cards show, their edits written here first
    ke::DriverObject driverDraft_;
    ComponentCard* jointCard_ = nullptr;
    QLabel *jointMount_ = nullptr, *jointLive_ = nullptr;
    InlineBanner* jointPower_ = nullptr; // a DC motor at 0 V with no driver: «стоит» and «Питание от батареи» at hand
    class FieldForm* jointFields_ = nullptr;
    ke::JointObject jointDraft_; // the joint the card shows, its edits written here first
    QTimer* liveTimer_ = nullptr;
    // The window's actions as code (SceneBuilderCode.cpp)
    void scheduleCode();
    void flushCode();
    bool handWatched_ = false;
    void announceHand(ke::SceneGraph& before); // handPlaced for what differs from `before`, inside the step the hand's edit took
    void codeAction(const QString& op, const QString& py, QJsonObject args = {}, bool flushFirst = true);
    // An action on objects as its line: `scene.objects["Куб 1"].method()` for one, `scene.method(a, b)`
    // for several. Made before the action runs (the names it removes are still there).
    QString codeCall(const QString& method, const std::vector<uint32_t>& ids) const;
    QString codeRefs(const std::vector<uint32_t>& ids) const; // scene.objects["Куб 1"], scene.objects["Шар 1"]
    ke::SceneGraph coded_;                      // the scene as the lines of code so far make it
    bool codePending_ = false;                  // a hand's edit since then (scheduleCode): only then the two are compared
    void codeSynced() { coded_ = graph_, codePending_ = false; } // the lines so far make the scene as it is
    std::vector<uint32_t> codedSelection_;      // the selection as they make it (the active one last)
    QTimer* codeTimer_ = nullptr;
    int apiDepth_ = 0;
    std::function<void(const QString&, const QJsonObject&)> reportCode_;
};

// The names of the shapes, in the order of ke::ShapeKind: "Куб", "Сфера" ... "Модель".
const char* shapeName(ke::ShapeKind k);
// The names and icons of the kinds of light: "Солнце", "Лампа", "Прожектор".
const char* lightName(ke::LightKind k);
SceneIcon lightIcon(ke::LightKind k);
SceneIcon forceIcon(ke::ForceShape s, ke::ForceMode m); // each of the four forces its own
// The words of the API (SceneBuilderCode.cpp): "box", "sun", "rigid" - as the scene file and kinetica
// say them; and back (-1: no such word).
const char* lightWord(ke::LightKind k);
const char* roleWord(RoleIcon r);
QString tuple(const ke::Vector3& v); // a point as Python writes it, numbers as the scene file does: (0.4, 0.1, -0.25)
QJsonArray jsonIds(const std::vector<uint32_t>& ids);
