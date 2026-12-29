#pragma once
// OpenGL viewport: the orbit camera with its control schemes and the navigation cube; the robot's
// bodies as lit meshes (smooth or faceted, textured; see-through marks such as an IK goal after the
// rest); the floor grid; the outline of the selected and hovered bodies; joint and sensor glyphs; the
// probe's debug lines, points and labels; the colliders as green guide lines and the IK goals' paths;
// lights and cameras as wireframes; the gizmo; the ghosts of the magnet's link and of a shape being
// drawn; a 2D overlay with the scene's name, its clock and the frame rate. In edit mode the frame is
// the scene graph as authored (EditView.h), in play the running world's (ke::Frame). The scene's
// lights shade the meshes and the view can look through a camera of the scene (ViewportLights.cpp);
// the shadows are in ViewportShadows.cpp, the bodies' textures in ViewportTextures.cpp and a picture
// dropped on an object in ViewportTextureDrop.cpp, the mouse and keys in ViewportInput.cpp and
// ViewportTools.cpp, the play frame, the orbit pivot and following a body in ViewportPlay.cpp, what
// the Laboratory draws (its marker, contact dots, probe labels) in ViewportLab.cpp.
// Needs only OpenGL 3.0 (GLSL 1.30): runs on any GPU of the last ~15 years and on the CPU through
// Mesa llvmpipe (--software-gl). A 3.3 core context is used when the driver offers one.

#include "devices/Lens.h"
#include "ColliderGuides.h"
#include "ControlScheme.h"
#include "EditView.h"
#include "Gizmo.h"
#include "NavCube.h"
#include "OrbitCamera.h"
#include "PostChain.h"
#include "SceneMarkers.h"
#include "ViewportTools.h"
#include "sim/Frame.h"

#include <QGuiApplication>
#include <QColor>
#include <QElapsedTimer>

#include <array>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLExtraFunctions>
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPainterPath>
#include <QPolygonF>
#include <QVector3D>
#include <QVector4D>

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>

class QTimer;

// World-space line pairs, xyz and optional opacity in the fourth slot.
struct LineLayer {
    std::vector<float> lines;
    QVector4D colour;
    float pixels = 1.0f; // wide as a joint's glyph: 2
    uint32_t liveLidar = 0; // Move ray starts with this sensor between graph updates.
    bool vertexOpacity = false;
    void followLidar(const ke::Frame& frame);
};
// The joints' one colour (JointGlyphs.h): their glyphs, their ties, a joint about to be made.
inline const QVector4D kMirrorPreviewColour{0.45f, 0.78f, 1.0f, 0.95f};
inline const QVector4D kJointColour{1.0f, 0.82f, 0.3f, 1.0f};
// The opacity of every 2D plate over the scene (a label's, a hint's, the performance plate), 0..255: the scene shows
// through (the user: at 190-215 they were black slabs). A plugin's plate asks its own and gets at most this.
inline constexpr int kPlateAlpha = 140;

class Viewport : public QOpenGLWidget, protected QOpenGLExtraFunctions {
    Q_OBJECT
public:
    explicit Viewport(QWidget* parent = nullptr);
    ~Viewport() override;

    void setSnapshot(std::shared_ptr<const ke::Frame> s);
    const std::shared_ptr<const ke::Frame>& snapshot() const { return snap_; }
    // An edit-only presentation. Only the window and its picking use the displaced copy.
    using Offsets = std::map<uint32_t, ke::Vector3>;
    void setLayoutOffsets(Offsets offsets, double seconds, bool guides, bool fit = false);
    const Offsets& layoutOffsets() const { return layout_.current; }
    const std::shared_ptr<const ke::Frame>& displayFrame() const { return layout_.frame ? layout_.frame : snap_; }
    // A stereo camera's pair (its glyph's axes: x ahead, y to the left lens, z up): the left picture, then the right; the depths as drawEye's. A camera (kind 11): its one picture as left, right untouched.
    // samples (odd, 1..7): each picture drawn samples x samples times finer and every pixel the mean of its block in linear light - a pixel
    // gathers the light of its whole area, as a sensor's does; the depths are the blocks' centre samples, the pixels' own centres.
    bool renderStereo(const ke::SensorVis& sensor, QImage& left, QImage& right, std::vector<float>* leftDepth = nullptr, std::vector<float>* rightDepth = nullptr,
                      int samples = 1);
    // A stereo camera's lens as a w x h picture sees it: its focal and principal point (Visuals.h) scaled to that width, a pinhole's frustum
    // whose pixel u, v is where OpenCV's is (u = fx X / Z + cx, the top left pixel's centre 0, 0) - a camera's K, not a field of view about the centre.
    static QMatrix4x4 stereoLens(const ke::SensorVis& sensor, int w, int h);
    static constexpr float kEyeNear = 0.05f, kEyeFar = 60.0f; // an eye's depth range, m: the true depth reads 0 beyond it
    // The pair the live panel's way: asked for here, drawn by the next frame of the window (both eyes into buffers the card fills while the window goes on) and collected by a later one when
    // the card is through (a whole pair in one call stops the window's thread on the card: each read of a picture waits for every command before it, the window's own frame among them).
    // It comes by `stereoPair` with the ticket of the request, rows from the top, and the window's thread's time over it, ms; empty pictures when it could not be drawn.
    // truth: the left eye's true depth is read back with the pair, the same way (takeStereoDepth) - for the one who verifies, never for a robot's input.
    quint64 requestStereo(const ke::SensorVis& sensor, bool truth = false); // the ticket of the request
    std::vector<float> takeStereoDepth() { return std::move(livePair_.depth); } // the true depth of the last pair collected, m along the axis, rows from the top, 0: nothing; empty without truth
    void dropStereoRequest(); // a request not yet drawn is let go
    // The pair for a network that never leaves the GPU: both eyes drawn at the network's own size (the lens's horizontal field of view as it is), made the
    // network's input by a shader (grey, then (x * scale - mean) / deviation, three planes one under the other, rows from the picture's top) into two R32F
    // textures, and `compute` called with them and a third R32F texture for the answer - all with the window's context current, so the texture ids are
    // good for CUDA and for the panel. Nothing is read back. False and `why` when it could not be drawn or `compute` said no.
    struct StereoTextures { uint32_t left = 0, right = 0, disparity = 0; };
    struct StereoInput { int width = 0, height = 0; float scale = 1.0f / 255.0f, mean[3] = {0, 0, 0}, deviation[3] = {1, 1, 1}; };
    bool renderStereoOnGpu(const ke::SensorVis& sensor, const StereoInput& input, const std::function<bool(const StereoTextures&)>& compute, StereoTextures* kept = nullptr, bool* busy = nullptr, std::vector<float>* disparity = nullptr);
    void frameScene();
    // What "Показать всё" (F) and a new scene frame: the scene builder's objects instead of the whole
    // world box (an invalid box: the world box again).
    void setFocusBox(const ke::AABB& box) { focusBox_ = box; }
    float renderFps() const { return fps_; }
    const QString& renderer() const { return renderer_; } // GL_RENDERER: the GPU, or llvmpipe
    // The performance plate (ViewportHud.cpp): frames a second, frame times, paint and step, speed, renderer.
    void setShowHud(bool on);
    bool showHud() const { return showHud_; }
    double liveFps() const;                     // over the last 30 painted frames
    double physicsHz() const { return editMode_ ? 0 : physicsHz_; } // completed simulation frames per wall second
    double realtime() const { return realtime_; } // scene seconds a wall second, over the last second (0: editing)
    // The GPU's time for a frame and for its shadow pass, from timer queries two frames old (-1: none, a GL without
    // timer queries). A view bound by the GPU shows here, not in paintMs: the CPU only hands the frame over.
    float gpuMs() const { return gpuMs_; }
    float gpuShadowMs() const { return gpuShadowMs_; }
    float paintMs() const { return paintMs_; } // one frame's painting on the window's thread, the last second's mean

    // Interaction (used by the ViewportTool strategies; ViewportInput.cpp)
    OrbitCamera& camera() { return camera_; }
    bool followBody(uint32_t object); // 0 restores the independent scene camera
    // The body the camera follows whenever the world plays - now, or from the next ▶ (0: none, the editor's own view);
    // a camera move of the editor's own (F, Home, another scene, looking through a camera) ends it. followChanged says so.
    void setFollow(uint32_t body);
    // view_look's glide (ViewportPlay.cpp): the camera flies to `eye` looking at `target` in `seconds`, eased in and out
    // along its orbit (a smooth view), then turns about the
    // target at `orbit` degrees a second (a turntable) until a person takes the view - a press,
    // the wheel - or it follows a body.
    void glideTo(const QVector3D& eye, const QVector3D& target, float seconds, float orbit);
    void stopGlide();
    bool gliding() const;
    double glideSeconds() const { return glide_.last; } // the glide's own clock at its last step, s: a turntable's yaw is orbit times it
    // The chase camera, as games make it (Cinemachine's recentering, a SpringArm's lag): no jump - it starts where it
    // looks; going forward, after a second with no hand on the orbit, it swings behind the motion, the faster the faster;
    // it aims a little ahead of the body. Off: the plain follow.
    void setChase(bool on);
    bool chase() const { return chase_; }
    uint32_t followWish() const { return followWish_; }
    uint32_t followedBody() const { return followedBody_; }

    // Which mouse button moves the camera, and how (ControlScheme.h).
    void setControlScheme(ControlScheme s) { scheme_ = s; updateHint(); }
    ControlScheme controlScheme() const { return scheme_; }
    CameraMove cameraMoveFor(Qt::MouseButton b, Qt::KeyboardModifiers m) const { return ::cameraMoveFor(scheme_, b, m); }
    // What the cursor is on (an object, a body), else the floor: the camera orbits and zooms around it.
    QVector3D pointUnderCursor(const QPointF& pos) const;
    bool flying() const { return rightHeld_ && !flyKeys_.empty(); } // the right button held with W A S D
    bool flewThisPress() const { return flew_; } // W A S D were used while the right button was down (no menu then)
    // Looks along ball k of the navigation cube (+X, -X, +Y, -Y, +Z, -Z): the numpad views too.
    void viewAlong(int k);
    const NavCube& navCube() const { return navCube_; }
    // What the mouse buttons and keys do right now, for the status bar (hintChanged when it changes).
    QString mouseHint() const;
    QString createLabel() const { return createMode_ ? createTool_.label(createWhat_) : QString(); } // the words by the cursor while making a thing
    // The tool's words by the cursor; `at` (pixels): by that point instead - the mouse not in the view yet.
    void setMagnetLabel(const QString& text, QPointF at = QPointF(-1, -1)) { magnetLabel_ = text, magnetLabelAt_ = at; update(); }
    const QString& magnetLabel() const { return magnetLabel_; }
    // The keys held at the last mouse event of the magnet tools - the event's own, as a hand's or a script's mouse carries them
    // (the keyboard's state alone missed a Ctrl a script's click held).
    void setMouseKeys(Qt::KeyboardModifiers keys) { mouseKeys_ = keys; }
    Qt::KeyboardModifiers mouseKeys() const { return mouseKeys_ | QGuiApplication::keyboardModifiers(); }
    // Play: the nearest body of the physics engine the mouse may grab hit by the ray (its mesh's
    // triangles; a body only a few pixels wide is taken when the ray passes near it).
    bool pickBody(const Ray& ray, int& body, ke::Vector3& hit, bool allowNear = true) const;
    // Any body under the cursor, static ones and drawn-only geometry too (not the marks): index into the frame's bodies.
    bool pickAnyBody(const Ray& ray, int& body, ke::Vector3& hit) const;
    // The scene builder's feedback (indices into the frame's bodies): the bodies of the selected thing
    // get an outline; in edit mode the body under the mouse a lighter one and geometry without a role a faint one.
    void setHighlightBodies(const std::vector<int>& bodies) { highlight_ = bodies; update(); }
    void setSelectedJoint(uint32_t id) { selectedJoint_ = id; update(); } // drawn with more: its axes, its turn now (0: none)
    void setSelectedSensor(uint32_t id) { selectedSensor_ = id; update(); } // drawn with its numbers (0: none)
    // What each sensor draws of what it senses (the scene's SensorObject::hits, rays, beam, force) - with the marks off too; and
    // the gate over them all: off, no sensor draws its signal (the shelf's eye «Сигналы датчиков», view_show signals).
    void setSignalsShown(bool on) { signalsShown_ = on; update(); }
    bool signalsShown() const { return signalsShown_; }
    // Extra layers for an operator's shot, including clean screenshots. Never sensor input.
    struct DebugLayers {
        bool colliders = false, contacts = false, sensors = false;
        int stride = 1;
    };
    DebugLayers debugLayers() const { return debugLayers_; }
    void setDebugLayers(DebugLayers layers) {
        const bool changed = debugLayers_.contacts != layers.contacts;
        debugLayers_ = layers;
        if (changed) emit contactDemandChanged();
        update();
    }
    void setSensorSignals(SensorSignals shown) { sensorSignals_ = std::move(shown); update(); }
    size_t signalRaysDrawn() const { return signalRays_; } // what the last frame drew of them: rays, echoes, beams (a check reads them)
    size_t signalHitsDrawn() const { return signalHits_; }
    size_t signalBeamsDrawn() const { return signalBeams_; }
    // Looking through a camera sensor: its own glyph is not drawn (it would hang before the eye); its numbers are one line in the corner.
    void setThroughSensor(uint32_t id, const QString& numbers) { throughSensor_ = id, throughNumbers_ = numbers; update(); }
    void setThroughLensGrid(bool on) { throughGrid_ = on; update(); } // the looked-through camera's angle grid over its eye's view
    bool throughLensGrid() const { return throughGrid_; }
    void setThroughLens(const ke::LensDistortion& lens, float frameX = 0, float frameY = 0); // the looked-through camera's lens and its picture's half extent (z = 1): the view bends as its picture does (D all 0: straight)
    void drawGraticule(class QPainter& p);                // the world's angles over the eye's view, through its lens
    void setHoverBodies(const std::vector<int>& bodies) { hoverBodies_ = bodies; update(); }
    void setGhostBodies(const std::vector<int>& bodies) { ghostBodies_ = bodies; update(); }
    // Per body (index into the frame's bodies): locked, the mouse passes through it to what is behind.
    void setUnpickableBodies(const std::vector<char>& flags) { unpickable_ = flags; }
    bool unpickable(int body) const { return body >= 0 && body < int(unpickable_.size()) && unpickable_[size_t(body)]; }
    // The collider wireframes: pairs of points, x y z state (ColliderGuides::State: moving, fixed, asleep).
    void setColliderGuides(std::vector<float> lines);
    const std::vector<float>& colliderGuides() const { return colliderGuides_; }
    // The collider mode's points (SceneBuilder::shapeHandles; none: the mode is off): drawn over everything, each dragged
    // along its line - the press, the moves, the release and Esc reported as shapeHandleDragged.
    void setShapeHandles(std::vector<ShapeHandle> handles);
    const std::vector<ShapeHandle>& shapeHandles() const { return handles_; }
    bool colliderMode() const { return !handles_.empty() && !handles_.front().plugin; } // the points are a collider's
    int shapeHandleAt(const QPointF& pos) const;                   // the point within 9 px of the pixel (-1: none)
    float reachAlong(const ShapeHandle& h, const QPointF& pos) const; // where the mouse ray passes nearest its line
    ke::Vector3 handlePoint(const ShapeHandle& h, const QPointF& pos) const; // where the mouse takes it: on its line, or (free) in the plane facing the eye
    QPointF pixelOf(const ke::Vector3& world, bool* inFront = nullptr) const;
    void setHoveredHandle(int i);
    // The IK goals' paths (Entity::path): segments, x y z 0 per point - drawn over the scene, faint where hidden.
    void setGraphLayers(std::vector<LineLayer> layers) {
        if (graphLayers_.empty() && layers.empty()) return;
        graphLayers_ = std::move(layers);
        update();
    }
    const std::vector<LineLayer>& graphLayers() const { return graphLayers_; }
    void setRawLidars(std::set<uint32_t> ids) {
        if (ids == rawLidars_) return;
        rawLidars_ = std::move(ids);
        update();
    }
    void setPathLines(std::vector<float> lines) { pathLines_ = std::move(lines), update(); }
    void setOpensFile(std::function<bool(const QString&)> opens) { opensFile_ = std::move(opens); } // which dropped files are fileDropped
    // A picture over the view (view_draw): a plugin's or an agent's lines, points and words, in world metres, by key - the
    // same key again replaces it. Drawn while the scene plays: gone at Stop, as everything of a run.
    struct Fill { // a flat picture's closed outlines (ViewportFills.cpp)
        std::vector<QPainterPath> parts; // y down, in thousandths of the picture's unit
        std::vector<QPainterPath> edges; // each part's edge, as wide as asked: painted under the parts in the stroke's colour (none: no stroke)
        QRectF box;                      // around them all
    };
    struct Drawing {
        std::vector<float> strip, segments; // four floats a point (lines.vert): a line through them, or pairs
        std::vector<ke::Vector3> points;
        QString text;
        ke::Vector3 at{0.0f};
        QColor colour{255, 146, 40}; // a plugin's orange
        float size = 6;
        bool play = false; // drawn while the scene ran (played or paused)
        // A flat picture, filled (ViewportFills.cpp): closed outlines in its own units, x right and y up, put by its
        // space - World: on its own plane at `at`, turned by `turn`, a unit `scale` metres; Label: on the screen at the
        // world's point `at`, facing the viewer; Screen: in the frame at `place` (fractions of the view from its left
        // top); in both a unit is `scale` of the view's height. `object`: the picture is that object's and goes where it
        // goes - in the world `at` and `turn` are in the object's frame, a label's `at` is from the object's place along
        // the world's axes - and a click on it takes the object.
        enum class Space { World, Label, Screen };
        std::shared_ptr<const Fill> fill;
        Space space = Space::World;
        ke::Quaternion turn;
        QPointF place{0.5, 0.5};
        float scale = 1;
        uint32_t object = 0;
        QColor stroke; // the edge's colour, when the fill has edges: letters read on any background
        // A leader line (ISO 128-22 leader and reference line; ГОСТ 2.316 «линия-выноска» и «полка»): a reference line
        // under the words or the picture, and from its end nearer the part a line to `leaderPoint` on it - in the object's
        // own frame (it turns with the part; no object: the world) - ending in a dot (on the part), an arrow (on its
        // outline) or bare. Words and part move: the line follows both.
        enum class End { None, Dot, Arrow };
        bool leader = false;
        ke::Vector3 leaderPoint{0.0f};
        End leaderEnd = End::Dot;
        // What a plugin animating a callout sets, frame by frame (the formula plugin's appearance): how much of the leader
        // is drawn - from the part, the line, then the reference line -, a ring's phase at the point (-1: none) and how much
        // the words show.
        float leaderGrow = 1, leaderPulse = -1, leaderWords = 1; // words: how much the words or the picture show - after the line
        float opacity = 1; // the whole drawing's: a picture that fades in, out or to grey
        // Placed aside (leader place "aside"): not at `at` but laid out with the other callouts so placed, every frame
        // (arrangeCallouts): their leaders never cross however the view turns.
        bool aside = false;
        // A soft halo of the drawing's colour round what it draws - its words, its leader, its picture's outlines (0..1:
        // how strong); a drawing of only an object draws that object: its silhouette glows in the view (drawHighlight).
        float glow = 0;
        QColor background; // a plate behind the words, as subtitles have (invalid: none)
        QString title;     // a heading over the words - small capitals, bold, in the stroke's colour: a lower third's label
        bool objectOnly() const { return object && strip.empty() && segments.empty() && points.empty() && text.isEmpty() && !fill; }
    };
    // The glow round a path the painter draws: wide strokes of the colour, fainter outwards.
    static void paintGlow(class QPainter& p, const QPainterPath& path, const QColor& colour, float glow);
    // view_draw's fill - rows of "M x y L x y C x1 y1 x2 y2 x y Z" - as a Fill (null and `error`: a row that is none).
    // `edge`: an edge so wide, in the picture's units, round every outline (0: none).
    static std::shared_ptr<const Fill> fillOf(const QStringList& rows, QString& error, double edge = 0);
    QPolygonF fillBox(const QString& key) const; // where the last paint drew the key's filled picture: its box's corners (empty: not in the view)
    // Where an object that is no body of the frame is now (a light, a group): the scene builder's answer.
    void setObjectPose(std::function<bool(uint32_t, ke::Vector3&, ke::Quaternion&)> pose) { objectPose_ = std::move(pose); }
    // The play frame's colour (drawPlayFrame), the run's: green playing, amber paused, red recording (MainWindow::syncRecord).
    void setRunFrame(const QColor& c) { if (c != runFrame_) runFrame_ = c, update(); }
    QColor runFrame() const { return runFrame_; }
    void setDrawing(const QString& key, Drawing d);
    int clearDrawings(const QString& prefix); // every key that starts so ("": all); how many went
    void clearPlayDrawings();                 // Stop: what was drawn while the scene ran goes with the run
    size_t drawings() const { return drawings_.size(); }
    bool hasDrawing(const QString& key) const { return drawings_.count(key) > 0; }
    const Drawing* drawing(const QString& key) const { // what stands under the key (a check reads its points)
        const auto at = drawings_.find(key);
        return at == drawings_.end() ? nullptr : &at->second;
    }
    // A tool that is an operation - a plugin's (PluginHost) or the ruler (view_measure): while on, a left click calls `op`
    // with the point, the normal and the object under the mouse; Esc, another tool of the shelf or making shapes leaves it.
    // drags: its command takes `to` - a press, a drag and a release give it two points, a line between them drawn meanwhile.
    void setPluginTool(const QString& op, const QString& label, bool drags = false);
    bool pluginToolDrags() const { return toolDrags_; }
    const QString& pluginTool() const { return toolOp_; }
    bool surfaceAt(const QPointF& pos, ke::Vector3& point, ke::Vector3& normal, uint32_t& object) const; // an object, else the floor
    void clickTool(const QPointF& pos);
    void dragTool(const QPointF& from, const QPointF& to); // a drag tool's two points: under the press, under the release
    // The 2D text over the view (the scene's name, the axes, the navigation cube); off for the gallery's pictures.
    void setOverlayVisible(bool on) { overlayVisible_ = on; update(); }
    // The editor's own marks in the scene - joints and their ties, sensors, lights, cameras, the gizmo, outlines: off, the
    // frame is what a camera would film. What a plugin or an agent drew (view_draw) is the scene's and stays.
    // How the view is drawn: Quick - the scene as it is, the lightest; Beautiful - the same scene through the chain of passes of PostChain.h (occlusion in the
    // creases, a glow round highlights, smooth edges), a few milliseconds more on the card. The window's view only: a camera's picture is never touched by it.
    enum class RenderQuality { Quick, Beautiful, Wire }; // Wire: «Каркас» - every body its edges only, no fill
    void setRenderQuality(RenderQuality quality) { quality_ = quality, update(); }
    RenderQuality renderQuality() const { return quality_; }
    double beautifulMs() const { return post_.passMs(); } // what the chain's passes took on the card last, ms (0: not drawn that way yet)
    bool beautifulAvailable() const { return post_.ready(); }
    void setMarksVisible(bool on) { marksVisible_ = on; update(); }
    void setGizmoHidden(bool on) { gizmoHidden_ = on; } // a picture of what a camera would film (view_screenshot marks: false): no gizmo in it either
    bool marksVisible() const { return marksVisible_; }
    // What is drawn: the marks asked for, except in a camera sensor's eye - it films the world, as the robot sees it, not the editor's marks
    bool marksDrawn() const { return marksVisible_ && !(lookThrough_ && throughSensor_); }
    // What plugins and agents draw over the view (view_draw), shown or hidden by kind:
    // the cards (what stands in the frame - a step's card, a title - and an object's glow) and the labels (what stands in
    // the scene - formulas, leaders, words over the parts, a plugin's lines). The editor's own (editor/, sequencer/: the
    // ruler, motion paths) always shown.
    void setCardsShown(bool on) { cardsShown_ = on; update(); }
    void setLabelsShown(bool on) { labelsShown_ = on; update(); }
    bool cardsShown() const { return cardsShown_; }
    bool labelsShown() const { return labelsShown_; }
    bool shown(const QString& key) const;
    // While an agent drives the editor through the API the gizmo is not drawn: nobody takes its handles then, and its
    // arrows stood over the hand the agent moved, hiding what it did.
    void setAgentDriving(bool driving) { // said at every call of an agent: a paint only when it changes - a paint a call
        if (agentDriving_ == driving) return; // made every call wait for the one before it to be drawn (7 ms, not 0.05)
        agentDriving_ = driving, update();
    }
    // The Laboratory (ViewportLab.cpp). While it is open a click - a press and a release without a
    // drag - is reported as labClicked, besides what the click does anyway; the thing its card shows
    // gets a ring in the view; and the words the debug layers write (Probe labels) are drawn.
    void setLabInspect(bool on) { labInspect_ = on; }
    bool labInspect() const { return labInspect_; }
    void setLabMarker(bool on, const ke::Vector3& at = ke::Vector3(0.0f));
    bool labMarkerShown() const { return labMarker_; }

    // Edit mode: the scene as authored, nothing simulated. The mouse selects objects through the
    // picker the scene builder gives (every object on a ray, nearest first) and drags the gizmo.
    void setEditMode(bool on);
    bool editMode() const { return editMode_; }
    // The line under the title in edit mode.
    // While the scene plays: a coloured frame round the view (ViewportPlay.cpp).
    void setPlayFrame(bool on);
    bool playFrame() const { return playFrame_; }
    // Drawn on the CPU (Mesa llvmpipe), not on a GPU.
    bool softwareRenderer() const { return renderer_.contains("llvmpipe", Qt::CaseInsensitive); }
    // While the camera orbits: a small mark on the point it turns around (on = false: none).
    void setOrbitPivot(const QVector3D& pivot, bool on);
    bool orbitPivotShown() const { return orbiting_; }
    void setEditPicker(std::function<std::vector<PickHit>(const Ray&)> picker) { picker_ = std::move(picker); }
    // The view's magnets: their tool takes the left button in edit mode; the ghost of the link about to
    // be put (white) and its joint's glyph (yellow), line pairs x y z 0 (empty: nothing under the mouse) -
    // or a picture of its own layers, drawn over everything in their order.
    void setMagnetMode(bool on);
    void setMagnetPreview(std::vector<float> ghost, std::vector<float> joint);
    void setMagnetLayers(std::vector<LineLayer> layers);
    const std::vector<LineLayer>& magnetLayers() const { return magnetLayers_; }
    // Making things with the mouse (CreateTool, ViewportTools.h): on, its tool takes the left button in edit
    // mode and makes `what` after `what`, step by step, until Esc or a right click with nothing begun,
    // another tool or the magnet, or play.
    void setCreateMode(bool on, const CreateWhat& what = {});
    // The magnet «На грань» hands its click or drag over to the drawing: `what` from a place of a face, in the face's frame, as
    // if the click there had begun it; the rest of the drag and the steps after are the drawing's, and the mode ends with the
    // shape made or dropped - the magnet has the mouse again.
    void drawFrom(const CreateWhat& what, const DrawStart& start);
    bool magnetMode() const { return magnetMode_; } // the magnet or «Сустав» has the mouse
    bool createMode() const { return createMode_; }
    const CreateWhat& createWhat() const { return createWhat_; }
    // Joints drawn with both their frames and the gap between them (the solver's error).
    std::vector<PickHit> pickAll(const Ray& ray) const; // the picker's hits, the object of a filled picture under the ray before them (ViewportFills.cpp)
    uint32_t pickEntity(const Ray& ray, ke::Vector3* hit = nullptr) const;
    // A click: the nearest object under the cursor; a second click on the same spot (or Alt+click)
    // takes the next one behind it along the ray, and so on round. Emits entityClicked.
    uint32_t clickSelect(const QPointF& pos, bool next);
    void setHoveredEntity(uint32_t id);
    Gizmo& gizmo() { return gizmo_; }
    GizmoView gizmoView() const { return GizmoView{camera_, size()}; }
    // What the gizmo sits on: the selected object (visible = there is one that may be edited).
    void setGizmoTarget(bool visible, const ke::Vector3& position, const ke::Quaternion& rotation);
    bool gizmoShown() const { return gizmoVisible_ && gizmo_.mode() != GizmoMode::Select && !magnetMode_ && !createMode_; }
    // Keyboard transforms (G, Shift+R, Shift+S): see Gizmo.h.
    void startModal(GizmoMode m);
    void finishModal();
    void cancelModal();
    void cancelGizmoDrag(); // Esc or the right button during a handle drag: the object goes back

    // A joint's tie as the last paint drew it (ViewportJoints.cpp): its pin and where it takes its two bodies, on the
    // screen; a joint to the world has its second end at the pin.
    struct JointTie { uint32_t id; QPointF pin, a, b; bool grounded; QPointF bendA, bendB; }; // bend: where a tie meets a hinge's axis
    const std::vector<JointTie>& jointTies() const { return jointTies_; }
    // Lights and cameras drawn as wireframes (SceneMarkers.h), from the scene builder.
    void setSceneMarkers(std::vector<SceneMarker> markers) { markers_ = std::move(markers); update(); }
    const std::vector<SceneMarker>& sceneMarkers() const { return markers_; }
    // Looking through a camera of the scene: the view is that camera - its eye, its turn (roll too)
    // and its lens. Moving the view then moves the camera (lookThroughMoved). Off: the editor's own view comes back as it was.
    void setLookThrough(bool on, const ke::Vector3& eye, const ke::Vector3& forward, const ke::Vector3& up, float fovDeg,
                        float nearClip, float farClip);
    bool lookingThrough() const { return lookThrough_; }

    bool sunShadowDrawn() const { return sunShadowDrawn_; } // the last frame had a sun's shadow map
    // Shadows are drawn for at most this many lights a frame: each costs a render pass (a lamp six).
    static constexpr int kMaxShadowLights = 4;
    // The lights (indices into the snapshot's lights) that asked for a shadow and got none in the last
    // frame, because more than kMaxShadowLights were ticked.
    const std::vector<int>& lightsWithoutShadow() const { return shadowLess_; }

signals:
    void contactDemandChanged();
    void titleEnds(int x); // where the scene's name in the corner ends, when that changes: the camera list stands beside it
    void stereoPair(quint64 ticket, QImage left, QImage right, double ms); // a pair asked for by requestStereo, from a frame of the window: connect it queued
    void grabStarted(int body, ke::Vector3 point);    // play: the left button took a body (its engine index)
    void grabMoved(ke::Vector3 target);
    void grabReleased();
    void impulseRequested(uint32_t object, ke::Vector3 point, ke::Vector3 impulse);
    void goalDragged(uint32_t goal, ke::Vector3 position, ke::Quaternion turn, bool end); // play: the mouse drags an IK goal (GoalTool)
    void bodyClicked(int body);                       // play: left click on a body (index into the frame's bodies)
    void followChanged(uint32_t body);                // setFollow: the body the camera follows when the world plays (0: none)
    void sensorClicked(uint32_t id);                  // playing: left click on a sensor's glyph
    void entityClicked(uint32_t id);                  // edit mode: a click selected this object (0: empty space); play: a see-through goal clicked
    void entityHovered(uint32_t id);                  // edit mode: the object under the mouse changed
    void gizmoStarted();                              // a handle, a Shift+drag or a keyboard transform began
    void gizmoMoved(const GizmoPose& pose);           // where it has taken the object so far
    void gizmoFinished();                             // confirmed: one step of the undo history
    void gizmoCancelled();                            // Esc / right button: put the object back
    void shapeHandleDragged(int index, ke::Vector3 point, int phase); // a point taken: 0 pressed, 1 moved, 2 released, 3 Esc
    void toolClicked(const QString& op, ke::Vector3 point, ke::Vector3 normal, uint32_t object); // a plugin's tool used
    void toolDragged(const QString& op, ke::Vector3 point, ke::Vector3 normal, uint32_t object, ke::Vector3 to, uint32_t toObject);
    void pluginToolChanged(const QString& op); // its tool taken or left (empty)
    void cloneDragStarted();                          // Shift was held when the handle drag began
    void cloneDragFinished(QPointF pos);              // ... and it ended here: ask how many copies
    void editContextMenu(QPointF pos);                // edit mode: a right click without a drag
    void entityToggled(uint32_t id);                  // edit mode: Shift / Ctrl + click on an object
    void boxSelected(QRectF rect, Qt::KeyboardModifiers modifiers); // edit mode: the selection box, released
    void frameSelectedRequested();                    // edit mode: a double click (F)
    void creationModeChanged();
    void hintChanged(QString hint);                   // what the buttons and keys do now changed
    // Looking through a camera, the view was moved (orbit, pan, zoom, fly, an axis view): the camera goes there.
    void lookThroughMoved(ke::Vector3 eye, ke::Vector3 forward, ke::Vector3 up);
    // The GPU / driver cannot do OpenGL 3.0: the window offers a restart in software mode.
    void openGLUnsupported(QString renderer);
    // The lights left without a shadow changed (indices into the snapshot's lights; empty: none).
    void shadowsLeftOut(std::vector<int> lights);
    // The magnet: the mouse moved with no button; the left button pressed (Ctrl: connect two shapes),
    // dragged, released; a key of the magnet (1-8 a ready link, 0 the suggested one, A the axis, Tab
    // flip, M mirror, Esc out).
    void magnetMoved(QPointF pos);
    void magnetPressed(QPointF pos, Qt::KeyboardModifiers modifiers);
    void magnetDragged(QPointF pos);
    void magnetReleased(QPointF pos);
    void magnetKey(int key);
    // Making things: one is drawn - a shape's centre (standing on the surface), size and its own y (`axis`: up, or the
    // normal of the face it was drawn on); a light's or a camera's place and the point it looks at.
    void created(CreateWhat what, ke::Vector3 position, ke::Vector3 size, ke::Vector3 target, ke::Vector3 axis);
    // Edit mode: an image file dropped on an object (ViewportTextureDrop.cpp) - its texture.
    void imageDropped(uint32_t id, QString file);
    void fileDropped(QString file); // a file the window opens (setOpensFile): a model, a robot (URDF)...
    // The Laboratory is open and the left button was clicked here (pressed and released within 4 px).
    void labClicked(QPointF pos);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    void enterEvent(QEnterEvent* e) override;
    void leaveEvent(QEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;
    void keyReleaseEvent(QKeyEvent* e) override;
    void focusOutEvent(QFocusEvent* e) override;
    bool event(QEvent* e) override; // a keyboard transform takes the keys its shortcuts would get
    void dragEnterEvent(QDragEnterEvent* e) override; // ViewportTextureDrop.cpp
    void dragMoveEvent(QDragMoveEvent* e) override;
    void dragLeaveEvent(QDragLeaveEvent* e) override;
    void dropEvent(QDropEvent* e) override;

private:
    struct Buffer {
        QOpenGLVertexArrayObject vao;
        QOpenGLBuffer vbo{QOpenGLBuffer::VertexBuffer};
        int count = 0;
    };
    // A body's mesh on the GPU: expanded triangles, smooth or faceted normals, a model's own colours.
    struct GpuMesh {
        std::unique_ptr<QOpenGLVertexArrayObject> vao;
        std::unique_ptr<QOpenGLBuffer> vbo;
        int count = 0;
        float radius = 0;   // the farthest vertex from the body's origin, m: the sphere that holds it
        bool slab = false;  // a large flat thing (a floor, a wall): it takes no part in fitting a sun's shadow map to what casts
        // A model with pictures of its own: its triangles in runs, one a material, each with its picture laid by UV
        // (a submesh). Empty: the mesh is drawn whole.
        struct Part { int first = 0, count = 0; ke::SurfaceTexture surface; };
        std::vector<Part> parts;
        // The mesh is held here too, so its address (the cache key) cannot be taken by a new mesh
        // while the entry exists; the entry is dropped once only the cache holds the mesh.
        std::shared_ptr<const ke::TriMesh> mesh;
    };
    struct ImageTexture { GLuint id = 0; qint64 stamp = 0; };

    void buildShaders();
    void buildMeshShader(const QString& slotKinds);
    void beginFrame();
    void setFrameState(int pixelsWide, int pixelsHigh);   // the viewport and the GL state a frame is drawn with, nothing cleared
    void beginFrameSized(int pixelsWide, int pixelsHigh); // the GL state of a frame, for a target of this size
    void prepareScene();                                  // the frame's meshes, shadow maps and shader before anything is drawn
    // One eye into the cached target (the context current, the scene prepared): what a camera films, no overlays and no editor marks,
    // rows from the top; with `depth` the distance of every pixel along the eye's axis, metres (0: nothing) - the renderer's truth, for
    // the one who verifies.
    QImage drawEye(const ke::Vector3& eye, const ke::Vector3& forward, const ke::Vector3& up, const QMatrix4x4& lens, int w, int h, std::vector<float>* depth);
    std::shared_ptr<const ke::Frame> shadowsOf_; // the frame the shadow maps in the slots were drawn for
    std::unique_ptr<QOpenGLFramebufferObject> eyeTarget_; // the camera's picture is drawn into this one, kept between passes
    void paintEye(const ke::Vector3& eye, const ke::Vector3& forward, const ke::Vector3& up, const QMatrix4x4& lens, int w, int h); // into eyeTarget_; lens: the projection
    const ke::SensorVis* dots_ = nullptr; // the stereo camera whose eyes are being drawn, when its projector is on: paintEye lights the scene with its dots
    // The GPU-resident pair's targets (renderStereoOnGpu), kept: the network's input planes of each eye and the answer, with the shader that fills them.
    struct GpuPair {
        int width = 0, height = 0;
        GLuint input[2] = {0, 0}, inputFbo[2] = {0, 0}, disparity = 0;
        std::unique_ptr<QOpenGLShaderProgram> normalise;
    } gpuPair_;
    void ensureGpuPair(int w, int h);
    // The live pair (requestStereo): the sensor asked for, whether it is waiting to be drawn or drawn and waiting for the card, a buffer and a fence each eye.
    struct LivePair {
        bool requested = false, waiting = false;
        int width = 0, height = 0;
        quint64 ticket = 0, drawn = 0;
        double ms = 0;
        ke::SensorVis sensor;
        GLuint buffer[2] = {0, 0};
        GLsync fence[2] = {nullptr, nullptr};
        bool truth = false, drawnTruth = false; // asked for / read with the pair in flight
        GLuint depthBuffer = 0;                 // the left eye's depth, four bytes a pixel
        std::vector<float> depth;               // the last collected, till taken
    } livePair_;
    static void depthMetres(const float* raw, int w, int h, std::vector<float>& out); // GL's depth (rows from the bottom) to metres along the axis, rows from the top
    quint64 stereoTickets_ = 0;
    void stepLivePair();
    GLuint glVaoForNormalise_ = 0;
    GLsync gpuFence_ = nullptr; // the last GPU-resident pass's end: the next is not started before it (`busy`)
    void drawBackground();
    void drawFloor(const QMatrix4x4& vp);
    void drawLines(const std::vector<float>& data, GLenum mode, const QMatrix4x4& vp, const QVector4D& color,
                   bool vertexOpacity = false);
    // Line pairs `pixels` wide: each a band of two triangles facing the eye (a GL line is one pixel), smoothed by multisampling.
    void drawThick(const std::vector<float>& segments, const QMatrix4x4& vp, const QVector4D& color, float pixels,
                   bool vertexOpacity = false);
    GpuMesh& gpuMesh(const std::shared_ptr<const ke::TriMesh>& m, bool smooth);
    void pruneMeshCache(); // needs the GL context current (paintGL)
    void setSurfaceTexture(const ke::SurfaceTexture& texture);
    GLuint imageTexture(const QString& file);
    void releaseImageTextures();
    bool showBody(const ke::Frame::Body& body, bool sensor) const;
    void drawBodies(const QMatrix4x4& view, const QMatrix4x4& proj, bool sensor);
    void drawSeeThrough(const QMatrix4x4& view, const QMatrix4x4& proj, bool sensor);
    void drawWire(const QMatrix4x4& vp, bool sensor);
    void drawOverlays3D(const QMatrix4x4& vp);
    void drawDebugProbe(const QMatrix4x4& vp); // the probe's lines and points
    // Silhouette outlines: selection (orange), hover (faint white), geometry without a role (fainter).
    void drawHighlight(const QMatrix4x4& vp);
    void drawGlow(const QMatrix4x4& vp); // view_draw {object, glow}: the objects' halos
    bool ensureMaskTarget(int w, int h);
    void buildMaskTriangles();
    void appendBodyTriangles(const ke::Frame::Body& b, std::vector<float>& out) const;
    void drawGizmo(const QMatrix4x4& vp);
    void drawJoints(const QMatrix4x4& vp);
    void drawSensors(const QMatrix4x4& vp);
    void drawSensorSignals(const QMatrix4x4& vp);
    void drawGhosts(const QMatrix4x4& vp); // what a click would make: the magnet's link, the shape being drawn
    // ViewportLights.cpp: the wireframes of lights and cameras, the view through a camera, the lights.
    void drawSceneMarkers(const QMatrix4x4& vp);
    void syncLookThrough();                    // the view moved while looking through: say where to
    void applySceneLights(const QMatrix4x4& view); // the mesh shader's lights for this frame
    // ViewportShadows.cpp: the shadow maps of the lights with "Отбрасывает тени" ticked.
    void renderShadows();                      // choose the lights, draw their maps
    std::vector<int> pickShadowLights(std::vector<int>& without) const;
    bool renderDepthMap(int slot, const ke::Frame::LightInfo& light);
    bool renderDistanceCube(int slot, const ke::Frame::LightInfo& light);
    bool ensureDepthMap(int slot);
    bool ensureDistanceCube(int slot);
    void drawShadowCasters(QOpenGLShaderProgram& program);
    void bindShadowMaps(const QMatrix4x4& view); // the maps and their matrices, into the mesh shader
    void releaseShadowMaps();
    int depthMapSize() const; // a sun's or a spotlight's map, texels a side: fine on a card, coarse on the processor
    void drawEditLabel(class QPainter& p); // the live amount of a drag next to the cursor
    bool modalKey(QKeyEvent* e);
    void dragKey(QKeyEvent* e);        // X / Y / Z during a handle drag
    bool flyKey(QKeyEvent* e, bool down);
    void flyTick();
    void stopFlying();
    bool navPress(QMouseEvent* e);     // the navigation cube takes the press
    void updateHint();
    void drawSelectionBox(class QPainter& p);
    void drawShapeHandles(class QPainter& p);
    // A drawing's leader line to its part, from the reference line under `label` (its words' or picture's box on screen).
    void paintLeader(class QPainter& p, const Drawing& d, const QRectF& label) const;
    // The callouts placed aside, laid out for this frame as a drawing's notes are (boundary labeling): two columns, left and
    // right of their points, each callout on its point's side and in its point's order from the top - so no two leaders
    // cross - spread apart so that none overlaps. Their places on the screen, by key.
    void arrangeCallouts(class QPainter& p);
    bool leaderAnchor(const Drawing& d, QPointF& out) const; // the point of the part a leader goes to, on the screen
    std::map<QString, QRectF> calloutAt_;
    std::map<QString, QPointF> calloutShown_; // where each was drawn last: it glides from there
    std::map<QString, bool> calloutLeft_;     // the side each is on: kept until its point is well past the middle
    std::vector<QString> calloutOrder_[2];    // each column's order from the top: kept until a point is well past its neighbour
    QElapsedTimer calloutClock_;
    void modalDrag(); // the keyboard changed the transform: recompute it at the cursor
    bool playHandleAt(const QPointF& pos) const; // play: a press there takes the gizmo's handle
    uint32_t pickHandle(const Ray& ray, float& distance) const; // play: a see-through goal on the ray (0: none)
    ViewportTool& toolFor(Qt::MouseButton button, const QPointF& pos);
    void drawOverlay();
    void drawAxesAndHints(class QPainter& p);
    void drawPlayFrame(class QPainter& p);  // ViewportPlay.cpp
    void drawOrbitPivot(class QPainter& p);
    void drawContactDots(class QPainter& p);
    void drawProbeLabels(class QPainter& p);
    void drawLabMarker(class QPainter& p);     // ViewportLab.cpp
    void drawColliderGuides(const QMatrix4x4& vp);
    void drawPaths(const QMatrix4x4& vp);
    void drawGoalDrops(const QMatrix4x4& vp); // a plumb line from each IK goal to what is under it
    static constexpr size_t kContactDotsMost = 3000; // more contacts than this: no dots
    void countFrame(qint64 paintNs);
    void recordFrameInterval();
    void beginGpuFrame();  // ViewportGpuClock.cpp: the finished frames' GPU times read, this frame's first mark
    void markGpuShadows(); // after the shadow pass
    void endGpuFrame();
    void releaseGpuClock(); // its queries, while the context is current
    void drawHud(QPainter& p);
    void updateBodyOrbit();
    static QMatrix4x4 modelMatrix(const ke::Frame::Body& b); // the body's pose: its mesh into the world
    QMatrix4x4 viewMatrix() const { return camera_.view(); }
    QMatrix4x4 projMatrix() const { return camera_.projection(float(width()) / std::max(1, height())); }

    std::shared_ptr<const ke::Frame> snap_;
    struct Layout {
        Offsets from, to, current;
        std::shared_ptr<const ke::Frame> frame;
        std::optional<OrbitCamera> home;
        QElapsedTimer clock;
        double seconds = 0;
        bool guides = false;
    } layout_;
    void stepLayout();
    void drawLayoutGuides(const QMatrix4x4& vp);
    uint64_t snapSerial_ = 0; // every snapshot gets a new serial: the outline mask is rebuilt once per snapshot

    QOpenGLShaderProgram meshProg_, lineProg_, bgProg_, outlineProg_, shadowProg_, distanceProg_;
    Buffer bg_, lines_;
    std::map<std::pair<const ke::TriMesh*, bool>, GpuMesh> meshCache_; // by mesh and smooth
    std::map<const ke::TriMesh*, std::pair<std::shared_ptr<const ke::TriMesh>, std::vector<float>>> wireCache_; // featureEdges, the mesh held so its address is not reused
    std::map<QString, ImageTexture> imageTextures_;
    std::vector<const ke::Frame::Body*> seeThrough_; // reused every frame

    QString renderer_;   // OpenGL renderer (GPU name, or llvmpipe on the CPU)
    bool glOk_ = true;   // OpenGL 3.0 or newer available
    RenderQuality quality_ = RenderQuality::Quick;
    PostChain post_;
    // A camera's lens over the view looked through it (ViewportLens.cpp): the frame drawn wider by an ideal lens into its own
    // target, then each window pixel taken through the lens (shaders/lens.frag). Off: an ideal camera, drawn straight.
    struct LensView {
        ke::LensDistortion model;          // the lens of the camera looked through (ideal: none)
        bool on = false;                   // looking through a camera whose lens bends
        unsigned fbo = 0, tex = 0, depth = 0;
        int w = 0, h = 0;
        std::unique_ptr<QOpenGLShaderProgram> program;
        unsigned vao = 0;
        float fs = 0, fw = 0;              // the camera's focal length in window pixels, and the wide drawing's (this frame)
        float fold = 1e6f;                 // where the lens folds back, as the ray's tangent: no ray beyond (LensDistortion::foldRadius)
        float frameX = 0, frameY = 0;      // the camera's picture's half extent on the plane z = 1 (its pixels over its focal length)
        float savedFov = 0;
    } lens_;
    unsigned frameTarget() { return lens_.on && lens_.fbo ? lens_.fbo : defaultFramebufferObject(); } // where this frame is drawn
    bool lensBegin(int w, int h);  // the wide drawing bound and the camera's lens widened; false: drawn straight
    void lensFinish(int w, int h); // the window's pixels taken through the lens
    QString glslHeader_; // "#version 330 core" on 3.3 core contexts, "#version 130" on 3.0
    OrbitCamera camera_;
    OrbitCamera sceneOrbit_, bodyOrbit_;
    uint32_t followedBody_ = 0;
    uint32_t followWish_ = 0; // setFollow: followed whenever the world plays
    bool bodyOrbitSaved_ = false;
    bool chase_ = false;
    double chaseTime_ = -1;     // the world's time of the last frame the chase moved on (-1: start anew)
    double chaseTouched_ = 0;   // when the mouse last turned the orbit [s of the world]
    float chaseYaw_ = 0;        // the yaw the chase left: another one next frame - the mouse turned it
    float chaseNose_ = 0;       // the yaw behind the body's nose last frame: how fast it turns by itself
    QVector3D chaseCentre_, chaseVelocity_; // the body's centre last frame, its velocity smoothed

    CameraTool cameraTool_;
    GrabTool grabTool_;
    GoalTool goalTool_;
    EditTool editTool_;
    MagnetTool magnetTool_;
    CreateTool createTool_;
    bool magnetMode_ = false, createMode_ = false;
    CreateWhat createWhat_;
    std::vector<LineLayer> magnetLayers_;
    ViewportTool* grabbed_ = nullptr; // tool that received the press, keeps the drag
    bool framedOnce_ = false;
    std::string lastSceneName_;    // the scene is framed again when another one is loaded
    ke::AABB focusBox_;            // what to frame when valid (the builder's objects)
    std::vector<int> highlight_;   // bodies outlined as selected
    uint32_t selectedJoint_ = 0;   // the joint selected: its glyph detailed
    SensorSignals sensorSignals_;
    size_t signalRays_ = 0, signalHits_ = 0, signalBeams_ = 0;
    bool signalsShown_ = true;
    DebugLayers debugLayers_;
    uint32_t selectedSensor_ = 0;  // the sensor selected (or the eyes of the housing selected): its glyph's numbers
    uint32_t throughSensor_ = 0;   // the camera sensor looked through: not drawn (its lens's grid alone when throughGrid_)
    bool throughGrid_ = false;
    QString throughNumbers_;       // its angle, pixels, focus and lens, in the corner
    std::vector<struct SensorWord> sensorWords_; // those numbers, written over the view after the frame
    std::vector<int> hoverBodies_, ghostBodies_;
    bool overlayVisible_ = true, marksVisible_ = true, gizmoHidden_ = false, agentDriving_ = false, cardsShown_ = true, labelsShown_ = true;
    QColor runFrame_;                   // the frame round the view while the scene runs (invalid: none)
    std::vector<char> unpickable_;          // per body: the mouse passes through
    std::vector<float> colliderGuides_;     // x y z state per point, two points a segment
    std::vector<ShapeHandle> handles_;      // the collider mode's points
    int hoveredHandle_ = -1;
    std::vector<float> guidesByState_[3];   // the same lines sorted by state: one colour per draw
    std::vector<float> pathLines_;
    std::vector<LineLayer> graphLayers_;
    std::set<uint32_t> rawLidars_;
    std::map<QString, Drawing> drawings_;
    PluginTool pluginTool_;
    QString toolOp_, toolLabel_;
    bool toolDrags_ = false;
    void drawToolDrag(class QPainter& p);
    void drawOverlayLines(const QMatrix4x4& vp);
    void drawOverlayMarks(QPainter& p);
    void drawOverlayFills(QPainter& p); // ViewportFills.cpp
    void drawJointTies(QPainter& p);    // ViewportJoints.cpp: each joint's tie from its two bodies to its pin
    bool objectPose(uint32_t id, ke::Vector3& position, ke::Quaternion& rotation) const;
    struct FillDrawn { QString key; uint32_t object; QPolygonF box; ke::Vector3 anchor; };
    std::vector<FillDrawn> fillsDrawn_; // by the last paint, in the order drawn
    std::vector<JointTie> jointTies_;   // by the last paint
    std::function<bool(uint32_t, ke::Vector3&, ke::Quaternion&)> objectPose_;
    QString draggedImage_;                  // an image file being dragged over the view
    QString draggedFile_;                   // ... or a file the window opens
    std::function<bool(const QString&)> opensFile_;
    bool labInspect_ = false;               // the Laboratory is open: clicks are reported (labClicked)
    bool labMarker_ = false;                // the ring round what the Laboratory's card shows
    ke::Vector3 labMarkerAt_{0.0f};
    QPointF labPress_;                      // where the left button went down, to tell a click from a drag
    bool labPressed_ = false;
    ControlScheme scheme_ = ControlScheme::Simple;
    NavCube navCube_;
    int navHover_ = NavCube::kOutside, navPressHit_ = NavCube::kOutside;
    bool navPressed_ = false, navDragged_ = false;
    QPoint navLast_;
    bool rightHeld_ = false, flew_ = false; // the right button is down; W A S D were used during it
    std::set<int> flyKeys_;
    QTimer* flyTimer_ = nullptr;
    struct Glide {
        QVector3D target[2];
        float distance[2] = {0, 0}, yaw[2] = {0, 0}, pitch[2] = {0, 0}, seconds = 0, orbit = 0;
        double last = 0;
        bool landed = false; // put exactly at the end: a slow frame may come after the glide's time is up
        QElapsedTimer clock;
    } glide_;
    QTimer* glideTimer_ = nullptr;
    void glideTick();
    QElapsedTimer flyClock_;
    QString lastHint_;
    QString magnetLabel_; // «Сустав»'s step, by the cursor (drawEditLabel)
    Qt::KeyboardModifiers mouseKeys_;
    QPointF magnetLabelAt_{-1, -1};
    bool editMode_ = false, gizmoVisible_ = false;
    Gizmo gizmo_;
    std::vector<GizmoPiece> gizmoPieces_; // reused every frame: drawing the gizmo allocates nothing
    std::function<std::vector<PickHit>(const Ray&)> picker_;
    uint32_t hoveredEntity_ = 0;
    QPointF lastMouse_;
    QString typed_; // the number typed during a keyboard transform
    bool playFrame_ = false;   // the play mode's frame round the view
    bool orbiting_ = false;    // the camera orbits: the pivot is marked
    QVector3D orbitPivot_;
    std::vector<SceneMarker> markers_;
    std::vector<float> markerSolid_, markerFaint_; // reused every frame
    bool lookThrough_ = false;
    OrbitCamera editorCamera_;                 // the editor's own view while looking through a camera
    QVector3D lookEye_, lookForward_, lookUp_; // the view as last set or reported (moves are the difference)
    // Shadows: one slot per light that casts one this frame (ViewportShadows.cpp).
    struct ShadowMap {
        int light = -1;                   // which of the snapshot's lights (-1: the slot is unused)
        bool cube = false;                // a lamp: a cube of distances; a sun or a spotlight: a depth map
        QMatrix4x4 viewProj;              // world -> the light's clip space (sun, spotlight)
        float nearClip = 0, farClip = 0;  // a spotlight's lens (0 0 for a sun); a lamp's reach in farClip
        ke::Vector3 lampAt;               // a lamp's position
        GLuint fbo = 0, depth = 0;        // the depth map
        GLuint cubeFbo = 0, cubeTex = 0, cubeDepth = 0; // the cube of distances and its depth buffer
            float texelWorld = 0; // a sun's map: one texel in metres; a spotlight's: one texel in metres at a metre from the light (the shader scales it by the distance)
    };
    ShadowMap shadowMaps_[kMaxShadowLights];
    std::vector<int> shadowLess_;              // ticked, but over the budget in the last frame
    bool sunShadowDrawn_ = false;
    QString meshSlots_;                        // the shadow slots compiled into the mesh shader (M map, C cube, - none)
    // The outline mask: an offscreen target the outlined objects are drawn into, and their triangles
    // in world space (selected, hovered, without a role), rebuilt only when the scene or the lists change.
    GLuint maskFbo_ = 0, maskTex_ = 0;
    int maskW_ = 0, maskH_ = 0;
    std::vector<float> maskTriangles_[3];
    uint64_t maskSerial_ = ~0ull;
    std::vector<int> maskLists_[3];
    // Cycling through the objects on one ray: the last click and what it found.
    QPointF lastClickPos_;
    QElapsedTimer lastClickTime_;
    QMatrix4x4 lastClickView_;
    std::vector<uint32_t> lastClickHits_;
    int lastClickIndex_ = -1;

    // fps
    QElapsedTimer rateClock_;
    uint64_t physicsFrame_ = 0;
    double physicsHz_ = 0;
    int fpsFrames_ = 0;
    float fps_ = 0, paintMs_ = 0;
    qint64 paintNs_ = 0;
    QElapsedTimer frameClock_;                  // since the last painted frame
    std::array<float, 120> frameMs_{};          // the last 120 frames' intervals, a ring
    size_t frameAt_ = 0, frameCount_ = 0;
    bool showHud_ = false; // F3: off at first - a corner of numbers was noise to a newcomer
    double realtime_ = 0, sceneAtSecond_ = -1;  // the scene's time when the last second began
    class QOpenGLTimeMonitor* gpuClock_[2] = {}; // two frames' marks in turn: one read while the other records
    bool gpuPending_[2] = {};
    int gpuAt_ = 0;
    int titleEnd_ = -1;     // where the scene's name ended when last drawn (titleEnds)
    bool gpuTimed_ = false;                      // this frame records marks
    float gpuMs_ = -1, gpuShadowMs_ = -1;
};
