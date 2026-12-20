#pragma once
// The «Стерео» panel: what a stereo camera of the scene sees - its left picture, its right one, and the depth a matcher finds from the two,
// as a heat map - in a dock beside the inspector. The window draws the pair with its own renderer at the sensor's size - the live panel's pair with one of the window's frames and collected by a later one (Viewport::requestStereo), so nothing waits for the card;
// a matcher of src/devices (the first of the table: OpenCV's SGBM and WLS) gives the disparity on a worker thread, so the window is never held by
// it; the same worker turns the disparity into a distance (Z = f B / d) and the distance into a colour on the «turbo» scale and gives the pictures the size they are painted at, so the window's
// thread only paints them. The depth is the matcher's
// estimate, what a robot may read. «Истина» (off by default) adds, for the one who verifies, the renderer's true depth of the left eye - read back with the pair, the
// same way - and where the estimate is off by more than 2 %: what the panel shows a person, never a robot's input.
#include "devices/StereoMatcher.h"
#include "scene/Visuals.h"
#include "sim/Frame.h"

#include <QElapsedTimer>
#include <QImage>
#include <QWidget>

#include <atomic>
#include <memory>
#include <optional>
#include <set>
#include <vector>

class Viewport;
class SceneBuilder;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QTimer;

class StereoView; // the widget that paints the pictures (StereoPanel.cpp)

// The scale a camera's depth is coloured on: the fixed one, or (fit) the one fitted to what the camera saw last, moving a quarter of the way to each new picture's.
struct DepthScale { bool fit = true, fitted = false; float near = 0.5f, far = 6.0f; bool grayscale = false; };

class StereoPanel : public QWidget {
    Q_OBJECT
public:
    StereoPanel(Viewport* view, SceneBuilder* builder, QWidget* parent = nullptr);
    ~StereoPanel() override;

    // One pass now, for the panel's timer and for the tests: the pair of the stereo sensor `sensor` (0: the selected one, else the first) drawn
    // and matched here, shown. False and `why` when the scene has no stereo camera or no matcher is built in.
    bool refreshNow(int sensor, QString* why = nullptr);
    // One GPU-resident pass now, for the tests (see gpuPass); `ran` tells whether the matcher has that way at all.
    bool gpuPassNow(int sensor, QString* why = nullptr) { return gpuPass(sensor, why); }
    // The newest result as the panel shows it (for the self-test: what the picture was made from).
    const ke::DisparityMap& disparity() const { return disparity_; }
    double focalPixels() const { return focal_; }
    double baseline() const { return baseline_; }
    QImage grabPicture(); // the GL widget's picture as it is on the screen (the panel's own three views)
    double renderMs() const { return renderMs_; }
    int passes() const { return passes_; } // how many results the panel has shown
    double matchMs() const { return matchMs_; }
    // Where a live pass spends its time, the last one, ms: drawing the pair (the window's thread), turning it grey and the matcher (the worker), showing the result (the window's thread).
    struct Stages { double draw = 0, grey = 0, match = 0, show = 0; };
    Stages stages() const { return stages_; }
    void setRange(double nearMeters, double farMeters);
    // Who computes the depth: a matcher of the table by its word (stereoMatchers()); false when there is none such. For a network, the model file.
    bool chooseMatcher(const QString& word);
    void chooseModel(const QString& file);
    void showEyes(bool on); // the two pictures above the depth (off by default)
    void showTruth(bool on); // the true depth and the estimate's error beside the depth (off by default)
    bool truthShown() const;
    void setGrayscale(bool on); // View and graph thumbnails only. Depth stays in metres.
    bool grayscale() const;
    double fps() const { return fps_; }       // passes shown a second
    double within() const { return within_; } // of the last pass with the truth: the share of estimated pixels within 2 % of the true depth; -1 none yet
    bool chooseEngine(const QString& word); // the inference engine that runs the model: its word (inferenceEngines()), "" - by the file's extension
    QString matcherWord() const;
    QString modelFile() const { return model_; }
    // sensor_watch: a plain matcher word or an absolute path. Listing reads recipes, never network weights.
    static QStringList stereoFiles(const QString& directory);
    QStringList depthSources() const;
    QString depthSource() const;
    QString engineWord() const;
    bool selectDepthSource(const QString& source, const QString& engine, QString& error);
    size_t rows() const; // the cameras on the panel now, a row each
    bool serves(uint32_t sensor) const; // the one rule of what the panel shows: a stereo camera of the scene whose output is on (SensorObject::depth)
    int pickedSensor() const; // the camera the panel serves first: the selected one, else the first; 0 when it serves none
    // The graph shares the viewport's stereo renderer and the panel's matched depth and scale.
    void setGraphCameras(std::set<uint32_t> ids) { graphCameras_ = std::move(ids); }
    bool drawGraphDepth(QPainter& painter, uint32_t sensor, const QRect& rect) const;
    void setInspectorCameras(std::set<uint32_t> ids);
    bool drawInspector(QPainter& painter, uint32_t sensor, const QRect& rect) const;

signals:
    void graphDepthChanged();
    void grayscaleRequested(bool on);
    void depthRequested(const QString& source, const QString& engine);
    void saveRequested(int sensor); // «Сохранить кадр…»: the window asks where to put the pair (sensor_frame) of this camera

private:
    struct Job {
        QImage left, right;
        ke::SensorVis sensor;
        double focal = 0, baseline = 0, greyMs = 0;
        QImage depth; // the depth coloured, by the worker (a pass done whole here has none yet: shown() makes it)
        std::vector<float> truth; // the left eye's true depth (requestStereo's truth), m; empty without it
        QImage truthDepth, error; // coloured by the worker: the truth on the depth's scale, the estimate's error
        double within = -1, dense = 0; // estimated pixels within 2 % of the truth, of those with an estimate; estimated of those with a truth
        QSize cell;   // the size the panel paints a picture at, when it is known: the worker scales the pictures to it, the window's thread only copies them
        DepthScale scale;
    };
    bool capture(int sensor, Job& job, QString* why); // the pair drawn whole, here and now (refreshNow)
    const ke::SensorVis* pick(const ke::Frame& frame, int sensor) const; // the stereo sensor asked for (0: the selected one, else the first), or null
    // The live pair: asked of the window for a camera (Viewport::requestStereo), which draws it with one of its frames and collects it with a later one; it arrives here (pairArrived) and goes
    // to the worker.
    bool beginPair(int sensor, QString* why);
    void pairArrived(quint64 ticket, QImage left, QImage right, double ms);
    bool pairing_ = false;
    Job pair_;
    quint64 pairTicket_ = 0;
    // The GPU-resident pass (StereoPanel.cpp): true when it ran or let the frame go (the card is busy), false when the way of the processor is to be taken.
    bool gpuPass(int sensor, QString* why);
    ke::StereoMatcher::GpuInput gpuInput_;
    // Each frame of the scene is taken once by every camera served, in turn; a scene that stands still is shown whole, then the panel waits for a newer frame.
    std::set<uint32_t> served_;
    std::set<uint32_t> graphCameras_;
    std::set<uint32_t> inspectorCameras_;
    uint32_t lastCamera_ = 0;
    std::vector<uint32_t> servedCameras(const ke::Frame& frame) const; // the cameras in the frame that the panel serves, by id
    void took(const ke::Frame* frame, uint32_t sensor);               // `sensor` has had `frame`
    void saveClicked();                                                // «Сохранить…»: asks the window to save the camera in turn, or says why there is none
    QString titleOf(uint32_t sensor) const; // a sensor's name in the scene
    int gpu_ = 0; // of the current matcher: 0 not asked, 1 it has the GPU-resident way, 2 it has not
    bool gpuShown_ = false, gpuWhyShown_ = false;
    void matchAsync(Job job);
    void shown(Job& job, ke::DisparityMap disparity, double matchMs, const QString& matcher);
    void tick();
    void failed(const QString& why); // a pass that did not come out: said where the depth would be and in the status, the old depth gone

    Viewport* view_;
    SceneBuilder* builder_;
    StereoView* gl_ = nullptr;
    QLabel* status_ = nullptr;
    QCheckBox *live_ = nullptr, *eyes_ = nullptr, *truth_ = nullptr;
    QDoubleSpinBox *near_ = nullptr, *far_ = nullptr;
    QCheckBox* fit_ = nullptr; // each camera on a scale of its own, fitted to what it sees
    QCheckBox* gray_ = nullptr;
    QTimer* timer_ = nullptr;
    QComboBox *who_ = nullptr, *engine_ = nullptr;
    void refreshSources();
    void resetMatcher();
    QString model_; // the network's file, remembered between runs
    QString matcherKey_;
    std::shared_ptr<ke::StereoMatcher> matcher_; // one for the passes: a worker uses it alone, one pass at a time
    int matcherDisparities_ = 0;
    std::shared_ptr<ke::StereoMatcher> matcherFor(int disparities);
    std::atomic<bool> busy_{false};
    std::optional<Job> next_; // the pair drawn while the worker still matches the one before: a pipeline one deep, drawing and matching overlap
    const void* lastFrame_ = nullptr;
    ke::DisparityMap disparity_;
    double focal_ = 0, baseline_ = 0, renderMs_ = 0, matchMs_ = 0;
    int passes_ = 0;
    Stages stages_;
    QElapsedTimer fpsClock_, gpuClock_; // gpuClock_: since the last GPU-resident pass
    int fpsPasses_ = 0;
    double fps_ = 0, within_ = -1;
};
