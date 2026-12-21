// Shared declarations for the graph dock, commands, painting and input.
#pragma once

#include "NodeGraphPanel.h"
#include "NodeGraphPreview.h"
#include "GraphOverlay.h"
#include "PlotPanel.h"
#include <QGraphicsView>
#include <QElapsedTimer>
#include <QPointer>
#include <QTimer>

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QTabBar;
class QTableWidget;
class QVBoxLayout;
class StereoPanel;
class SignalPanel;
class GraphScriptRows;

namespace graphui {
inline constexpr int widthNode = 192;
inline constexpr auto inspectorKey = "nodeGraph/inspectorVisible";
inline const QColor mint("#5bdeb6"), blue("#80bbff");
QIcon nodeIcon(const QString& type);
QString fieldTitle(const QString& key);
QString waveTitle(const QString& wave);
QString signalUnit(const QString& signal);
QRectF box(const Node& n);

struct Pin {
    int id = 0, index = 0;
    bool output = false;
    bool matches(int node, int at, bool out) const { return node == id && index == at && output == out; }
};

class Canvas final : public QGraphicsView {
public:
    Canvas(QMainWindow* owner, EditorOps* ops, QVBoxLayout* panel, SceneBuilder* scene, SimController* ctrl, PlotPanel* plots, ControllerKeys* keys, Viewport* view);
    void frame(int id = 0);

    void bindNetwork(NetworkView* panel);

private:
    EditorOps* ops_;
    SceneBuilder* scene_;
    SimController* ctrl_;
    PlotPanel* plots_;
    ControllerKeys* keys_;
    QPointer<Viewport> view_;
    QPointer<StereoPanel> stereo_;
    QPointer<SignalPanel> outputs_;
    GraphOverlay overlay_;
    QSet<int> shown3D_;
    int muted_ = 0; // Unpin hides the selected preview until the selection changes.
    struct Lines {
        QString key;
        std::vector<std::shared_ptr<PlotSeries>> series;
    };
    std::map<int, Lines> scopes_;
    QCheckBox* offset_;
    std::shared_ptr<Playback> run_;
    QString sceneFile_;
    QPushButton *remove_, *undo_, *redo_, *allPorts_;
    QPushButton* compact_;
    QWidget* inspector_;
    const QStringList pageNames_{"properties","node","graph"};
    QWidget* properties_;
    QTabBar* pageBar_;
    QLabel* sourceTitle_;
    QPlainTextEdit* sourceView_;
    int previewNode_ = -1;
    QToolButton* inspectorToggle_;
    QLabel* mount_;
    Focus focus_;
    QMap<int, Node> filtered_;
    QSet<int> selection_, movingIds_;
    QMap<int,int> owner_;
    QMap<Endpoint,int> inbound_, outbound_;
    QPushButton* group_;
    bool boxing_ = false, space_ = false;
    QPointF boxStart_;

    QSet<Endpoint> compatible_;
    const QMap<int, Node>& displayed() const { return filtered_; }
    int drop_ = 0;
    int mountDrop_ = 0;
    bool mountAllowed_ = false;
    QString priorHint_;
    bool numberEdit_ = false;
    bool frameOnShow_ = false;
    bool fitOnResize_ = false;
    QString beforeDrag_;
    QList<QPushButton*> fields_;
    QLabel* hint_;
    GraphScriptRows* scripts_;
    QPushButton *openCode_, *reloadCode_, *focusNode_;
    QPushButton* networkButton_;
    QMainWindow* main_;
    QPointer<NetworkView> network_;

    QCheckBox* enableCode_;
    QTimer codeTimer_;
    QMap<int,QPair<QString,bool>> permission_;
    QLineEdit* title_;
    QComboBox *type_, *object_;
    QTableWidget* table_;
    Document doc_;
    int lastFields_ = 0;
    Preview signals_;
    QTimer timer_;
    QElapsedTimer clock_;
    struct HistoryEntry { Document doc; bool tracesOnly; int pinId = 0; bool viewOnly = false; };
    QList<HistoryEntry> undoStack_, redoStack_;
    quint64 sceneEpoch_ = 0;
    int selected_ = 0;
    Pin dragging_, hover_;
    bool moving_ = false, panning_ = false;
    QPointF pointer_, dragOffset_;
    QPoint last_, preview_;

    void setInspectorVisible(bool on);
    void syncSource();
    QJsonArray selectionIds() const;
    void groupSelection();
    void updateProjection();

    void hideNetwork();
    void refreshNetwork();
    bool showNetwork(const Node& node, const QString& side = {});
    void updateNetwork();

    bool bound() const;
    QString sceneDraft() const;
    void storeDraft() const;
    static QString readCode(const QString& path);
    QString loadCode(Document& draft, int id, bool create = false, const QString& initial = {});
    void refreshCode();
    void openDraft(const QString& file);
    QMap<int, QString> objects(const QString& type) const;
    void showObjects(const Node& n);
    void readSamples();
    ke::Vector3 separation(int from, int to) const;
    void syncPlots();
    void flushPlots();
    void syncRun(int reloadId = 0);
    void updateTimer();
    void resizeEvent(QResizeEvent* event) override;
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;
    void resetGesture();
    void parameterFields(const Node& n);
    void drawSpatial();
    void syncSpatial(bool preview);
    void syncFocus();
    void sync();
    void changeField(int row, bool remove);
    void addField(const QString& op, const QString& label);

    void command(QJsonObject a);
    QString graphRevision() const;
    void commitGraph(Document draft, bool tracesOnly = false, int pinId = 0, bool viewOnly = false);
    QJsonObject compileGraph(const QJsonObject& args);
    void editAssembly();
    QJsonObject apply(const QJsonObject& a);
    QPoint nextNodePosition() const;
    void addNode();
    void addAt(QPoint pos);
    void deleteNode();

    Node shown(int id) const;
    int hit(QPointF point) const;
    int mountTarget(QPointF point) const;
    Pin pinAt(QPointF point) const;
    QString outputAt(const Node& n, QPointF at) const;
    void showSignal(const QString& key);
    void outputMenu(const Node& n, QPointF at, QPoint global);
    QPainterPath path(const Wire& w) const;
    void drawBackground(QPainter* p, const QRectF& area) override;
    void drawStereo(QPainter& p, const Node& n);
    void drawForeground(QPainter* p, const QRectF& area) override;
    void chooseMethod(const Node& n);
    const Wire* wireAt(QPointF at) const;
    bool viewportEvent(QEvent* event) override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    static bool focusShortcut(const QKeyEvent* event);
    static bool inspectorShortcut(const QKeyEvent* event);
    bool event(QEvent* e) override;
    void keyReleaseEvent(QKeyEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;
};
} // namespace graphui
