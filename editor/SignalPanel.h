// A single scrollable inspector for stereo images and live graph output ports.
#pragma once

#include <QJsonObject>
#include <QPointer>
#include <QSet>
#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;
class QTimer;
class SceneBuilder;
class StereoPanel;
namespace graphui { struct Document; class Preview; }

class SignalPanel final : public QWidget {
    Q_OBJECT
public:
    explicit SignalPanel(SceneBuilder* scene);
    void setStereo(StereoPanel* stereo);
    void setGraph(const graphui::Document& doc);
    void sample(const graphui::Preview& graph);
    QJsonObject configure(const QJsonObject& args);

signals:
    void requested(const QJsonObject& args);
    void reading();
    void visibilityChanged();

private:
    struct Row {
        QString key, name, port, unit;
        int node = 0;
        uint32_t camera = 0;
        bool operator==(const Row& b) const {
            return key == b.key && name == b.name && port == b.port && unit == b.unit;
        }
    };
    void rebuild();
    void refresh();
    void showEvent(QShowEvent*) override;
    void hideEvent(QHideEvent*) override;
    SceneBuilder* scene_;
    QPointer<StereoPanel> stereo_;
    QComboBox* mode_;
    QLineEdit* filter_;
    QPushButton* back_;
    QLabel* detail_;
    QString focusKey_;
    int previousScroll_ = 0;
    QLabel* count_;
    QLabel* empty_;
    QListWidget* list_;
    QTimer* timer_;
    QList<Row> ports_, rows_;
    QSet<QString> favorites_;
    QList<int> visibleRows_;
    QList<QJsonValue> samples_;
};
