// Read-only layer inspector. Samples come from the graph's simulation clock.
#pragma once
#include <QWidget>
#include <QJsonArray>
#include <QJsonObject>
#include <QMap>

class QLabel;
class QCheckBox;
class QComboBox;
class QTimer;

namespace graphui {
class NetworkView final : public QWidget {
    Q_OBJECT
public:
    explicit NetworkView(QWidget* parent);
    void sources(const QMap<int,QString>& nodes);
    void inspect(int id, const QString& title, const QJsonArray& sizes);
    void setWeightMode(const QString& mode);
    QJsonObject configure(const QJsonObject& options);
    void sample(const QJsonObject& frame, const QString& state);
    int node() const { return id_; }
    const QJsonArray& sizes() const { return sizes_; }
signals:
    void requested(int id);
    void optionsRequested(const QJsonObject& options);
    void visibleChanged();
private:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;
    class Canvas;
    class AttentionMap;
    AttentionMap* attentionMap_;
    QJsonArray attention_, weights_, stages_, kernels_;
    Canvas* canvas_;
    QComboBox* source_;
    QLabel *status_, *selection_, *zoom_;
    QCheckBox *freeze_, *allLinks_, *flow_;
    QWidget* weightBar_;
    QComboBox* mode_;
    QLabel *identity_, *step_, *legend_;
    QTimer* timer_;
    QJsonObject latest_;
    int tick_ = 0;
    int stage() const;
    double progress() const;
    void animate();
    void display(const QJsonObject& frame, const QString& state);
    int id_ = 0;
    QJsonArray sizes_, values_, inputs_, outputs_;
    int layer_ = 0, index_ = 0;
    QString channel(int layer, int index) const;
    void describe();
};
}
