// The list owns metadata only. One delegate paints every visible camera and value.
#include "SignalPanel.h"

#include "EditorOps.h"
#include "NodeGraphPreview.h"
#include "SceneBuilder.h"
#include "StereoPanel.h"
#include "UiLanguage.h"

#include <QComboBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QScrollBar>
#include <QStyledItemDelegate>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>

namespace {
enum Role { Key = Qt::UserRole, Camera, Title, Port, Unit, Favorite, Reading, Expanded };
const QStringList modes{"all","cameras","values","favorites"};

class SignalList final : public QListWidget {
public:
    bool starPressed = false;
    void mousePressEvent(QMouseEvent* e) override {
        const auto pos = e->position().toPoint();
        const auto row = visualRect(indexAt(pos));
        starPressed = pos.x() >= row.right()-34 && pos.y() < row.top()+fontMetrics().height()+16;
        QListWidget::mousePressEvent(e);
    }
};

QString display(const QJsonValue& value) {
    if (value.isDouble()) return QString::number(value.toDouble(), 'g', 5);
    if (value.isBool()) return value.toBool() ? "1" : "0";
    if (value.isString()) return value.toString();
    if (value.isArray()) {
        QStringList parts;
        for (const auto& part : value.toArray()) parts << display(part);
        return parts.join("   ");
    }
    if (value.isObject()) {
        const auto v = value.toObject();
        if (v.contains("a") && v.contains("b") && v.contains("z"))
            return QString("A %1   B %2   Z %3").arg(display(v["a"]), display(v["b"]), display(v["z"]));
        if (v.contains("ranges")) {
            const auto ranges = v["ranges"].toArray();
            double nearest = -1;
            for (const auto& r : ranges)
                if (r.toDouble() > 0 && (nearest < 0 || r.toDouble() < nearest)) nearest = r.toDouble();
            return QString(uiText("Kinetica", "%1 лучей · мин. %2")).arg(ranges.size()).arg(nearest < 0 ? "—" : display(nearest));
        }
        return QString::fromUtf8(QJsonDocument(v).toJson(QJsonDocument::Compact));
    }
    return QStringLiteral("—");
}

class OutputDelegate final : public QStyledItemDelegate {
public:
    OutputDelegate(QListWidget* list, StereoPanel* stereo)
        : QStyledItemDelegate(list), list_(list), stereo_(stereo) {}

    QSize sizeHint(const QStyleOptionViewItem& opt, const QModelIndex& index) const override {
        const int line = std::max(19, opt.fontMetrics.height()+3);
        const int height = index.data(Camera).toUInt() ? line + 38 + std::clamp(list_->viewport()->width()*3/4, 180, 480)
            : index.data(Expanded).toBool() ? line * 3 + 50 : line * 2 + 12;
        return {100, height};
    }

    void paint(QPainter* p, const QStyleOptionViewItem& opt, const QModelIndex& index) const override {
        p->save();
        const QRect r = opt.rect.adjusted(1, 2, -1, -2);
        p->setClipRect(r, Qt::IntersectClip);
        const int line = std::max(19, opt.fontMetrics.height()+3);
        p->setRenderHint(QPainter::Antialiasing);
        p->setBrush(opt.state & QStyle::State_MouseOver ? QColor("#29384b") : QColor("#1b222c"));
        p->setPen(QColor("#354352"));
        p->drawRoundedRect(r, 5, 5);
        const QRect top(r.left()+10, r.top()+3, r.width()-40, line);
        const bool starred = index.data(Favorite).toBool();
        p->setPen(starred ? QColor("#ffd16c") : QColor("#8e9bab"));
        p->drawText(QRect(r.right()-27,top.y(),24,line), Qt::AlignCenter, starred ? "★" : "☆");
        p->setPen(QColor("#adbdce"));
        const auto title = index.data(Title).toString();
        p->drawText(top, Qt::AlignVCenter, opt.fontMetrics.elidedText(title, Qt::ElideMiddle, top.width()));
        const auto camera = index.data(Camera).toUInt();
        if (camera) {
            const QRect area = r.adjusted(8, line+7, -8, -5);
            if (!stereo_ || !stereo_->drawInspector(*p, camera, area)) {
                p->setPen(QColor("#8e9bab"));
                p->drawText(area, Qt::AlignCenter, uiText("Kinetica", "Нет кадра"));
            }
        } else {
            const QRect bottom = r.adjusted(10, line+3, -9, -3);
            const auto port = index.data(Port).toString();
            const QString unit = index.data(Unit).toString();
            const QString reading = index.data(Reading).toString();
            const auto text = reading.isEmpty() || reading == "—" ? QStringLiteral("—") :
                              reading + (unit.isEmpty() ? QString{} : " "+unit);
            const bool expanded = index.data(Expanded).toBool();
            const int space = expanded ? bottom.width() : std::min(int(bottom.width()*.43), opt.fontMetrics.horizontalAdvance(port)+8);
            p->setPen(QColor("#edf3fa"));
            auto label = bottom;
            if (expanded) label.setHeight(line+5);
            p->drawText(label, Qt::AlignVCenter, opt.fontMetrics.elidedText(port, Qt::ElideRight, space));
            p->setPen(QColor("#63dfcc"));
            if (expanded) {
                const auto area = bottom.adjusted(0,line+6,0,0);
                auto font = opt.font;
                font.setBold(true);
                font.setPixelSize(text.size() <= 14 ? line+10 : line-2);
                p->setFont(font);
                p->drawText(area,Qt::AlignVCenter | Qt::TextWrapAnywhere,text);
            } else {
                p->drawText(bottom, Qt::AlignVCenter | Qt::AlignRight,
                            opt.fontMetrics.elidedText(text, Qt::ElideRight, bottom.width()-space));
            }
        }
        p->restore();
    }
private:
    QListWidget* list_;
    QPointer<StereoPanel> stereo_;
};
} // namespace

SignalPanel::SignalPanel(SceneBuilder* scene) : scene_(scene) {
    setObjectName("signalPanel");
    setProperty("tabKey", "signals");
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 7, 6, 4);
    auto* bar = new QHBoxLayout;
    mode_ = new QComboBox;
    mode_->setObjectName("signalMode");
    mode_->addItems({uiText("Kinetica", "Все"), uiText("Kinetica", "Камеры"),
                     uiText("Kinetica", "Выходы"), uiText("Kinetica", "★ Избранное")});
    filter_ = new QLineEdit;
    filter_->setObjectName("signalSearch");
    filter_->setClearButtonEnabled(true);
    filter_->setPlaceholderText(uiText("Kinetica", "Имя, порт или номер"));
    back_ = new QPushButton(uiText("Kinetica", "← К списку"));
    back_->setObjectName("signalBack");
    detail_ = new QLabel;
    detail_->setStyleSheet("color: #81c9ff; font-weight: 600");
    count_ = new QLabel;
    bar->addWidget(mode_);
    bar->addWidget(filter_, 1);
    bar->addWidget(back_);
    bar->addWidget(detail_, 1);
    bar->addWidget(count_);
    layout->addLayout(bar);
    empty_ = new QLabel;
    empty_->setAlignment(Qt::AlignCenter);
    empty_->setWordWrap(true);
    layout->addWidget(empty_);
    auto* cards = new SignalList;
    list_ = cards;
    list_->setObjectName("signalList");
    list_->viewport()->setCursor(Qt::PointingHandCursor);
    list_->setMouseTracking(true);
    list_->setSelectionMode(QAbstractItemView::NoSelection);
    list_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    list_->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    list_->setResizeMode(QListView::Adjust);
    list_->setFrameShape(QFrame::NoFrame);
    list_->verticalScrollBar()->setSingleStep(26);
    layout->addWidget(list_, 1);
    timer_ = new QTimer(this);
    timer_->setInterval(100);
    connect(timer_, &QTimer::timeout, this, &SignalPanel::refresh);
    connect(list_->verticalScrollBar(), &QScrollBar::valueChanged, this, [this] { refresh(); });
    connect(filter_, &QLineEdit::textEdited, this, [this](const QString& text) { emit requested({{"text",text}}); });
    connect(mode_, &QComboBox::activated, this, [this](int i) { emit requested({{"mode",modes[i]}}); });
    connect(back_, &QPushButton::clicked, this, [this] { emit requested({{"key",""}}); });
    connect(list_, &QListWidget::itemClicked, this, [this,cards](QListWidgetItem* item) {
        const auto key = item->data(Key).toString();
        if (cards->starPressed) emit requested({{"key",key}, {"on",!item->data(Favorite).toBool()}});
        else if (focusKey_ != key) emit requested({{"key",key}});
    });
    connect(scene, &SceneBuilder::sceneFileChanged, this, [this] {
        favorites_.clear();
        focusKey_.clear();
        previousScroll_ = 0;
        filter_->clear();
        mode_->setCurrentIndex(0);
        rebuild();
    });
    connect(scene, &SceneBuilder::editSnapshot, this, [this] { rebuild(); });
}

void SignalPanel::setStereo(StereoPanel* stereo) {
    stereo_ = stereo;
    list_->setItemDelegate(new OutputDelegate(list_, stereo));
    rebuild();
}

void SignalPanel::setGraph(const graphui::Document& doc) {
    QList<Row> ports;
    for (const auto& n : doc.nodes) {
        if (n.type == "group" || n.type == "node" || n.type == "stereo") continue;
        for (int i = 0; i < n.outputs.size(); ++i) {
            if (!n.available(true, i)) continue;
            const auto& port = n.outputs[i];
            const auto channel = n.type == "scope" ? doc.outputChannel(n.id, i) : n.channel(true,i);
            ports.append({QString("node/%1/").arg(n.id)+port, n.name+"  #"+QString::number(n.id),
                          port, graphui::signalType(channel).unit, n.id});
        }
    }
    if (ports == ports_) return;
    ports_ = std::move(ports);
    rebuild();
}

QJsonObject SignalPanel::configure(const QJsonObject& a) {
    const auto mode = modes.indexOf(a["mode"].toString(modes[mode_->currentIndex()]));
    if (mode < 0) return EditorOps::error("unknown signals mode");
    if (a.contains("index") && (a["index"].toInt(-1) < 0 || a.contains("key")))
        return EditorOps::error("expected a non-negative index separate from key");
    if (a.contains("on") && !a.contains("key")) return EditorOps::error("missing signals key");
    const auto key = a["key"].toString();
    const bool focus = a.contains("key") && !a.contains("on");
    if (a.contains("key") && !(focus && key.isEmpty())) {
        const bool known = std::any_of(ports_.cbegin(),ports_.cend(),[&](const Row& r) {
            return r.key == key || (focus && key == QString("node/%1").arg(r.node));
        }) ||
            std::any_of(scene_->graph().sensors.begin(), scene_->graph().sensors.end(), [&](const auto& s) {
                return s.kind == ke::SensorKind::Stereo && s.depth && key == QString("camera/%1").arg(s.id);
            });
        if (!known) return EditorOps::error("unknown signals key");
    }
    if (a.contains("on")) {
        if (a["on"].toBool()) favorites_.insert(key);
        else favorites_.remove(key);
    }
    const auto oldFocus = focusKey_;
    if (focus) focusKey_ = key;
    else if (a.contains("mode") || a.contains("text")) focusKey_.clear();
    if (oldFocus.isEmpty() && !focusKey_.isEmpty()) previousScroll_ = list_->verticalScrollBar()->value();
    mode_->setCurrentIndex(mode);
    if (a.contains("text") && filter_->text() != a["text"].toString()) filter_->setText(a["text"].toString());
    rebuild();
    if (focusKey_ != oldFocus) {
        list_->doItemsLayout();
        list_->verticalScrollBar()->setValue(focusKey_.isEmpty() ? previousScroll_ : 0);
    }
    if (a.contains("index")) {
        const int index = a["index"].toInt();
        if (index >= list_->count()) return EditorOps::error("signals index out of range");
        list_->scrollToItem(list_->item(index), QAbstractItemView::PositionAtTop);
    }
    auto result = EditorOps::ok({{"mode",modes[mode]}, {"text",filter_->text()}, {"count",list_->count()}});
    if (!focusKey_.isEmpty()) result["key"] = focusKey_;
    return result;
}

void SignalPanel::rebuild() {
    QList<Row> next;
    const auto text = filter_->text().trimmed();
    const bool focused = !focusKey_.isEmpty();
    mode_->setVisible(!focused);
    filter_->setVisible(!focused);
    back_->setVisible(focused);
    detail_->setVisible(focused);
    if (focused) detail_->setText(focusKey_.startsWith("camera/") ? uiText("Kinetica","Стереокамера") :
        focusKey_.count('/') == 1 ? uiText("Kinetica","Выходы ноды") : uiText("Kinetica","Выходной сигнал"));
    const int mode = focused ? 0 : mode_->currentIndex();
    auto add = [&](Row row) {
        if (focused) {
            if (row.key == focusKey_ || (row.node && focusKey_ == QString("node/%1").arg(row.node)))
                next.append(std::move(row));
            return;
        }
        if (mode == 3 && !favorites_.contains(row.key)) return;
        if ((row.name+" "+row.port+" "+row.key).contains(text, Qt::CaseInsensitive)) next.append(std::move(row));
    };
    if (mode != 2) for (const auto& s : scene_->graph().sensors)
        if (s.kind == ke::SensorKind::Stereo && s.depth)
            add({QString("camera/%1").arg(s.id), QString::fromStdString(s.name)+QString("  #%1   ·   %2 × %3").arg(s.id).arg(s.width).arg(s.height),
                 {}, {}, 0, s.id});
    if (mode != 1) for (const auto& row : std::as_const(ports_)) add(row);
    count_->setText(QString::number(next.size()));
    empty_->setVisible(next.isEmpty());
    empty_->setText(mode == 3 ? uiText("Kinetica", "Нажмите ☆ у нужной камеры или выхода.") :
                               uiText("Kinetica", "Нет подходящих камер или выходов графа."));
    if (rows_ != next) {
        rows_ = std::move(next);
        const QSignalBlocker guard(list_->verticalScrollBar());
        list_->clear();
        for (const auto& r : std::as_const(rows_)) {
            auto* item = new QListWidgetItem(list_);
            item->setData(Key,r.key);
            item->setData(Title,r.name);
            item->setData(Camera,r.camera);
            item->setData(Port,r.port);
            item->setData(Unit,r.unit);
            item->setData(Qt::AccessibleTextRole,r.name+" "+r.port);
            item->setToolTip(r.name+"  "+r.port+"\n"+r.key);
        }
    }
    for (int i = 0; i < list_->count(); ++i) {
        list_->item(i)->setData(Expanded, focusKey_ == rows_[i].key);
        list_->item(i)->setData(Favorite, favorites_.contains(rows_[i].key));
    }
    refresh();
}

void SignalPanel::sample(const graphui::Preview& graph) {
    for (int i : std::as_const(visibleRows_)) {
        const auto& r = rows_.at(i);
        samples_.append(graph.sampled(r.node, r.port));
    }
}

void SignalPanel::refresh() {
    if (!isVisible() || !stereo_) return;
    std::set<uint32_t> cameras;
    visibleRows_.clear();
    const auto first = list_->indexAt(QPoint(2, 1));
    for (int i = first.row(); i >= 0 && i < list_->count(); ++i) {
        if (list_->visualItemRect(list_->item(i)).top() >= list_->viewport()->height()) break;
        if (const auto id = rows_[i].camera) cameras.insert(id);
        else visibleRows_.append(i);
    }
    stereo_->setInspectorCameras(std::move(cameras));
    samples_.clear();
    if (!visibleRows_.isEmpty()) emit reading();
    for (int j = 0; j < samples_.size(); ++j) {
        const auto value = display(samples_[j]);
        auto* item = list_->item(visibleRows_[j]);
        if (item->data(Reading).toString() != value) {
            item->setData(Reading,value);
            item->setToolTip(rows_[visibleRows_[j]].name+"  "+rows_[visibleRows_[j]].port+"\n"+value+"\n"+item->data(Key).toString());
        }
    }
    list_->viewport()->update();
}

void SignalPanel::showEvent(QShowEvent* e) {
    QWidget::showEvent(e);
    timer_->start();
    emit visibilityChanged();
    refresh();
}

void SignalPanel::hideEvent(QHideEvent* e) {
    timer_->stop();
    if (stereo_) stereo_->setInspectorCameras({});
    QWidget::hideEvent(e);
    emit visibilityChanged();
}
