// Live activations and a slow, layer-by-layer replay of one simulation sample.
#include "NetworkView.h"
#include "UiLanguage.h"
#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QApplication>
#include <QWheelEvent>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace graphui {
// Rows are queries, columns are keys. Bend opposite directed links to different sides.
class NetworkView::AttentionMap final : public QWidget {
    NetworkView& view_;
    int row_ = 0;
    int key_ = -1;
    int size() const { return int(view_.attention_.size()); }
    int side() const { return std::min(176, width()/2-8); }
    QPointF center() const { return {(width()+side()+20.)*.5, 109.}; }
    QPointF point(int i) const {
        const double angle = i*6.283185307179586/size();
        const double radius = std::min(72.,(width()-side()-48.)*.5);
        return center()+radius*QPointF(std::sin(angle),-std::cos(angle));
    }
    static QColor color(double value) {
        const double t = std::min(1., std::sqrt(value)*1.55);
        return QColor::fromRgbF(.09+.2*t, .16+.74*t, .24+.56*t);
    }
    void mousePressEvent(QMouseEvent* event) override {
        if (!size() || event->button()!=Qt::LeftButton) return;
        const auto pos = event->position();
        const auto cell = (pos-QPointF(8,28))*(double(size())/side());
        if (cell.x() >= 0 && cell.x() < size() && cell.y() >= 0 && cell.y() < size()) {
            row_ = int(cell.y());
            key_ = int(cell.x());
        } else {
            for (int i=0; i<size(); ++i) if (QLineF(pos,point(i)).length()<14.) {
                row_ = i;
                key_ = -1;
            }
        }
        if (view_.sizes_.at(0).toInt() >= size()) {
            view_.layer_ = 0;
            view_.index_ = row_;
            view_.describe();
        }
        update();
    }
    void paintEvent(QPaintEvent*) override {
        const int n = size();
        if (!n || width()<150) return;
        if (row_>=n) row_=0;
        const auto weights = view_.attention_.at(row_).toArray();
        int key = key_ >= 0 && key_ < n ? key_ : 0;
        if (key_ < 0) for (int j=1; j<n; ++j)
            if (weights.at(j).toDouble() > weights.at(key).toDouble()) key = j;
        QPainter p(this);
        p.fillRect(rect(),QColor("#111a25"));
        QFont small = font();
        small.setPixelSize(11);
        p.setFont(small);
        p.setPen(QColor("#daecff"));
        p.drawText(QRect(8,3,width()-16,20),Qt::AlignCenter,
                   QString(uiText("Kinetica","Внимание  %1 × %1   ·   строка %2")).arg(n).arg(row_));
        const double d = double(side())/n;
        for (int i=0; i<n; ++i) {
            auto data = view_.attention_.at(i).toArray();
            for (int j=0; j<n; ++j)
                p.fillRect(QRectF(8+j*d,28+i*d,d-1,d-1),color(data.at(j).toDouble()));
        }
        p.setPen(QPen(QColor("#ebf4ff"),1));
        p.drawRect(QRectF(7,27+row_*d,side()+1,d+1));
        p.setPen(QPen(QColor("#ffc072"),2));
        p.drawRect(QRectF(8+key*d,28+row_*d,d-1,d-1));
        p.setRenderHint(QPainter::Antialiasing);
        const bool moving = view_.stage() == -1;
        const bool all = view_.allLinks_->isChecked();
        for (int pass=0; pass<2; ++pass) {
            for (int i=0; i<n; ++i) {
                if ((i==row_) != (pass==1) || (!all && i!=row_)) continue;
                const auto row = view_.attention_.at(i).toArray();
                for (int k=0; k<n; ++k) {
                    const auto w = row.at(k).toDouble();
                    const auto from = point(k), to = point(i), diff = to-from;
                    QPainterPath path(from);
                    if (i == k) {
                        const auto v = (from-center())*.36, normal = QPointF(-v.y(),v.x())*.7;
                        path.cubicTo(from+v+normal,from+v-normal,from);
                    } else {
                        path.quadTo(.65*((from+to)*.5)+.35*center()+.055*QPointF(-diff.y(),diff.x()),to);
                    }
                    auto ink = pass && k==key ? QColor("#ffb465") : color(w);
                    if (!pass) ink.setAlpha(std::min(150,22+int(w*370)));
                    p.setPen(QPen(ink,pass ? .8+std::min(3.,w*8.) : .8));
                    p.setBrush(Qt::NoBrush);
                    p.drawPath(path);
                    if (moving && w>0) {
                        p.setPen(Qt::NoPen);
                        p.setBrush(QColor(168,255,241,std::min(255,30+int(std::sqrt(w)*440))));
                        p.drawEllipse(path.pointAtPercent(view_.progress()),1.6,1.6);
                    }
                }
            }
        }
        for (int k=0; k<n; ++k) {
            auto at = point(k);
            p.setPen(QPen(k == row_ ? QColor("#ffffff") : k == key ? QColor("#ffb465") :
                           QColor("#415675"),k == row_ || k == key ? 2. : 1.));
            p.setBrush(color(weights.at(k).toDouble()));
            p.drawEllipse(at,9.,9.);
            p.setPen(weights.at(k).toDouble()>.14 ? QColor("#0b1722") : QColor("#ffffff"));
            p.drawText(QRectF(at.x()-10,at.y()-9,20,18),Qt::AlignCenter,QString::number(k));
        }
        p.setPen(QColor("#ffca89"));
        p.drawText(QRect(2,207,width()-4,20),Qt::AlignCenter,
                   QString("%1°  ←  %2°     %3 %").arg(qRound(360.*row_/n)).arg(qRound(360.*key/n))
                   .arg(weights.at(key).toDouble()*100,0,'f',1));
    }
public:
    explicit AttentionMap(NetworkView& parent) : QWidget(&parent), view_(parent) {
        setFixedHeight(231);
        setCursor(Qt::PointingHandCursor);
        setToolTip(uiText("Kinetica","Щёлкните сектор или ячейку. Строка получает, столбец передаёт. 0° — вперёд."));
        hide();
    }
};

class NetworkView::Canvas final : public QWidget {
    NetworkView& view_;
    double zoom_ = 1.;
    QPointF offset_, pressed_, last_;
    Qt::MouseButton button_ = Qt::NoButton;
    bool dragging_ = false;
    int map_ = -1, row_ = 0, col_ = 0;
    static constexpr int band = 46;
    double mapsHeight() const { return view_.stages_.size()*band; }
    double fitScale() const {
        int rows = 0;
        for (auto n : view_.sizes_) rows = std::max(rows,n.toInt());
        const double w = std::max(view_.stages_.isEmpty() ? 1. : 380., 76.*view_.sizes_.size());
        return std::max(.01,std::min({1.,width()/w,height()/(mapsHeight()+60+9*rows)}));
    }
    double sceneWidth() const { return width()/fitScale(); }
    double denseHeight() const { return height()/fitScale()-mapsHeight(); }
    QRectF grid(int index) const { return {109.,index*band+5.,sceneWidth()-119.,band-10.}; }
    QJsonArray rows(int index) const { return view_.stages_.at(index).toArray().at(1).toArray(); }
    // Trace a selected activation back through consecutive undilated 1-D kernels.
    // Half-open intervals exclude the zero padding at either edge.
    std::pair<int,int> sourceRange(int source) const {
        if (map_<=source || map_>view_.kernels_.size()) return {0,0};
        int left = col_, right = col_+1;
        for (int i=map_-1; i>=source; --i) {
            const auto kernel = view_.kernels_.at(i).toArray();
            const int stride = kernel.at(1).toInt(), pad = kernel.at(2).toInt();
            const int width = int(rows(i).at(0).toArray().size());
            left = std::max(0,left*stride-pad);
            right = std::min(width,(right-1)*stride-pad+kernel.at(0).toInt());
        }
        return {left,right};
    }
    void drawMaps(QPainter& p) const {
        p.save();
        p.setRenderHint(QPainter::Antialiasing,false);
        for (int s=0; s<view_.stages_.size(); ++s) {
            const auto data = rows(s);
            const int h = int(data.size()), w = int(data.at(0).toArray().size());
            if (!w || !h) continue;
            const auto box = grid(s);
            const bool active = view_.stage() == -3-s;
            const auto [left,right] = sourceRange(s);
            const auto label = view_.stages_.at(s).toArray().at(0).toString();
            p.setPen(active || right>left ? QColor("#ffda82") : QColor("#dbeaf8"));
            p.drawText(QRectF(10,box.y(),96,18), Qt::AlignVCenter,
                       p.fontMetrics().elidedText(label,Qt::ElideRight,96));
            p.setPen(QColor("#99b5d0"));
            const auto dimensions = QString("↓  %1 × %2").arg(h).arg(w);
            p.drawText(QRectF(10,box.y()+17,96,18),Qt::AlignVCenter,dimensions);
            const double dx = box.width()/w, dy = box.height()/h;
            p.fillRect(box,QColor("#1b2938"));
            QRectF highlight;
            for (int r=0; r<h; ++r) {
                const auto row = data.at(r).toArray();
                for (int c=0; c<w; ++c) {
                    const auto value = row.at(c).toDouble();
                    QColor ink(value < 0 ? "#ff9865" : "#43e4c2");
                    ink.setAlphaF(float(std::sqrt(std::min(1.,std::abs(value)))));
                    const QRectF cell(box.x()+c*dx,box.y()+r*dy,dx,dy);
                    p.fillRect(cell.adjusted(.3,.3,-.3,-.3),ink);
                    if (map_==s && row_==r && col_==c) highlight = cell;
                }
            }
            p.setBrush(Qt::NoBrush);
            if (active) {
                p.setPen(QColor("#fff1a4"));
                p.drawRect(box);
            }
            if (right>left) {
                const QRectF source(box.x()+left*dx,box.y(),(right-left)*dx,box.height());
                p.fillRect(source,QColor(255,210,105,32));
                p.setPen(QPen(QColor("#ffda82"),1.4));
                p.drawRect(source);
                const auto next = grid(s+1);
                const auto [a,b] = sourceRange(s+1);
                const int n = int(rows(s+1).at(0).toArray().size());
                if (n) {
                    const double step = next.width()/n;
                    p.drawLine(source.bottomLeft(),QPointF(next.x()+step*(s+1==map_ ? col_ : a),next.top()));
                    p.drawLine(source.bottomRight(),QPointF(next.x()+step*(s+1==map_ ? col_+1 : b),next.top()));
                }
            }
            if (!highlight.isEmpty()) {
                p.setPen(QPen(Qt::white,1.4));
                p.drawRect(highlight);
            }
        }
        p.restore();
    }
    int count(int layer) const { return view_.sizes_.at(layer).toInt(); }
    QPointF point(int layer, int index) const {
        const int n = count(layer);
        return {36. + layer * (sceneWidth()-72.) / (view_.sizes_.size()-1),
                46. + (denseHeight()-59.) * (.5 + (index - (n-1)*.5) / std::max(n<=2 ? 4 : 15,n-1))};
    }
    void links(QPainter& p, int k) const {
        const bool all = view_.allLinks_->isChecked();
        const bool active = view_.stage() == k;
        const auto values = view_.values_.at(k).toArray();
        const auto weights = view_.weights_.at(k).toArray();
        const bool measured = !weights.isEmpty() && !values.isEmpty();
        const double t = view_.progress();
        // The signed summand of each destination's preactivation is w[j][i] * a[i].
        // Use a fixed display scale so a stopped/zero network really goes dark.
        for (int j=0; j<count(k+1); ++j) {
            const auto row = weights.at(j).toArray();
            const auto to = point(k+1,j);
            for (int i=0; i<count(k); ++i) {
                const bool focus = (view_.layer_==k && view_.index_==i) ||
                                   (view_.layer_==k+1 && view_.index_==j);
                if (!all && !focus) continue;
                const auto from = point(k,i);
                const double v = measured ? row.at(i).toDouble()*values.at(i).toDouble() : 0.;
                const double strength = std::sqrt(std::min(1.,std::abs(v)));
                QColor ink = !measured || v==0 ? QColor("#85a6c7") :
                             v>0 ? QColor("#43e4c2") : QColor("#ff9865");
                const double gain = active ? 1.55 : view_.stage() != -2 ? .58 : 1.;
                ink.setAlpha(std::min(255,int(gain*((focus ? 48 : measured ? 9 : 19)
                                             + (focus ? 174 : 112)*strength))));
                p.setPen(QPen(ink,focus ? 1.15 : .75));
                p.drawLine(from,to);
                if (active && v!=0) {
                    ink.setAlpha(std::min(255,int(28+330*strength)));
                    p.setPen(QPen(ink,1.3+2.*strength,Qt::SolidLine,Qt::RoundCap));
                    p.drawLine(from+std::max(0.,t-.045)*(to-from),from+t*(to-from));
                }
            }
        }
    }
    void wheelEvent(QWheelEvent* event) override {
        const auto at = event->position();
        const double delta = event->angleDelta().y() ? event->angleDelta().y() : event->pixelDelta().y();
        navigate({{"factor",std::pow(1.2,delta/120.)},{"x",at.x()},{"y",at.y()}});
        event->accept();
    }
    void mouseDoubleClickEvent(QMouseEvent* event) override {
        if (event->button()==Qt::LeftButton) navigate({{"fit",true}});
    }
    void mousePressEvent(QMouseEvent* event) override {
        if (event->button()!=Qt::LeftButton && event->button()!=Qt::MiddleButton) return;
        button_ = event->button();
        pressed_ = last_ = event->position();
        dragging_ = false;
    }
    void mouseMoveEvent(QMouseEvent* event) override {
        if (button_==Qt::NoButton || !(event->buttons() & button_)) return;
        if (!dragging_ && (event->position()-pressed_).manhattanLength()<QApplication::startDragDistance()) return;
        setCursor(Qt::ClosedHandCursor);
        dragging_ = true;
        const auto delta = event->position()-last_;
        last_ = event->position();
        navigate({{"pan_x",delta.x()},{"pan_y",delta.y()}});
    }
    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button()!=button_) return;
        button_ = Qt::NoButton;
        setCursor(Qt::OpenHandCursor);
        if (dragging_ || event->button()!=Qt::LeftButton) return;
        auto at = (event->position()-offset_)/(zoom_*fitScale());
        for (int i=0; i<view_.stages_.size(); ++i) {
            const auto box = grid(i);
            if (!box.contains(at)) continue;
            const auto data = rows(i);
            const int h = int(data.size()), w = int(data.at(0).toArray().size());
            map_ = i;
            row_ = std::min(h-1,int(h*(at.y()-box.y())/box.height()));
            col_ = std::min(w-1,int(w*(at.x()-box.x())/box.width()));
            view_.describe();
            return;
        }
        at.ry() -= mapsHeight();
        double best = 15.;
        for (int k=0; k<view_.sizes_.size(); ++k) {
            for (int i=0; i<count(k); ++i) {
                const auto d = (at-point(k,i)).manhattanLength();
                if (d < best) {
                    map_ = -1;
                    best = d;
                    view_.layer_ = k;
                    view_.index_ = i;
                }
            }
        }
        view_.describe();
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(), QColor("#111a25"));
        QFont small = font();
        small.setPixelSize(11);
        p.setFont(small);
        const int layers = int(view_.sizes_.size());
        if (layers < 2) return;
        p.translate(offset_);
        p.scale(zoom_*fitScale(),zoom_*fitScale());
        drawMaps(p);
        p.translate(0,mapsHeight());
        const auto selected = point(view_.layer_,view_.index_);
        for (int k=0; k<layers; ++k) {
            const QString name = k == 0 ? uiText("Kinetica","Входы") :
                k+1 == layers ? uiText("Kinetica","Выходы") :
                QString(uiText("Kinetica","Скрытый %1")).arg(k);
            const auto x = point(k,0).x();
            p.setPen(QColor("#dbeaf8"));
            p.drawText(QRectF(x-38,4,76,18),Qt::AlignCenter,p.fontMetrics().elidedText(name, Qt::ElideRight,74));
            p.setPen(QColor("#99b5d0"));
            p.drawText(QRectF(x-48,22,96,16),Qt::AlignCenter,QString::number(count(k)));
            if (k+1 < layers) {
                const double mid = (x+point(k+1,0).x())*.5;
                p.setPen(view_.stage()==k ? QColor("#fff1a4") : QColor("#7993ad"));
                p.drawText(QRectF(mid-8,22,16,16),Qt::AlignCenter,"→");
                links(p,k);
            }
        }
        for (int k=0; k<layers; ++k) {
            const auto row = view_.values_.at(k).toArray();
            const double radius = count(k) == 1 ? 9. : std::clamp((denseHeight()-59.) / count(k) * .36, 3., 7.);
            for (int j=0; j<count(k); ++j) {
                auto center = point(k,j);
                auto value = row.at(j);
                p.setPen(Qt::NoPen);
                p.setBrush(QColor("#304052"));
                p.drawEllipse(center,radius,radius);
                if (value.isDouble()) {
                    QColor color(value.toDouble() < 0 ? "#ff9865" : "#43e4c2");
                    color.setAlphaF(float(std::min(1.,std::abs(value.toDouble()))));
                    p.setBrush(color);
                    p.drawEllipse(center,radius,radius);
                }
                if (map_ < 0 && center == selected) {
                    p.setPen(QPen(QColor("#ffffff"),1.6));
                    p.setBrush(Qt::NoBrush);
                    p.drawEllipse(center,radius+2,radius+2);
                }
                if (value.isDouble() && count(k) <= 2) {
                    p.setPen(QColor("#daecff"));
                    p.drawText(QRectF(center.x()-36,center.y()-26,72,15),Qt::AlignCenter,
                               p.fontMetrics().elidedText(view_.channel(k,j),Qt::ElideRight,70));
                    p.drawText(QRectF(center.x()-36,center.y()+10,72,15),Qt::AlignCenter,
                               QString::number(value.toDouble(),'f',3));
                }
            }
        }
    }
public:
    explicit Canvas(NetworkView& view) : view_(view) { setCursor(Qt::OpenHandCursor); }
    void resetSelection(bool selectKernel) {
        map_ = selectKernel ? 1 : -1;
        row_ = 0;
        col_ = selectKernel ? int(rows(1).at(0).toArray().size()/2) : 0;
    }
    QString mapSelection() {
        if (map_<0) return {};
        const auto value = rows(map_).at(row_).toArray().at(col_);
        if (!value.isDouble()) {
            map_ = -1;
            return {};
        }
        const auto [left,right] = sourceRange(0);
        if (right>left)
            return QString(uiText("Kinetica","%1 %2–%3 → фильтр %4 · столбец %5 → %6"))
                .arg(view_.stages_.at(0).toArray().at(0).toString()).arg(left+1).arg(right)
                .arg(row_+1).arg(col_+1).arg(value.toDouble(),0,'g',5);
        return QString("%1   [%2, %3]   =   %4")
            .arg(view_.stages_.at(map_).toArray().at(0).toString()).arg(row_+1).arg(col_+1)
            .arg(value.toDouble(),0,'g',6);
    }
    QJsonObject navigate(const QJsonObject& args) {
        if (args["fit"].toBool()) {
            zoom_ = 1.;
            offset_ = {};
        }
        const QPointF anchor(args["x"].toDouble(width()*.5),args["y"].toDouble(height()*.5));
        const auto next = std::clamp(zoom_*args["factor"].toDouble(1.),.25,16.);
        offset_ = anchor - (anchor-offset_)*(next/zoom_);
        offset_ += QPointF(args["pan_x"].toDouble(),args["pan_y"].toDouble());
        zoom_ = next;
        view_.zoom_->setText(QString::number(qRound(100*zoom_))+"%");
        update();
        return {{"zoom",zoom_},{"pan_x",offset_.x()},{"pan_y",offset_.y()}};
    }
};

NetworkView::NetworkView(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(2,6,2,5);
    layout->addWidget(source_ = new QComboBox);
    source_->setObjectName("networkSource");
    source_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    source_->setMinimumContentsLength(10);
    source_->setPlaceholderText(uiText("Kinetica","Выберите сеть"));
    connect(source_, &QComboBox::activated, this, [this](int i) { emit requested(source_->itemData(i).toInt()); });
    weightBar_ = new QWidget;
    auto* weights = new QHBoxLayout(weightBar_);
    weights->setContentsMargins(0,0,0,0);
    weights->addWidget(new QLabel(uiText("Kinetica","Веса")));
    weights->addWidget(mode_ = new QComboBox,1);
    mode_->setObjectName("networkWeightMode");
    mode_->addItem(uiText("Kinetica","Обученные"),"trained");
    mode_->addItem(uiText("Kinetica","Случайные · 42"),"random");
    mode_->addItem(uiText("Kinetica","Нулевые"),"zero");
    mode_->setToolTip(uiText("Kinetica","Меняет веса и смещения в памяти. Для сравнения с одной позиции нажмите Стоп перед сменой весов."));
    weights->addWidget(identity_ = new QLabel);
    identity_->setTextFormat(Qt::PlainText);
    auto* restore = new QPushButton(uiText("Kinetica","Загрузить обученные"));
    restore->setObjectName("networkRestore");
    weights->addWidget(restore);
    layout->addWidget(weightBar_);
    connect(mode_, &QComboBox::activated, this, [this](int i) {
        emit optionsRequested({{"weight_mode",mode_->itemData(i).toString()}});
    });
    connect(restore,&QPushButton::clicked,this,[this] { emit optionsRequested({{"weight_mode","trained"}}); });
    auto* bar = new QHBoxLayout;
    layout->addLayout(bar);
    bar->addWidget(status_ = new QLabel,1);
    status_->setTextFormat(Qt::PlainText);
    status_->setWordWrap(true);
    bar->addWidget(freeze_ = new QCheckBox(uiText("Kinetica","Пауза вида")));
    freeze_->setObjectName("networkFreeze");
    auto* modes = new QHBoxLayout;
    modes->addWidget(allLinks_ = new QCheckBox(uiText("Kinetica","Все связи")));
    allLinks_->setObjectName("networkAllLinks");
    allLinks_->setChecked(true);
    allLinks_->setToolTip(uiText("Kinetica","Снимите флажок, чтобы выделить связи одного нейрона."));
    modes->addWidget(flow_ = new QCheckBox(uiText("Kinetica","Ход сигнала")));
    flow_->setObjectName("networkReplay");
    flow_->setToolTip(uiText("Kinetica","Замедленный показ одного кадра по слоям. Пауза вида повторяет тот же кадр. Симуляция продолжается."));
    modes->addWidget(step_ = new QLabel,1);
    step_->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
    step_->setStyleSheet("color: #ffdc90");
    layout->addLayout(modes);
    auto option = [this](QCheckBox* box, const QString& key) {
        connect(box,&QCheckBox::clicked,this,[this,key](bool on) { emit optionsRequested({{key,on}}); });
    };
    option(allLinks_,"all_links");
    option(flow_,"slow_replay");
    option(freeze_,"freeze_view");
    timer_ = new QTimer(this);
    timer_->setInterval(40);
    connect(timer_,&QTimer::timeout,this,[this] {
        if (++tick_ >= 25*(stages_.size()+sizes_.size()-1+!attention_.isEmpty())) {
            tick_ = 0;
            if (!freeze_->isChecked()) display(latest_,{});
        }
        animate();
    });
    layout->addWidget(attentionMap_ = new AttentionMap(*this));
    attentionMap_->setObjectName("networkAttention");
    auto* navigation = new QHBoxLayout;
    auto addButton = [this,navigation](const QString& label, const char* name, QJsonObject args) {
        auto* button = new QPushButton(label);
        button->setObjectName(name);
        navigation->addWidget(button);
        connect(button,&QPushButton::clicked,this,[this,args] { emit optionsRequested(args); });
    };
    addButton("−","networkZoomOut",{{"factor",1./1.25}});
    navigation->addWidget(zoom_ = new QLabel("100%"));
    zoom_->setAlignment(Qt::AlignCenter);
    addButton("+","networkZoomIn",{{"factor",1.25}});
    addButton(uiText("Kinetica","Вписать"),"networkFit",{{"fit",true}});
    navigation->addStretch();
    layout->addLayout(navigation);
    canvas_ = new Canvas(*this);
    canvas_->setMinimumHeight(240);
    canvas_->setObjectName("networkMap");
    canvas_->setToolTip(uiText("Kinetica","Колесо — масштаб под курсором. Перетащите карту мышью. Щелчок — значение, двойной щелчок — вписать."));
    layout->addWidget(canvas_,1);
    layout->addWidget(selection_ = new QLabel);
    selection_->setObjectName("networkValue");
    selection_->setWordWrap(true);
    legend_ = new QLabel;
    legend_->setWordWrap(true);
    layout->addWidget(legend_);
    inspect(0, {}, {});
}

int NetworkView::stage() const {
    if (!flow_->isChecked() || values_.isEmpty()) return -2;
    // -2 idle, -1 attention, 0..N dense links, -3 and below channel maps.
    if (tick_/25 < stages_.size()) return -3-tick_/25;
    return tick_/25 - int(stages_.size()) - int(!attention_.isEmpty());
}

double NetworkView::progress() const { return (tick_%25)/24.; }

void NetworkView::animate() {
    const auto k = stage();
    if (k != -2 && isVisible()) {
        if (!timer_->isActive()) timer_->start();
        const auto title = k <= -3 ? stages_.at(-3-k).toArray().at(0).toString() :
            k == -1 ? uiText("Kinetica","Внимание") :
            QString("%1 → %2").arg(sizes_.at(k).toInt()).arg(sizes_.at(k+1).toInt());
        step_->setText(QString("%1/%2  ·  %3").arg(tick_/25+1).arg(stages_.size()+sizes_.size()-1+!attention_.isEmpty()).arg(title));
    } else {
        timer_->stop();
        step_->clear();
    }
    canvas_->update();
    attentionMap_->update();
}

QJsonObject NetworkView::configure(const QJsonObject& options) {
    if (options.contains("all_links")) allLinks_->setChecked(options["all_links"].toBool());
    if (options.contains("freeze_view")) freeze_->setChecked(options["freeze_view"].toBool());
    if (options.contains("slow_replay")) {
        flow_->setChecked(options["slow_replay"].toBool());
        tick_ = 0;
    }
    if (!flow_->isChecked() && !freeze_->isChecked() && !latest_.isEmpty()) display(latest_,{});
    animate();
    auto result = canvas_->navigate(options);
    result.insert("all_links",allLinks_->isChecked());
    result.insert("slow_replay",flow_->isChecked());
    result.insert("freeze_view",freeze_->isChecked());
    return result;
}

void NetworkView::setWeightMode(const QString& mode) {
    weightBar_->setVisible(!mode.isEmpty());
    mode_->setCurrentIndex(mode_->findData(mode));
}

void NetworkView::showEvent(QShowEvent* event) {
    QWidget::showEvent(event);
    emit visibleChanged();
    animate();
}

void NetworkView::hideEvent(QHideEvent* event) {
    QWidget::hideEvent(event);
    timer_->stop();
    emit visibleChanged();
}

void NetworkView::sources(const QMap<int,QString>& nodes) {
    source_->clear();
    for (auto it = nodes.cbegin(); it != nodes.cend(); ++it)
        source_->addItem(it.value(),it.key());
    source_->setCurrentIndex(source_->findData(id_));
}

void NetworkView::inspect(int id, const QString& title, const QJsonArray& sizes) {
    source_->setCurrentIndex(source_->findData(id));
    source_->setToolTip(title);
    id_ = id;
    sizes_ = sizes;
    weights_ = {};
    latest_ = {};
    setWeightMode({});
    identity_->clear();
    legend_->clear();
    identity_->setToolTip({});
    tick_ = 0;
    timer_->stop();
    step_->clear();
    values_ = {};
    inputs_ = {};
    outputs_ = {};
    attention_ = {};
    stages_ = {};
    kernels_ = {};
    canvas_->navigate({{"fit",true}});
    canvas_->resetSelection(false);
    attentionMap_->hide();
    freeze_->setChecked(false);
    freeze_->setEnabled(id != 0);
    if (!id) {
        status_->setText(uiText("Kinetica","Выберите сеть"));
        selection_->clear();
        canvas_->update();
        return;
    }
    layer_ = sizes.size() > 2 ? 1 : 0;
    index_ = sizes.at(layer_).toInt()/2;
    describe();
}

void NetworkView::sample(const QJsonObject& frame, const QString& state) {
    latest_ = frame;
    if (state.isEmpty() && !frame.isEmpty() && !values_.isEmpty()
        && (freeze_->isChecked() || (flow_->isChecked() && timer_->isActive()))) return;
    if (!state.isEmpty() || frame.isEmpty()) {
        freeze_->setChecked(false);
        tick_ = 0;
    }
    display(frame,state);
    if (timer_->isActive() != (stage() != -2)) animate();
}

void NetworkView::display(const QJsonObject& frame, const QString& state) {
    const auto id = frame["weight_id"].toString();
    identity_->setText(id.left(8));
    identity_->setToolTip(id);
    const auto values = frame["layers"].toArray();
    const auto weights = frame["attention"].toArray();
    if (weights != attention_) {
        attention_ = weights;
        attentionMap_->setVisible(!weights.isEmpty());
        attentionMap_->update();
    }
    status_->setText(!state.isEmpty() ? state : frame.isEmpty() ? uiText("Kinetica","Нет сигнала") :
        QString::number(frame["sample_ns"].toDouble()*1e-9,'f',2) + " s   " + frame["label"].toString());
    const auto inputs = frame["inputs"].toArray(), outputs = frame["outputs"].toArray();
    const auto matrices = frame["weights"].toArray();
    const auto maps = frame["stages"].toArray();
    const auto kernels = frame["kernels"].toArray();
    if (values_ == values && inputs_ == inputs && outputs_ == outputs && matrices == weights_
        && maps == stages_ && kernels == kernels_) return;
    if (maps.size()!=stages_.size()) tick_ = 0;
    stages_ = maps;
    if (kernels_!=kernels) canvas_->resetSelection(!kernels.isEmpty());
    kernels_ = kernels;
    weights_ = matrices;
    legend_->setText(!kernels_.isEmpty()
        ? uiText("Kinetica","Нажмите клетку Conv1D. Золотая рамка показывает её входы. Бирюзовый +  ·  Оранжевый −")
        : weights_.isEmpty()
        ? uiText("Kinetica","Бирюзовый +   ·   Оранжевый −   ·   Серые связи без данных о весах")
        : uiText("Kinetica","Бирюзовый +   ·   Оранжевый −   ·   Точка — сигнал   ·   Линия — сигнал × вес"));
    inputs_ = inputs;
    outputs_ = outputs;
    values_ = values;
    describe();
}

QString NetworkView::channel(int layer, int index) const {
    if (layer == 0) return inputs_.at(index).toString();
    if (layer == sizes_.size()-1) return outputs_.at(index).toString();
    return {};
}

void NetworkView::describe() {
    canvas_->update();
    selection_->setTextFormat(Qt::PlainText);
    const auto selected = canvas_->mapSelection();
    if (!selected.isEmpty()) {
        selection_->setText(selected);
        return;
    }
    const auto value = values_.at(layer_).toArray().at(index_);
    const auto name = channel(layer_,index_);
    selection_->setText((name.isEmpty() ? QString{} : name + "   ·   ") +
        QString(uiText("Kinetica","Слой %1   ·   Нейрон %2   ·   Значение %3"))
        .arg(layer_+1).arg(index_+1).arg(value.isDouble() ? QString::number(value.toDouble(),'g',7) : "—"));
}
}
