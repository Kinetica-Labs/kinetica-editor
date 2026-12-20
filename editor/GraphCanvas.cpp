// Draw the graph, resolve ports under the pointer and turn gestures into commands.
#include "GraphCanvas.h"
#include "ApiConsole.h"
#include "CodeEditor.h"
#include <QFileInfo>
#include "ControllerKeys.h"
#include "GraphScriptRows.h"
#include "EditorOps.h"
#include "Icons.h"
#include "NetworkView.h"
#include "SceneBuilder.h"
#include "StereoPanel.h"
#include "SignalPanel.h"
#include "UiLanguage.h"
#include <QComboBox>
#include <QPlainTextEdit>
#include <QHelpEvent>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QQuaternion>
#include <QRegion>
#include <QScrollBar>
#include <QTableWidget>
#include <QTabBar>
#include <QToolButton>
#include <QToolTip>
#include <algorithm>
#include <cmath>

namespace graphui {
constexpr int pitch = 25;
const QColor ink("#e9eff9");
const QColor amber("#ffb45a");

// The same property uses one row for both sides. Hidden ports never consume canvas space.
QStringList visibleKeys(const Node& n) {
    QStringList keys;
    for (bool out : {false, true}) {
        const auto& list = out ? n.outputs : n.inputs;
        for (int i = 0; i < list.size(); ++i)
            if (n.shows(out, i) && !keys.contains(list[i])) keys.append(list[i]);
    }
    return keys;
}

// One catalogue for the type picker and canvas. Scene devices share their outliner art.
QIcon nodeIcon(const QString& type) {
    if (type == "group") return svgIcon("tools/graph",24);
    if (type == "gnss") return deviceIcon(DeviceIcon::Gnss,24);
    if (type == "lidar") return deviceIcon(DeviceIcon::Lidar,24);
    if (type == "stereo") return deviceIcon(DeviceIcon::Stereo,24);
    if (type == "imu") return deviceIcon(DeviceIcon::Imu,24);
    if (type == "joint") return deviceIcon(DeviceIcon::Effort,24);
    if (type == "encoder") return deviceIcon(DeviceIcon::Encoder,24);
    if (type == "scope") return panelIcon(PanelIcon::Plots,24);
    if (type == "cube") return shapeIcon(ke::ShapeKind::Box,24);
    if (type == "body") return roleIcon(RoleIcon::Rigid,24);
    if (type == "node") return svgIcon("tools/graph",24);
    if (type == "code") {
        const auto editor = codeEditorShortcut();
        return editor.icon.isNull() ? svgIcon("tools/script",24) : editor.icon;
    }
    return svgIcon("nodes/" + type,24);
}

QString fieldTitle(const QString& key) {
    if (key == "left_x") return uiText("Kinetica", "Левый X");
    if (key == "left_y") return uiText("Kinetica", "Левый Y");
    if (key == "right_x") return uiText("Kinetica", "Правый X");
    if (key == "right_y") return uiText("Kinetica", "Правый Y");
    if (key == "left_trigger") return uiText("Kinetica", "Левый курок");
    if (key == "right_trigger") return uiText("Kinetica", "Правый курок");
    if (key == "left_bumper") return uiText("Kinetica", "Левый бампер");
    if (key == "right_bumper") return uiText("Kinetica", "Правый бампер");
    if (key == "connected") return uiText("Kinetica", "Подключён");
    if (key.size() == 1 && gamepadChannels().contains(key)) return key.toUpper();
    if (key == "bodyOrientation") return uiText("Kinetica", "Корпус");
    if (key == "scan") return uiText("Kinetica", "Скан");
    if (key == "ground") return uiText("Kinetica", "Пол");
    if (key == "obstacles") return uiText("Kinetica", "Объекты");
    if (key == "abz") return "A / B / Z";
    if (key == "angularSpeed") return uiText("Kinetica", "Угловая скорость");
    if (key == "count") return uiText("Kinetica", "Отсчёты");
    if (key == "angle") return uiText("Kinetica", "Угол");
    if (key == "orientation") return uiText("Kinetica", "Поворот");
    if (key == "velocity") return uiText("Kinetica", "Скорость");
    if (key == "accel") return uiText("Kinetica", "Ускорение");
    if (key == "position") return uiText("Kinetica", "Положение");
    if (key == "color") return uiText("Kinetica", "Цвет");
    if (key == "texture") return uiText("Kinetica", "Текстура");
    if (key == "opacity") return uiText("Kinetica", "Непрозрачность");
    if (key == "size") return uiText("Kinetica", "Размер");
    if (key == "emissionColor") return uiText("Kinetica", "Цвет свечения");
    if (key == "intensity") return uiText("Kinetica", "Яркость");
    if (key == "density") return uiText("Kinetica", "Плотность");
    if (key == "friction") return uiText("Kinetica", "Трение");
    if (key == "restitution") return uiText("Kinetica", "Упругость удара");
    if (key == "colliderOffset") return uiText("Kinetica", "Смещение коллайдера");
    return key;
}

QColor wireColor(const QString& key) {
    if (key == "angularSpeed") return blue;
    if (key == "position") return QColor("#f9bf6a");
    if (key == "color" || key == "emissionColor") return QColor("#f19dce");
    if (key == "texture") return QColor("#bba3ff");
    return mint;
}

QString sampleLabel(const QString& key, const ke::ChannelValue& value) {
    auto number = [](double v) { return QString::number(v, 'f', 2); };
    if (const auto* v = std::get_if<ke::Real>(&value))
        return key == "count" ? QString::number(*v, 'f', 0) : number(*v);
    if (const auto* v = std::get_if<ke::Vector3>(&value)) {
        if (key == "color" || key == "emissionColor") {
            auto channel = [](double x) { return std::clamp(x, 0., 1.); };
            return QColor::fromRgbF(channel(v->x), channel(v->y), channel(v->z)).name();
        }
        return number(v->x) + "  " + number(v->y) + "  " + number(v->z);
    }
    if (const auto* q = std::get_if<ke::Quaternion>(&value))
        return number(q->w) + "  " + number(q->x) + "  " + number(q->y) + "  " + number(q->z);
    if (const auto* t = std::get_if<ke::SurfaceTexture>(&value))
        return QFileInfo(QString::fromStdString(t->file)).fileName();
    return {};
}

constexpr int scopeRadius = 26;

QString methodTitle(const QString& algorithm) {
    return algorithm == "kalman" ? uiText("Kinetica","Фильтр Калмана") : uiText("Kinetica","Комплементарный фильтр");
}

QString rayTitle(const QString& mode) {
    return mode == "raw" ? uiText("Kinetica","Raw · при сканировании") : uiText("Kinetica","Live · от датчика");
}

QRectF methodRect(const Node& n) {
    if (n.type == "lidar") return QRectF(n.pos + QPointF(106,59), QSizeF(182,27));
    return QRectF(n.pos + QPointF(12,117), QSizeF(276,28));
}

// Only the open selector owns a widget. Other cards use the canvas transform like the ports.
class AlgorithmCombo final : public QComboBox {
public:
    using QComboBox::QComboBox;
    void hidePopup() override {
        QComboBox::hidePopup();
        hide();
        deleteLater();
    }
};

QRectF box(const Node& n) {
    if (n.type == "sensorFusion") return QRectF(n.pos,QSizeF(300,156 + pitch * n.properties.size()));
    if (n.type == "group") return QRectF(n.pos,QSizeF(300,n.collapsed ?
        49 + pitch * std::max(n.inputs.size(),n.outputs.size()) : 32));
    if (n.type == "code") return QRectF(n.pos, QSizeF(300, 70 + pitch * (std::max<qsizetype>({1,n.inputs.size(),n.outputs.size()}) + n.properties.size())));
    if (n.type == "imu" && n.shows(true,3)) return QRectF(n.pos, QSizeF(300, 163 + pitch * n.properties.size()));
    if (n.type == "stereo") return QRectF(n.pos, QSizeF(300, (n.depthPreview ? 259 : 94) + pitch * n.properties.size()));
    if (n.type == "lidar") return QRectF(n.pos, QSizeF(300, 94 + pitch * n.properties.size()));
    if (n.computes()) return QRectF(n.pos, QSizeF(300, 94 + pitch * n.properties.size()));
    if (n.type == "generator") return QRectF(n.pos, QSizeF(274, 98 + pitch * n.properties.size()));
    if (n.type == "scope") return QRectF(n.pos, QSizeF(2 * scopeRadius, 2 * scopeRadius));
    if (n.fieldRows())
        return QRectF(n.pos, QSizeF(300, 77 + pitch * (visibleKeys(n).size() + n.properties.size())));
    if (n.type != "node") return QRectF(n.pos, QSizeF(300, 138 + pitch * n.properties.size()));
    const int rows = std::max(n.inputs.size(), n.outputs.size()) + n.properties.size();
    return QRectF(n.pos, QSizeF(widthNode, 43 + pitch * rows));
}

QRectF eyeRect(const Node& n) {
    return QRectF(box(n).right()-76,n.pos.y()+1,31,29);
}

// Physical mounts meet both cards, never signal pins. The paired open tips
// mark the actual ends even when the dashed line crosses another node.
void drawMount(QPainter& p, const QRectF& a, const QRectF& b, QColor color, qreal width, qreal zoom) {
    auto start = a.center(), end = b.center();
    if (a.top() == b.top()) start.ry() = end.ry() = std::min(start.y(), end.y());
    const auto delta = end - start;
    const auto length = std::hypot(delta.x(), delta.y());
    if (length < 1) return;
    const auto unit = delta / length;
    auto exitDistance = [](QPointF point, const QRectF& rect, QPointF direction) {
        auto t = std::hypot(rect.width(), rect.height());
        if (direction.x() != 0)
            t = std::min(t, ((direction.x() > 0 ? rect.right() : rect.left()) - point.x()) / direction.x());
        if (direction.y() != 0)
            t = std::min(t, ((direction.y() > 0 ? rect.bottom() : rect.top()) - point.y()) / direction.y());
        return t;
    };
    const auto left = exitDistance(start, a, unit), right = exitDistance(end, b, -unit);
    const auto span = length - left - right;
    if (span <= 0) return;
    const auto gap = std::min(span * .16, std::max(9., 2.5 / zoom));
    start += (left + gap) * unit;
    end -= (right + gap) * unit;
    QPen pen(color, width, Qt::DashLine, Qt::RoundCap);
    pen.setDashPattern({2.2, 2.2});
    p.setPen(pen);
    p.drawLine(start, end);
    const auto size = std::min((span - 2 * gap) * .36, std::max(9., 5. / zoom));
    if (size * zoom < 2) return;
    const QPointF wing(-unit.y() * size * .6, unit.x() * size * .6);
    p.setPen(QPen(color, std::max(width, 1.4 / zoom), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    for (const auto& tip : {start, end}) {
        const auto back = tip + (tip == start ? size : -size) * unit;
        const QPointF chevron[] = {back + wing, tip, back - wing};
        p.drawPolyline(chevron, 3);
    }
}

QRectF depthToggle(const Node& n) {
    return QRectF(n.pos + QPointF(193,60), QSizeF(97,26));
}

QRectF paletteToggle(const Node& n) {
    return QRectF(n.pos + QPointF(144,60), QSizeF(45,26));
}

QRect depthImage(const Node& n) {
    return QRect(n.pos + QPoint(13,90), QSize(274,160));
}

QString waveTitle(const QString& wave) {
    if (wave == "constant") return uiText("Kinetica", "Константа");
    if (wave == "square") return uiText("Kinetica", "Меандр");
    if (wave == "saw") return uiText("Kinetica", "Пила");
    if (wave == "triangle") return uiText("Kinetica", "Треугольник");
    return uiText("Kinetica", "Синус");
}

QString signalUnit(const QString& signal) {
    if (signal == "orientation") return "°";
    if (signal == "accel") return "m/s²";
    if (signal == "gyro" || signal == "angularSpeed") return "rad/s";
    if (signal == "position") return "m";
    return {};
}

QPointF port(const Node& n, bool output, int i) {
    if (n.type == "scope") return n.pos + QPointF(output ? 2 * scopeRadius : 0, scopeRadius);
    if (n.fieldRows())
        i = visibleKeys(n).indexOf((output ? n.outputs : n.inputs).value(i));
    else if (n.type == "cube" && output) return n.pos + QPointF(box(n).width(), 72 + i * pitch);
    return n.pos + QPointF(output ? box(n).width() : 0, 47 + i * pitch);
}

// Orthographic view with Z up. Coloured faces make a rotation about any axis readable.
void drawCube(QPainter& p, QPointF center, const ke::SensorReading* source) {
    const auto q = source ? source->orientation : ke::Quaternion{};
    const auto view = QQuaternion::fromEulerAngles(-65, 0, 32) * QQuaternion(q.w, q.x, q.y, q.z);
    const QVector3D axes[] = {view.rotatedVector({1,0,0}), view.rotatedVector({0,1,0}), view.rotatedVector({0,0,1})};
    const QColor colors[] = {QColor("#fa9753"), QColor("#5ec4fc"), QColor("#51dfbd"),
                             QColor("#e7777a"), QColor("#7a8eff"), QColor("#efc564")};
    auto project = [center](QVector3D v) { return center + QPointF(v.x(), -v.y()) * 26; };
    p.save();
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(8, 15, 26, 130));
    p.drawEllipse(center + QPointF(0, 39), 34, 5);
    for (int i = 0; i < 3; ++i) {
        const bool front = axes[i].z() > 0;
        const auto normal = front ? axes[i] : -axes[i];
        const auto a = axes[(i + 1) % 3], b = axes[(i + 2) % 3];
        const QColor base = source ? colors[i + (front ? 0 : 3)] : QColor("#78889d");
        const int light = int(87 + 21 * normal.y() - 12 * normal.x() + 13 * normal.z());
        QLinearGradient shade(center - QPointF(0, 36), center + QPointF(0, 36));
        shade.setColorAt(0, base.lighter(light + 15));
        shade.setColorAt(1, base.lighter(light - 12));
        p.setPen(QPen(base.lighter(130), 1.1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(shade);
        p.drawPolygon(QPolygonF{project(normal-a-b), project(normal+a-b), project(normal+a+b), project(normal-a+b)});
    }
    p.restore();
}

QPainterPath curve(QPointF a, QPointF b) {
    const QPointF offset(std::clamp((b.x() - a.x()) * .53, 45., 180.), 0);
    QPainterPath path(a);
    path.cubicTo(a + offset, b - offset, b);
    return path;
}


Node Canvas::shown(int id) const {
    Node n = displayed().value(id);
    if (moving_ && !mountDrop_ && movingIds_.contains(id)) n.pos += preview_ - doc_.nodes.value(selected_).pos;
    return n;
}

int Canvas::hit(QPointF point) const {
    auto it = displayed().cend();
    while (it != displayed().cbegin()) {
        --it;
        if (box(*it).adjusted(-12,0,12,0).contains(point)) return it.key();
    }
    return 0;
}

int Canvas::mountTarget(QPointF point) const {
    if (!moving_ || movingIds_.size() != 1 || dragOffset_.y() > 31) return 0;
    const int target = hit(point);
    if (!target || target == selected_ || !box(displayed().value(target)).contains(point)) return 0;
    const Node n = doc_.nodes.value(selected_);
    return n.object && n.isSensor() ? target : 0;
}

Pin Canvas::pinAt(QPointF point) const {
    const int id = hit(point);
    if (!id) return {};
    const Node n = displayed().value(id);
    if (n.type == "group") return {};
    const auto delta = point - n.pos;
    const bool output = delta.x() > box(n).width() / 2;
    if (n.type == "scope" && std::abs(delta.x() - scopeRadius) < scopeRadius - 9) return {};
    const auto& list = output ? n.outputs : n.inputs;
    for (int i = 0; i < list.size(); ++i)
        if (n.shows(output, i) && std::abs(point.y() - port(n, output, i).y()) < pitch * .5) return {id,i,output};
    return {};
}

// Hit the number in the middle of a Code row as well as the port on its right.
// Keep this separate from pinAt so the wire drag area stays unchanged.
QString Canvas::outputAt(const Node& n, QPointF at) const {
    if (n.type == "group" || n.type == "node") return {};
    if (n.type == "stereo" && n.depthPreview && depthImage(n).contains(at.toPoint()))
        return n.object ? QString("camera/%1").arg(n.object) : QString{};
    const auto pin = pinAt(at);
    int index = pin.output ? pin.index : -1;
    if (n.type == "code" && at.x() - n.pos.x() >= 97)
        for (int i = 0; i < n.outputs.size(); ++i)
            if (std::abs(at.y() - port(n,true,i).y()) < pitch * .5) { index = i; break; }
    if (index < 0 || !n.available(true,index)) return {};
    if (n.type == "stereo") return n.object ? QString("camera/%1").arg(n.object) : QString{};
    return QString("node/%1/").arg(n.id) + n.outputs[index];
}

void Canvas::showSignal(const QString& key) {
    const auto result = ops_->runNow("ui_show_signals", {{"key",key}});
    if (!result["ok"].toBool()) hint_->setText(uiText("Kinetica","Выход недоступен. Проверьте привязку и настройки датчика."));
}

void Canvas::outputMenu(const Node& n, QPointF at, QPoint global) {
    if (n.type == "group" || n.type == "node") return;
    auto* menu = new QMenu(this);
    menu->setAttribute(Qt::WA_DeleteOnClose);
    menu->setObjectName("graphOutputMenu");
    const auto add = [&](const QString& label, const QString& key) {
        menu->addAction(label, this, [this,key] { showSignal(key); });
    };
    if (n.type == "stereo") {
        if (n.object) add(uiText("Kinetica","Показать камеру в «Сигналах»"), QString("camera/%1").arg(n.object));
    } else {
        const auto key = outputAt(n,at);
        if (!key.isEmpty()) add(QString(uiText("Kinetica","Показать «%1» в «Сигналах»")).arg(key.section('/',2)),key);
        for (int i = 0; i < n.outputs.size(); ++i) if (n.available(true,i)) {
            if (key.isEmpty() || n.outputs.size() > 1)
                add(uiText("Kinetica","Показать все выходы в «Сигналах»"), QString("node/%1").arg(n.id));
            break;
        }
        if (n.type == "code") menu->addAction(uiText("Kinetica","Открыть код"),this,[this,id=n.id] {
            command({{"action","code_open"},{"id",id}});
        });
    }
    if (menu->isEmpty()) delete menu;
    else menu->popup(global);
}

QPainterPath Canvas::path(const Wire& w) const {
    const int from = owner_.value(w.from,w.from), to = owner_.value(w.to,w.to);
    if (from == to && from != w.from) return {};
    return curve(port(shown(from),true,outbound_.value({w.from,w.out},w.out)),
                 port(shown(to),false,inbound_.value({w.to,w.in},w.in)));
}

void Canvas::drawBackground(QPainter* p, const QRectF& area) {
    p->fillRect(area, QColor("#141a23"));
    p->setPen(QPen(QColor("#354252"), 1.6, Qt::SolidLine, Qt::RoundCap));
    const int spacing = transform().m11() < .3 ? 160 : 20;
    for (double x = std::floor(area.left() / spacing) * spacing; x < area.right(); x += spacing)
        for (double y = std::floor(area.top() / spacing) * spacing; y < area.bottom(); y += spacing)
            p->drawPoint(QPointF(x, y));
}

void Canvas::drawStereo(QPainter& p, const Node& n) {
    const auto& sensors = scene_->graph().sensors;
    const auto it = std::find_if(sensors.begin(),sensors.end(),[&](const auto& s) {
        return s.id == uint32_t(n.object) && n.acceptsSensor(s);
    });
    p.save();
    p.setPen(it == sensors.end() ? amber : mint);
    p.drawText(QRectF(n.pos + QPointF(13,35),QSizeF(178,24)),Qt::AlignVCenter,
               it == sensors.end() ? uiText("Kinetica","Без привязки") :
               QString("#%1   ·   %2 × %3").arg(n.object).arg(it->width).arg(it->height));
    if (it != sensors.end()) {
        p.setPen(blue);
    p.drawText(QRectF(n.pos + QPointF(13,61),QSizeF(130,24)),Qt::AlignVCenter,
               QString("L+R · %1 mm · %2°").arg(it->baseline*1000,0,'g',5).arg(it->fovDeg,0,'g',4));
    if (n.depthPreview && stereo_) {
        const auto chip = paletteToggle(n);
        p.setPen(QPen(chip.contains(pointer_) ? ink : blue, 1));
        p.setBrush(stereo_->grayscale() ? blue : QColor("#162132"));
        p.drawRoundedRect(chip, 5, 5);
        p.setPen(ink);
        p.drawText(chip, Qt::AlignCenter, uiText("Kinetica", "Ч/Б"));
    }
    }
    const auto toggle = depthToggle(n);
    const auto corner = toggle.topLeft() + QPointF(4,6);
    p.setBrush(n.depthPreview ? mint : QColor("#162132"));
    p.setPen(QPen(toggle.contains(pointer_) ? ink : n.depthPreview ? mint : blue,1.5));
    p.drawRoundedRect(QRectF(corner,QSizeF(14,14)),3,3);
    if (n.depthPreview) {
        p.setPen(QPen(QColor("#142330"),2,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(corner+QPointF(3,7),corner+QPointF(6,10));
        p.drawLine(corner+QPointF(6,10),corner+QPointF(11,4));
    }
    p.setPen(ink);
    p.drawText(toggle.adjusted(24,0,0,0),Qt::AlignVCenter,uiText("Kinetica","Глубина"));
    if (n.depthPreview) {
        const auto image = depthImage(n);
        p.fillRect(image.adjusted(0,0,0,-23),QColor("#101823"));
        if (!stereo_ || !stereo_->drawGraphDepth(p,n.object,image))
            p.drawText(image,Qt::AlignCenter,uiText("Kinetica","Нет сигнала"));
        if (n.object && image.contains(pointer_.toPoint()) && !moving_ && !dragging_.id) {
            p.setPen(QPen(mint,1.5));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(image.adjusted(-2,-2,2,2),4,4);
        }
    }
    p.restore();
}

void Canvas::drawForeground(QPainter* p, const QRectF& area) {
    p->setRenderHint(QPainter::Antialiasing);
    // Physical attachments stay behind signal wires and cards.
    for (const auto& m : focus_.mounts) {
        if (mountDrop_ && mountAllowed_ && m.child == selected_) continue;
        const bool active = selected_ == m.parent || selected_ == m.child;
        const int parent = owner_.value(m.parent,m.parent), child = owner_.value(m.child,m.child);
        if (parent == child) continue;
        const auto a = box(shown(parent)), b = box(shown(child));
        if (!area.intersects(a.united(b))) continue;
        drawMount(*p, a, b, active ? amber : QColor("#bc945f"), active ? 3.5 : 2.2, transform().m11());
    }
    if (mountDrop_ && mountAllowed_) {
        drawMount(*p, box(shown(selected_)), box(shown(mountDrop_)), mint, 3, transform().m11());
    }
    auto labelFont = font();
    labelFont.setPixelSize(14);
    labelFont.setBold(true);
    p->setFont(labelFont);
    QRegion labels;
    for (const auto& w : doc_.wires) {
        const auto wire = path(w);
        if (wire.isEmpty()) continue;
        if (!area.intersects(wire.controlPointRect().adjusted(-10,-14,10,14))) continue;
        const auto& from = *doc_.nodes.constFind(w.from);
        const bool live = from.available(true, w.out) && doc_.nodes.constFind(w.to)->available(false, w.in);
        const auto& key = from.outputs[w.out];
        const auto color = live ? wireColor(key) : QColor("#db7369");
        p->setBrush(Qt::NoBrush);
        p->setPen(QPen(color, 2.5, live ? Qt::SolidLine : Qt::DashLine));
        p->drawPath(wire);
        if (!live || from.type == "node" || transform().m11() < .48) continue;
        const auto text = sampleLabel(key, signals_.value(w.from, key));
        if (text.isEmpty()) continue;
        QRectF badge(0, 0, p->fontMetrics().horizontalAdvance(text) + 14, 23);
        badge.moveCenter(wire.pointAtPercent(.5));
        const auto margin = badge.adjusted(-6,-3,6,3).toAlignedRect();
        if (labels.intersects(margin) || box(shown(owner_.value(w.from,w.from))).intersects(margin) ||
            box(shown(owner_.value(w.to,w.to))).intersects(margin)) continue;
        labels += margin;
        p->setPen(QPen(color, 1.3));
        p->setBrush(QColor("#101924"));
        p->drawRoundedRect(badge, 6, 6);
        p->drawText(badge, Qt::AlignCenter, text);
    }
    p->setBrush(Qt::NoBrush);
    if (dragging_.id) {
        const auto a = port(shown(dragging_.id), dragging_.output, dragging_.index);
        const auto b = hover_.id ? port(shown(hover_.id), hover_.output, hover_.index) : pointer_;
        p->setPen(QPen(ink, 2, Qt::DashLine));
        p->drawPath(dragging_.output ? curve(a,b) : curve(b,a));
    }
    if (doc_.nodes.isEmpty()) {
        p->setPen(ink);
        p->drawText(mapToScene(viewport()->rect()).boundingRect(), Qt::AlignCenter,
                    uiText("Kinetica", "Дважды щёлкните здесь, чтобы создать первый узел"));
    }
    std::set<uint32_t> cameras;
    const auto visible = mapToScene(viewport()->rect()).boundingRect();
    for (const auto& item : displayed()) {
        const Node n = shown(item.id);
        const auto r = box(n);
        if (n.type == "stereo" && n.depthPreview && n.object && n.missing.isEmpty() && visible.intersects(r))
            cameras.insert(n.object);
        if (!area.intersects(r.adjusted(-10,-10,10,10))) continue;
        const bool current = selection_.contains(n.id);
        const bool related = focus_.related.contains(n.id);
        p->setBrush(QColor("#243041"));
        p->setPen(QPen(drop_ == n.id ? mint : current ? blue : related ? amber : QColor("#556781"),
                       drop_ == n.id || current ? 3 : related ? 2 : 1));
        if (mountDrop_ == n.id) p->setPen(QPen(mountAllowed_ ? mint : QColor("#ef8274"), 4));
        if (n.type == "scope") {
            // A passive probe: keep the centre free to grab and both sockets usable.
            p->setPen(QPen(current ? blue : mint, current ? 4 : 2.5));
            p->drawEllipse(r);
            const QPointF c = r.center();
            QPainterPath pulse(c + QPointF(-15,0));
            pulse.cubicTo(c + QPointF(-9,0), c + QPointF(-9,-12), c + QPointF(-5,-12));
            pulse.cubicTo(c + QPointF(0,-12), c + QPointF(0,12), c + QPointF(5,12));
            pulse.cubicTo(c + QPointF(9,12), c + QPointF(9,0), c + QPointF(15,0));
            p->setBrush(Qt::NoBrush);
            p->setPen(QPen(mint,3.5,Qt::SolidLine,Qt::RoundCap));
            p->drawPath(pulse);
            for (bool output : {false,true}) {
                const bool match = dragging_.id && dragging_.output != output && compatible_.contains({n.id,0});
                const bool hover = hover_.id == n.id && hover_.output == output;
                p->setPen(QPen(hover ? ink : mint,2));
                p->setBrush(output || match ? mint : QColor("#141a23"));
                const qreal size = hover || match ? 7 : 5;
                p->drawEllipse(port(n,output,0),size,size);
            }
            continue;
        }
        p->drawRoundedRect(r, 8, 8);
        auto f = font();
        f.setPixelSize(14);
        f.setBold(true);
        p->setFont(f);
        p->setPen(ink);
        const int titleLeft = 40;
        const int titleRight = (n.fieldRows() ? 143 : n.type == "imu" && !n.object ? 115 : 44) + (n.spatial() ? 32 : 0);
        if (n.spatial()) {
            const auto eye = eyeRect(n);
            const bool shown = shown3D_.contains(n.id);
            p->save();
            p->setPen(Qt::NoPen);
            if (n.pinned || eye.contains(pointer_)) {
                p->setBrush(n.pinned ? QColor("#226492") : QColor("#435a72"));
                p->drawRoundedRect(eye.adjusted(1,2,-1,-2),5,5);
            }
            p->setOpacity(shown ? 1 : .64);
            static const auto open = controlIcon(ControlIcon::Visible,22);
            static const auto closed = controlIcon(ControlIcon::Hidden,22);
            (shown ? open : closed).paint(p,eye.adjusted(4,3,-4,-3).toRect());
            p->restore();
        }
        (n.type == "group" ? nodeIcon(n.type) : type_->itemIcon(type_->findData(n.type))).paint(p,QRect(n.pos + QPoint(9,4),QSize(23,23)));
        p->drawText(r.adjusted(titleLeft, 0, -titleRight, 31 - r.height()), Qt::AlignVCenter,
                    p->fontMetrics().elidedText(n.name, Qt::ElideRight, int(r.width())-titleRight-titleLeft));
        f.setBold(false);
        f.setPixelSize(12);
        p->setFont(f);
        p->setPen(QColor("#99abc0"));
        p->drawText(r.adjusted(0, 0, -10, 31 - r.height()), Qt::AlignRight | Qt::AlignVCenter, "#" + QString::number(n.id));
        p->setPen(QColor("#445668"));
        p->drawLine(n.pos + QPoint(1,31), n.pos + QPoint(int(r.width())-1,31));
        if (n.type == "sensorFusion" || n.type == "lidar") {
            const auto choice = methodRect(n);
            p->setBrush(QColor("#162132"));
            p->setPen(QPen(QColor("#577598"),1));
            p->drawRoundedRect(choice,5,5);
            p->setPen(ink);
            p->drawText(choice.adjusted(9,0,-23,0),Qt::AlignVCenter,
                        n.type == "lidar" ? rayTitle(n.rayMode) : methodTitle(n.algorithm));
            p->setPen(blue);
            p->drawText(choice.adjusted(0,0,-9,0),Qt::AlignVCenter | Qt::AlignRight,"▾");
        }
        if (n.type == "sensorFusion") {
            if (const auto* pos = signals_.position(n.id)) {
                p->setPen(mint);
                p->drawText(QRectF(n.pos + QPointF(105,35),QSizeF(90,72)),Qt::AlignCenter,
                    QString("X  %1\nY  %2\nZ  %3").arg(pos->x,0,'f',3).arg(pos->y,0,'f',3).arg(pos->z,0,'f',3));
            }
        } else if (n.type == "group") {
            p->setPen(mint);
            p->drawText(r.adjusted(0,0,-48,31-r.height()),Qt::AlignVCenter | Qt::AlignRight,
                        QString(n.collapsed ? "▸ %1" : "▾ %1").arg(n.members.size()));
        } else if (n.type == "generator") {
            const auto& g = n.generator;
            const auto hz = g.wave == "constant" ? QString() : "   " + QString::number(g.frequency) + " Hz";
            p->setPen(blue);
            p->drawText(QRectF(n.pos + QPointF(13, 35), QSizeF(164, 24)), Qt::AlignVCenter, waveTitle(g.wave) + hz);
            if (const auto* s = signals_.reading(n.id)) {
                const auto axis = signalType(g.signal).type == "Scalar" ? QString() : g.axis.toUpper() + "   ";
                p->setPen(ink);
                const double wait = g.delay - s->sampleNs * 1e-9;
                p->drawText(QRectF(n.pos + QPointF(13, 61), QSizeF(245, 24)), Qt::AlignVCenter,
                            wait > 0 ? QString(uiText("Kinetica", "Старт через %1 с")).arg(wait,0,'f',2) :
                            axis + QString::number(s->value, 'f', 3) + " " + signalUnit(g.signal));
            }
        } else if (n.type == "code") {
            const auto error = n.code.error.isEmpty() ? signals_.codeError(n.id) : n.code.error;
            const auto* sample = signals_.reading(n.id);
            p->setPen(error.isEmpty() && n.code.enabled ? mint : amber);
            const QString status = !error.isEmpty() ? error : !n.code.enabled ? uiText("Kinetica", "Python выключен") :
                !sample ? uiText("Kinetica", "Нет сигнала") : QString();
            if (status.isEmpty()) for (int i = 0; i < n.outputs.size(); ++i) {
                const auto v = signals_.value(n.id,n.outputs[i]);
                const auto* number = std::get_if<ke::Real>(&v);
                if (number) p->drawText(QRectF(n.pos + QPointF(97,35 + pitch*i), QSizeF(106,24)), Qt::AlignCenter,
                                QString::number(*number,'g',4) + " " + signalType(n.channel(true,i)).unit);
            }
            p->drawText(QRectF(n.pos + QPointF(97,35), QSizeF(106,24)), Qt::AlignCenter,
                        p->fontMetrics().elidedText(status,Qt::ElideRight,105));
            p->setPen(blue);
            p->drawText(QRectF(n.pos + QPointF(13,35 + pitch * std::max<qsizetype>({1,n.inputs.size(),n.outputs.size()})), QSizeF(274,24)),
                        Qt::AlignVCenter,p->fontMetrics().elidedText("Code  ·  " + n.code.file + "  ↗",Qt::ElideRight,272));
        } else if (n.type == "stereo") {
            drawStereo(*p,n);
        } else if (n.type == "lidar" || n.type == "groundFilter") {
            const auto* scan = signals_.scan(n.id);
            const bool filter = n.type == "groundFilter";
            p->setPen(scan ? mint : amber);
            const QRectF row(n.pos + QPointF(92,35), QSizeF(116,24));
            p->drawText(row, Qt::AlignCenter, scan ? QString::number(scan->obstacleHits) : QStringLiteral("—"));
            p->setPen(blue);
            if (filter) p->drawText(row.translated(0,pitch), Qt::AlignCenter,
                                     scan ? QString::number(scan->groundHits) : QStringLiteral("—"));
            else p->drawText(QRectF(n.pos + QPointF(13,61),QSizeF(92,24)), Qt::AlignVCenter,
                             scan ? QString(uiText("Kinetica", "Лучи · %1")).arg(scan->obstacles.size()) :
                                    uiText("Kinetica", "Нет сигнала"));
        } else if (n.type == "counter") {
            const auto* sample = signals_.reading(n.id);
            p->setPen(sample ? mint : amber);
            p->drawText(QRectF(n.pos + QPointF(75,35), QSizeF(150,24)), Qt::AlignCenter,
                        sample ? QString::number(sample->count) : uiText("Kinetica", "Нет сигнала"));
            p->setPen(blue);
            p->drawText(QRectF(n.pos + QPointF(13,61),QSizeF(274,24)),Qt::AlignVCenter,"A/B ×4  ·  ticks");
        } else if (n.computes()) {
            const bool heading = n.outputs.first() == "angle";
            const auto* sample = signals_.reading(n.id);
            p->setPen(sample ? mint : amber);
            const auto label = !sample ? uiText("Kinetica", "Нет сигнала") :
                heading ? QString::number(sample->value * 180 / ke::kPi, 'f', 1) + "°" :
                          QString::number(sample->value, 'f', 2) + " rad/s";
            p->drawText(QRectF(n.pos + QPointF(102,35), QSizeF(96,24)), Qt::AlignCenter, label);
            if (n.type == "angularGain") {
                p->setPen(ink);
                p->drawText(QRectF(n.pos + QPointF(13,61), QSizeF(270,24)), Qt::AlignVCenter,
                            QString("K = %1 s⁻¹      ±%2 rad/s").arg(n.angularGain.gain).arg(n.angularGain.limit));
            }
        } else if (n.fieldRows()) {
            const bool pad = n.type == "gamepad";
            const bool online = !signals_.gamepadName().isEmpty();
            p->setPen(pad && !online ? amber : mint);
            p->drawText(QRectF(n.pos + QPointF(n.spatial() ? 123 : 155,0), QSizeF(100,31)), Qt::AlignRight | Qt::AlignVCenter,
                        pad ? (online ? uiText("Kinetica", "Подключён") : uiText("Kinetica", "Отключён")) :
                              QString(uiText("Kinetica", "Сцена #%1")).arg(n.object));
            int y = 35;
            for (const auto& key : visibleKeys(n)) {
                const int in = n.inputs.indexOf(key), out = n.outputs.indexOf(key);
                const bool sends = out >= 0 && n.shows(true, out), receives = in >= 0 && n.shows(false, in);
                p->setPen(receives ? blue : ink);
                p->drawText(QRectF(n.pos + QPointF(13,y), QSizeF(152,24)), Qt::AlignVCenter,
                            (receives ? "← " : "") + fieldTitle(key));
                const auto type = signalType(key);
                const auto signal = signals_.value(n.id, key);
                if (type.type == "RGB") {
                    if (const auto* rgb = std::get_if<ke::Vector3>(&signal))
                        p->fillRect(QRectF(n.pos + QPointF(182,y+6), QSizeF(28,12)),
                                    QColor::fromRgbF(std::clamp(double(rgb->x),0.,1.),std::clamp(double(rgb->y),0.,1.),std::clamp(double(rgb->z),0.,1.)));
                }
                const auto* number = std::get_if<ke::Real>(&signal);
                const QString reading = key == "abz" ? signals_.pinLevels(n.id) : number && !n.givesPosition() ? QString::number(*number, 'f', key == "count" ? 0 : 3) : type.type;
                p->setPen(sends ? wireColor(key) : QColor("#adbed1"));
                p->drawText(QRectF(n.pos + QPointF(161,y), QSizeF(126,24)), Qt::AlignRight | Qt::AlignVCenter,
                            reading + (type.unit.isEmpty() ? "" : " · " + type.unit) + (sends ? " →" : ""));
                y += pitch;
            }
            if (const auto* pos = signals_.position(n.id)) {
                p->setPen(ink);
                p->drawText(QRectF(n.pos + QPointF(13,y), QSizeF(274,28)), Qt::AlignVCenter,
                            QString("X   %1        Y   %2        Z   %3").arg(pos->x,0,'f',3).arg(pos->y,0,'f',3).arg(pos->z,0,'f',3));
            }
        } else if (n.type != "node") {
            const bool imu = n.type == "imu";
            const auto* source = signals_.reading(n.id);
            const bool calibrating = imu && n.object && source && !source->oriented;
            if (source && !source->oriented) source = nullptr;
            if (imu) drawCube(*p, n.pos + QPointF(59, 82), source);
            else if (!n.object) drawCube(*p, n.pos + QPointF(164, 82), source);
            p->setPen(source ? mint : QColor("#abbacd"));
            if (imu) {
                if (!n.object) p->drawText(QRectF(n.pos + QPointF(151, 0), QSizeF(72, 31)), Qt::AlignCenter, uiText("Kinetica", "IMU · демо"));
                if (n.shows(true,0)) p->drawText(QRectF(n.pos + QPointF(124, 35), QSizeF(90, 24)), Qt::AlignVCenter, "Quaternion");
                if (n.shows(true,1)) p->drawText(QRectF(n.pos + QPointF(124, 60), QSizeF(120, 24)), Qt::AlignVCenter, "Vector3 · m/s²");
                if (n.shows(true,2)) p->drawText(QRectF(n.pos + QPointF(124, 85), QSizeF(120, 24)), Qt::AlignVCenter, "Vector3 · rad/s");
                if (n.shows(true,3)) p->drawText(QRectF(n.pos + QPointF(124,110), QSizeF(90,24)), Qt::AlignVCenter, "Quaternion");
                if (calibrating) {
                    p->setPen(amber);
                    p->drawText(QRectF(n.pos + QPointF(124, n.shows(true,3) ? 133 : 108), QSizeF(171, 24)), Qt::AlignVCenter,
                                uiText("Kinetica", "Калибровка IMU…"));
                }
            }
            if (source) {
                const auto body = signals_.value(n.id,"bodyOrientation");
                const auto* rotation = std::get_if<ke::Quaternion>(&body);
                const auto& q = n.shows(true,3) && rotation ? *rotation : source->orientation;
                const auto number = [](double v) { return QString::number(v, 'f', 2); };
                p->setPen(ink);
                if (imu) {
                    p->drawText(QRectF(n.pos + QPointF(124, n.shows(true,3) ? 133 : 108), QSizeF(171, 24)), Qt::AlignVCenter,
                                number(q.w) + "   " + number(q.x) + "   " + number(q.y) + "   " + number(q.z));
                }
            }
        }
        for (bool output : {false, true}) {
            const auto& labels = output ? n.outputs : n.inputs;
            const auto color = output ? mint : blue;
            for (int i = 0; i < labels.size(); ++i) {
                if (!n.shows(output, i)) continue;
                const auto at = port(n, output, i);
                const bool hover = hover_.matches(n.id, i, output);
                const bool match = dragging_.id && output != dragging_.output && compatible_.contains({n.id,i});
                const bool dim = dragging_.id && !match && !dragging_.matches(n.id,i,output);
                const auto tint = dim ? QColor("#627086") : !n.available(output,i) ? QColor("#db7369") :
                                  n.fieldRows() || n.type == "generator" ? wireColor(labels[i]) : color;
                if (match) {
                    p->setPen(QPen(hover ? ink : mint, 2));
                    p->setBrush(QColor(91, 222, 182, 60));
                    p->drawEllipse(at, 11, 11);
                }
                p->setPen(QPen(hover ? ink : tint, 2));
                p->setBrush(output || hover || match ? tint : QColor("#162132"));
                p->drawEllipse(at, hover ? 8 : 5, hover ? 8 : 5);
                if (n.fieldRows()) continue;
                p->drawText(QRectF(at.x() + (output ? -92 : 13), at.y() - 12, 79, 24),
                            (output ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignVCenter,
                            p->fontMetrics().elidedText(n.type == "sensorFusion" || n.type == "groundFilter" || n.type == "lidar" || labels[i] == "bodyOrientation" ?
                                fieldTitle(labels[i]) : n.type == "counter" && !output ? QString("A/B/Z") : n.type == "tiltX" ? (output ? fieldTitle("angle") : QString("IMU")) :
                                (n.type == "feedback" || n.type == "meanAngle") ? (output ?
                                (n.type == "feedback" ? uiText("Kinetica", "Скорость") : fieldTitle("angle")) : QString(i ? "B" : "A")) :
                                n.type == "headingError" ?
                                (output ? uiText("Kinetica", "Ошибка") : i == 0 ? uiText("Kinetica", "Курс") : uiText("Kinetica", "Цель")) :
                                n.type == "angularGain" && !output ? fieldTitle("angle") :
                                (n.type == "generator" || n.type == "angularGain") && labels[i] == "angularSpeed"
                                ? uiText("Kinetica", "Скорость") : labels[i], Qt::ElideRight, 78));
            }
        }
        double y = r.bottom() - 8 - pitch * n.properties.size();
        for (auto it = n.properties.begin(); it != n.properties.end(); ++it) {
            p->fillRect(QRectF(n.pos.x()+6,y,r.width()-12,22), QColor("#1b2533"));
            p->setPen(QColor("#adbdd1"));
            p->drawText(QRectF(n.pos.x()+12,y,86,22), Qt::AlignVCenter, p->fontMetrics().elidedText(it.key(), Qt::ElideRight, 86));
            p->setPen(ink);
            p->drawText(QRectF(n.pos.x()+100,y,r.width()-112,22), Qt::AlignVCenter | Qt::AlignRight,
                        p->fontMetrics().elidedText(it.value(), Qt::ElideRight, int(r.width())-112));
            y += pitch;
        }
    }
    if (stereo_ && isVisible()) stereo_->setGraphCameras(std::move(cameras));
    if (boxing_) {
        p->setPen(QPen(blue,1.5,Qt::DashLine));
        p->setBrush(QColor(90,162,255,45));
        p->drawRect(QRectF(boxStart_,pointer_).normalized());
    }
}

void Canvas::chooseMethod(const Node& n) {
    auto* combo = new AlgorithmCombo(viewport());
    const bool lidar = n.type == "lidar";
    if (lidar) {
        combo->setObjectName("graphLidarRayMode");
        combo->setAccessibleName(uiText("Kinetica","Начало лучей лидара"));
        for (const auto& key : {QString("live"),QString("raw")}) combo->addItem(rayTitle(key),key);
    } else {
        combo->setObjectName("graphFusionMethod");
        combo->setAccessibleName(uiText("Kinetica","Алгоритм"));
        for (const auto& key : {QString("kalman"),QString("complementary")}) combo->addItem(methodTitle(key),key);
    }
    combo->setCurrentIndex(combo->findData(lidar ? n.rayMode : n.algorithm));
    auto rect = mapFromScene(methodRect(n)).boundingRect();
    rect.setSize(rect.size().expandedTo(combo->sizeHint()));
    combo->setGeometry(rect);
    connect(combo,&QComboBox::activated,this,[this,id=n.id,combo,lidar](int index){
        command({{"action",lidar ? "lidar" : "sensorFusion"},{"id",id},
                 {lidar ? "ray_mode" : "algorithm",combo->itemData(index).toString()}});
    });
    combo->show();
    combo->showPopup();
}

const Wire* Canvas::wireAt(QPointF at) const {
    QPainterPathStroker stroke;
    stroke.setWidth(13 / transform().m11());
    for (auto it = doc_.wires.crbegin(); it != doc_.wires.crend(); ++it)
        if (stroke.createStroke(path(*it)).contains(at)) return &*it;
    return nullptr;
}

bool Canvas::viewportEvent(QEvent* event) {
    if (event->type() == QEvent::ToolTip && !moving_ && !dragging_.id) {
        const auto* help = static_cast<QHelpEvent*>(event);
        const auto at = mapToScene(help->pos());
        if (!hit(at)) if (const auto* wire = wireAt(at)) {
            const auto sample = signals_.wireSample(doc_,*wire);
            const auto state = sample["state"].toString();
            const auto& src = *doc_.nodes.constFind(wire->from);
            const auto& dst = *doc_.nodes.constFind(wire->to);
            const QString route = QString("#%1 %2.%3 → #%4 %5.%6").arg(src.id).arg(src.name)
                .arg(sample["from_port"].toString()).arg(dst.id).arg(dst.name).arg(sample["to_port"].toString());
            QString detail;
            if (state == "unavailable") detail = uiText("Kinetica","Свойство недоступно у объекта.");
            else if (state == "untyped") detail = uiText("Kinetica","Связь без вычисления");
            else if (state == "disabled") detail = uiText("Kinetica","Выполнение Python выключено");
            else if (state == "error") detail = sample["error"].toString();
            else if (state == "waiting") detail = uiText("Kinetica","Нет сигнала");
            else {
                const auto value = sample["value"];
                const auto ranges = value.toObject()["ranges"].toArray();
                detail = ranges.isEmpty() ? ApiConsole::pythonLiteral(value).left(160)
                    : QString(uiText("Kinetica","Лучей %1")).arg(ranges.size());
                if (!sample["unit"].toString().isEmpty() && ranges.isEmpty()) detail += " " + sample["unit"].toString();
                if (sample.contains("sample_ns")) detail += QString("  ·  t = %1 s").arg(sample["sample_ns"].toDouble()*1e-9,0,'f',3);
            }
            if (sample.contains("role")) detail = sample["role"].toString() + " · " + detail;
            QToolTip::showText(help->globalPos(),"<b>" + route.toHtmlEscaped() + "</b><br>" +
                              detail.toHtmlEscaped(),viewport());
            return true;
        }
    }
    return QGraphicsView::viewportEvent(event);
}

void Canvas::mousePressEvent(QMouseEvent* e) {
    setFocus();
    last_ = e->position().toPoint();
    pointer_ = mapToScene(last_);
    const int id = hit(pointer_);
    if (e->button() == Qt::RightButton) {
        if (id) return outputMenu(shown(id), pointer_, e->globalPosition().toPoint());
        if (const auto* w = wireAt(pointer_))
            command({{"action","disconnect"},{"from",w->from},{"out",w->out},{"to",w->to},{"in",w->in}});
        return;
    }
    if (e->button() == Qt::LeftButton && !space_) {
        if (id && stereo_ && shown(id).type == "stereo" && shown(id).depthPreview && paletteToggle(shown(id)).contains(pointer_)) {
            ops_->runNow("sensor_watch", {{"grayscale", !stereo_->grayscale()}});
            return;
        }
        if (id && doc_.nodes.value(id).type == "stereo" && depthToggle(shown(id)).contains(pointer_))
            return command({{"action","depth_preview"},{"id",id},{"on",!doc_.nodes.value(id).depthPreview}});
        if (id && doc_.nodes.value(id).spatial() && eyeRect(shown(id)).contains(pointer_))
            return command({{"action","pin"},{"id",id},{"on",!doc_.nodes.value(id).pinned}});
        dragging_ = pinAt(pointer_);
        if (dragging_.id) {
            hover_ = {};
            compatible_ = doc_.candidates(dragging_.id, dragging_.output, dragging_.index);
            viewport()->update();
            return;
        }
        const bool extend = e->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier);
        if (!id) {
            if (!extend) command({{"action","select"},{"id",0}});
            boxing_ = true;
            boxStart_ = pointer_;
            viewport()->setCursor(Qt::CrossCursor);
            return;
        }
        if (extend) {
            auto list = selectionIds();
            if (selection_.contains(id)) {
                for (int i = 0; i < list.size(); ++i) if (list[i].toInt() == id) { list.removeAt(i); break; }
            }
            else list.append(id);
            command({{"action","select"},{"ids",list}});
            return;
        }
        command({{"action","select"},{"id",id},{"ids",selection_.contains(id) ? selectionIds() : QJsonArray{}}});
        if (id) {
            const auto n = doc_.nodes.value(id);
            if ((n.type == "sensorFusion" || n.type == "lidar") && methodRect(n).contains(pointer_)) return chooseMethod(n);
            movingIds_ = doc_.descendants(selection_);
            moving_ = true;
            preview_ = doc_.nodes.value(id).pos;
            dragOffset_ = pointer_ - preview_;
        }
    }
    panning_ = !moving_;
    viewport()->setCursor(Qt::ClosedHandCursor);
}

void Canvas::mouseMoveEvent(QMouseEvent* e) {
    const auto pixel = e->position().toPoint();
    pointer_ = mapToScene(pixel);
    if (boxing_) { viewport()->update(); return; }
    if (panning_ || moving_) fitOnResize_ = false;
    if (panning_) centerOn(mapToScene(viewport()->rect().center() + last_ - pixel));
    last_ = pixel;
    if (moving_) {
        preview_ = (pointer_ - dragOffset_).toPoint();
        const int target = mountTarget(pointer_);
        if (target != mountDrop_) {
            if (!mountDrop_) priorHint_ = hint_->text();
            mountDrop_ = target;
            mountAllowed_ = target && scene_->editing() && doc_.canMount(scene_->graph(), selected_, target);
            viewport()->setCursor(!target ? Qt::ClosedHandCursor : mountAllowed_ ? Qt::DragLinkCursor : Qt::ForbiddenCursor);
            hint_->setText(!target ? priorHint_ : mountAllowed_ ?
                QString(uiText("Kinetica", "Отпустите, чтобы закрепить датчик на «%1». Esc — отменить.")).arg(doc_.nodes.value(target).name) :
                !scene_->editing() ? uiText("Kinetica", "Остановите симуляцию, чтобы изменить крепление.") :
                uiText("Kinetica", "Для энкодера нужен шарнир с подходящей осью, для IMU и лидара — тело."));
        }
    }
    if (!moving_ && !panning_) {
        hover_ = pinAt(pointer_);
        const bool blocked = dragging_.id && hover_.id && (hover_.output == dragging_.output ||
                              !compatible_.contains({hover_.id,hover_.index}));
        if (blocked) hover_ = {};
        const int id = hit(pointer_);
        const bool eye = id && doc_.nodes.value(id).spatial() && eyeRect(shown(id)).contains(pointer_);
        const bool depth = id && doc_.nodes.value(id).type == "stereo" && depthToggle(shown(id)).contains(pointer_);
        const bool palette = id && stereo_ && shown(id).type == "stereo" && shown(id).depthPreview && paletteToggle(shown(id)).contains(pointer_);
        const bool inspect = id && !dragging_.id && !outputAt(shown(id),pointer_).isEmpty();
        viewport()->setToolTip(inspect ? uiText("Kinetica","Двойной щелчок — открыть в «Сигналах»") :
            palette ? uiText("Kinetica","Ближе — светлее. Чёрный — нет измерения.") : !eye ? QString() : doc_.nodes.value(id).pinned ?
            uiText("Kinetica","Скрыть в 3D") : uiText("Kinetica","Закрепить в 3D при смене выделения"));
        viewport()->setCursor(blocked ? Qt::ForbiddenCursor : hover_.id || eye || depth || palette || inspect ? Qt::PointingHandCursor :
                              id ? Qt::OpenHandCursor : Qt::ArrowCursor);
    }
    viewport()->update();
}

void Canvas::mouseReleaseEvent(QMouseEvent* e) {
    const auto at = mapToScene(e->position().toPoint());
    if (boxing_) {
        const QRectF area = QRectF(boxStart_,at).normalized();
        auto list = selectionIds();
        if (area.width() > 1 && area.height() > 1)
            for (const auto& node : displayed())
                if (!selection_.contains(node.id) && area.intersects(box(node))) list.append(node.id);
        return command({{"action","select"},{"ids",list}});
    }
    if (moving_ && selected_) {
        if (const int target = mountTarget(at))
            return command({{"action","mount"},{"id",selected_},{"parent",target}});
        const auto pos = (at - dragOffset_).toPoint();
        if (pos != doc_.nodes.value(selected_).pos)
            return command({{"action","move"},{"id",selected_},{"ids",selectionIds()},{"x",pos.x()},{"y",pos.y()}});
    }
    if (dragging_.id) {
        auto a = dragging_, b = pinAt(at);
        const int other = hit(at);
        if (!b.id && other && other != a.id && at.y() - doc_.nodes.value(other).pos.y() <= 31) {
            const auto& src = *doc_.nodes.constFind(a.id);
            const auto& dst = *doc_.nodes.constFind(other);
            const auto key = (a.output ? src.outputs : src.inputs).value(a.index);
            const int index = dst.matchPort(!a.output, key);
            if (index < 0 || src.type == "node" || dst.type == "node") {
                resetGesture();
                hint_->setText(uiText("Kinetica", "Нет однозначной пары. Укажите совместимый порт."));
                return;
            }
            b = {other,index,!a.output};
        }
        if (!a.output) std::swap(a, b);
        if (a.id && b.id && a.output && !b.output && a.id != b.id)
            return command({{"action","connect"},{"from",a.id},{"out",a.index},{"to",b.id},{"in",b.index}});
    }
    resetGesture();
    viewport()->update();
}

void Canvas::mouseDoubleClickEvent(QMouseEvent* e) {
    if (e->button() != Qt::LeftButton) return;
    resetGesture();
    const auto at = mapToScene(e->position().toPoint());
    const int id = hit(at);
    if (id && doc_.nodes.value(id).spatial() && eyeRect(shown(id)).contains(at)) return;
    if (id && doc_.nodes.value(id).type == "group")
        return command({{"action","fold"},{"id",id},{"on",!doc_.nodes.value(id).collapsed}});
    if (id) {
        const auto key = outputAt(shown(id),at);
        if (!key.isEmpty()) return showSignal(key);
    }
    if (id && doc_.nodes.value(id).type == "code") {
        command({{"action","code_open"},{"id",id}});
        return;
    }
    if (!id) {
        if (const auto* w = wireAt(at)) {
            const auto pos = at.toPoint() - QPoint(scopeRadius,scopeRadius);
            return command({{"action","insert_scope"},{"from",w->from},{"out",w->out},
                            {"to",w->to},{"in",w->in},{"x",pos.x()},{"y",pos.y()}});
        }
        addAt(at.toPoint() - QPoint(96,34));
    }
    else command({{"action","select"},{"id",id}});
    if (!inspector_->isHidden() && !properties_->isHidden()) {
        title_->setFocus();
        title_->selectAll();
    }
}

void Canvas::wheelEvent(QWheelEvent* e) {
    const double steps = e->pixelDelta().y() ? e->pixelDelta().y() / 100. : e->angleDelta().y() / 120.;
    if (!steps) { e->ignore(); return; }
    const auto at = e->position();
    command({{"action","zoom"},{"factor",std::pow(1.15,steps)},{"x",at.x()},{"y",at.y()}});
    e->accept();
}

bool Canvas::focusShortcut(const QKeyEvent* event) {
    return event->modifiers() == Qt::NoModifier &&
           (event->key() == Qt::Key_F || event->text().toLower() == QStringLiteral("а"));
}

bool Canvas::inspectorShortcut(const QKeyEvent* event) {
    return event->modifiers() == Qt::NoModifier &&
           (event->key() == Qt::Key_N || event->text().toLower() == QStringLiteral("т"));
}

bool Canvas::event(QEvent* e) {
    if (e->type() == QEvent::FocusOut) space_ = false;
    if (e->type() == QEvent::ShortcutOverride) {
        auto* k = static_cast<QKeyEvent*>(e);
        if (k->key() == Qt::Key_Space || (k->key() == Qt::Key_G && k->modifiers().testFlag(Qt::ControlModifier)) ||
            focusShortcut(k) || inspectorShortcut(k) || k->key() == Qt::Key_Delete || k->key() == Qt::Key_Backspace ||
            (k->key() == Qt::Key_Escape && (moving_ || dragging_.id || panning_ || boxing_)) ||
            k->matches(QKeySequence::Undo) || k->matches(QKeySequence::Redo)) {
            e->accept();
            return true;
        }
    }
    return QGraphicsView::event(e);
}

void Canvas::keyReleaseEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_Space) space_ = false;
    else QGraphicsView::keyReleaseEvent(e);
}

void Canvas::keyPressEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_Space) space_ = true;
    else if (e->key() == Qt::Key_G && e->modifiers() == Qt::ControlModifier && selection_.size() > 1) groupSelection();
    else if (e->key() == Qt::Key_G && e->modifiers() == (Qt::ControlModifier | Qt::ShiftModifier) &&
             doc_.nodes.value(selected_).type == "group") command({{"action","ungroup"},{"id",selected_}});
    else if (focusShortcut(e)) command({{"action","frame"},{"id",selected_}});
    else if (inspectorShortcut(e)) {
        if (!e->isAutoRepeat()) inspectorToggle_->click();
    }
    else if (e->key() == Qt::Key_Delete || e->key() == Qt::Key_Backspace) deleteNode();
    else if (e->key() == Qt::Key_Escape && (moving_ || dragging_.id || panning_ || boxing_)) { resetGesture(); viewport()->update(); }
    else if (e->matches(QKeySequence::Undo)) undo_->click();
    else if (e->matches(QKeySequence::Redo)) redo_->click();
    else QGraphicsView::keyPressEvent(e);
}

} // namespace graphui
