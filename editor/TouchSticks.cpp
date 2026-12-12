// Two thumb sticks over the game's view (see TouchSticks.h).
#include "TouchSticks.h"

#include <QInputDevice>
#include <QPainter>
#include <QTimer>
#include <QTouchEvent>

#include <algorithm>
#include <cmath>

namespace {

// The sticks as a pad: what they read now, at each of the panels' reads.
class TouchPad : public Gamepad {
public:
    explicit TouchPad(TouchSticks* sticks) : sticks_(sticks) { name_ = "touch"; }
    bool read() override {
        if (!sticks_) return false;
        for (const char* control : {"left_x", "left_y", "right_x", "right_y"}) state_[control] = sticks_->value(control);
        return true;
    }

private:
    QPointer<TouchSticks> sticks_;
};

} // namespace

TouchSticks::TouchSticks(QWidget* view) : QWidget(view) {
    setObjectName("touchSticks"); // only in a game on a touch screen: not in the window's table of names (ui.md)
    setAttribute(Qt::WA_AcceptTouchEvents);
    setAttribute(Qt::WA_TranslucentBackground);
    setGeometry(view->rect());
    view->installEventFilter(this);
    raise();
    show();
}

bool TouchSticks::touchScreen() {
    for (const QInputDevice* d : QInputDevice::devices())
        if (d->type() == QInputDevice::DeviceType::TouchScreen) return true;
    return false;
}

std::unique_ptr<Gamepad> TouchSticks::pad() { return std::make_unique<TouchPad>(this); }

void TouchSticks::follow(std::function<double(const std::string&)> pad) {
    follow_ = std::move(pad);
    auto* repaint = new QTimer(this);
    connect(repaint, &QTimer::timeout, this, qOverload<>(&QWidget::update));
    repaint->start(33);
}

double TouchSticks::radius() const { return std::max(40.0, std::min(width(), height()) / 8.0); }

QPointF TouchSticks::travel(const Stick& s) const {
    if (s.touch < 0) return {};
    QPointF d = (s.at - s.origin) / radius();
    const double length = std::hypot(d.x(), d.y());
    if (length > 1) d /= length;
    return {d.x(), -d.y()};
}

double TouchSticks::value(const std::string& control) const {
    const QPointF t = travel(control.rfind("left", 0) == 0 ? left_ : right_);
    return control.back() == 'x' ? t.x() : t.y();
}

bool TouchSticks::eventFilter(QObject* watched, QEvent* e) {
    if (watched == parent() && e->type() == QEvent::Resize) setGeometry(static_cast<QWidget*>(watched)->rect());
    return QWidget::eventFilter(watched, e);
}

bool TouchSticks::event(QEvent* e) {
    if (e->type() != QEvent::TouchBegin && e->type() != QEvent::TouchUpdate && e->type() != QEvent::TouchEnd && e->type() != QEvent::TouchCancel)
        return QWidget::event(e);
    for (const QEventPoint& p : static_cast<QTouchEvent*>(e)->points()) {
        Stick* s = p.id() == left_.touch ? &left_ : p.id() == right_.touch ? &right_ : nullptr;
        if (!s && p.state() == QEventPoint::Pressed) {
            const QWidget* above = parentWidget()->childAt(mapToParent(p.position().toPoint()));
            if (above && above != this && !isAncestorOf(above)) continue; // a button over the sticks (the game's camera) is its own
            s = p.position().x() < width() / 2.0 ? &left_ : &right_;
            if (s->touch >= 0) continue; // that half has its thumb
            s->touch = p.id(), s->origin = p.position();
        }
        if (!s) continue;
        s->at = p.position();
        if (p.state() == QEventPoint::Released || e->type() == QEvent::TouchCancel) s->touch = -1; // let go: back to the middle
    }
    update();
    e->accept();
    return true;
}

// Each stick a ring where its thumb came down and a knob where it is; a resting one faint in its corner.
void TouchSticks::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const double r = radius();
    const auto draw = [&](const Stick& s, const QPointF& rest, const char* side) {
        QPointF t = travel(s);
        if (s.touch < 0 && follow_) t = {follow_(std::string(side) + "_x"), follow_(std::string(side) + "_y")}; // the pad's
        const bool held = s.touch >= 0 || t != QPointF();
        const QPointF centre = s.touch >= 0 ? s.origin : rest;
        p.setPen(QPen(QColor(255, 255, 255, held ? 150 : 60), 3));
        p.setBrush(QColor(0, 0, 0, held ? 60 : 25));
        p.drawEllipse(centre, r, r);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, held ? 170 : 60));
        p.drawEllipse(centre + QPointF(t.x(), -t.y()) * r, r * 0.4, r * 0.4);
    };
    draw(left_, QPointF(r * 2.4, height() - r * 1.8), "left"); // clear of the edges a phone's rounded corners and camera cut
    draw(right_, QPointF(width() - r * 2.4, height() - r * 1.8), "right");
}
