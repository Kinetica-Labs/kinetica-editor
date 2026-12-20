// A person's keys to the scene's panels (see ControllerKeys.h).
#include "ControllerKeys.h"
#include "UiLanguage.h"

#include "EditorOps.h"
#include "Gamepad.h"
#include "KeyPlace.h"
#include "SceneBuilder.h"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QJsonArray>
#include <QJsonObject>
#include <QKeyEvent>
#include <QKeySequence>
#include <QTimer>

#include <algorithm>

namespace {

std::string keyName(const QKeyEvent* e) {
    const int key = keyByPlace(e);
    return key == Qt::Key_Space ? "Space" : QKeySequence(key).toString().toStdString();
}

bool typing() {
    QWidget* w = QApplication::focusWidget();
    // A widget taking text says so (Qt::WA_InputMethodEnabled: fields, editors, the terminal); a spin box through its field.
    // The terminal once lost its «t» to the pult's T.
    return w && (w->testAttribute(Qt::WA_InputMethodEnabled) || qobject_cast<QAbstractSpinBox*>(w));
}

const char* doing(ke::ControlDrive d) {
    switch (d) {
    case ke::ControlDrive::Plane: return uiText("Kinetica", "по полу");
    case ke::ControlDrive::Lift: return uiText("Kinetica", "вверх-вниз");
    case ke::ControlDrive::Turn: return uiText("Kinetica", "поворот");
    case ke::ControlDrive::Grip: return uiText("Kinetica", "схват");
    case ke::ControlDrive::Jog: return uiText("Kinetica", "сустав");
    case ke::ControlDrive::Duty: return uiText("Kinetica", "мотор");
    case ke::ControlDrive::Value: return uiText("Kinetica", "значение");
    }
    return "";
}

} // namespace

ControllerKeys::ControllerKeys(EditorOps* ops, SceneBuilder* builder, QObject* parent) : QObject(parent), ops_(ops), builder_(builder) {
    qApp->installEventFilter(this);
    padTimer_ = new QTimer(this);
    padTimer_->setInterval(20); // 50 Hz, as a pad's report
    connect(padTimer_, &QTimer::timeout, this, &ControllerKeys::readPad);
}

ControllerKeys::~ControllerKeys() = default;

void ControllerKeys::usePad(std::unique_ptr<Gamepad> pad) { given_ = std::move(pad); }

double ControllerKeys::pluggedValue(const std::string& control) const { return found_ ? found_->value(control) : 0.0; }

bool ControllerKeys::hasBinds(const char* device) const {
    for (const ke::ControllerObject& c : builder_->graph().controllers)
        for (const ke::ControllerAction& a : c.actions)
            for (const ke::ControlBinding& b : a.bindings)
                if (b.device == device && !b.controls.empty()) return true;
    return false;
}

bool ControllerKeys::hasKeys() const { return hasBinds("keys"); }

void ControllerKeys::watchGraphPad(bool on) {
    if (graphPad_ == on) return;
    graphPad_ = on;
    if (graphPad_ || panelPad_) padTimer_->start();
    else padTimer_->stop();
}

void ControllerKeys::readPad() {
    // None: looked for again every second - by a person's window only: a run nobody watches (a self-test) is not driven
    // by whatever pad the machine has (a test's is its own, usePad).
    if (!found_ && qApp->property("keInteractive").toBool() && padLooks_++ % 50 == 0) found_ = Gamepad::open();
    if (!given_ && !found_) return;
    bool touched = false;
    for (std::unique_ptr<Gamepad>* pad : {&given_, &found_}) {
        if (*pad && !(*pad)->read()) pad->reset(); // unplugged: its controls at rest - a car let go stops, it does not run on
        touched = touched || (*pad && (*pad)->touched());
    }
    if (graphPad_) emit padSampled();
    if (!panelPad_) return;
    if (!pressed_ && touched) pressed_ = true, emit changed();
    send();
}

bool ControllerKeys::bound(const std::string& key) const {
    for (const ke::ControllerObject& c : builder_->graph().controllers)
        for (const ke::ControllerAction& a : c.actions)
            for (const ke::ControlBinding& b : a.bindings)
                if (b.device == "keys" && std::find(b.controls.begin(), b.controls.end(), key) != b.controls.end()) return true;
    return false;
}

std::vector<ControllerKeys::KeyRow> ControllerKeys::rows() const {
    std::vector<KeyRow> rows;
    if (!active_) return rows;
    for (const ke::ControllerObject& c : builder_->graph().controllers)
        for (const ke::ControllerAction& a : c.actions)
            for (const ke::ControlBinding& b : a.bindings) {
                if (b.device != "keys" || b.controls.empty()) continue;
                KeyRow row{{}, doing(a.drive)};
                for (const std::string& k : b.controls) row.keys << (k == "Space" ? QString(uiText("Kinetica", "пробел")) : QString::fromStdString(k));
                rows.push_back(row);
            }
    return rows;
}

QString ControllerKeys::note() const {
    QStringList parts;
    for (const KeyRow& row : rows()) parts << row.keys.join(' ') + " — " + row.doing;
    return parts.isEmpty() ? QString() : parts.join(" · ") + uiText("Kinetica", " · T — клавиши окну");
}

void ControllerKeys::setActive(bool on) {
    if (on == active_) return;
    active_ = on;
    pressed_ = false; // on again: the card says the keys again
    held_.clear();
    send(); // let go: every value back to rest
    emit changed();
}

void ControllerKeys::sync() {
    const bool playing = builder_->mode() == SceneBuilder::Mode::Playing;
    const bool edited = builder_->editing();
    if (playing && !playing_ && !active_ && hasKeys()) setActive(true); // ▶ with a panel: the keys are its
    panelPad_ = playing && hasBinds("gamepad");
    if (panelPad_ || graphPad_) padTimer_->start();
    else padTimer_->stop();
    if (edited) setActive(false), toggled_.clear(), sent_.clear(), padDown_.clear();
    else if (!playing && !held_.empty()) held_.clear(), send(); // paused: nothing held
    playing_ = playing;
}

// Each panel's actions from the keys held: a vector of four (up down left right), an axis of two (+ -), a button of
// one (held, or flipped by a press when a toggle); plus the pad's controls, a stick (left_stick) a vector. Sent where the
// value changed, one call a panel.
void ControllerKeys::send() {
    if (builder_->editing()) return;
    for (const ke::ControllerObject& c : builder_->graph().controllers) {
        QJsonObject values;
        for (const ke::ControllerAction& a : c.actions) {
            double x = 0, y = 0;
            bool keyed = false;
            for (const ke::ControlBinding& b : a.bindings) {
                if (b.device != "keys" || b.controls.empty()) continue;
                keyed = true;
                const auto down = [this](const std::string& k) { return held_.count(k) ? 1.0 : 0.0; };
                const std::vector<std::string>& k = b.controls;
                const double sign = b.invert ? -1 : 1;
                if (k.size() >= 4) x += sign * (down(k[3]) - down(k[2])), y += sign * (down(k[0]) - down(k[1]));
                else if (k.size() == 2) x += sign * (down(k[0]) - down(k[1]));
                else x += sign * (b.toggle ? (toggled_[std::to_string(c.id) + "/" + a.name] ? 1.0 : 0.0) : down(k[0]));
            }
            for (const ke::ControlBinding& b : a.bindings) {
                if (b.device != "gamepad" || b.controls.empty()) continue;
                keyed = true;
                const std::string& word = b.controls[0];
                const std::string side = word.substr(0, word.find('_'));
                const bool stick = word == "left_stick" || word == "right_stick";
                const auto at = [this](const std::string& control) { // none: at rest
                    return (given_ ? given_->value(control) : 0.0) + (found_ ? found_->value(control) : 0.0);
                };
                double px = at(stick ? side + "_x" : word), py = stick ? at(side + "_y") : 0.0;
                if (b.toggle) { // the same flip as a toggle key's, on the button's press
                    const std::string held = std::to_string(c.id) + "/" + a.name;
                    bool& wasDown = padDown_[held];
                    if (px > 0.5 && !wasDown) toggled_[held] = !toggled_[held];
                    wasDown = px > 0.5, px = toggled_[held] ? 1.0 : 0.0, py = 0;
                }
                const double sign = b.invert ? -1 : 1;
                x += sign * px, y += sign * py;
            }
            if (!keyed) continue;
            x = std::clamp(x, -1.0, 1.0), y = std::clamp(y, -1.0, 1.0);
            const QString text = a.value == ke::ControlValue::Vector2 ? QString("%1 %2").arg(x).arg(y) : QString::number(x);
            std::string& last = sent_[std::to_string(c.id) + "/" + a.name];
            if (last == text.toStdString() || (last.empty() && x == 0 && y == 0)) continue;
            last = text.toStdString();
            values.insert(QString::fromStdString(a.name), a.value == ke::ControlValue::Vector2 ? QJsonValue(QJsonArray{x, y}) : QJsonValue(x));
        }
        if (!values.isEmpty()) ops_->run("controller_input", QJsonObject{{"id", int(c.id)}, {"values", values}}, [](const QJsonObject&) {}, "ui");
    }
}

// Before shortcuts (ShortcutOverride): a bound key is the panel's while it is on; T flips it while the scene plays.
bool ControllerKeys::eventFilter(QObject* watched, QEvent* event) {
    const QEvent::Type t = event->type();
    if ((t != QEvent::KeyPress && t != QEvent::KeyRelease && t != QEvent::ShortcutOverride) || !playing_ || typing())
        return QObject::eventFilter(watched, event);
    auto* k = static_cast<QKeyEvent*>(event);
    if (k->modifiers() & (Qt::ControlModifier | Qt::AltModifier)) return QObject::eventFilter(watched, event);
    const std::string key = keyName(k);
    const bool flip = keyByPlace(k) == Qt::Key_T;
    if (!flip && !(active_ && bound(key))) return QObject::eventFilter(watched, event);
    event->accept();
    if (t == QEvent::ShortcutOverride || k->isAutoRepeat()) return true;
    if (flip) {
        if (t == QEvent::KeyPress && hasKeys()) setActive(!active_);
        return true;
    }
    if (t == QEvent::KeyPress) {
        held_.insert(key);
        if (!pressed_) pressed_ = true, emit changed(); // the first key: the person found them, the card goes
        for (const ke::ControllerObject& c : builder_->graph().controllers) // a toggle button flips on its press
            for (const ke::ControllerAction& a : c.actions)
                for (const ke::ControlBinding& b : a.bindings)
                    if (b.device == "keys" && b.toggle && b.controls.size() == 1 && b.controls[0] == key) {
                        bool& on = toggled_[std::to_string(c.id) + "/" + a.name];
                        on = !on;
                    }
    } else held_.erase(key);
    send();
    return true;
}
