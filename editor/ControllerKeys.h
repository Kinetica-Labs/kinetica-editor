#pragma once
// A person's keys to the scene's panels while it plays (SceneGraph::controllers - the UR5e's «Пульт «Схват»»: W A S D
// along the floor, R F up and down, Z X a turn, Space the gripper). On while the scene plays with a panel that has
// keys, from the first ▶; T gives the keys back to the window and takes them again. Keys are read by their place on
// the board (KeyPlace.h: the Russian layout too); a key bound to a panel is the panel's while it is on - Space grips,
// it does not pause. A changed value is one call of controller_input (EditorOps): a script, an agent and a person
// move the arm the same way, and the console shows it. A text field keeps its keys. A game controller (Gamepad.h) is
// read 50 times a second while the scene plays, its bindings («bind grip gamepad a toggle») summed with the keys'; pulled
// out, its controls are at rest.
#include <QObject>
#include <QString>
#include <QStringList>

#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

class EditorOps;
class Gamepad;
class QTimer;
class SceneBuilder;

class ControllerKeys : public QObject {
    Q_OBJECT
public:
    ControllerKeys(EditorOps* ops, SceneBuilder* builder, QObject* parent = nullptr);
    ~ControllerKeys() override;
    void usePad(std::unique_ptr<Gamepad> pad); // a pad besides the one plugged in (a phone's thumb sticks, a self-test's)
    double pluggedValue(const std::string& control) const; // the plugged-in pad's control now (0: none)
    void watchGraphPad(bool on);
    const Gamepad* currentPad() const { return found_ ? found_.get() : given_.get(); }
    void sync();                // the mode changed: on at ▶ with a panel, off at ■, every key let go
    bool active() const { return active_; }
    bool waiting() const { return active_ && !pressed_; } // on, and no key of a panel pressed yet: the robot stands still
    struct KeyRow { QStringList keys; QString doing; };   // «W S A D» - «по полу»
    std::vector<KeyRow> rows() const; // every bound key of the scene's panels and what it does (empty: off)
    QString note() const;       // the rows in one line, for the simulation bar (empty: off)

signals:
    void padSampled();
    void changed();             // on or off

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    bool hasKeys() const;       // a panel of the scene with a key bound
    bool hasBinds(const char* device) const; // a panel of the scene with a control of `device` bound
    void readPad();             // the pad's news to the panels; plugged in again, found within a second
    void setActive(bool on);
    void send();                // every panel's values from the keys held, where they changed
    bool bound(const std::string& key) const;

    EditorOps* ops_;
    SceneBuilder* builder_;
    bool active_ = false, playing_ = false, pressed_ = false;
    std::set<std::string> held_;
    std::map<std::string, bool> toggled_;     // "panel/action": a toggle button's state
    std::map<std::string, std::string> sent_; // "panel/action": the value sent last, as text
    std::unique_ptr<Gamepad> given_, found_;  // usePad's, and the one plugged in: their controls summed
    QTimer* padTimer_ = nullptr;
    bool graphPad_ = false, panelPad_ = false;
    int padLooks_ = 0;                        // ticks since the last look for a pad
    std::map<std::string, bool> padDown_;     // "panel/action": a toggle's pad button down at the last read
};
