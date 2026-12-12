#pragma once
// Two sticks under a person's thumbs over the game's view, for a screen with no keys (a phone): a touch on the left half
// is the left stick, on the right half the right stick, each centred where the thumb came down; its travel over a
// radius of an eighth of the screen's short side is the stick's full value. To the panels they are a game controller
// (Gamepad.h) - left_x, left_y, right_x, right_y -, so the scene's own gamepad bindings drive the robot: a car's throttle
// on the left stick's y, its steering on the right stick's x. A plugged-in pad's sticks are shown on them as they move
// (follow). Shown only on a touch screen, in a game (MainWindowStart.cpp).
#include "Gamepad.h"

#include <QPointF>
#include <QPointer>
#include <QWidget>

#include <functional>

class TouchSticks : public QWidget {
public:
    explicit TouchSticks(QWidget* view);
    std::unique_ptr<Gamepad> pad(); // a game controller reading these sticks, for ControllerKeys::usePad
    double value(const std::string& control) const;
    static bool touchScreen();      // the machine has one
    void follow(std::function<double(const std::string&)> pad); // draw this pad's sticks where no thumb is

protected:
    bool event(QEvent* e) override;
    bool eventFilter(QObject* watched, QEvent* e) override;
    void paintEvent(QPaintEvent*) override;

private:
    struct Stick { int touch = -1; QPointF origin, at; };
    double radius() const;
    QPointF travel(const Stick& s) const; // -1..1 each way, y up
    Stick left_, right_;
    std::function<double(const std::string&)> follow_;
};
