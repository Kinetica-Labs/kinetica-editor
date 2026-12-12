#pragma once
// A person's game controller, in the words of a controller's bindings (ControlBinding in scene/SceneGraph.h: left_x,
// right_y, left_trigger, a, start...): a stick's y up positive, a trigger 0..1, a button 0 or 1, a stick's few
// hundredths around its middle 0. What each axis and button is comes from the device (on Linux its axis and button maps:
// the input codes), not from their order - a DualShock, an Xbox pad and a Switch Pro read alike. ControllerKeys sends it
// to the scene's panels with the keys. The platform halves, one file each (CMake picks): Gamepad_linux.cpp
// (/dev/input/js*), Gamepad_android.cpp (what the package's activity hears), Gamepad_none.cpp (no pad yet).
#include <map>
#include <memory>
#include <string>

class Gamepad {
public:
    virtual ~Gamepad() = default;
    static std::unique_ptr<Gamepad> open(); // the first pad plugged in (null: none)
    virtual bool read() = 0;                // take what it said since the last read; false: it is gone (unplugged)
    double value(const std::string& control) const {
        const auto it = state_.find(control);
        return it != state_.end() ? it->second : 0.0;
    }
    bool touched() const { // a control off its rest: a hand on the pad
        for (const auto& [control, v] : state_)
            if (v != 0) return true;
        return false;
    }
    const std::string& name() const { return name_; }

protected:
    static constexpr double kDead = 0.08; // a stick's share around its middle read as 0: a resting stick is seldom at 0
    std::map<std::string, double> state_;
    std::string name_;
};
