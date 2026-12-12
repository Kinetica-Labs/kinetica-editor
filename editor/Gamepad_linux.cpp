// A game controller on Linux: the joystick device /dev/input/js*, read without blocking (Gamepad.h). Its axis and button
// maps (JSIOCGAXMAP, JSIOCGBTNMAP) give each control's input code, and the code its word.
#include "Gamepad.h"

#include <linux/joystick.h>

#include <fcntl.h>
#include <glob.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <utility>

namespace {

struct Axis { const char* word; int sign; }; // sign 0: a trigger, its rest -1 read as 0..1
const std::map<int, Axis> kAxes = {{ABS_X, {"left_x", 1}},  {ABS_Y, {"left_y", -1}},       {ABS_RX, {"right_x", 1}},
                                   {ABS_RY, {"right_y", -1}}, {ABS_Z, {"left_trigger", 0}}, {ABS_RZ, {"right_trigger", 0}}};
const std::map<int, const char*> kButtons = {{BTN_SOUTH, "a"},      {BTN_EAST, "b"},           {BTN_NORTH, "y"},
                                             {BTN_WEST, "x"},       {BTN_TL, "left_bumper"},   {BTN_TR, "right_bumper"},
                                             {BTN_TL2, "left_trigger"}, {BTN_TR2, "right_trigger"}, {BTN_SELECT, "back"},
                                             {BTN_START, "start"}}; // by their place on the pad, whatever is printed there

class LinuxPad : public Gamepad {
public:
    LinuxPad(int fd, std::string name) : fd_(fd) {
        name_ = std::move(name);
        ioctl(fd_, JSIOCGAXMAP, axes_);
        ioctl(fd_, JSIOCGBTNMAP, buttons_);
        for (uint8_t code : axes_) analogTriggers_ = analogTriggers_ || code == ABS_Z || code == ABS_RZ;
    }
    ~LinuxPad() override { close(fd_); }

    bool read() override {
        js_event events[64];
        for (;;) {
            const ssize_t n = ::read(fd_, events, sizeof events);
            if (n < 0) return errno == EAGAIN || errno == EINTR;
            if (n == 0) return false;
            for (ssize_t k = 0; k < n / ssize_t(sizeof(js_event)); ++k) take(events[k]);
            if (size_t(n) < sizeof events) return true;
        }
    }

private:
    void take(const js_event& e) {
        const int type = e.type & ~JS_EVENT_INIT; // INIT: the state it says on opening
        if (type == JS_EVENT_AXIS && e.number < sizeof axes_) {
            const auto it = kAxes.find(axes_[e.number]);
            if (it == kAxes.end()) return;
            const double v = e.value / 32767.0;
            state_[it->second.word] = it->second.sign == 0 ? (v + 1) / 2 : v > -kDead && v < kDead ? 0.0 : it->second.sign * v;
        } else if (type == JS_EVENT_BUTTON && e.number < sizeof buttons_ / sizeof buttons_[0]) {
            const auto it = kButtons.find(buttons_[e.number]);
            const bool trigger = buttons_[e.number] == BTN_TL2 || buttons_[e.number] == BTN_TR2;
            if (it != kButtons.end() && !(trigger && analogTriggers_)) state_[it->second] = e.value ? 1.0 : 0.0; // a trigger's travel, not its click
        }
    }

    int fd_;
    uint8_t axes_[ABS_CNT] = {};
    uint16_t buttons_[KEY_MAX - BTN_MISC + 1] = {};
    bool analogTriggers_ = false;
};

} // namespace

std::unique_ptr<Gamepad> Gamepad::open() {
    glob_t found{};
    std::unique_ptr<Gamepad> pad;
    if (glob("/dev/input/js*", 0, nullptr, &found) == 0)
        for (size_t k = 0; k < found.gl_pathc && !pad; ++k) {
            const int fd = ::open(found.gl_pathv[k], O_RDONLY | O_NONBLOCK);
            if (fd < 0) continue;
            char name[128] = {};
            ioctl(fd, JSIOCGNAME(sizeof name - 1), name);
            pad = std::make_unique<LinuxPad>(fd, name);
        }
    globfree(&found);
    return pad;
}
