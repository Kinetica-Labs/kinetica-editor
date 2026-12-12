// A game controller on Android (Gamepad.h): the package's activity (packaging/android/.../GameActivity.java) hands the
// pad's sticks, triggers and buttons here through JNI, on Android's thread; the panels read them on Qt's. Found once the
// pad has said anything.
#include "Gamepad.h"

#include <jni.h>

#include <mutex>

namespace {

struct Heard {
    std::mutex mutex;
    std::map<std::string, double> state;
    bool any = false;
};
Heard& heard() {
    static Heard h;
    return h;
}

double dead(double v) { return v > -0.08 && v < 0.08 ? 0.0 : v; } // a resting stick is seldom at 0 (Gamepad::kDead)

class AndroidPad : public Gamepad {
public:
    AndroidPad() { name_ = "android"; }
    bool read() override {
        std::lock_guard<std::mutex> lock(heard().mutex);
        state_ = heard().state;
        return true;
    }
};

} // namespace

std::unique_ptr<Gamepad> Gamepad::open() {
    std::lock_guard<std::mutex> lock(heard().mutex);
    return heard().any ? std::make_unique<AndroidPad>() : nullptr;
}

extern "C" JNIEXPORT void JNICALL Java_org_kinetica_game_GameActivity_padAxes(JNIEnv*, jclass, jfloat leftX, jfloat leftY, jfloat rightX,
                                                                              jfloat rightY, jfloat leftTrigger, jfloat rightTrigger) {
    std::lock_guard<std::mutex> lock(heard().mutex);
    auto& s = heard().state;
    s["left_x"] = dead(leftX), s["left_y"] = dead(leftY), s["right_x"] = dead(rightX), s["right_y"] = dead(rightY);
    s["left_trigger"] = leftTrigger, s["right_trigger"] = rightTrigger;
    heard().any = true;
}

extern "C" JNIEXPORT void JNICALL Java_org_kinetica_game_GameActivity_padButton(JNIEnv* env, jclass, jstring control, jboolean down) {
    const char* word = env->GetStringUTFChars(control, nullptr);
    {
        std::lock_guard<std::mutex> lock(heard().mutex);
        heard().state[word] = down ? 1.0 : 0.0;
        heard().any = true;
    }
    env->ReleaseStringUTFChars(control, word);
}
