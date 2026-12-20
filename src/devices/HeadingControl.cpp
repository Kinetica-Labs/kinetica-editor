// Port of the Sprint heading loop. The command already in effect covers the preceding interval.
#include "math/ElementaryFunctions.h"
#include "devices/HeadingControl.h"

#include <algorithm>
#include <cmath>

namespace ke {

double HeadingControl::step(HeadingMode mode, double scale, double throttle, double turn,
                            const std::array<double, 4>& q, double pitch, double dt) {
    constexpr double tau = 6.28318530717958647693;
    constexpr double maxError = .18, rateTime = .05, courseGain = 2., rateGain = .20;
    if (!(dt > 0 && dt <= .1) || !std::isfinite(pitch) || std::abs(pitch) > .85 ||
        !std::isfinite(throttle) || !std::isfinite(turn) || (throttle == 0 && turn == 0) ||
        !std::isfinite(scale) || scale <= 0) {
        *this = {};
        return 0;
    }
    turn = std::clamp(turn, -1., 1.);
    if (mode == HeadingMode::Direct) return turn;
    const auto& [w, x, y, z] = q;
    const double norm = w*w + x*x + y*y + z*z;
    if (!(norm > .95 && norm < 1.05)) {
        *this = {};
        return 0;
    }
    const double yaw = ke::atan2(2*(x*z - w*y), norm - 2*(y*y + z*z));
    if (!ready) {
        ready = true;
        target = yaw;
    } else {
        const double delta = std::remainder(yaw - previous, tau);
        rate += (1 - ke::exp(-dt / rateTime)) * (delta / dt - rate);
        if (mode == HeadingMode::Course) {
            error = std::clamp(std::remainder(target + dt*request - yaw, tau), -maxError, maxError);
            target = std::remainder(yaw + error, tau);
        }
    }
    previous = yaw;
    request = scale*turn;
    const double desired = request + courseGain*error;
    return std::clamp(turn + rateGain*(desired - rate), -1., 1.);
}

} // namespace ke
