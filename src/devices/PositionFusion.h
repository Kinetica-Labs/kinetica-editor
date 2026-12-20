// Estimate IMU position and velocity in the scene frame from acceleration and timestamped position fixes.
#pragma once
#include "math/KalmanAxis.h"
#include "math/Vector3.h"
#include <algorithm>
#include <cstdint>

namespace ke {
struct PositionFusion {
    enum class Method { Kalman, Complementary };
    Method method = Method::Kalman;
    Vector3 position{0}, velocity{0};
    int64_t time = -1, lastFix = -1;
    KalmanAxis axes[3];

    // A method change keeps the current motion estimate and starts a new covariance.
    void select(Method next) {
        if (method == next) return;
        method = next;
        for (auto& axis : axes) axis.started = false;
    }

    // Fixed-gain alpha-beta correction or covariance-weighted correction of the same prediction.
    void update(int64_t ns, Vector3 acceleration, int64_t fixNs, Vector3 fix, Vector3 sigma, Real correlation) {
        if (ns < 0 || fixNs < 0 || fixNs > ns || ns == time) return;
        if (time < 0 || ns < time || ns - time > 250000000 || fixNs < lastFix) {
            position = fix;
            velocity = Vector3(0);
            for (int i = 0; i < 3; ++i) axes[i].start(fix[i],0,sigma[i],1,0.3_r);
            lastFix = fixNs;
            time = ns;
            return;
        }
        const Real dt = Real((ns-time)*1e-9);
        const Real elapsed = Real((fixNs-lastFix)*1e-9);
        const bool fresh = fixNs > lastFix;
        time = ns;
        if (fresh) lastFix = fixNs;
        const auto at = fix + velocity * Real((ns-fixNs)*1e-9);
        if (method == Method::Complementary) {
            position = position + velocity * dt + acceleration * (dt*dt/2);
            velocity = velocity + acceleration * dt;
            if (fresh) {
                const auto residual = at - position;
                position = position + residual * 0.6_r;
                velocity = velocity + residual * (0.12_r/elapsed);
            }
            return;
        }
        for (int i = 0; i < 3; ++i) {
            auto& axis = axes[i];
            if (!axis.started) axis.start(position[i],velocity[i],sigma[i],1,0.3_r);
            axis.predict(acceleration[i],dt,0.15_r,0.02_r,sigma[i],std::max(0.001_r,correlation));
            if (fresh) axis.correctPosition(at[i]);
            position[i] = axis.x[KalmanAxis::Place];
            velocity[i] = axis.x[KalmanAxis::Velocity];
        }
    }
};
} // namespace ke
