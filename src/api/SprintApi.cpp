// Typed C interface to Sprint's real-time controllers and stereo model.
#include "api/kinetica.h"

#include "devices/BalanceControl.h"
#include "devices/StereoPilot.h"

static_assert(KE_SPRINT_PIXELS == ke::sprint::pixels && KE_SPRINT_FEATURES == ke::sprint::features);
static_assert(KE_SPRINT_PARAMETERS == ke::sprint::parameters && KE_SPRINT_ACTIVATIONS == ke::sprint::activations);

extern "C" {

int ke_axle_step(ke_axle_state* state, int filter, double ax, double ay, double az, double gyro_x,
                 int64_t ticks, double dt, ke_axle_estimate* result) {
    if (!state || !result) return 0;
    ke::PitchFilter mode;
    switch (filter) {
    case KE_PITCH_COMPLEMENTARY: mode = ke::PitchFilter::Complementary; break;
    case KE_PITCH_KALMAN: mode = ke::PitchFilter::Kalman; break;
    case KE_PITCH_EKF: mode = ke::PitchFilter::Ekf; break;
    default: return 0;
    }
    ke::AxleObserver observer{state->elapsed, state->rest_y, state->rest_z, state->bias, state->pitch,
                              state->rate, state->wheel, state->speed, state->pp, state->pb, state->bb, state->zero};
    const auto sample = observer.step(mode, {ax,ay,az}, gyro_x, ticks, dt);
    *state = {observer.elapsed, observer.restY, observer.restZ, observer.bias, observer.pitch, observer.rate,
              observer.wheel, observer.speed, observer.pp, observer.pb, observer.bb, observer.zero};
    *result = {sample.pitch, sample.pitchRate, sample.wheel, sample.wheelRate, sample.speedMps};
    return 1;
}

int ke_balance_step(ke_balance_state* state, double linear, double angular, double throttle, double turn,
                    double pitch, double pitch_rate, double wheel, double wheel_rate, double dt, ke_wheel_rates* result) {
    if (!state || !result) return 0;
    ke::BalanceControl control{state->target, state->travel, state->steer};
    const auto rates = control.step(linear, angular, throttle, turn, pitch, pitch_rate, wheel, wheel_rate, dt);
    *state = {control.target, control.travel, control.steer};
    *result = {rates[0], rates[1]};
    return 1;
}

int ke_sprint_pool(const int16_t* disparity, size_t pixels, double fx, double baseline, float* image, size_t features) {
    if (!disparity || !image || pixels != KE_SPRINT_PIXELS || features != KE_SPRINT_FEATURES) return 0;
    return ke::sprint::pool(disparity, fx, baseline, image);
}

int ke_sprint_infer(const float* image, size_t features, const float* weights, size_t parameters,
                    float* output, size_t activations) {
    if (!image || !weights || !output || features != KE_SPRINT_FEATURES ||
        parameters != KE_SPRINT_PARAMETERS || activations != KE_SPRINT_ACTIVATIONS) return 0;
    return ke::sprint::infer(image, weights, output);
}

} // extern "C"
