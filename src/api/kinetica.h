/* The C facade of the core (CApi.cpp): every operation of ops_list from any language with a C FFI - Rust, C#, Julia, Go,
   Python's ctypes - in its own process, no pipe. For scene operations with JSON in and JSON out, ke_call
   takes its name and arguments as the wire does and gives its answer as the wire does ({"ok": true, ...} or {"ok": false,
   "error": ...}). The C++ host behind it is api/Scene.h; the window's own operations (sim_play, view_*, ui_*) are not here.
   Serialize calls on a handle. Different handles own independent worlds, sensor tables and probe channels. */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ke_scene ke_scene;

/* A scene with its sensor tables read from <data_dir>/sensors ("" - none). Null: the folder is not there - ke_error(null)
   says why. */
ke_scene* ke_open(const char* data_dir);

/* An operation by name with its arguments as a JSON object (null or "" - none): its answer as JSON, never null; free it with
   ke_free. Never throws and never exits: a mistake is {"ok": false, "error": ...} and the scene is as it was. */
char* ke_call(ke_scene* scene, const char* op, const char* args_json);

/* What ke_open could not do (null scene), else the last ke_call's error, "" when it went well; owned by the library. */
const char* ke_error(const ke_scene* scene);

/* Optional, synchronous graph Code service. Write one UTF-8 JSON object ({value}, {values} or {error})
   into out and return its byte count, 0 on failure. Inputs are a JSON array. No reentry on this scene.
   Keep callback and user alive until unbound (null callback), scene replacement, stop or close. */
typedef size_t (*ke_graph_fn)(void* user, int node, int64_t ns, const char* inputs, char* out, size_t capacity);
void ke_set_graph_callback(ke_scene* scene, ke_graph_fn callback, void* user);

void ke_free(char* answer);
void ke_close(ke_scene* scene);

/* No scene or allocation for a controller tick. Zero-initialize one state per controller and reset
   it to zero on mode changes. Angles are radians, rates rad/s and dt seconds of simulated time. */
typedef struct ke_heading_state {
    double previous, target, request, rate, error;
    int ready;
} ke_heading_state;

enum ke_heading_mode { KE_HEADING_DIRECT = 0, KE_HEADING_RATE = 1, KE_HEADING_COURSE = 2 };

/* scale is the calibrated yaw rate at full stick. Quaternion order w,x,y,z. Returns a normalized
   turn in [-1,1], positive from +X to +Z. A missing state or invalid mode returns zero. */
double ke_heading_step(ke_heading_state* state, int mode, double scale, double throttle, double turn,
                       double w, double x, double y, double z, double pitch, double dt);

/* Sprint controllers. Zero-initialize each instance. Invalid dt (outside (0,0.1] seconds)
   resets the controller. No allocation or scene handle. */
enum ke_pitch_filter { KE_PITCH_COMPLEMENTARY = 0, KE_PITCH_KALMAN = 1, KE_PITCH_EKF = 2 };
typedef struct ke_axle_state {
    double elapsed, rest_y, rest_z, bias, pitch, rate, wheel, speed, pp, pb, bb;
    int64_t zero;
} ke_axle_state;
typedef struct ke_axle_estimate {
    double pitch, pitch_rate, wheel, wheel_rate, speed_mps;
} ke_axle_estimate;

/* Body acceleration in m/s^2, gyro X in rad/s, sum of the two 4096-count encoders.
   The estimate is zero during the first 1.25 s of calibration. Returns 0 on invalid pointer or filter. */
int ke_axle_step(ke_axle_state* state, int filter, double ax, double ay, double az, double gyro_x,
                 int64_t ticks, double dt, ke_axle_estimate* result);

typedef struct ke_balance_state { double target, travel, steer; } ke_balance_state;
typedef struct ke_wheel_rates { double left, right; } ke_wheel_rates;

/* Full-stick scales in m/s and rad/s, pitch and wheel angles in rad, rates in rad/s.
   Returns 0 on invalid pointer. Both wheels stop for invalid samples and falls. */
int ke_balance_step(ke_balance_state* state, double linear, double angular, double throttle, double turn,
                    double pitch, double pitch_rate, double wheel, double wheel_rate, double dt, ke_wheel_rates* result);

/* Fixed Sprint CNN v1. Buffers are contiguous, caller-owned, non-overlapping. Counts are in
   elements, not bytes. Return 1 on success, 0 on error (discard output). */
enum { KE_SPRINT_PIXELS = 256*512, KE_SPRINT_FEATURES = 2*32*64,
       KE_SPRINT_PARAMETERS = 3976, KE_SPRINT_ACTIVATIONS = 5730 };
/* Signed Q4 disparity -> normalized optical Z and support in CHW order. fx in pixels, baseline in m. */
int ke_sprint_pool(const int16_t* disparity, size_t pixels, double fx, double baseline, float* image, size_t features);
/* Weights (OIHW or OI) then biases per layer. All six outputs in order, ending in throttle and turn. */
int ke_sprint_infer(const float* image, size_t features, const float* weights, size_t parameters,
                    float* output, size_t activations);

#ifdef __cplusplus
}
#endif
