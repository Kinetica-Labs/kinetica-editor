#pragma once
// An optical flow sensor, as a drone carries one looking down (a PixArt PMW3901 and its kind): a small camera that
// compares each frame with the last and reports how fast the picture of the surface slides across its view - an angular
// rate, rad/s, about its own y and z (it looks along its x). The slide is the sensor's speed across the view over the
// distance to the surface, plus its own turn: flow = (x × (-v)) / d - w across, so a host adds the gyroscope's turn back and
// multiplies by a range finder's distance to get the speed, v_y = -d (flow_z + w_z), v_z = d (flow_y + w_y). It sees a
// surface from min to max (80 mm to «infinity» for the PMW3901) along its axis (its 42 degree view is not modelled); nearer, or no surface, or
// sliding faster than its limit: quality 0 and no flow, as the chip's SQUAL falls. Its numbers (OpticalFlowSpec) come
// from data/sensors/optical_flow.csv. What the surface is and how the body moves is the physics' - the probe in
// sim/LiveSensors.cpp casts the axis and takes the point's velocity.
#include "core/Random.h"
#include "math/Vector3.h"

#include <cstdint>

namespace ke {

struct OpticalFlowSpec {
    double minM = 0.08, maxM = 30;  // the working range; «infinity» taken as 30 m
    double maxRadS = 7.4;           // the fastest slide it follows
    double rateHz = 100;            // frames a second the host reads
    double noiseRadS = 0.02;        // the flow's jitter (1 sigma) at full light
};

class OpticalFlow {
public:
    explicit OpticalFlow(const OpticalFlowSpec& spec = OpticalFlowSpec(), uint32_t seed = 1, bool noise = false) : spec_(spec), random_(seed), noise_(noise) {}

    // One frame: the true slide (rad/s, its y and z; x unused) of a surface at `distance` (< 0: none in view). The flow
    // a host reads, and its quality 0 ... 255 (0: nothing to follow - the flow then zero).
    Vector3 read(const Vector3& slide, double distance, int& quality);
    int64_t periodNs() const { return int64_t(1e9 / (spec_.rateHz > 0 ? spec_.rateHz : 1)); }
    const OpticalFlowSpec& spec() const { return spec_; }

private:
    OpticalFlowSpec spec_;
    Random random_;
    bool noise_;
};

} // namespace ke
