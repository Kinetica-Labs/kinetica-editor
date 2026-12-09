// OpticalFlow (OpticalFlow.h): the frame's flow with its jitter, and when it has nothing to follow.
#include "devices/OpticalFlow.h"

#include <cmath>

namespace ke {

Vector3 OpticalFlow::read(const Vector3& slide, double distance, int& quality) {
    const double fast = std::sqrt(double(slide.y) * slide.y + double(slide.z) * slide.z);
    if (distance < spec_.minM || distance > spec_.maxM || fast > spec_.maxRadS) return quality = 0, Vector3(0.0_r);
    quality = 255;
    if (!noise_) return Vector3(0.0_r, slide.y, slide.z);
    const Real y = slide.y + Real(random_.normal() * spec_.noiseRadS); // y drawn first: in one call's arguments the order is the compiler's
    return Vector3(0.0_r, y, slide.z + Real(random_.normal() * spec_.noiseRadS));
}

} // namespace ke
