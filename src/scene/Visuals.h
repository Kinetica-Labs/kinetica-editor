#pragma once
// What a viewer draws of a robot besides its bodies: the joints as gizmos, the sensors as glyphs, the
// IK goals on their paths. The graph gives them at its own poses while it is edited (Assembly.h:
// jointVisuals, sensorVisuals); the running world at the poses its bodies have now (src/sim).
#include "devices/Lens.h"
#include "devices/Lidar.h"
#include "math/Math.h"
#include "scene/JointModel.h"

#include <cstdint>
#include <vector>

namespace ke {

struct JointVis {
    uint32_t id = 0;         // the joint's own (0: a ghost of one not made yet)
    JointType type = JointType::Hinge;
    Vector3 anchorA, anchorB, axis;
    // What it ties, for the tie drawn from each body to the joint: the two bodies' own places. `grounded`: b is the
    // world, and bodyB is not used.
    uint32_t a = 0, b = 0;
    Vector3 bodyA, bodyB;
    bool grounded = false;
    Vector3 reference{1.0_r, 0.0_r, 0.0_r};
    Real angle = 0;          // hinge [rad]
    bool limited = false;
    Real lower = 0, upper = 0;
    Real size = 0.05_r;
    // Both frames in the world, and per freedom (travel x y z, turn x y z of frame b) its motion, limits, coordinate now,
    // whether driven, and a servo's target: what the glyph is drawn from (editor/JointGlyphs.h).
    Quaternion frameA{}, frameB{};
    JointMotion motion[6] = {JointMotion::Locked, JointMotion::Locked, JointMotion::Locked,
                             JointMotion::Locked, JointMotion::Locked, JointMotion::Locked};
    Real lowers[6] = {0, 0, 0, 0, 0, 0}, uppers[6] = {0, 0, 0, 0, 0, 0}, coordinates[6] = {0, 0, 0, 0, 0, 0};
    bool driven[6] = {false, false, false, false, false, false};
    bool servo[6] = {false, false, false, false, false, false};
    Real targets[6] = {0, 0, 0, 0, 0, 0};
    bool held = true; // in play: the engine holds it (false: it has no joint of this kind - the links go free)
};

// The sensors (SensorObject) as glyphs: an encoder's ring about its axis, an IMU's chip and axes, a
// sonar's beam as long as its echo - where they are now, and what they read.
struct SensorVis {
    uint32_t id = 0;
    int kind = 0;               // SensorKind: 0 encoder, 1 IMU, 2 sonar, 3 touch, 4 wrench, 5 effort, 6 stereo, 7 lidar
    Vector3 position{0.0_r};
    Quaternion rotation{};      // the sensor's frame: its x the measured axis or the beam
    Real reading = 0;           // an encoder's turn [rad] or travel [m]; a sonar's distance (-1: no echo)
    Real size = 0.03_r;         // the glyph's scale [m]
    Real fovDeg = 0, baseline = 0, aspect = 0; // a stereo camera: its horizontal field of view, the distance between its lenses, height / width
    int width = 0, height = 0;  // ... and the pixels of each picture it takes
    Real cx = 0, cy = 0;        // ... and its principal point, px (OpenCV: the top left pixel's centre is 0, 0)
    LensDistortion lens;              // a camera's lens (devices/Lens.h)
    Real rectify = -1;                // its picture straightened, crop alpha 0..1; below 0 - raw
    bool projector = false;           // a stereo camera: its projector lays its pattern of dots on what both eyes film
    LidarSpec lidar;            // a lidar: its pattern of rays and range
    std::vector<Real> ranges;   // ... what its rays read in a running world, in their order (-1: nothing; none: not yet)
    // The housing follows the current pose. Each scan stays fixed where it was acquired.
    bool hasScanPose = false;
    Vector3 scanPosition{0};
    Quaternion scanRotation{};
};

// An IK goal that walks a path (Entity::path), where the world has taken it now.
struct GoalVis {
    uint32_t id = 0;
    Vector3 position{0.0_r};
    Quaternion rotation{};
};

} // namespace ke
