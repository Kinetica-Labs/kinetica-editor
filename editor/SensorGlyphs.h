#pragma once
// The sensors in the 3D view (ke::SensorVis) as lines, the way the joints are drawn:
//   Энкодер - a ring about its axis with 8 ticks round it and a spoke that turns with its reading, the
//             shaft's own angle (a linear encoder's spoke turns a radian per 10 mm of travel);
//   IMU     - its chip, flat in the chip's x-y plane, and its three axes: x red, y green, z blue;
//   Сонар   - its two transducers and its beam, the 7.5-degree cone, as long as its echo - faint out to
//             the full 4 m when nothing answers;
//   Стерео  - the mount between its lenses and each lens's pyramid of view through its principal point: bright over
//             the depth's working range (from where both lenses see to where one pixel of disparity is 5 % of the
//             distance), faint grey beyond; selected - its angles and pixels on the near plane, the range at the planes
//             and the depth's step for one pixel at ruler ticks (1-2-5) on the axis.
// Edited, the sensors stand where the graph puts them (ke::sensorVisuals); playing, where the bodies
// carrying them are now (ke::Frame::sensors). Lines are pairs of points, x y z 0 each.
#include "OrbitCamera.h"
#include "sim/Simulation.h"

#include <QString>

#include <vector>

// A word of a sensor's glyph: written in the view where its point stands (a detailed glyph's numbers).
struct SensorWord {
    ke::Vector3 at;
    QString text;
};

struct SensorGlyphLines {
    std::vector<float> encoder, chip, axis[3], beam, faint, ray; // ray: a lidar's, thin and translucent - the scene shows through
    std::vector<float> hits; // a lidar's echoes: a point (x y z 0) where a ray met something - drawn as a dot a few pixels wide
    std::vector<SensorWord> words;
};

// detailed: the selected sensor's - a stereo camera adds its numbers and its depth's precision.
// Raw lidar rays start at the acquisition pose. Both modes keep the measured endpoints.
void appendSensorGlyph(SensorGlyphLines& out, const ke::SensorVis& v, bool detailed = false, bool rawLidar = false);
// Where the ray meets the ball round the sensor's glyph (t along the ray).
bool sensorHit(const ke::SensorVis& v, const Ray& ray, float& t);
