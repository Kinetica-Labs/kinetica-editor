// Spatial graph overlays share the viewport's depth-tested line renderer.
#include "GraphOverlay.h"
#include "JointGlyphs.h"
#include "SensorGlyphs.h"
#include "scene/Assembly.h"
#include <algorithm>
#include <cmath>

void LineLayer::followLidar(const ke::Frame& frame) {
    if (!liveLidar) return;
    for (const auto& sensor : frame.sensors) {
        if (sensor.id != liveLidar) continue;
        // Two xyzw vertices per segment. Never move the measured endpoint.
        for (size_t i = 0; i + 7 < lines.size(); i += 8) {
            lines[i] = float(sensor.position.x);
            lines[i+1] = float(sensor.position.y);
            lines[i+2] = float(sensor.position.z);
        }
        return;
    }
}

namespace graphui {
namespace {
using ke::Vector3;
using ke::Real;

void segment(LineLayer& layer, Vector3 a, Vector3 b) {
    layer.lines.insert(layer.lines.end(),{float(a.x),float(a.y),float(a.z),0,float(b.x),float(b.y),float(b.z),0});
}

void marker(LineLayer& layer, Vector3 p, Real radius) {
    Vector3 prev = p + Vector3(radius,0,0);
    for (int i = 1; i <= 48; ++i) {
        const Real a = ke::kPi * i / 24;
        const Vector3 next = p + Vector3(radius*std::cos(a),0,radius*std::sin(a));
        if (i % 12 != 0) segment(layer,prev,next);
        prev = next;
    }
    for (int axis : {0,2}) {
        Vector3 d(0);
        d[axis] = radius;
        segment(layer,p-d*.42f,p+d*.42f);
        for (int sign : {-1,1}) segment(layer,p+d*Real(sign)*.82f,p+d*Real(sign)*1.18f);
    }
}

void arrow(LineLayer& layer, Vector3 from, Vector3 d) {
    const Real length = ke::length(d);
    if (length < .003f) return;
    const auto axis = d / length;
    const auto side = ke::normalize(ke::cross(axis,std::abs(axis.y) < .9f ? Vector3(0,1,0) : Vector3(1,0,0)));
    const auto tip = from+d;
    const Real head = std::min(Real(.048),length*.3f);
    segment(layer,from,tip);
    for (int sign : {-1,1}) segment(layer,tip,tip-axis*head+side*(head*Real(sign)*.48f));
}

void axes(std::vector<LineLayer>& layers, Vector3 origin, const ke::Quaternion& q, Real size) {
    const QVector4D colours[] = {{1,.32f,.23f,1},{.34f,1,.55f,1},{.28f,.62f,1,1}};
    for (int k = 0; k < 3; ++k) {
        Vector3 axis(0);
        axis[k] = size;
        layers.push_back({{},colours[k],3});
        arrow(layers.back(),origin,q.rotate(axis));
    }
}

// The body estimate is relative to the initial heading. Only the authored mount
// and initial heading orient the dial. Never use the live body rotation to correct drift.
void imuBasis(std::vector<LineLayer>& layers, const ke::SensorVis& sensor, const ke::SceneGraph& scene,
              const ke::Quaternion& body) {
    const auto* mount = ke::findObject(scene,sensor.id);
    if (!mount) return;
    ke::Quaternion heading;
    if (const auto* parent = ke::findEntity(scene,mount->parent)) {
        Vector3 p;
        ke::Quaternion initial;
        ke::worldPose(scene,*parent,p,initial);
        const auto forward = initial.rotate({1,0,0});
        if (forward.x*forward.x + forward.z*forward.z > 1e-8f)
            heading = ke::Quaternion::fromAxisAngle({0,1,0},std::atan2(-forward.z,forward.x));
    }
    const Real size = sensor.size * 7;
    const Vector3 up(0,size,0);
    LineLayer vertical{{},{.87f,.92f,1,.78f},1.5f};
    for (int i = 0; i < 8; ++i) {
        const auto start = sensor.position + up*(i*.15f);
        segment(vertical,start,start+up*.08f);
    }
    layers.push_back(std::move(vertical));
    axes(layers,sensor.position,heading*body*ke::objectRotation(*mount),size);
}

void jointLayers(std::vector<LineLayer>& layers, const ke::JointVis& joint) {
    // Use the same axis, limits, positive direction and stop colours as the scene tool.
    JointGlyphLines glyph;
    appendJointGlyph(glyph,joint,std::clamp(float(joint.size)*2.4f,.055f,.40f));
    if (!glyph.shape.empty()) layers.push_back({std::move(glyph.shape),kJointColour,3});
    if (!glyph.limit.empty()) layers.push_back({std::move(glyph.limit),{1,.3f,.25f,1},3});
}

void encoderLayers(std::vector<LineLayer>& layers, const ke::SensorVis& sensor,
                   const ke::Frame& frame, const ke::SceneGraph* scene,
                   const ke::SensorReading* sample, int direction) {
    // Keep the scale in the sensor's stationary frame. For a coaxial cylinder put it
    // just beyond the outer cap so the wheel cannot hide its own dial.
    auto origin = sensor.position;
    Real radius = sensor.size * 3;
    const auto axis = sensor.rotation.rotate({1,0,0});
    if (const auto* device = scene ? ke::findObject(*scene,sensor.id) : nullptr) {
        const auto joint = std::find_if(frame.joints.begin(),frame.joints.end(),
            [&](const auto& j){ return j.id == device->parent; });
        const auto* rotor = joint != frame.joints.end() ? ke::findEntity(*scene,joint->a) : nullptr;
        if (rotor && rotor->shape == ke::ShapeKind::Cylinder && ke::length(joint->bodyA-origin) < .001f) {
            const auto wheel = std::find_if(frame.bodies.begin(),frame.bodies.end(),
                [&](const auto& body){ return body.object == joint->a; });
            if (wheel != frame.bodies.end() && std::abs(ke::dot(wheel->rot.rotate({0,1,0}),axis)) > .999f) {
                radius = std::min(rotor->size.x,rotor->size.z)*.415f;
                const Real side = joint->grounded ? 1 : ke::dot(origin-joint->bodyB,axis);
                origin += axis * std::copysign(rotor->size.y*.5f + .015f*radius,side);
            }
        }
    }
    const auto zero = sensor.rotation.rotate({0,1,0});
    const auto quarter = ke::cross(axis,zero);
    const auto at = [&](Real angle, Real scale) {
        return origin + (zero*std::cos(angle) + quarter*std::sin(angle))*(scale*radius);
    };
    LineLayer scale{{},{.34f,.88f,1,.92f},2};
    for (int i = 0; i < 72; ++i) {
        const Real a = i*ke::kPi/36;
        segment(scale,at(a,1),at((i+1)*ke::kPi/36,1));
        if (i % 2 == 0) segment(scale,at(a,i % 6 == 0 ? .86f : .94f),at(a,1));
    }
    layers.push_back(std::move(scale));
    LineLayer index{{},{1,1,1,1},3};
    segment(index,at(0,.85f),at(0,1.11f));
    layers.push_back(std::move(index));
    if (!sample || !std::isfinite(sample->value)) return;
    const Real a = sample->value;
    LineLayer needle{{},{.34f,1,.66f,1},3};
    segment(needle,origin,at(a,.84f));
    for (int sign : {-1,1}) segment(needle,at(a,.84f),at(a+sign*.10f,.68f));
    if (direction) {
        for (int i = 0; i < 12; ++i)
            segment(needle,at(a-direction*i*.06f,.64f),at(a-direction*(i+1)*.06f,.64f));
        for (int sign : {-1,1}) segment(needle,at(a,.64f),at(a-direction*.21f,.64f+sign*.09f));
    }
    layers.push_back(std::move(needle));
}

void scanLayers(std::vector<LineLayer>& layers, const Preview& preview, int id, bool split,
                uint32_t liveLidar, const ke::Frame* frame) {
    const auto* pose = preview.scanPose(id);
    const auto* scan = preview.scan(id);
    if (!pose || !scan || !pose->rays || pose->rays->size() != scan->obstacles.size()) return;
    LineLayer rays{{},{.27f,.84f,1,.15f}}, hits{{},{1,.52f,.19f,.98f},3}, floor{{},{.46f,.61f,.74f,.64f},2};
    const auto& dirs = *pose->rays;
    // Bound the drawing work for multi-ring lidars, leaving the scan itself untouched.
    const auto step = std::max<size_t>(1,(dirs.size()+4095)/4096);
    for (size_t k = 0; k < dirs.size(); k += step) {
        const bool ground = split && k < scan->ground.size() && scan->ground[k] > 0;
        const Real distance = ground ? scan->ground[k] : scan->obstacles[k];
        if (!(distance > 0) || !std::isfinite(distance)) continue;
        const Vector3 end = pose->origin + pose->rotation.rotate(dirs[k])*distance;
        if (!split) segment(rays,pose->origin,end);
        const Vector3 tick(0,.014f,0);
        segment(ground ? floor : hits,end-tick,end+tick);
    }
    if (!rays.lines.empty()) {
        rays.liveLidar = liveLidar;
        if (frame) rays.followLidar(*frame);
        layers.push_back(std::move(rays));
    }
    if (!floor.lines.empty()) layers.push_back(std::move(floor));
    if (!hits.lines.empty()) layers.push_back(std::move(hits));
}
} // namespace

std::vector<LineLayer> GraphOverlay::build(const Document& doc, const Preview& preview,
                                           const QSet<int>& visible, const ke::Frame* frame,
                                           const ke::SceneGraph* scene) {
    std::vector<LineLayer> layers;
    // A visible filter takes over the rays of its own lidar for the same sample.
    QSet<int> filteredSources;
    for (int id : visible) {
        const int source = preview.filteredLidar(id);
        if (source && visible.contains(source)) filteredSources.insert(source);
    }
    // Keep the draw order deterministic when two measured tracks coincide.
    auto ordered = visible.values();
    std::sort(ordered.begin(),ordered.end());
    std::vector<size_t> bodyTrails;
    for (int id : ordered) {
        if (filteredSources.contains(id)) continue;
        const auto node = doc.nodes.constFind(id);
        if (node == doc.nodes.cend()) continue;
        if (node->type == "code" && node->code.paths) {
            const auto plan = preview.paths(id);
            const auto draw = [&](const QString& name, QVector4D color, float width, Real height) {
                const auto lines = plan[name].toArray();
                if (lines.isEmpty()) return;
                layers.push_back({{},color,width});
                for (const auto& line : lines) {
                    Vector3 previous{};
                    bool first = true;
                    for (const auto& point : line.toArray()) {
                        const auto p = point.toArray();
                        const Vector3 here{Real(p.at(0).toDouble()),height,Real(p.at(1).toDouble())};
                        if (!first) segment(layers.back(),previous,here);
                        previous = here;
                        first = false;
                    }
                }
            };
            draw("candidates",{.29f,.73f,1.f,.47f},1,.018f);
            draw("rejected",{1.f,.38f,.14f,.63f},1,.022f);
            draw("moving",{1.f,.35f,.83f,.98f},3,.025f);
            draw("selected",{.08f,1.f,.69f,1.f},4,.028f);
            continue;
        }
        if (node->type == "joint" || node->type == "encoder") {
            if (!frame || !node->object || !node->missing.isEmpty()) continue;
            const auto matches = [&](const auto& object){ return object.id == uint32_t(node->object); };
            if (node->type == "joint") {
                const auto j = std::find_if(frame->joints.begin(),frame->joints.end(),matches);
                if (j != frame->joints.end()) jointLayers(layers,*j);
            } else {
                const auto s = std::find_if(frame->sensors.begin(),frame->sensors.end(),matches);
                if (s != frame->sensors.end() && s->kind == int(ke::SensorKind::Encoder))
                    encoderLayers(layers,*s,*frame,scene,preview.reading(id),preview.encoderDirection(id));
            }
            continue;
        }
        if (node->type == "lidar" || node->type == "groundFilter") {
            const int source = node->type == "lidar" ? id : preview.filteredLidar(id);
            const bool showGround = node->type == "groundFilter" && !filteredSources.contains(source);
            const auto lidar = doc.nodes.constFind(source);
            const auto live = lidar != doc.nodes.cend() && lidar->rayMode == "live" ? lidar->object : 0;
            scanLayers(layers,preview,id,showGround,live,frame);
            continue;
        }
        if (node->type == "stereo") {
            if (!frame || !node->object || !node->missing.isEmpty()) continue;
            for (const auto& sensor : frame->sensors) {
                if (sensor.id != uint32_t(node->object) || sensor.kind != int(ke::SensorKind::Stereo)) continue;
                SensorGlyphLines glyph;
                appendSensorGlyph(glyph,sensor);
                layers.push_back({std::move(glyph.chip),{.15f,1.f,.76f,1.f},2});
                layers.push_back({std::move(glyph.faint),{.26f,.83f,1.f,.85f},1.5f});
                break;
            }
            continue;
        }
        if (node->type == "imu") {
            const auto orientation = preview.value(id,node->object ? "bodyOrientation" : "orientation");
            const auto* q = std::get_if<ke::Quaternion>(&orientation);
            if (!node->object) {
                if (q) axes(layers,Vector3(0),*q,.31f);
                continue;
            }
            if (!frame) continue;
            const auto found = std::find_if(frame->sensors.begin(),frame->sensors.end(),
                [&](const auto& s){ return s.id == uint32_t(node->object) && s.kind == int(ke::SensorKind::Imu); });
            if (found == frame->sensors.end()) continue;
            if (q && scene) imuBasis(layers,*found,*scene,*q);
            else if (frame->time == 0) axes(layers,found->position,found->rotation,found->size*7);
            continue;
        }
        const auto* pos = preview.position(id);
        if (!pos) continue;
        if (node->givesPosition()) {
            const auto rotation = preview.value(id,"orientation");
            if (const auto* q = std::get_if<ke::Quaternion>(&rotation)) axes(layers,*pos,*q,.24f);
        }
        const bool fix = node->type == "gnss";
        const auto colour = fix ? QVector4D(1,.72f,.22f,1) : node->type == "sensorFusion" ?
                            QVector4D(.2f,.89f,1,1) : QVector4D(.37f,1,.61f,1);
        layers.push_back({{},colour,2.5f});
        marker(layers.back(),*pos,fix ? .085f : .14f);
        const auto velocity = preview.value(id,"velocity");
        if (auto* v = std::get_if<Vector3>(&velocity)) arrow(layers.back(),*pos,*v*.5f);
        const auto* trail = preview.trail(id);
        if (!trail || trail->size() < 2) continue;
        // Keep the recorded history independent of the visible time window.
        const auto cutoff = preview.trailTimeNs() - Preview::trailDurationNs;
        auto first = std::upper_bound(trail->begin(),trail->end(),cutoff,
            [](int64_t ns, const Preview::TrailPoint& p) { return ns < p.ns; });
        // Fade the crossing segment to zero, but never reconnect across a long stop.
        if (first != trail->begin() && first != trail->end() &&
            first->ns - (first - 1)->ns < Preview::trailDurationNs) --first;
        if (trail->end() - first < 2) continue;
        QVector4D ink(colour.toVector3D(),.86f);
        const auto* body = scene && node->type == "body" ? ke::findEntity(*scene,node->object) : nullptr;
        if (body) {
            // Match the chassis hue while keeping the line legible against a dark floor.
            const auto& c = body->color;
            const float peak = std::max({float(c.x),float(c.y),float(c.z)});
            if (peak > .001f) ink = QVector4D(float(c.x)/peak,float(c.y)/peak,float(c.z)/peak,.98f);
            bodyTrails.push_back(layers.size());
        }
        layers.push_back({{},ink,body ? 3.f : 2.f});
        auto& layer = layers.back();
        layer.vertexOpacity = true;
        layer.lines.reserve(8 * (trail->end() - first - 1));
        auto vertex = [&](const Preview::TrailPoint& p) {
            const float t = std::max(0.f, float(p.ns - cutoff) / float(Preview::trailDurationNs));
            const auto& v = p.position;
            layer.lines.insert(layer.lines.end(),{float(v.x),float(v.y),float(v.z),t*t*(3.f-2.f*t)});
        };
        for (auto it = first + 1; it != trail->end(); ++it) {
            vertex(*(it - 1));
            vertex(*it);
        }
    }
    // Show both colours along a shared centreline without moving either path.
    if (bodyTrails.size()==2) layers[bodyTrails.front()].pixels = 6.f;
    return layers;
}
} // namespace graphui
