// One catalogue for discovering, reading and writing properties. No editor or renderer dependencies.
#include "scene/EntityChannels.h"
#include "scene/Animation.h"
#include <string_view>

namespace ke {
namespace {
bool always(const Entity&) { return true; }
bool luminous(const Entity& e) { return e.emission.enabled; }
bool rigid(const Entity& e) { return e.rigid.enabled; }
bool collider(const Entity& e) { return e.collider.enabled; }

bool assign(Vector3& destination, const ChannelValue& signal) {
    const auto* v = std::get_if<Vector3>(&signal);
    if (!v || (v->x == destination.x && v->y == destination.y && v->z == destination.z)) return false;
    destination = *v;
    return true;
}

template<class T>
bool assign(T& destination, const ChannelValue& signal) {
    const auto* value = std::get_if<T>(&signal);
    if (!value || destination == *value) return false;
    destination = *value;
    return true;
}
} // namespace

const std::vector<EntityChannel>& entityChannels() {
    static const std::vector<EntityChannel> channels = {
        {"position", "Position3", "m", always, nullptr, nullptr},
        {"orientation", "Quaternion", "", always, nullptr, nullptr},
        {"color", "RGB", "", always,
            [](const Entity& e) -> ChannelValue { return e.color; },
            [](Entity& e, const ChannelValue& v) { return assign(e.color, v); }},
        {"texture", "Texture", "", always,
            [](const Entity& e) -> ChannelValue { return e.texture; },
            [](Entity& e, const ChannelValue& v) { return assign(e.texture, v); }},
        {"opacity", "Scalar", "", always,
            [](const Entity& e) -> ChannelValue { return e.opacity; },
            [](Entity& e, const ChannelValue& v) {
                const auto* x = std::get_if<Real>(&v);
                return x && *x >= 0 && *x <= 1 && assign(e.opacity, v);
            }},
        {"size", "Size3", "m", always,
            [](const Entity& e) -> ChannelValue { return e.size; },
            [](Entity& e, const ChannelValue& v) {
                const auto* s = std::get_if<Vector3>(&v);
                return s && s->x > 0 && s->y > 0 && s->z > 0 && assign(e.size, v);
            }},
        {"emissionColor", "RGB", "", luminous,
            [](const Entity& e) -> ChannelValue { return e.emission.color; },
            [](Entity& e, const ChannelValue& v) { return assign(e.emission.color, v); }},
        {"intensity", "Scalar", "", luminous,
            [](const Entity& e) -> ChannelValue { return e.emission.intensity; },
            [](Entity& e, const ChannelValue& v) {
                const auto* x = std::get_if<Real>(&v);
                return x && *x >= 0 && assign(e.emission.intensity, v);
            }},
        {"density", "Scalar", "kg/m³", rigid, [](const Entity& e) -> ChannelValue { return e.rigid.density; }, nullptr},
        {"friction", "Scalar", "", rigid, [](const Entity& e) -> ChannelValue { return e.rigid.friction; }, nullptr},
        {"restitution", "Scalar", "", rigid, [](const Entity& e) -> ChannelValue { return e.rigid.restitution; }, nullptr},
        {"colliderOffset", "Offset3", "m", collider, [](const Entity& e) -> ChannelValue { return e.collider.offset; }, nullptr}
    };
    return channels;
}

const EntityChannel* entityChannel(const std::string& name) {
    for (const auto& channel : entityChannels()) if (channel.name == name) return &channel;
    return nullptr;
}

bool visualTarget(const SceneGraph& scene, const Entity& e) {
    if (!e.visible || e.locked || e.goalOf || e.targetOf || gluedGroupOf(scene, e)) return false;
    if (const auto* clip = playingSequence(scene); clip && trackOf(*clip, e.id)) return false;
    if (e.instanceOf) {
        if (!findEntity(scene, e.instanceOf)) return false;
        const auto shape = resolveInstance(scene, e);
        return !shape.rigid.enabled && !shape.collider.enabled;
    }
    return !e.rigid.enabled && !e.collider.enabled;
}

bool channelWritable(const SceneGraph& scene, const Entity& e, const EntityChannel& channel) {
    if (!visualTarget(scene, e)) return false;
    if (!channel.read) return true; // world pose
    if (!channel.write || !channel.present(e)) return false;
    const std::string_view key = channel.name;
    if (e.instanceOf && key != "color") return false; // properties inherited from a master
    if (key == "size" && e.shape != ShapeKind::Box) return false;
    if (const auto* clip = playingSequence(scene))
        for (const auto& t : clip->fields)
            if (t.object == e.id && ((t.line == "shape" && t.key == key) ||
                (t.line == "emission" && (key == "emissionColor" || key == "intensity")))) return false;
    return true;
}

} // namespace ke
