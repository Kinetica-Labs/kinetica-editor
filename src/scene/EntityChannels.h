// Typed properties exposed by a scene entity. Names are stable across UI languages and graph layouts.
#pragma once

#include "scene/SceneGraph.h"
#include <variant>

namespace ke {

using ChannelValue = std::variant<std::monostate, Real, Vector3, Quaternion, SurfaceTexture>;

struct EntityChannel {
    const char* name;
    const char* type; // semantic type, e.g. a colour and a position are not interchangeable triples
    const char* unit;
    bool (*present)(const Entity&);
    ChannelValue (*read)(const Entity&);
    bool (*write)(Entity&, const ChannelValue&); // null for read-only properties and world poses
};

// The two pose channels use worldPose / setVisualPose, including parent transforms.
const std::vector<EntityChannel>& entityChannels();
const EntityChannel* entityChannel(const std::string& name);
bool visualTarget(const SceneGraph& scene, const Entity& entity);
bool channelWritable(const SceneGraph& scene, const Entity& entity, const EntityChannel& channel);

} // namespace ke
