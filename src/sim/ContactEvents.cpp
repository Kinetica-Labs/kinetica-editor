// Contact lifetimes at the solver's collision passes, grouped by the scene objects involved.
#include "sim/RobotWorld.h"
#include <algorithm>

namespace ke {

std::map<ContactPair, ContactSample> RobotWorld::contactPairs(const PhysicsWorld& physics) const {
    std::map<ContactPair, ContactSample> pairs;
    for (const auto& c : contactsNow(physics)) {
        const auto a = objectIdOfBody(c.a), b = objectIdOfBody(c.b);
        auto& hit = pairs[std::minmax(a, b)];
        if (hit.points == 0 || double(c.depth) > hit.depth) {
            hit.point = c.point;
            hit.normal = a <= b ? c.normal : -c.normal;
        }
        ++hit.points;
        hit.depth = std::max(hit.depth, double(c.depth));
        hit.impulseKnown &= c.impulseKnown;
        if (c.impulseKnown) hit.impulse += double(c.normalImpulse);
        else if (c.endNormalForce) hit.endNormalForce += double(*c.endNormalForce);
        else hit.forceKnown = false;
    }
    return pairs;
}

void RobotWorld::watchContacts(bool enable) {
    if (watchingContacts_ == enable) return;
    watchingContacts_ = enable;
    previousContacts_.clear();
    contactEvents_.clear();
}

void RobotWorld::sampleContactEvents(const PhysicsWorld& physics) {
    auto next = contactPairs(physics);
    using Phase = ContactEvent::Phase;
    for (const auto& [pair, hit] : next) {
        if (pair.first == pair.second) continue; // copies belonging to a single scene entity
        const auto phase = previousContacts_.count(pair) ? Phase::Stay : Phase::Begin;
        contactEvents_.push_back({phase, pair, clockNs_, hit});
    }
    for (const auto& [pair, hit] : previousContacts_) {
        if (pair.first != pair.second && !next.count(pair))
            contactEvents_.push_back({Phase::End, pair, clockNs_, {}});
    }
    previousContacts_ = std::move(next);
}

} // namespace ke
