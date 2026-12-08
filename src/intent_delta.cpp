#include "intent_delta.h"

#include <godot_cpp/core/math.hpp>

namespace mm_intent {

Delta compute(const godot::Vector3& p_previous, const godot::Vector3& p_current, bool p_has_previous) {
    Delta delta;
    if (!p_has_previous) {
        return delta;
    }

    const float previous_speed = p_previous.length();
    const float current_speed = p_current.length();
    const bool was_moving = previous_speed > START_STOP_EPSILON;
    const bool is_moving = current_speed > START_STOP_EPSILON;

    // Start/stop first: the original returns here, so a direction or tier change
    // alongside it is not reported separately.
    if (was_moving != is_moving) {
        delta.started = is_moving;
        delta.stopped = was_moving;
        delta.changed = true;
        return delta;
    }
    if (!is_moving) {
        return delta;
    }

    const float angle = p_previous.normalized().angle_to(p_current.normalized());
    delta.sector_changed = angle > SECTOR_CHANGE_RADIANS;

    const float tier_delta = previous_speed * TIER_CHANGE_FRACTION;
    const float threshold = tier_delta > START_STOP_EPSILON ? tier_delta : START_STOP_EPSILON;
    delta.tier_changed = godot::Math::abs(current_speed - previous_speed) > threshold;

    delta.changed = delta.sector_changed || delta.tier_changed;
    return delta;
}

} // namespace mm_intent