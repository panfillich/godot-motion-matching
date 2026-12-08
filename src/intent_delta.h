#ifndef MM_INTENT_DELTA_H
#define MM_INTENT_DELTA_H

#include <godot_cpp/variant/vector3.hpp>

// Godot-object-free intent-delta unit (fork extraction, design D4).
//
// The intent-change detection used to live in
// MMAnimationNode::_intent_changed, where it read the node's previous intent and
// the query input directly. This unit is a pure function over the previous and
// the current aim-local velocity: godot::Vector3 math only, no engine singleton,
// no node state. The node keeps the "has a previous intent" bit and the stored
// velocity.
//
// Thresholds are the ones the behaviour was tuned with (KI-018):
//   - 0.05 m/s  start/stop boundary;
//   - > 20 deg  sector change;
//   - > 15 %    tier speed change, floored by the start/stop epsilon.
//
// The original short-circuits as soon as the moving state flips, so sector and
// tier are only meaningful while both samples are moving; the `changed` flag
// keeps that precedence.

namespace mm_intent {

constexpr float START_STOP_EPSILON = 0.05f;
constexpr float SECTOR_CHANGE_RADIANS = 0.34906585f;
constexpr float TIER_CHANGE_FRACTION = 0.15f;

struct Delta {
    bool started = false;        // previous still, current moving
    bool stopped = false;        // previous moving, current still
    bool sector_changed = false; // direction moved by more than the sector limit
    bool tier_changed = false;   // speed moved by more than the tier fraction
    bool changed = false;        // the flag the node acts on
};

// p_has_previous mirrors the node's _has_query_intent: the first query of a
// session never reports a change.
Delta compute(const godot::Vector3& p_previous, const godot::Vector3& p_current, bool p_has_previous);

} // namespace mm_intent

#endif // MM_INTENT_DELTA_H