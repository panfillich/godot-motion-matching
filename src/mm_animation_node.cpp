#include "mm_animation_node.h"

#include "editor/animation_tree_handler_plugin.h"
#include "math/spring.hpp"
#include "mm_query.h"

#include <godot_cpp/classes/animation.hpp>
#include <godot_cpp/classes/animation_library.hpp>
#include <godot_cpp/classes/animation_tree.hpp>
#include <godot_cpp/classes/engine.hpp>

// Only play the matched animation if the matched time position
// is QUERY_TIME_ERROR away from the current time
constexpr float QUERY_TIME_ERROR = 0.05;
// Intent-change bypass thresholds (KI-018): a start/stop, a sector change of
// more than 20 degrees or a tier speed change of more than 15 % bypasses the
// class-change dwell so a real intent change is never delayed.
constexpr float INTENT_START_STOP_EPSILON = 0.05f;
constexpr float INTENT_SECTOR_CHANGE_RADIANS = 0.34906585f;
constexpr float INTENT_TIER_CHANGE_FRACTION = 0.15f;

PackedFloat32Array MMAnimationNode::_process_animation_node(const PackedFloat64Array& p_playback_info, bool p_test_only) {
    PackedFloat32Array default_result;
    default_result.resize(6);
    default_result.fill(0.0);
    if (Engine::get_singleton()->is_editor_hint()) {
        return default_result;
    }

    if (library.is_empty()) {
        return default_result;
    }
    const double delta_time = p_playback_info[1];
    // Owned-fork surface (intent-query patch): a bounded playback scale warps the
    // clip phase without touching the capsule. The tree pre-advances the input
    // time, so the unscaled phase is the input minus our last reported offset;
    // the query compares against that phase to avoid transition thrash.
    const double unwarped_time = p_playback_info[0] - _last_warp_offset;
    _last_warp_offset = delta_time * (playback_scale - 1.0);
    const double time = unwarped_time + _last_warp_offset;
    _current_animation_info.time = time;
    _current_animation_info.delta = delta_time;
    _current_animation_info.seeked = p_playback_info[4] > 0.5;
    _current_animation_info.is_external_seeking = p_playback_info[5] > 0.5;
    // Looping clips (walk / run cycles) keep cycling; only one-shot clips end and force a query.
    // Otherwise every cycle ends in a cross-fade of the clip with itself.
    _wrap_time(_current_animation_info);

    const bool has_ended = !_current_animation_info.loop && _current_animation_info.time >= _current_animation_info.length;

    const MMQueryInput* query_input = Object::cast_to<MMQueryInput>(get_parameter("motion_matching_input"));

    // We run queries periodically, or when the animation is about to end
    const bool has_current_animation = !_last_query_output.animation_match.is_empty();
    const bool should_force_query = _should_force_query(query_input, delta_time);

    _prev_requested_velocity = query_input->target_velocity;
    _prev_facing = query_input->controller_transform.get_basis().get_euler().y;

    const bool should_query =
        (_time_since_last_query > (1.0 / query_frequency)) ||
        has_ended ||
        !has_current_animation ||
        should_force_query;

    if (!should_query) {
        _time_since_last_query += delta_time;
        return _update_current_animation(p_test_only);
    }

    if (!query_input || !query_input->is_valid()) {
        _time_since_last_query += delta_time;
        return _update_current_animation(p_test_only);
    }

    _time_since_last_query = 0.f;

    // Intent-change detection is evaluated once per query against the previous
    // query's intent, so a step change between query frames is still seen.
    const bool intent_changed = _intent_changed(query_input);
    _query_intent_velocity = _intent_local_velocity(query_input);
    _has_query_intent = true;

    // Run query
    AnimationTree* animation_tree = Object::cast_to<AnimationTree>(ObjectDB::get_instance(get_processing_animation_tree_instance_id()));
    Ref<MMAnimationLibrary> animation_library = animation_tree->get_animation_library(library);
    ERR_FAIL_COND_V_MSG(animation_library.is_null(), PackedFloat32Array(), "Library not found: " + library);
    ERR_FAIL_COND_V_MSG(
        animation_library->db_anim_index.is_empty() || animation_library->db_time_index.is_empty(),
        PackedFloat32Array(),
        "Library not baked: " + library);
    const MMQueryOutput query_output = animation_library->query(*query_input);

    const bool is_same_animation = query_output.animation_match == _last_query_output.animation_match;
    const bool has_current_class = !_last_query_output.animation_match.is_empty();
    const bool is_same_class =
        has_current_class &&
        _animation_class(query_output.animation_match) == _animation_class(_last_query_output.animation_match);
    bool is_same_time = _time_distance(_current_animation_info, query_output.time_match, unwarped_time) < QUERY_TIME_ERROR;
    // Zero-intent phase continuity: the pose feature is demoted so the
    // stationary trajectory decides the clip; a phase-independent time_match
    // must not cross-fade the clip it already chose.
    if (phase_continuity && is_same_animation) {
        is_same_time = true;
    }
    bool should_transition = !is_same_animation || !is_same_time;

    // A steady moving hold must not fall back to a transition take: once a
    // steady class is established and the intent is unchanged, keep it even if
    // an idle/start/stop clip wins the noisy cost comparison. A real intent
    // change (including the stop release) bypasses this, and a zero intent must
    // still be able to reach idle/stop.
    const bool moving_intent = _query_intent_velocity.length() > INTENT_START_STOP_EPSILON;
    const bool challenger_transitional = _is_transitional_class(query_output.animation_match);
    if (should_transition && has_current_class && !is_same_class && challenger_transitional &&
        !_is_transitional_class(_last_query_output.animation_match) && !intent_changed &&
        moving_intent) {
        should_transition = false;
    }

    // At zero intent a start-from-rest take must not replace a moving class: the
    // capsule is decelerating or stopped, so the stop take or idle owns the
    // pose. Selecting start here cross-fades through a large pelvis offset and
    // reads as a fast 90 deg turn to the camera.
    if (should_transition && has_current_class && !is_same_class && !moving_intent &&
        _animation_class(query_output.animation_match) == "start") {
        should_transition = false;
    }

    // Class-change hysteresis (KI-018): the pose feature can make the query flip
    // between movement classes at a constant intent. Keep the selected class
    // unless a challenger beats its last query cost by the configured margin for
    // the configured dwell; same-class phase corrections and a real intent
    // change bypass the dwell. A transitional incumbent is bypassed only while
    // the intent is moving: at zero intent the idle hold keeps the gate (the idle
    // bias must not let a moving clip take over once the capsule has stopped).
    const bool incumbent_transitional =
        _is_transitional_class(_last_query_output.animation_match);
    if (should_transition && class_change_hysteresis && has_current_class && !is_same_class &&
        !(incumbent_transitional && moving_intent)) {
        if (intent_changed) {
            _class_change_dwell_count = 0;
        } else {
            const float current_cost = _last_query_output.cost;
            const bool challenger_wins =
                current_cost <= 0.000001f ||
                query_output.cost < current_cost * (1.0f - class_change_cost_margin);
            if (challenger_wins) {
                _class_change_dwell_count++;
            } else {
                _class_change_dwell_count = 0;
            }
            if (_class_change_dwell_count < class_change_dwell) {
                should_transition = false;
            }
        }
    } else if (!should_transition || is_same_class) {
        _class_change_dwell_count = 0;
    }

    // Play selected animation
    if (should_transition) {
        const String animation_match = query_output.animation_match;
        const float time_match = query_output.time_match;
        if (!p_test_only) {
            _start_transition(animation_match, time_match);
        }
        _last_query_output = query_output;
        _class_change_dwell_count = 0;
        query_input->on_query_result(query_output);
    }

    return _update_current_animation(p_test_only);
}

String MMAnimationNode::_animation_class(const String& p_animation) {
    const int separator = p_animation.find("__");
    if (separator < 0) {
        return p_animation;
    }
    return p_animation.substr(separator + 2);
}

// Idle and the start/stop transition takes are not a steady moving class: the
// hysteresis only applies after a steady class is established, so the first
// steady class can replace a transitional one immediately (design D3).
bool MMAnimationNode::_is_transitional_class(const String& p_animation) {
    const String movement_class = _animation_class(p_animation);
    return movement_class.is_empty() ||
        movement_class == "idle" ||
        movement_class == "start" ||
        movement_class == "stop";
}

Vector3 MMAnimationNode::_intent_local_velocity(const MMQueryInput* p_input) const {
    Vector3 world_velocity = p_input->target_velocity;
    if (!p_input->trajectory.empty()) {
        // The intent provider's trajectory tail is the steady target velocity.
        world_velocity = p_input->trajectory.back().velocity;
    }
    return p_input->controller_transform.basis.transposed().xform(world_velocity);
}

bool MMAnimationNode::_intent_changed(const MMQueryInput* p_input) const {
    if (!_has_query_intent) {
        return false;
    }
    const Vector3 current = _intent_local_velocity(p_input);
    const float previous_speed = _query_intent_velocity.length();
    const float current_speed = current.length();
    const bool was_moving = previous_speed > INTENT_START_STOP_EPSILON;
    const bool is_moving = current_speed > INTENT_START_STOP_EPSILON;
    if (was_moving != is_moving) {
        return true;
    }
    if (!is_moving) {
        return false;
    }
    const float angle = _query_intent_velocity.normalized().angle_to(current.normalized());
    if (angle > INTENT_SECTOR_CHANGE_RADIANS) {
        return true;
    }
    const float tier_delta = previous_speed * INTENT_TIER_CHANGE_FRACTION;
    const float threshold = tier_delta > INTENT_START_STOP_EPSILON ? tier_delta : INTENT_START_STOP_EPSILON;
    return Math::abs(current_speed - previous_speed) > threshold;
}

void MMAnimationNode::_start_transition(const StringName p_animation, float p_time) {
    AnimationTree* animation_tree = Object::cast_to<AnimationTree>(ObjectDB::get_instance(get_processing_animation_tree_instance_id()));
    Ref<Animation> anim = animation_tree->get_animation(p_animation);
    ERR_FAIL_COND_MSG(anim.is_null(), vformat("Animation not found: %s", p_animation));

    // A same-clip phase correction cannot be cross-faded: the mixer blends the
    // same animation instance twice and keeps one weight, so the rest pose fills
    // the remainder and sweeps the body (~180 deg pelvis flip). Snap the phase
    // and keep the clip at full weight instead.
    const bool same_animation = !_current_animation_info.name.is_empty() &&
        p_animation == _current_animation_info.name;
    if (!_current_animation_info.name.is_empty() && blending_enabled && !same_animation) {
        _prev_animation_queue.push_front(_current_animation_info);
    }

    _current_animation_info.name = p_animation;
    _current_animation_info.length = anim->get_length();
    _current_animation_info.loop = anim->get_loop_mode() == Animation::LOOP_LINEAR;
    _current_animation_info.time = p_time;
    _current_animation_info.weight = (blending_enabled && !same_animation) ? 0.f : 1.f;
    _last_warp_offset = 0.0;
}

void MMAnimationNode::_wrap_time(AnimationInfo& p_info) {
    if (p_info.length <= 0.0) {
        return;
    }
    if (p_info.loop) {
        p_info.time = Math::fposmod(p_info.time, p_info.length);
    } else {
        p_info.time = MIN(p_info.time, p_info.length);
    }
}

double MMAnimationNode::_time_distance(const AnimationInfo& p_info, double p_a, double p_b) {
    const double d = Math::abs(p_a - p_b);
    if (p_info.loop && p_info.length > 0.0) {
        return MIN(d, p_info.length - d);
    }
    return d;
}

PackedFloat32Array MMAnimationNode::_update_current_animation(bool p_test_only) {
    const bool will_end = !_current_animation_info.loop &&
        _current_animation_info.time + _current_animation_info.delta >= _current_animation_info.length;

    Spring::_simple_spring_damper_exact(
        _current_animation_info.weight,
        _current_animation_info.blend_spring_speed,
        1.,
        transition_halflife,
        (real_t)_current_animation_info.delta);

    for (AnimationInfo& prev_info : _prev_animation_queue) {
        Spring::_simple_spring_damper_exact(
            prev_info.weight,
            prev_info.blend_spring_speed,
            0.f,
            transition_halflife,
            _current_animation_info.delta);
    }

    // The queue is pushed at the front, so the oldest (most blended-out) entries
    // are at the back. Prune from the back so a fully faded clip cannot linger
    // with a zero weight.
    while (!_prev_animation_queue.empty() && _prev_animation_queue.back().weight <= SMALL_NUMBER) {
        _prev_animation_queue.pop_back();
    }

    // Normalized blend weights in the queue. Only entries the mixer can actually
    // instance count: an empty animation name is skipped below, so it must not
    // make the total look complete. With no valid previous pose the current clip
    // must carry the full weight, because a partial weight lets the mixer fill
    // the residual with the rest pose (a ~180 deg pelvis sweep at a transition).
    float prev_blend_total = 0.f;
    for (AnimationInfo& prev_info : _prev_animation_queue) {
        if (!prev_info.name.is_empty()) {
            prev_blend_total += prev_info.weight;
        }
    }

    float inv_blend = 1.f - _current_animation_info.weight;
    if (prev_blend_total <= SMALL_NUMBER) {
        _current_animation_info.weight = 1.f;
        inv_blend = 0.f;
    } else {
        for (AnimationInfo& prev_info : _prev_animation_queue) {
            prev_info.weight *= inv_blend / prev_blend_total;
        }
    }

    if (!p_test_only) {
        for (AnimationInfo& prev_info : _prev_animation_queue) {
            // Defensive: an empty name means no animation was ever selected; the
            // mixer cannot instance it (animation.is_null() at make_animation_instance).
            if (prev_info.name.is_empty()) {
                continue;
            }
            blend_animation(
                prev_info.name,
                prev_info.time,
                prev_info.delta,
                prev_info.seeked,
                prev_info.is_external_seeking,
                prev_info.weight);
        }
        // First-frame guard: before the first valid query starts a transition,
        // _current_animation_info.name is empty and must not be blended.
        if (!_current_animation_info.name.is_empty()) {
            blend_animation(
                _current_animation_info.name,
                _current_animation_info.time,
                _current_animation_info.delta,
                _current_animation_info.seeked,
                _current_animation_info.is_external_seeking,
                _current_animation_info.weight);
        }
    }

    PackedFloat32Array result;
    result.append(0.0);
    result.append(_current_animation_info.time);
    result.append(_current_animation_info.delta);
    result.append(static_cast<float>(Animation::LoopMode::LOOP_NONE));
    result.append(will_end);
    result.append(false); // Is Infinity
    return result;
}

Array MMAnimationNode::_get_parameter_list() const {
    Array parameter_list;
    parameter_list.push_back(Dictionary(PropertyInfo(Variant::Type::OBJECT, "motion_matching_input", PROPERTY_HINT_RESOURCE_TYPE, "MMQueryInput", PROPERTY_USAGE_STORAGE)));

    return parameter_list;
}

Variant MMAnimationNode::_get_parameter_default_value(const StringName& p_parameter) const {
    Variant ret = AnimationNodeExtension::_get_parameter_default_value(p_parameter);
    if (ret != Variant()) {
        return ret;
    }

    if (p_parameter == StringName("motion_matching_input")) {
        Ref<MMQueryInput> p;
        p.instantiate();
        return p;
    }

    return Variant();
}

bool MMAnimationNode::_is_parameter_read_only(const StringName& p_parameter) const {
    if (AnimationNodeExtension::_is_parameter_read_only(p_parameter)) {
        return true;
    }

    if (p_parameter == StringName("motion_matching_input")) {
        return false;
    }

    return false;
}

String MMAnimationNode::_get_caption() const {
    return "Motion Matching";
}

bool MMAnimationNode::_has_filter() const {
    return true;
}

void MMAnimationNode::_validate_property(PropertyInfo& p_property) const {
    if (p_property.name == StringName("transition_halflife")) {
        if (!blending_enabled) {
            p_property.usage = PROPERTY_USAGE_NO_EDITOR;
        }
    }

    if (p_property.name == StringName("library")) {
        AnimationTreeHandlerPlugin* plugin = AnimationTreeHandlerPlugin::get_singleton();
        if (!plugin) {
            return;
        }
        AnimationTree* tree = plugin->get_animation_tree();
        if (!tree) {
            return;
        }
        String animations;
        TypedArray<StringName> library_names = tree->get_animation_library_list();

        for (int i = 0; i < library_names.size(); i++) {
            Ref<MMAnimationLibrary> lib = tree->get_animation_library(library_names[i]);
            if (lib.is_null()) {
                continue;
            }
            if (!animations.is_empty()) {
                animations += ",";
            }
            animations += (String)library_names[i];
        }
        if (animations.is_empty()) {
            return;
        }
        p_property.hint = PROPERTY_HINT_ENUM;
        p_property.hint_string = animations;
    }

    AnimationNodeExtension::_validate_property(p_property);
}

void MMAnimationNode::_bind_methods() {
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::STRING_NAME, library);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, query_frequency);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, velocity_change_threshold);
    ClassDB::bind_method(D_METHOD("get_blending_enabled"), &MMAnimationNode::get_blending_enabled);
    ClassDB::bind_method(D_METHOD("set_blending_enabled", "value"), &MMAnimationNode::set_blending_enabled);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "blending_enabled"), "set_blending_enabled", "get_blending_enabled");

    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, transition_halflife);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, playback_scale);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::BOOL, phase_continuity);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::BOOL, class_change_hysteresis);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, class_change_cost_margin);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::INT, class_change_dwell);
    ClassDB::bind_method(D_METHOD("get_current_animation_name"), &MMAnimationNode::get_current_animation_name);
    ClassDB::bind_method(D_METHOD("get_current_animation_time"), &MMAnimationNode::get_current_animation_time);
    ClassDB::bind_method(D_METHOD("get_debug_blend_state"), &MMAnimationNode::get_debug_blend_state);
}

Dictionary MMAnimationNode::get_debug_blend_state() const {
    Dictionary result;
    result["name"] = _current_animation_info.name;
    result["weight"] = _current_animation_info.weight;
    result["queue_size"] = static_cast<int>(_prev_animation_queue.size());
    float prev_total = 0.0f;
    Array prev_names;
    for (const AnimationInfo& prev_info : _prev_animation_queue) {
        prev_total += prev_info.weight;
        prev_names.append(prev_info.name);
    }
    result["prev_total"] = prev_total;
    result["prev_names"] = prev_names;
    return result;
}

Dictionary MMAnimationNode::_output_to_dict(const MMQueryOutput& output) {    Dictionary result;

    result.get_or_add("animation", output.animation_match);
    result.get_or_add("time", output.time_match);
    result.get_or_add("frame_data", output.matched_frame_data);
    result.merge(output.feature_costs);
    result.get_or_add("total_cost", output.cost);

    return result;
}

bool MMAnimationNode::_should_force_query(const MMQueryInput* p_input, double p_delta_time) const {
    const Vector3& current_target_velocity = p_input->target_velocity;
    const Vector3 velocity_change = (current_target_velocity - _prev_requested_velocity) / p_delta_time;

    const float current_facing = p_input->controller_transform.get_basis().get_euler().y;
    const float facing_change = abs((current_facing - _prev_facing) / p_delta_time);
    return (velocity_change.length() > velocity_change_threshold) || (facing_change > facing_change_threshold);
}

bool MMAnimationNode::get_blending_enabled() const {
    return blending_enabled;
}

void MMAnimationNode::set_blending_enabled(bool value) {
    blending_enabled = value;
    notify_property_list_changed();
}
