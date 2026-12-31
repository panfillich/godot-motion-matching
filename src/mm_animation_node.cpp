#include "mm_animation_node.h"

#include "transition_carry_policy.h"
#include "editor/animation_tree_handler_plugin.h"
#include "inertialization_policy.h"
#include "intent_delta.h"
#include "mm_query.h"
#include "query_driver_policy.h"
#include "selection_decision.h"

#include <godot_cpp/classes/animation.hpp>
#include <godot_cpp/classes/animation_library.hpp>
#include <godot_cpp/classes/animation_tree.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/time.hpp>

#include <cmath>

// Only play the matched animation if the matched time position
// is QUERY_TIME_ERROR away from the current time
constexpr float QUERY_TIME_ERROR = 0.05;

// Fork (fix-ki018-pose-seam-blend, task 2B.3): inertialization seam selection.
// The population measurement (evidence/gap-histogram) shows the attributed and
// green same-kind gap distributions overlap completely (median 2.97 vs 2.97,
// ranges 2.08-8.27 vs 0.31-9.31): no positive gap threshold separates them, and
// every measured switch is below the old 9.9 schedule window. The transition
// mechanism is therefore uniform: every clip switch with an available gap uses
// the published post-process inertialization offset decay (threshold 0.0), the
// sole pose-continuity filter on the weightless presentation path. The 0.2 s
// blend window is the published default (inertialization_policy.h), not fitted.
constexpr double INERTIALIZATION_MIN_GAP = 0.0;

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
    // Take-commitment cadence clock (design D1/D2): every processed tick counts,
    // so throttle skips and forced queries cannot stretch or shrink the window.
    // The editor-hint and empty-library early returns above precede delta_time.
    _take_commitment_time = _take_commitment_time > delta_time ? _take_commitment_time - delta_time : 0.0;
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
    _wrap_time(_current_animation_info);

    const bool has_ended = !_current_animation_info.loop && _current_animation_info.time >= _current_animation_info.length;

    MMQueryInput* query_input = Object::cast_to<MMQueryInput>(get_parameter("motion_matching_input"));
    // Per-tick command-flip accumulation (design D2): every processed tick
    // folds its edge into the pending bit BEFORE the throttle early return, so
    // throttle skips and forced queries can neither drop nor double-count a
    // flip. The next deciding executed query consumes it.
    if (query_input != nullptr) {
        _pending_command_flip = _pending_command_flip || query_input->command_flip;
        if (query_input->reset_phase_carry) {
            reset_phase_carry();
            query_input->reset_phase_carry = false;
        }
    }

    // We run queries periodically, or when the animation is about to end
    const bool has_current_animation = !_last_query_output.animation_match.is_empty();
    const bool should_force_query = _should_force_query(query_input, delta_time);

    _prev_requested_velocity = query_input->target_velocity;
    _prev_facing = query_input->controller_transform.get_basis().get_euler().y;

    // KI-023: accumulate how long the intent has stayed a steady moving hold.
    // The one-shot start/stop takes are excluded from the query once this
    // outlives the handoff window (the node resets it on an intent change).
    if (_has_query_intent && _query_intent_velocity.length() > mm_intent::START_STOP_EPSILON) {
        _steady_intent_time += delta_time;
    } else {
        _steady_intent_time = 0.0;
    }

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
    // Diagnostics (change instrument-motion-matching-query): the total clock
    // spans the executed-query block from here to both of its exits below.
    const int64_t total_start = static_cast<int64_t>(Time::get_singleton()->get_ticks_usec());

    // Intent-change detection is evaluated once per query against the previous
    // query's intent, so a step change between query frames is still seen.
    const mm_intent::Delta intent_delta = _intent_delta(query_input);
    const bool intent_changed = intent_delta.changed;
    // Reopen the handoff window on a start-from-rest or a pure tier (speed)
    // change, so the move-handoff pose demotion can promote to the new tier's
    // class (walk -> run). A sector change while moving must NOT reopen it in
    // aim_lock: A -> W replayed the forward `start` take and over-rotated the
    // body. In orient_to_movement the body turns toward the new velocity, so a
    // moving sector change reopens the handoff to admit the registered OneShot
    // turn takes (design D4; mode-scoped, the aim_lock guard stays verbatim).
    const Vector3 intent_local = _intent_local_velocity(query_input);
    const bool is_moving = intent_local.length() > mm_intent::START_STOP_EPSILON;
    _query_intent_velocity = intent_local;
    _has_query_intent = true;

    const bool reopen_handoff = mm_driver::reopen_handoff(
        intent_delta.started,
        intent_delta.tier_changed,
        intent_delta.sector_changed,
        is_moving,
        query_input->rotation_mode);
    if (reopen_handoff || !is_moving) {
        _steady_intent_time = 0.0;
    }
    mm_selection::SteadyIntentInput steady_input;
    steady_input.moving_intent = is_moving;
    steady_input.steady_intent_seconds = static_cast<float>(_steady_intent_time);
    steady_input.handoff_seconds = transition_handoff_seconds;
    query_input->exclude_transition_clips = mm_selection::exclude_transition_clips(steady_input);

    // Run query
    AnimationTree* animation_tree = Object::cast_to<AnimationTree>(ObjectDB::get_instance(get_processing_animation_tree_instance_id()));
    Ref<MMAnimationLibrary> animation_library = animation_tree->get_animation_library(library);
    ERR_FAIL_COND_V_MSG(animation_library.is_null(), PackedFloat32Array(), "Library not found: " + library);
    ERR_FAIL_COND_V_MSG(
        animation_library->db_anim_index.is_empty() || animation_library->db_time_index.is_empty(),
        PackedFloat32Array(),
        "Library not baked: " + library);
    const int64_t search_start = static_cast<int64_t>(Time::get_singleton()->get_ticks_usec());
    const MMQueryOutput query_output = animation_library->query(*query_input);
    _last_query_search_usec = static_cast<int64_t>(Time::get_singleton()->get_ticks_usec()) - search_start;
    _last_query_path = query_output.search_path;
    _last_query_candidate_count = query_output.candidates_considered;

    // Zero-intent rest constraint (design D1): an empty or non-rest constrained
    // result (the library reported a missing rest class) keeps the incumbent
    // without starting a transition, updating the accepted output or advancing
    // the dwell. It never falls back to the stop take.
    // Class comparisons use the library's load-time ids (TD-009), not per-query
    // `find("__") + substr`.
    const int32_t challenger_class_id =
        animation_library->animation_class_id_at_pose(query_output.matched_pose_index);
    if (query_input->rest_class_constraint &&
        (query_output.animation_match.is_empty() ||
            !animation_library->is_rest_at_pose(query_output.matched_pose_index))) {
        // Second exit of the executed-query block: the total row must describe
        // this query too, or it would keep a stale value.
        _last_query_total_usec = static_cast<int64_t>(Time::get_singleton()->get_ticks_usec()) - total_start;
        return _update_current_animation(p_test_only);
    }

    const bool is_same_animation = query_output.animation_match == _last_query_output.animation_match;
    const bool has_current_class = !_last_query_output.animation_match.is_empty();
    const bool is_same_class =
        has_current_class &&
        challenger_class_id >= 0 &&
        challenger_class_id ==
            animation_library->animation_class_id_at_pose(_last_query_output.matched_pose_index);
    const double time_distance = _time_distance(_current_animation_info, query_output.time_match, unwarped_time);
    const bool is_same_time = time_distance < QUERY_TIME_ERROR;

    // Decision gate (design D4): the moving-selection decision is a pure function
    // over POD inputs, so a unit test can pin it without an AnimationTree or a
    // mixer. The node keeps only the state it owns (the dwell counter) and the
    // animation side effects below.
    mm_selection::DecisionInput decision_input;
    decision_input.has_current_class = has_current_class;
    decision_input.is_same_class = is_same_class;
    decision_input.is_same_animation = is_same_animation;
    decision_input.is_same_time = is_same_time;
    decision_input.phase_continuity = phase_continuity;
    decision_input.incumbent_transitional =
        animation_library->is_transitional_at_pose(_last_query_output.matched_pose_index);
    decision_input.challenger_transitional =
        animation_library->is_transitional_at_pose(query_output.matched_pose_index);
    decision_input.challenger_is_start = animation_library->is_start_at_pose(query_output.matched_pose_index);
    decision_input.moving_intent = _query_intent_velocity.length() > mm_intent::START_STOP_EPSILON;
    decision_input.intent_changed = intent_changed;
    decision_input.command_flip = _pending_command_flip;
    _pending_command_flip = false;
    decision_input.rest_class_constraint = query_input->rest_class_constraint;
    decision_input.challenger_is_rest = animation_library->is_rest_at_pose(query_output.matched_pose_index);
    decision_input.commitment_active = _take_commitment_time > 0.0;
    decision_input.incumbent_steady =
        animation_library->is_steady_at_pose(_last_query_output.matched_pose_index);
    decision_input.challenger_steady =
        animation_library->is_steady_at_pose(query_output.matched_pose_index);
    decision_input.deferred_command_flip = _deferred_command_flip;
    decision_input.hysteresis_enabled = class_change_hysteresis;
    decision_input.current_cost = _last_query_output.cost;
    decision_input.challenger_cost = query_output.cost;
    decision_input.cost_margin = class_change_cost_margin;
    decision_input.dwell_count = _class_change_dwell_count;
    decision_input.dwell_required = class_change_dwell;

    // Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 1): lateral
    // foot-order gate inputs. Current pose from the raw query pose snapshot
    // (query_input->skeleton_state is the character's raw capture); challenger
    // from the baked pose-feature slice at the matched pose. Never the live
    // post-modifier skeleton; O(1) per executed query, no allocation.
    //
    // The two foot bone indices are resolved once by name (foot_l / foot_r)
    // and cached as ints, so the execute path performs no string work and does
    // not hard-bind to the shipped bone_names order. The policy only understands
    // the humanoid two-foot pair: when the pair cannot be resolved uniquely or
    // an index falls out of range, the inputs stay at their defaults
    // (order_opposed / order_deferral_available false), so the gate behaves
    // exactly as before instead of reading a wrong bone entry.
    const int32_t foot_bone_count =
        static_cast<int32_t>(query_input->skeleton_state.bone_states.size());
    if (_current_foot_bone_count != foot_bone_count) {
        _current_foot_bone_count = foot_bone_count;
        _current_foot_l_index = -1;
        _current_foot_r_index = -1;
        if (foot_bone_count > 0) {
            const int32_t left_index = static_cast<int32_t>(
                query_input->skeleton_state.bone_name_to_index.get(StringName("foot_l"), -1));
            const int32_t right_index = static_cast<int32_t>(
                query_input->skeleton_state.bone_name_to_index.get(StringName("foot_r"), -1));
            if (left_index >= 0 && left_index < foot_bone_count) {
                _current_foot_l_index = left_index;
            }
            if (right_index >= 0 && right_index < foot_bone_count) {
                _current_foot_r_index = right_index;
            }
        }
    }
    float order_retimed_time = 0.0f;
    if (_current_foot_l_index >= 0 && _current_foot_r_index >= 0 &&
        _current_foot_l_index < foot_bone_count && _current_foot_r_index < foot_bone_count) {
        const float current_left_x = static_cast<float>(
            query_input->skeleton_state.bone_states[static_cast<size_t>(_current_foot_l_index)].pos.x);
        const float current_right_x = static_cast<float>(
            query_input->skeleton_state.bone_states[static_cast<size_t>(_current_foot_r_index)].pos.x);
        float challenger_left_x = 0.0f;
        float challenger_right_x = 0.0f;
        if (animation_library->get_pose_foot_lateral(
                query_output.matched_pose_index, challenger_left_x, challenger_right_x)) {
            decision_input.order_opposed = mm_selection::lateral_order_opposed(
                current_left_x, current_right_x, challenger_left_x, challenger_right_x);
            const int current_order = mm_selection::lateral_order(current_left_x, current_right_x);
            const int challenger_order =
                mm_selection::lateral_order(challenger_left_x, challenger_right_x);
            if (current_order != 0) {
                // Deferral resolves when the incumbent reaches the challenger's
                // order (the source's normal-order phase) or the query's
                // candidate set holds a same-order phase; a non-looping source
                // that will never reach it cannot resolve, so no hold.
                bool incumbent_reaches_challenger_order = false;
                if (challenger_order != 0 && _last_query_output.matched_pose_index >= 0) {
                    incumbent_reaches_challenger_order = animation_library->animation_has_order(
                        _last_query_output.matched_pose_index, challenger_order);
                }
                const bool candidate_has_current_order =
                    animation_library->has_order_in_candidate_set(
                        current_order, query_input->rest_class_constraint,
                        query_input->exclude_transition_clips);
                decision_input.order_deferral_available =
                    incumbent_reaches_challenger_order || candidate_has_current_order;
                // Mechanism 2 (design D3): the accepted target phase must hold
                // the incumbent's order through the published blend window;
                // otherwise (opposed or about to invert) re-time to the take's
                // nearest order-stable same-order phase.
                const int32_t hold_poses = static_cast<int32_t>(
                    std::lround(static_cast<double>(mm_selection::ORDER_STABLE_WINDOW_SECONDS) *
                        static_cast<double>(animation_library->get_sampling_rate())));
                if (challenger_order == current_order) {
                    decision_input.order_target_inverts = !animation_library->pose_order_stable(
                        query_output.matched_pose_index, current_order, hold_poses);
                }
                if (decision_input.order_opposed || decision_input.order_target_inverts) {
                    float candidate_time = 0.0f;
                    if (animation_library->find_order_stable_time(
                            query_output.matched_pose_index, current_order, hold_poses,
                            candidate_time)) {
                        decision_input.order_retime_available = true;
                        order_retimed_time = candidate_time;
                    }
                }
            }
        }
    }

    const mm_selection::DecisionResult decision = mm_selection::decide(decision_input);
    _class_change_dwell_count = decision.dwell_count;
    _deferred_command_flip = decision.deferred_command_flip;
    _last_decision_reason = static_cast<int>(decision.reason);
    _last_decision_armed = decision.arm_commitment;

    // Play selected animation
    if (decision.decision != mm_selection::Decision::Keep) {
        const String animation_match = query_output.animation_match;
        const float time_match = decision.retime_target_order ? order_retimed_time
                                                              : query_output.time_match;
        if (!p_test_only) {
            // Fork change (a): the pose gap at this switch selects the fade
            // length. The gap is the L2 distance over the bone-data feature
            // span of the already-normalized query and matched frame vectors.
            double gap = -1.0;
            if (!animation_library.is_null()) {
                int32_t gap_start = 0;
                int32_t gap_count = 0;
                const int64_t query_size = query_output.query_vector.size();
                if (animation_library->get_bone_feature_span(gap_start, gap_count) &&
                    query_size > 0 && query_size == query_output.matched_frame_data.size()) {
                    gap = mm_carry::feature_gap(
                        query_output.query_vector.ptr(),
                        query_output.matched_frame_data.ptr(),
                        static_cast<int>(query_size),
                        gap_start,
                        gap_count);
                }
            }
            _start_transition(
                animation_match,
                time_match,
                gap,
                animation_library->role_at_pose(query_output.matched_pose_index));
        }
        _last_query_output = query_output;
        _class_change_dwell_count = 0;
        if (decision.arm_commitment) {
            _take_commitment_time = take_commitment_seconds;
        }
        // D3b (lifecycle transparency): every non-arming acceptance preserves
        // the window's remaining time â€” the per-tick clock expires it after the
        // last flip-driven arm (neither cleared nor restarted).
        _deferred_command_flip = decision.deferred_command_flip;
        query_input->on_query_result(query_output);
    }

    _last_query_total_usec = static_cast<int64_t>(Time::get_singleton()->get_ticks_usec()) - total_start;
    return _update_current_animation(p_test_only);
}

Vector3 MMAnimationNode::_intent_local_velocity(const MMQueryInput* p_input) const {
    Vector3 world_velocity = p_input->target_velocity;
    if (!p_input->trajectory.empty()) {
        // The intent provider's trajectory tail is the steady target velocity.
        world_velocity = p_input->trajectory.back().velocity;
    }
    return p_input->controller_transform.basis.transposed().xform(world_velocity);
}

mm_intent::Delta MMAnimationNode::_intent_delta(const MMQueryInput* p_input) const {
    const Vector3 current = _intent_local_velocity(p_input);
    return mm_intent::compute(_query_intent_velocity, current, _has_query_intent);
}

bool MMAnimationNode::_intent_changed(const MMQueryInput* p_input) const {
    // The threshold math lives in the Godot-free intent-delta unit; the node only
    // supplies the aim-local velocity of this query and the previous one.
    return _intent_delta(p_input).changed;
}

void MMAnimationNode::_start_transition(
    const StringName p_animation, float p_time, double p_gap, int32_t p_role) {
    AnimationTree* animation_tree = Object::cast_to<AnimationTree>(ObjectDB::get_instance(get_processing_animation_tree_instance_id()));
    Ref<Animation> anim = animation_tree->get_animation(p_animation);
    ERR_FAIL_COND_MSG(anim.is_null(), vformat("Animation not found: %s", p_animation));

    // The playing clip owns its clock: a same-animation "phase correction"
    // would re-seek the clip backwards a few frames on every query, which reads
    // as a stuttering micro-freeze.
    // Ignore it instead: the phase drift is a matcher-quality signal, not a
    // playback command, and a same-clip query is a no-op for carry and clock.
    const bool same_animation = !_current_animation_info.name.is_empty() &&
        p_animation == _current_animation_info.name;
    if (same_animation) {
        return;
    }

    // Read-only gap of this accepted switch for gap-adaptive filter duration;
    // the seam rule below and phase-carry resolution are unchanged.
    _last_transition_gap = p_gap;

    // First match resets the lifecycle history rather than carrying a stale
    // clip from before the current animation existed.
    if (_current_animation_info.name.is_empty()) {
        mm_carry::reset(_phase_carry);
        _last_carry_active = false;
        _last_carry_from = StringName();
        _last_carry_time = 0.0;
    } else {
        mm_carry::Entry outgoing;
        outgoing.animation = String(_current_animation_info.name).utf8().get_data();
        // _wrap_time already made this the wrapped (looping) or end-clamped
        // (one-shot) playback time for this tick.
        outgoing.time = _current_animation_info.time;
        outgoing.length = _current_animation_info.length;
        outgoing.loops = _current_animation_info.loop;
        outgoing.role = _current_animation_info.role;
        mm_carry::record_outgoing(_phase_carry, outgoing);
    }

    // The existing published inertialization filter is the sole pose-continuity
    // filter; the switch still serializes and flags it for the single filter
    // point in MMCharacter. The first match is never inertialized.
    const bool inertialize = !_current_animation_info.name.is_empty() &&
        mm_inertialization::should_inertialize(p_gap, INERTIALIZATION_MIN_GAP);

    const bool loops = anim->get_loop_mode() == Animation::LOOP_LINEAR;
    mm_carry::Entry incoming_query;
    incoming_query.animation = String(p_animation).utf8().get_data();
    incoming_query.time = p_time;
    incoming_query.length = anim->get_length();
    incoming_query.loops = loops;
    incoming_query.role = p_role;
    double entry_time = p_time;
    const mm_carry::Entry* carry_source = nullptr;
    const bool carry_used = mm_carry::resolve_entry(_phase_carry, incoming_query, entry_time, &carry_source);
    _last_carry_active = carry_used;
    _last_carry_from = carry_used && carry_source != nullptr
        ? StringName(String(carry_source->animation.c_str()))
        : StringName();
    _last_carry_time = carry_used ? entry_time : 0.0;

    _current_animation_info.name = p_animation;
    _current_animation_info.length = anim->get_length();
    _current_animation_info.loop = loops;
    _current_animation_info.time = entry_time;
    _current_animation_info.role = p_role;
    _last_warp_offset = 0.0;
    _inertialization_serial += 1;
    _last_transition_inertialized = inertialize;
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

    // Weightless presentation: the current clip is always presented at weight
    // 1. No previous clip, queue or blend weight exists on the production path;
    // pose continuity at a switch is owned solely by the inertialization
    // filter in MMCharacter.
    if (!p_test_only && !_current_animation_info.name.is_empty()) {
        blend_animation(
            _current_animation_info.name,
            _current_animation_info.time,
            _current_animation_info.delta,
            _current_animation_info.seeked,
            _current_animation_info.is_external_seeking,
            1.0f);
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

void MMAnimationNode::set_transition_handoff_seconds(float p_value) {
    if (!std::isfinite(p_value) || p_value < 0.f || take_commitment_seconds >= p_value) {
        ERR_PRINT(vformat(
            "MMAnimationNode: 'transition_handoff_seconds' rejected (%s); keeping %s",
            p_value,
            transition_handoff_seconds));
        return;
    }
    transition_handoff_seconds = p_value;
}

void MMAnimationNode::set_take_commitment_seconds(float p_value) {
    if (!std::isfinite(p_value) || p_value < 0.f || p_value >= transition_handoff_seconds) {
        ERR_PRINT(vformat(
            "MMAnimationNode: 'take_commitment_seconds' rejected (%s); keeping %s",
            p_value,
            take_commitment_seconds));
        return;
    }
    take_commitment_seconds = p_value;
}

void MMAnimationNode::_validate_property(PropertyInfo& p_property) const {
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
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, transition_handoff_seconds);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, take_commitment_seconds);
    ClassDB::bind_method(D_METHOD("reset_phase_carry"), &MMAnimationNode::reset_phase_carry);
    ClassDB::bind_method(D_METHOD("get_current_animation_name"), &MMAnimationNode::get_current_animation_name);
    ClassDB::bind_method(D_METHOD("get_current_animation_time"), &MMAnimationNode::get_current_animation_time);
    ClassDB::bind_method(D_METHOD("get_debug_blend_state"), &MMAnimationNode::get_debug_blend_state);
    // Read-only query diagnostics (change instrument-motion-matching-query):
    // getter-only properties, updated once per executed query.
    ClassDB::bind_method(D_METHOD("get_last_query_search_usec"), &MMAnimationNode::get_last_query_search_usec);
    ClassDB::bind_method(D_METHOD("get_last_query_total_usec"), &MMAnimationNode::get_last_query_total_usec);
    ClassDB::bind_method(D_METHOD("get_last_query_path"), &MMAnimationNode::get_last_query_path);
    ClassDB::bind_method(D_METHOD("get_last_query_candidate_count"), &MMAnimationNode::get_last_query_candidate_count);
    ADD_PROPERTY(PropertyInfo(Variant::INT, "last_query_search_usec"), "", "get_last_query_search_usec");
    ADD_PROPERTY(PropertyInfo(Variant::INT, "last_query_total_usec"), "", "get_last_query_total_usec");
    ADD_PROPERTY(PropertyInfo(Variant::INT, "last_query_path"), "", "get_last_query_path");
    ADD_PROPERTY(PropertyInfo(Variant::INT, "last_query_candidate_count"), "", "get_last_query_candidate_count");
    // Read-only selection-gate diagnostics (change
    // pivot-command-flip-cadence-trigger): getter-only properties, updated on
    // every deciding executed query.
    ClassDB::bind_method(D_METHOD("get_last_decision_reason"), &MMAnimationNode::get_last_decision_reason);
    ClassDB::bind_method(D_METHOD("get_last_decision_armed"), &MMAnimationNode::get_last_decision_armed);
    ADD_PROPERTY(PropertyInfo(Variant::INT, "last_decision_reason"), "", "get_last_decision_reason");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "last_decision_armed"), "", "get_last_decision_armed");
    // Read-only inertialization switch diagnostics (fix-ki018-pose-seam-blend):
    // the pose assembly reads the serial/flag after the mixer applies.
    ClassDB::bind_method(D_METHOD("get_inertialization_serial"), &MMAnimationNode::get_inertialization_serial);
    ClassDB::bind_method(D_METHOD("is_last_transition_inertialized"), &MMAnimationNode::is_last_transition_inertialized);
    ADD_PROPERTY(PropertyInfo(Variant::INT, "inertialization_serial"), "", "get_inertialization_serial");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "last_transition_inertialized"), "", "is_last_transition_inertialized");
    // Read-only gap at the latest accepted switch (dead-blending-transition-policy):
    // the character's gap-adaptive duration reads it; never persisted in query state.
    ClassDB::bind_method(D_METHOD("get_last_transition_gap"), &MMAnimationNode::get_last_transition_gap);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "last_transition_gap"), "", "get_last_transition_gap");
}

Dictionary MMAnimationNode::get_debug_blend_state() const {
    // Stable legacy schema (transition-authority, D3): the queue is retired, so
    // these keys are explicit documented stubs and cannot assert a live queue.
    Dictionary result;
    result["name"] = _current_animation_info.name;
    result["weight"] = 1.0f;
    result["queue_size"] = 0;
    result["prev_total"] = 0.0f;
    result["prev_names"] = Array();
    result["sum_weights"] = 1.0f;
    result["cap_drops"] = 0;

    // Additive weightless phase-carry readback: active/from/time describe the
    // entry phase resolved by the latest switch; entries/names are the bounded
    // history (newest outgoing entry first).
    result["phase_carry_active"] = _last_carry_active;
    result["phase_carry_from"] = _last_carry_from;
    result["phase_carry_time"] = _last_carry_time;
    Array names;
    for (const mm_carry::Entry& entry : _phase_carry.entries) {
        names.append(StringName(String(entry.animation.c_str())));
    }
    result["phase_carry_entries"] = static_cast<int>(_phase_carry.entries.size());
    result["phase_carry_names"] = names;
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
    // Compatibility no-op (transition-authority, D3): stored readback only;
    // the weighted blend queue is retired and never returns.
    blending_enabled = value;
    notify_property_list_changed();
}

void MMAnimationNode::reset_phase_carry() {
    mm_carry::reset(_phase_carry);
    _last_carry_active = false;
    _last_carry_from = StringName();
    _last_carry_time = 0.0;
}

