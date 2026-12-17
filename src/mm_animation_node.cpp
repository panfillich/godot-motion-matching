#include "mm_animation_node.h"

#include "blend_policy.h"
#include "editor/animation_tree_handler_plugin.h"
#include "inertialization_policy.h"
#include "intent_delta.h"
#include "math/spring.hpp"
#include "mm_query.h"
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

// Newest queued blend sources kept when a new transition starts. The prune below
// removes entries the pose can no longer see; the cap is a guard against a
// pathological transition storm, not a working mechanism (consolidation keeps the
// queue at 2-4 entries in practice). Six is derived from the halflife: at
// 0.15 s / 30 Hz a faded entry takes ~26 ticks to reach 0.02, and a tap every
// 4 ticks produces ~6 transitions in that window.
constexpr int MAX_PREVIOUS_ANIMATIONS = mm_blend::MAX_PREVIOUS_ANIMATIONS;

// A queued entry below this weight is invisible to the pose; it is dropped and
// its weight is handed to the current clip so the weights keep summing to 1.
constexpr float BLEND_PRUNE_WEIGHT = mm_blend::BLEND_PRUNE_WEIGHT;

// Fork change (a): gap-adaptive transition halflife. Small pose gaps keep the
// configured base (0.15 s is green for sprint-entry switches); large gaps ramp
// to the cap (0.2 is the fixed value that made D15 green, so it is the floor of
// the cap). The gap thresholds are calibrated from the canonical-case gap log.
constexpr double TRANSITION_GAP_BASE = 9.9;
constexpr double TRANSITION_GAP_MAX = 10.2;
constexpr double TRANSITION_HALFLIFE_MAX = 0.2;

// Fork (fix-ki018-pose-seam-blend, task 2B.3): inertialization seam selection.
// The population measurement (evidence/gap-histogram) shows the attributed and
// green same-kind gap distributions overlap completely (median 2.97 vs 2.97,
// ranges 2.08-8.27 vs 0.31-9.31): no positive gap threshold separates them, and
// every measured switch is below the old 9.9 schedule window. The transition
// mechanism is therefore uniform: every clip switch with an available gap takes
// the published post-process inertialization offset decay (threshold 0.0); the
// existing cross-fade remains untouched underneath for every seam. The 0.2 s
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
    // Otherwise every cycle ends in a cross-fade of the clip with itself.
    _wrap_time(_current_animation_info);

    const bool has_ended = !_current_animation_info.loop && _current_animation_info.time >= _current_animation_info.length;

    MMQueryInput* query_input = Object::cast_to<MMQueryInput>(get_parameter("motion_matching_input"));
    // Per-tick command-flip accumulation (design D2): every processed tick
    // folds its edge into the pending bit BEFORE the throttle early return, so
    // throttle skips and forced queries can neither drop nor double-count a
    // flip. The next deciding executed query consumes it.
    if (query_input != nullptr) {
        _pending_command_flip = _pending_command_flip || query_input->command_flip;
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
    // class (walk -> run). A sector change while moving must NOT reopen it:
    // A -> W replayed the forward `start` take and over-rotated the body.
    const Vector3 intent_local = _intent_local_velocity(query_input);
    const bool is_moving = intent_local.length() > mm_intent::START_STOP_EPSILON;
    _query_intent_velocity = intent_local;
    _has_query_intent = true;

    const bool reopen_handoff = intent_delta.started ||
        (intent_delta.tier_changed && !intent_delta.sector_changed);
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

    const mm_selection::DecisionResult decision = mm_selection::decide(decision_input);
    _class_change_dwell_count = decision.dwell_count;
    _deferred_command_flip = decision.deferred_command_flip;
    _last_decision_reason = static_cast<int>(decision.reason);
    _last_decision_armed = decision.arm_commitment;

    // Play selected animation
    if (decision.decision != mm_selection::Decision::Keep) {
        const String animation_match = query_output.animation_match;
        const float time_match = query_output.time_match;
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
                    gap = mm_blend::feature_gap(
                        query_output.query_vector.ptr(),
                        query_output.matched_frame_data.ptr(),
                        static_cast<int>(query_size),
                        gap_start,
                        gap_count);
                }
            }
            _start_transition(animation_match, time_match, gap, animation_library);
        }
        _last_query_output = query_output;
        _class_change_dwell_count = 0;
        if (decision.arm_commitment) {
            _take_commitment_time = take_commitment_seconds;
        }
        // D3b (lifecycle transparency): every non-arming acceptance preserves
        // the window's remaining time — the per-tick clock expires it after the
        // last flip-driven arm (neither cleared nor restarted).
        _deferred_command_flip = decision.deferred_command_flip;
        query_input->on_query_result(query_output);
    }

    _last_query_total_usec = static_cast<int64_t>(Time::get_singleton()->get_ticks_usec()) - total_start;
    return _update_current_animation(p_test_only);
}

// Transitional takes are not a steady moving class: the hysteresis only applies
// after a steady class is established, so the first steady class can replace a
// transitional one immediately (design D3). The role comes from the library's
// load-time cache, never from the clip name.
bool MMAnimationNode::_is_transitional_class(
    const Ref<MMAnimationLibrary>& p_library, const String& p_animation) const {
    if (p_library.is_null()) {
        return true;
    }
    return p_library->is_transitional_animation(p_animation);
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
    const StringName p_animation, float p_time, double p_gap, const Ref<MMAnimationLibrary>& p_library) {
    AnimationTree* animation_tree = Object::cast_to<AnimationTree>(ObjectDB::get_instance(get_processing_animation_tree_instance_id()));
    Ref<Animation> anim = animation_tree->get_animation(p_animation);
    ERR_FAIL_COND_MSG(anim.is_null(), vformat("Animation not found: %s", p_animation));

    // Fork change (a): the pose gap at this switch selects the fade length. At
    // or below TRANSITION_GAP_BASE the configured base wins; larger gaps ramp to
    // TRANSITION_HALFLIFE_MAX.
    const double adapt_halflife = p_gap >= 0.0
        ? mm_blend::transition_halflife_for_gap(
              transition_halflife, p_gap, TRANSITION_GAP_BASE, TRANSITION_GAP_MAX, TRANSITION_HALFLIFE_MAX)
        : static_cast<double>(transition_halflife);

    // The playing clip owns its clock: the matcher selects the entry phase when
    // the clip is entered and may never move it afterwards. A same-animation
    // "phase correction" would re-seek the clip backwards a few frames on every
    // query (30 Hz inside the idle cross-fade), which reads as a stuttering
    // micro-freeze. Ignore it instead: the phase drift is a matcher-quality
    // signal, not a playback command.
    const bool same_animation = !_current_animation_info.name.is_empty() &&
        p_animation == _current_animation_info.name;

    // A clip can only be instanced once: the mixer keeps one weight per
    // animation, and a duplicate's remainder is filled by the rest pose. If the
    // incoming clip is still queued (an A->B->A switch, or a rapid intent
    // toggle), drop that entry and carry its weight and phase into the incoming
    // clip, so the pose neither pops nor stacks a duplicate.
    real_t carried_weight = 0.f;
    double carried_time = 0.0;
    bool has_carried_time = false;
    for (auto entry = _prev_animation_queue.begin(); entry != _prev_animation_queue.end();) {
        if (entry->name == p_animation) {
            if (!has_carried_time) {
                carried_time = entry->time;
                has_carried_time = true;
            }
            carried_weight += entry->weight;
            entry = _prev_animation_queue.erase(entry);
        } else {
            ++entry;
        }
    }

    if (same_animation) {
        // No clock move, no warp reset, no queue push.
        _current_animation_info.weight = CLAMP(
            _current_animation_info.weight + carried_weight, 0.f, 1.f);
        return;
    }

    // Fork (fix-ki018-pose-seam-blend): the transition serial/flag tell the
    // fork's pose assembly that a clip switch started. The existing cross-fade
    // path below is unchanged for every seam (the published post-process
    // inertialization offset decays the residual discontinuity at the final
    // presented pose; the startup transition with an empty current name is
    // never inertialized and keeps the startup-snap path).
    const bool inertialize = !_current_animation_info.name.is_empty() &&
        mm_inertialization::should_inertialize(p_gap, INERTIALIZATION_MIN_GAP);

    if (!_current_animation_info.name.is_empty() && blending_enabled) {
        _prev_animation_queue.push_front(_current_animation_info);
    }

    // Bounded blend: only the newest entries survive; the rest are dropped by
    // weight in _update_current_animation, which hands their weight to the
    // current clip so the weights keep summing to 1.
    while (static_cast<int>(_prev_animation_queue.size()) > MAX_PREVIOUS_ANIMATIONS) {
        _prev_animation_queue.pop_back();
    }

    // Single-phase consolidation: the incoming clip's weight was carried from the
    // queued entry (`carried = w_old / (w_old + w_cur)` with `w_cur = 0`, so the
    // merged entry is fully the phase that was already playing). The entry phase
    // splits by class: rest/transitional takes keep the queued phase while the
    // wrapped shortest delta is inside PHASE_CONSOLIDATE_MAX_FRAC of the clip
    // length; steady locomotion always takes the matcher phase (its queued phase
    // is stale). The result is wrapped into the clip range.
    double entry_time = p_time;
    if (has_carried_time && carried_weight > SMALL_NUMBER) {
        const double length = anim->get_length();
        const bool loops = anim->get_loop_mode() == Animation::LOOP_LINEAR;
        entry_time = mm_blend::consolidated_entry_time(
            loops, length, carried_time, p_time, _is_transitional_class(p_library, p_animation));
    }

    _current_animation_info.name = p_animation;
    _current_animation_info.length = anim->get_length();
    _current_animation_info.loop = anim->get_loop_mode() == Animation::LOOP_LINEAR;
    _current_animation_info.time = entry_time;
    _current_animation_info.weight = blending_enabled
        ? CLAMP(carried_weight, 0.f, 1.f)
        : 1.f;
    _current_animation_info.blend_halflife = static_cast<real_t>(adapt_halflife);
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

    const real_t current_halflife = _current_animation_info.blend_halflife > 0.f
        ? _current_animation_info.blend_halflife
        : transition_halflife;
    Spring::_simple_spring_damper_exact(
        _current_animation_info.weight,
        _current_animation_info.blend_spring_speed,
        1.,
        current_halflife,
        (real_t)_current_animation_info.delta);

    for (AnimationInfo& prev_info : _prev_animation_queue) {
        const real_t prev_halflife = prev_info.blend_halflife > 0.f
            ? prev_info.blend_halflife
            : transition_halflife;
        Spring::_simple_spring_damper_exact(
            prev_info.weight,
            prev_info.blend_spring_speed,
            0.f,
            prev_halflife,
            _current_animation_info.delta);
    }

    // The weight spring is underdamped, so a step can overshoot: clamp the
    // incoming weight to [0, 1] and every queued weight to non-negative, so the
    // residual handed to the queue (`1 - current`) is never negative and a faded
    // clip can never be scaled below zero.
    _current_animation_info.weight = CLAMP(_current_animation_info.weight, 0.f, 1.f);

    // Normalized blend weights in the queue. Only entries the mixer can actually
    // instance count: an empty animation name is skipped below, so it must not
    // make the total look complete. With no valid previous pose the current clip
    // must carry the full weight, because a partial weight lets the mixer fill
    // the residual with the rest pose (a ~180 deg pelvis sweep at a transition).
    float prev_blend_total = 0.f;
    for (AnimationInfo& prev_info : _prev_animation_queue) {
        prev_info.weight = MAX(prev_info.weight, 0.f);
        if (!prev_info.name.is_empty()) {
            prev_blend_total += prev_info.weight;
        }
    }

    // "No valid previous pose" is a true absence of non-empty previous entries,
    // not a non-positive total (which a negative spring overshoot used to fake).
    const bool has_previous_pose = prev_blend_total > SMALL_NUMBER;
    float inv_blend = 1.f - _current_animation_info.weight;
    if (!has_previous_pose) {
        _current_animation_info.weight = 1.f;
        inv_blend = 0.f;
    } else {
        for (AnimationInfo& prev_info : _prev_animation_queue) {
            prev_info.weight = MAX(prev_info.weight * inv_blend / prev_blend_total, 0.f);
        }
    }

    // Post-normalisation prune: entries below the visible weight and any entry
    // beyond the cap are dropped from the back (the oldest, most blended-out
    // entries). Their weight is handed to the current clip, never to the
    // normaliser, so the presented weights still sum to one and the pose shifts
    // towards the target instead of towards unrelated clips.
    float dropped_weight = 0.f;
    while (!_prev_animation_queue.empty()) {
        const mm_blend::PruneStep step = mm_blend::next_prune(
            static_cast<int>(_prev_animation_queue.size()),
            _prev_animation_queue.back().weight,
            MAX_PREVIOUS_ANIMATIONS,
            BLEND_PRUNE_WEIGHT);
        if (!step.drop) {
            break;
        }
        if (step.cap_drop) {
            _cap_drops += 1;
        }
        dropped_weight += _prev_animation_queue.back().weight;
        _prev_animation_queue.pop_back();
    }
    if (dropped_weight > 0.f) {
        _current_animation_info.weight = CLAMP(
            _current_animation_info.weight + dropped_weight, 0.f, 1.f);
    }

    // Invariant: the presented weights sum to one, so the mixer never fills the
    // remainder with the rest pose. One threshold (1e-2) with the probe gate.
    float prev_total_after_prune = 0.f;
    for (const AnimationInfo& prev_info : _prev_animation_queue) {
        prev_total_after_prune += prev_info.weight;
    }
    const float weight_sum = _current_animation_info.weight + prev_total_after_prune;
    if (Math::abs(weight_sum - 1.f) > 1e-2f) {
        WARN_PRINT_ONCE(vformat("MMAnimationNode: blend weights sum to %f, expected 1.", weight_sum));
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
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, transition_handoff_seconds);
    BINDER_PROPERTY_PARAMS(MMAnimationNode, Variant::FLOAT, take_commitment_seconds);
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
    result["sum_weights"] = _current_animation_info.weight + prev_total;
    result["cap_drops"] = _cap_drops;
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
