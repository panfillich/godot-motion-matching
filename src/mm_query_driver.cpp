#include "mm_query_driver.h"

#include "mm_animation_node.h"

#include "common.h"

#include <godot_cpp/classes/animation_node_blend_tree.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <cmath>
#include <functional>

using namespace godot;

namespace {

// Pose-weight demotions and the windows that drive them (design D2; the single
// source of the constants is the design table). The scales are double and the
// arithmetic is double, exactly like GDScript's float64 multiply before the
// float32 property assignment: a floatxfloat product rounds one ULP away and
// flips near-tie matches (K2 replay, 2026-12-14).
constexpr double IDLE_BIAS_POSE_WEIGHT_SCALE = 0.02;
constexpr double TIER_CHANGE_POSE_WEIGHT_SCALE = 0.15;
constexpr double MOVE_HANDOFF_POSE_WEIGHT_SCALE = 0.1;
constexpr double TIER_CHANGE_BIAS_MAX_SECONDS = 1.0;
constexpr double IDLE_BIAS_PHASE_HOLD_SECONDS = 0.4;
constexpr double TELEPORT_DISTANCE = 1.0;

} // namespace

MMQueryDriver::MMQueryDriver() {
}

MMQueryDriver::~MMQueryDriver() {
}

void MMQueryDriver::_bind_methods() {
    using namespace godot;

    ClassDB::bind_method(
        D_METHOD(
            "submit_capsule_state",
            "position",
            "velocity",
            "body_yaw",
            "aim_yaw",
            "rotation_mode",
            "target_velocity",
            "intent_zero",
            "delta"),
        &MMQueryDriver::submit_capsule_state);
    ClassDB::bind_method(
        D_METHOD("set_offset_params", "translation_radius", "yaw_limit_deg"),
        &MMQueryDriver::set_offset_params);
    ClassDB::bind_method(D_METHOD("get_offset_params"), &MMQueryDriver::get_offset_params);

    ClassDB::bind_method(D_METHOD("get_last_query"), &MMQueryDriver::get_last_query);
    ClassDB::bind_method(D_METHOD("get_last_past"), &MMQueryDriver::get_last_past);
    ClassDB::bind_method(D_METHOD("get_last_query_transform"), &MMQueryDriver::get_last_query_transform);
    ClassDB::bind_method(D_METHOD("get_last_snapshot"), &MMQueryDriver::get_last_snapshot);
    ClassDB::bind_method(D_METHOD("get_last_query_snapshot"), &MMQueryDriver::get_last_query_snapshot);
    ClassDB::bind_method(D_METHOD("get_query_count"), &MMQueryDriver::get_query_count);
    ClassDB::bind_method(D_METHOD("get_matched_clip"), &MMQueryDriver::get_matched_clip);
    ClassDB::bind_method(D_METHOD("get_matched_time"), &MMQueryDriver::get_matched_time);
    ClassDB::bind_method(D_METHOD("get_rest_class_constraint"), &MMQueryDriver::get_rest_class_constraint);
    ADD_PROPERTY(PropertyInfo(Variant::STRING, "matched_clip"), "", "get_matched_clip");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "matched_time"), "", "get_matched_time");
    ClassDB::bind_method(D_METHOD("get_current_animation_name"), &MMQueryDriver::get_current_animation_name);
    ClassDB::bind_method(D_METHOD("get_current_animation_time"), &MMQueryDriver::get_current_animation_time);
    ClassDB::bind_method(D_METHOD("get_debug_blend_state"), &MMQueryDriver::get_debug_blend_state);

    ClassDB::bind_method(D_METHOD("get_raw_pose_sample"), &MMQueryDriver::get_raw_pose_sample);
    ClassDB::bind_method(D_METHOD("get_raw_pose_sample_at", "updates"), &MMQueryDriver::get_raw_pose_sample_at);
    ClassDB::bind_method(D_METHOD("get_query_pose_sample"), &MMQueryDriver::get_query_pose_sample);
    ClassDB::bind_method(D_METHOD("get_raw_pose_updates"), &MMQueryDriver::get_raw_pose_updates);
    ClassDB::bind_method(D_METHOD("get_query_pose_updates"), &MMQueryDriver::get_query_pose_updates);

    ClassDB::bind_static_method(
        "MMQueryDriver",
        D_METHOD(
            "configuration_issues",
            "character",
            "animation_tree",
            "skeleton",
            "blend_node_name",
            "library_name"),
        &MMQueryDriver::configuration_issues,
        DEFVAL(StringName()),
        DEFVAL(StringName()));

    ADD_GROUP("Configuration", "");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::OBJECT, character, PROPERTY_HINT_NODE_TYPE, "MMCharacter");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::OBJECT, animation_tree, PROPERTY_HINT_NODE_TYPE, "AnimationTree");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::OBJECT, skeleton, PROPERTY_HINT_NODE_TYPE, "Skeleton3D");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::STRING_NAME, blend_node_name, PROPERTY_HINT_NONE, "");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::STRING_NAME, library_name, PROPERTY_HINT_NONE, "");

    ADD_GROUP("Query Policy", "");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::FLOAT, query_rate_hz);
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::PACKED_FLOAT64_ARRAY, past_point_ages);
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::FLOAT, idle_bias_rest_speed);
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::FLOAT, turn_in_place_aim_rate_deg);
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::FLOAT, trajectory_acceleration);
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::FLOAT, trajectory_deceleration);

    ADD_GROUP("Diagnostics", "");
    BINDER_PROPERTY_PARAMS(MMQueryDriver, Variant::BOOL, record_query_snapshot);
}

void MMQueryDriver::_notification(int p_what) {
    switch (p_what) {
    case NOTIFICATION_READY: {
        _resolve_configuration();
    } break;
    case NOTIFICATION_EXIT_TREE: {
        _on_exit_tree();
    } break;
    default:
        break;
    }
}

// Restores the disk-truth baked pose weight when the scene is freed mid-bias
// (REV-02): the library is a cached shared resource, so a demoted weight left
// behind would bias the next spawn's queries.
void MMQueryDriver::_on_exit_tree() {
    if (_pose_feature.is_valid() && _baked_pose_weight > 0.0f) {
        _pose_feature->set_weight(_baked_pose_weight);
    }
}

PackedStringArray MMQueryDriver::configuration_issues(
    MMCharacter* p_character,
    AnimationTree* p_tree,
    Skeleton3D* p_skeleton,
    const StringName& p_blend_node_name,
    const StringName& p_library_name) {
    PackedStringArray issues;
    AnimationTree* tree = p_tree;
    if (p_character != nullptr && tree == nullptr) {
        tree = p_character->get_animation_tree();
    }
    if (p_character == nullptr) {
        // Proxy mode: the driver needs a skeleton and a tree, never a body.
        if (p_skeleton == nullptr) {
            issues.append("'character' is unassigned and no proxy 'skeleton' was supplied");
        }
    } else if (p_character->get_skeleton() == nullptr) {
        issues.append("character.skeleton is unassigned");
    }
    if (tree == nullptr) {
        issues.append("'animation_tree' is unassigned and the character has none");
        return issues;
    }
    if (p_character != nullptr && p_character->get_animation_tree() != tree) {
        issues.append("animation_tree must be the AnimationTree assigned on the character");
    }
    if (p_blend_node_name.is_empty()) {
        issues.append("'blend_node_name' is unassigned (the AnimationNode name inside the blend tree)");
    } else {
        AnimationNode* motion = _find_named_node(tree->get_tree_root().ptr(), p_blend_node_name);
        if (motion == nullptr) {
            issues.append(vformat(
                "the AnimationTree has no node named '%s' (the installed addon build does not "
                "match this driver)",
                p_blend_node_name));
        } else if (!motion->has_method("set_phase_continuity")) {
            issues.append(vformat(
                "the '%s' node has no phase-continuity surface (rebuild the addon)",
                p_blend_node_name));
        } else if (!motion->has_method("set_playback_scale")) {
            issues.append(vformat(
                "the '%s' node has no playback-scale surface (rebuild the addon)",
                p_blend_node_name));
        }
    }
    if (p_library_name.is_empty()) {
        issues.append("'library_name' is unassigned (the AnimationTree library name)");
        return issues;
    }
    const Ref<MMAnimationLibrary> library = tree->get_animation_library(p_library_name);
    if (library.is_null()) {
        issues.append(vformat("the AnimationTree has no animation library named '%s'", p_library_name));
        return issues;
    }
    if (library->find_pose_feature().is_null()) {
        issues.append(vformat("the '%s' library has no pose-data feature (MMFeature capability)", p_library_name));
        return issues;
    }
    if (String(library->get("resource_path")).is_empty()) {
        issues.append(vformat(
            "the '%s' library has no resource_path; the baked pose weight is unknown",
            p_library_name));
    }
    return issues;
}

void MMQueryDriver::_resolve_configuration() {
    _configured = false;
    _motion_node = nullptr;
    _library.unref();
    _pose_feature.unref();
    if (Engine::get_singleton()->is_editor_hint()) {
        return;
    }
    if (character == nullptr) {
        if (skeleton == nullptr) {
            ERR_PRINT("MMQueryDriver: 'character' is unassigned and no proxy 'skeleton' was supplied");
            return;
        }
    }
    if (animation_tree == nullptr && character != nullptr) {
        animation_tree = character->get_animation_tree();
    }
    if (animation_tree == nullptr) {
        ERR_PRINT("MMQueryDriver: 'animation_tree' is unassigned and the character has none");
        return;
    }
    const PackedStringArray issues =
        configuration_issues(character, animation_tree, skeleton, blend_node_name, library_name);
    if (!issues.is_empty()) {
        for (int index = 0; index < issues.size(); ++index) {
            ERR_PRINT(vformat("MMQueryDriver: %s", issues[index]));
        }
        return;
    }

    // Query Policy numeric validation (design D4, loud fail - never a silent
    // clamp). A failure leaves the driver unconfigured: no queries submitted.
    PackedStringArray policy_issues;
    if (!std::isfinite(query_rate_hz) || !(query_rate_hz > 0.0)) {
        policy_issues.append(
            vformat("'query_rate_hz' must be finite and > 0 (got %s)", query_rate_hz));
    }
    if (past_point_ages.size() != mm_driver::PAST_POINT_COUNT) {
        policy_issues.append(vformat(
            "'past_point_ages' must hold exactly %d entries (got %d)",
            mm_driver::PAST_POINT_COUNT,
            past_point_ages.size()));
    } else {
        double previous_age = -1.0;
        for (int index = 0; index < past_point_ages.size(); ++index) {
            const double age = past_point_ages[index];
            if (!std::isfinite(age) || !(age > 0.0)) {
                policy_issues.append(vformat(
                    "'past_point_ages' entry %d must be finite and > 0 (got %s)", index, age));
            } else if (index > 0 && !(age > previous_age)) {
                policy_issues.append(vformat(
                    "'past_point_ages' must be strictly ascending (entry %d is %s after %s)",
                    index,
                    age,
                    previous_age));
            }
            previous_age = age;
        }
    }
    if (!std::isfinite(idle_bias_rest_speed) || !(idle_bias_rest_speed >= 0.0)) {
        policy_issues.append(vformat(
            "'idle_bias_rest_speed' must be finite and >= 0 (got %s)", idle_bias_rest_speed));
    }
    if (!std::isfinite(turn_in_place_aim_rate_deg) || !(turn_in_place_aim_rate_deg > 0.0)) {
        policy_issues.append(vformat(
            "'turn_in_place_aim_rate_deg' must be finite and > 0 (got %s)",
            turn_in_place_aim_rate_deg));
    }
    if (!std::isfinite(trajectory_acceleration) || !(trajectory_acceleration > 0.0)) {
        policy_issues.append(vformat(
            "'trajectory_acceleration' must be finite and > 0 (got %s)", trajectory_acceleration));
    }
    if (!std::isfinite(trajectory_deceleration) || !(trajectory_deceleration > 0.0)) {
        policy_issues.append(vformat(
            "'trajectory_deceleration' must be finite and > 0 (got %s)", trajectory_deceleration));
    }
    if (!policy_issues.is_empty()) {
        for (int index = 0; index < policy_issues.size(); ++index) {
            ERR_PRINT(vformat("MMQueryDriver: %s", policy_issues[index]));
        }
        return;
    }
    // Resolve the policy numbers ONCE at ready. The hot path reads `_params`
    // (via the configured `_policy`) and never touches the properties.
    _params.query_rate_hz = query_rate_hz;
    for (int index = 0; index < mm_driver::PAST_POINT_COUNT; ++index) {
        _params.past_point_ages[static_cast<size_t>(index)] = past_point_ages[index];
    }
    _params.idle_bias_rest_speed = idle_bias_rest_speed;
    _params.turn_in_place_aim_rate_deg = turn_in_place_aim_rate_deg;
    _params.acceleration = trajectory_acceleration;
    _params.deceleration = trajectory_deceleration;
    _policy.configure(_params);

    _motion_node = _find_named_node(animation_tree->get_tree_root().ptr(), blend_node_name);
    const Ref<MMAnimationLibrary> library = animation_tree->get_animation_library(library_name);
    _library = library;
    _pose_feature = library->find_pose_feature();

    // The baseline weight is the one baked on disk, never the live shared
    // resource: a previous scene's deferred free can make the next _ready() run
    // before its _exit_tree() restore (REV-02). A failed load is a configuration
    // error, never a silent 0 baseline (which would zero the pose weight).
    if (!String(library->get("resource_path")).is_empty() && _pose_feature.is_valid()) {
        ResourceLoader* loader = ResourceLoader::get_singleton();
        const String resource_path = String(library->get("resource_path"));
        const Ref<Resource> disk = loader->load(resource_path, "", ResourceLoader::CACHE_MODE_IGNORE);
        const Ref<MMAnimationLibrary> disk_library = Object::cast_to<MMAnimationLibrary>(disk.ptr());
        if (disk_library.is_null()) {
            ERR_PRINT(vformat(
                "MMQueryDriver: cannot load the baked '%s' library from '%s' (uncached) for "
                "the pose-weight baseline",
                library_name,
                resource_path));
            return;
        }
        const Ref<MMFeature> disk_pose = disk_library->find_pose_feature();
        if (disk_pose.is_null()) {
            ERR_PRINT(vformat(
                "MMQueryDriver: the on-disk '%s' library has no pose-data feature (MMFeature capability)",
                library_name));
            return;
        }
        _baked_pose_weight = disk_pose->get_weight();
        if (_baked_pose_weight <= 0.0f) {
            ERR_PRINT("MMQueryDriver: the on-disk baked pose weight is not positive; refusing to bias it");
            return;
        }
    }

    if (character == nullptr) {
        _proxy_pose = SkeletonState(skeleton);
    }
    _collect_input_params();
    if (_mm_input_params.is_empty()) {
        ERR_PRINT(
            "MMQueryDriver: the AnimationTree exposes no MMQueryInput parameter; the installed addon "
            "build does not match this driver");
        return;
    }
    _arm_startup_pose_snap();
    _configured = true;
}

void MMQueryDriver::_collect_input_params() {
    _mm_input_params.clear();
    if (animation_tree == nullptr) {
        return;
    }
    const TypedArray<Dictionary> properties = animation_tree->get_property_list();
    for (int property_index = 0; property_index < properties.size(); ++property_index) {
        const Dictionary& property = properties[property_index];
        if (property.get("hint_string", "") == "MMQueryInput") {
            _mm_input_params.push_back(property.get("name", StringName()));
        }
    }
}

AnimationNode* MMQueryDriver::_find_named_node(AnimationNode* p_root, const StringName& p_name) {
    if (p_root == nullptr) {
        return nullptr;
    }
    AnimationNodeBlendTree* blend_tree = Object::cast_to<AnimationNodeBlendTree>(p_root);
    if (blend_tree == nullptr) {
        return nullptr;
    }
    const TypedArray<StringName> nodes = blend_tree->get_node_list();
    for (int index = 0; index < nodes.size(); ++index) {
        const StringName child_name = nodes[index];
        AnimationNode* child = blend_tree->get_node(child_name).ptr();
        if (child_name == p_name) {
            return child;
        }
        AnimationNode* found = _find_named_node(child, p_name);
        if (found != nullptr) {
            return found;
        }
    }
    return nullptr;
}

void MMQueryDriver::submit_capsule_state(
    const Vector3& p_position,
    const Vector3& p_velocity,
    double p_body_yaw,
    double p_aim_yaw,
    int64_t p_rotation_mode,
    const Vector3& p_target_velocity,
    bool p_intent_zero,
    double p_delta) {
    mm_driver::CapsuleState state;
    state.position = p_position;
    state.velocity = p_velocity;
    state.body_yaw = p_body_yaw;
    state.aim_yaw = p_aim_yaw;
    state.rotation_mode = static_cast<int>(p_rotation_mode);
    state.target_velocity = p_target_velocity;
    state.intent_zero = p_intent_zero;

    const mm_driver::QueryResult& result = _policy.submit(state, p_delta);
    _update_offset(result, p_delta);
    if (result.fired) {
        _query_count = static_cast<int64_t>(result.query_count);
        // The query frame is the capsule position at `body_yaw`: never the
        // skeleton, the matched clip or the visual offset (design D4). Recorded
        // on the fire, like the deleted bridge's read surface.
        _last_query_transform =
            Transform3D(Basis(Vector3(0.0, 1.0, 0.0), result.body_yaw), result.capsule_position);
        _apply_policy(result);
    }
    // The pinned path re-submitted the query input every physics tick from the
    // character's physics notification (fresh raw pose, last built trajectory),
    // and the node sampled it at its own query frequency. The corpus pins that
    // timing: fire ticks rebuild the policy, every tick commits the input.
    if (_configured) {
        _submit_query(_policy.last());
    }
}

// The decision policy half: pose bias, phase hold/lock, tier-change window and
// the startup-snap restore. Runs on the controller push (before the mixer),
// which is the timing the deleted GDScript bridge used.
void MMQueryDriver::_apply_policy(const mm_driver::QueryResult& p_result) {
    const double step = 1.0 / _params.query_rate_hz;
    // Restore happens on the submission AFTER the first query result (the
    // two-step startup snap), never inside the result callback.
    _restore_transition_halflife();

    if (p_result.idle_bias) {
        _idle_bias_time = std::fmin(_idle_bias_time + step, IDLE_BIAS_PHASE_HOLD_SECONDS);
    } else {
        _idle_bias_time = 0.0;
    }
    const bool handoff_bias = p_result.intent_moving && _is_transitional_clip(_matched_clip);
    const Vector3 tier_tail = mm_driver::trajectory_tail_velocity(p_result.future);
    const bool tier_changed =
        mm_driver::is_pure_tier_change(_prev_intent_tail, tier_tail, _has_prev_intent_tail);
    _update_tier_change_bias(tier_changed && p_result.intent_moving, p_result.intent_moving, step);
    _prev_intent_tail = tier_tail;
    _has_prev_intent_tail = true;
    const bool phase_lock = _idle_bias_time >= IDLE_BIAS_PHASE_HOLD_SECONDS ||
                            mm_driver::is_steady_phase_lock(
                                p_result.intent_moving, handoff_bias, _tier_change_bias);
    _apply_pose_bias(p_result.idle_bias, phase_lock, handoff_bias, _tier_change_bias);
    _last_rest_class_constraint = p_result.idle_bias;
}

void MMQueryDriver::_submit_query(const mm_driver::QueryResult& p_result) {
    if (!_configured) {
        return;
    }

    Ref<MMQueryInput> query_input;
    query_input.instantiate();
    query_input->controller_velocity = p_result.capsule_velocity;
    query_input->trajectory = _to_trajectory_points(p_result.future);
    query_input->trajectory_history = _to_trajectory_points(p_result.past);
    query_input->controller_transform = _last_query_transform;
    query_input->character_transform = _last_query_transform;
    // Rewritten every submission, so the constraint cannot stick after the gate
    // lifts (design D1).
    query_input->rest_class_constraint = p_result.idle_bias;
    query_input->command_flip = _policy.command_flip();
    // The pose feature reads the raw mixer-output snapshot (KI-043), sampled by
    // the character before any presentation modifier writes the skeleton. Proxy
    // mode samples its own skeleton: no body and no modifiers exist there.
    if (character != nullptr) {
        query_input->skeleton_state = character->prepare_query_pose();
    } else {
        MMCharacter::sample_skeleton_state(skeleton, _proxy_pose);
        query_input->skeleton_state = _proxy_pose;
    }
    query_input->on_query_result = std::bind(&MMQueryDriver::_on_query_result, this, std::placeholders::_1);
    for (const StringName& parameter : _mm_input_params) {
        animation_tree->set(parameter, query_input);
    }
    _apply_offset_to_skeleton();
    if (record_query_snapshot) {
        _capture_snapshot(p_result);
    }
}

void MMQueryDriver::_apply_pose_bias(
    bool p_idle_bias, bool p_phase_lock, bool p_handoff_bias, bool p_tier_change_bias) {
    if (!_pose_feature.is_valid()) {
        return;
    }
    double weight = static_cast<double>(_baked_pose_weight);
    if (p_idle_bias) {
        weight *= IDLE_BIAS_POSE_WEIGHT_SCALE;
    } else if (p_tier_change_bias) {
        weight *= TIER_CHANGE_POSE_WEIGHT_SCALE;
    } else if (p_handoff_bias) {
        weight *= MOVE_HANDOFF_POSE_WEIGHT_SCALE;
    }
    _pose_feature->set_weight(static_cast<float>(weight));
    if (_motion_node != nullptr && _motion_node->has_method("set_phase_continuity")) {
        _motion_node->set("phase_continuity", p_phase_lock);
    }
}

void MMQueryDriver::_update_tier_change_bias(bool p_tier_changed, bool p_intent_moving, double p_step) {
    if (p_tier_changed) {
        _tier_change_bias = true;
        _tier_change_bias_time = 0.0;
        return;
    }
    if (!_tier_change_bias) {
        return;
    }
    if (!p_intent_moving) {
        _tier_change_bias = false;
        return;
    }
    _tier_change_bias_time += p_step;
    if (_tier_change_bias_time >= TIER_CHANGE_BIAS_MAX_SECONDS) {
        _tier_change_bias = false;
    }
}

void MMQueryDriver::_arm_startup_pose_snap() {
    if (_motion_node == nullptr) {
        return;
    }
    const Variant value = _motion_node->get("transition_halflife");
    if (value.get_type() != Variant::FLOAT) {
        ERR_PRINT(
            "MMQueryDriver: the motion-matching node has no 'transition_halflife' property; the "
            "startup pose cannot be snapped");
        return;
    }
    _configured_transition_halflife = value;
    _motion_node->set("transition_halflife", 0.0);
    _startup_snap_armed = true;
}

void MMQueryDriver::_restore_transition_halflife() {
    if (!_startup_snap_restore) {
        return;
    }
    _startup_snap_restore = false;
    _startup_snap_armed = false;
    if (_motion_node == nullptr) {
        return;
    }
    _motion_node->set("transition_halflife", _configured_transition_halflife);
}

void MMQueryDriver::_on_query_result(const MMQueryOutput& p_output) {
    _matched_clip = p_output.animation_match;
    _matched_time = p_output.time_match;
    // Keep the snap armed through the blend this first match starts; the
    // configured value is restored on the next submission (two-step).
    if (_startup_snap_armed) {
        _startup_snap_restore = true;
    }
}

bool MMQueryDriver::_is_transitional_clip(const String& p_clip) const {
    if (_library.is_null()) {
        return true;
    }
    return _library->is_transitional_animation(p_clip);
}

void MMQueryDriver::_update_offset(const mm_driver::QueryResult& p_result, double p_delta) {
    Vector3 root_delta;
    double root_delta_yaw = 0.0;
    bool teleport = false;
    if (character != nullptr) {
        root_delta = character->get_last_root_motion_position();
        const Quaternion rotation = character->get_last_root_motion_rotation();
        root_delta_yaw = rotation.get_euler().y;
        teleport = _last_query_transform.origin.distance_to(p_result.capsule_position) > TELEPORT_DISTANCE;
    }
    _offset.update(
        p_delta,
        root_delta,
        root_delta_yaw,
        p_result.intent_moving,
        p_result.idle_bias,
        teleport,
        _offset_params);
}

void MMQueryDriver::_apply_offset_to_skeleton() {
    // Presentation only: the offset never enters the query or the capsule. At the
    // shipped R = 0 it is identically zero, so this is a no-op.
    if (character == nullptr || skeleton == nullptr) {
        return;
    }
    if (_offset.translation().length_squared() <= 0.0 && _offset.yaw() == 0.0) {
        return;
    }
    Transform3D pose = skeleton->get_global_transform();
    pose.origin += _offset.translation();
    skeleton->set_global_transform(pose);
}

void MMQueryDriver::_capture_snapshot(const mm_driver::QueryResult& p_result) {
    _last_query_snapshot.clear();
    _last_query_snapshot["trajectory"] = _to_dict_array(p_result.future);
    _last_query_snapshot["trajectory_history"] = _to_dict_array(p_result.past);
    _last_query_snapshot["character_transform"] = _last_query_transform;
    _last_query_snapshot["controller_transform"] = _last_query_transform;
    _last_query_snapshot["query_source"] = 1;
    _last_query_snapshot["pose_sample"] = _pose_sample_label();
    _last_query_snapshot["raw_pose_updates"] = get_raw_pose_updates();
    _last_query_snapshot["offset"] = get_offset_params();
    _last_query_snapshot["command_flip"] = _policy.command_flip();
}

std::vector<MMTrajectoryPoint> MMQueryDriver::_to_trajectory_points(
    const std::vector<mm_driver::TrajectoryPoint>& p_points) {
    std::vector<MMTrajectoryPoint> points;
    points.reserve(p_points.size());
    for (const mm_driver::TrajectoryPoint& source : p_points) {
        MMTrajectoryPoint point;
        point.position = source.position;
        point.velocity = source.velocity;
        point.facing_angle = source.facing;
        point.collision_state.on_floor = source.on_floor;
        points.push_back(point);
    }
    return points;
}

TypedArray<Dictionary> MMQueryDriver::_to_dict_array(
    const std::vector<mm_driver::TrajectoryPoint>& p_points) {
    TypedArray<Dictionary> result;
    for (const mm_driver::TrajectoryPoint& point : p_points) {
        Dictionary data;
        data["position"] = point.position;
        data["velocity"] = point.velocity;
        data["facing"] = point.facing;
        data["on_floor"] = point.on_floor;
        result.push_back(data);
    }
    return result;
}

TypedArray<Dictionary> MMQueryDriver::get_last_query() const {
    return _to_dict_array(_policy.last().future);
}

TypedArray<Dictionary> MMQueryDriver::get_last_past() const {
    return _to_dict_array(_policy.last().past);
}

Dictionary MMQueryDriver::get_last_snapshot() const {
    const mm_driver::QueryResult& last = _policy.last();
    Dictionary snapshot;
    snapshot["future_points"] = static_cast<int64_t>(last.future.size());
    snapshot["past_points"] = static_cast<int64_t>(last.past.size());
    snapshot["facing"] = last.body_yaw;
    snapshot["aim_yaw"] = last.aim_yaw;
    snapshot["rotation_mode"] = last.rotation_mode;
    snapshot["offset"] = get_offset_params();
    snapshot["query_transform"] = _last_query_transform;
    snapshot["pose_sample"] = _pose_sample_label();
    snapshot["aim_rate_deg"] = last.aim_rate_deg;
    snapshot["turn_in_place"] = last.turn_in_place;
    snapshot["idle_bias"] = last.idle_bias;
    return snapshot;
}

Dictionary MMQueryDriver::get_last_query_snapshot() const {
    return _last_query_snapshot;
}

String MMQueryDriver::_pose_sample_label() const {
    // The query pose feature reads the raw mixer snapshot by default (KI-043);
    // the legacy rollback flips the flag, and a proxy samples its own skeleton.
    if (character == nullptr) {
        return "live";
    }
    return bool(character->get("use_raw_pose_snapshot")) ? "raw" : "live";
}

void MMQueryDriver::set_offset_params(float p_translation_radius, float p_yaw_limit_deg) {
    _offset_params.translation_radius = p_translation_radius;
    _offset_params.yaw_limit_deg = p_yaw_limit_deg;
}

Dictionary MMQueryDriver::get_offset_params() const {
    Dictionary params;
    params["translation_radius"] = _offset_params.translation_radius;
    params["yaw_limit_deg"] = _offset_params.yaw_limit_deg;
    return params;
}

String MMQueryDriver::get_current_animation_name() const {
    MMAnimationNode* node = Object::cast_to<MMAnimationNode>(_motion_node);
    if (node != nullptr) {
        return String(node->get_current_animation_name());
    }
    return _matched_clip;
}

double MMQueryDriver::get_current_animation_time() const {
    MMAnimationNode* node = Object::cast_to<MMAnimationNode>(_motion_node);
    if (node != nullptr) {
        return node->get_current_animation_time();
    }
    return _matched_time;
}

Dictionary MMQueryDriver::get_debug_blend_state() const {
    MMAnimationNode* node = Object::cast_to<MMAnimationNode>(_motion_node);
    if (node != nullptr) {
        return node->get_debug_blend_state();
    }
    return Dictionary();
}

PackedFloat32Array MMQueryDriver::get_raw_pose_sample() const {
    if (character == nullptr) {
        return PackedFloat32Array();
    }
    return character->get_raw_pose_sample();
}

PackedFloat32Array MMQueryDriver::get_raw_pose_sample_at(int64_t p_updates) const {
    if (character == nullptr) {
        return PackedFloat32Array();
    }
    return character->get_raw_pose_sample_at(p_updates);
}

PackedFloat32Array MMQueryDriver::get_query_pose_sample() const {
    if (character == nullptr) {
        return PackedFloat32Array();
    }
    return character->get_query_pose_sample();
}

int64_t MMQueryDriver::get_raw_pose_updates() const {
    if (character == nullptr) {
        return 0;
    }
    return character->get_raw_pose_updates();
}

int64_t MMQueryDriver::get_query_pose_updates() const {
    if (character == nullptr) {
        return 0;
    }
    return character->get_query_pose_updates();
}
