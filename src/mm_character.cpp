#include "mm_character.h"

#include "math/spring.hpp"
#include "mm_animation_library.h"
#include "mm_animation_node.h"

#include <godot_cpp/classes/animation.hpp>
#include <godot_cpp/classes/animation_library.hpp>
#include <godot_cpp/classes/animation_node_blend_tree.hpp>
#include <godot_cpp/classes/animation_root_node.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_test_motion_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_result3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/property_info.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cmath>
#include <cstdint>

namespace {

MMAnimationNode* find_motion_matching_node(AnimationNode* p_root) {
    if (p_root == nullptr) {
        return nullptr;
    }
    MMAnimationNode* direct = Object::cast_to<MMAnimationNode>(p_root);
    if (direct != nullptr) {
        return direct;
    }
    AnimationNodeBlendTree* blend_tree = Object::cast_to<AnimationNodeBlendTree>(p_root);
    if (blend_tree == nullptr) {
        return nullptr;
    }
    const TypedArray<StringName> children = blend_tree->get_node_list();
    for (int32_t index = 0; index < children.size(); ++index) {
        const StringName child_name = children[index];
        AnimationNode* child = blend_tree->get_node(child_name).ptr();
        MMAnimationNode* found = find_motion_matching_node(child);
        if (found != nullptr) {
            return found;
        }
    }
    return nullptr;
}

} // namespace

MMCharacter::MMCharacter()
    : CharacterBody3D() {
}

MMCharacter::~MMCharacter() {
}

// The query pose feature reads the raw mixer-output snapshot (post-blend,
// pre-offset, pre-IK, pre-aim; KI-043) so presentation modifiers cannot feed
// selection. The legacy live sample stays available for rollback.
const SkeletonState& MMCharacter::_query_skeleton_state() const {
    if (use_raw_pose_snapshot && !_raw_skeleton_state.bone_states.empty()) {
        return _raw_skeleton_state;
    }
    return _skeleton_state;
}

void MMCharacter::_capture_root_motion() {
    if (!animation_tree) {
        return;
    }
    _last_root_motion_position = animation_tree->get_root_motion_position();
    _last_root_motion_rotation = animation_tree->get_root_motion_rotation();
}

// Re-anchor the top-level skeleton to the capsule (position + aim yaw, no
// root-motion offset). This is a visual anchor: it never moves the body.
void MMCharacter::_anchor_skeleton_to_body() {
    if (!skeleton) {
        return;
    }
    Transform3D body_transform = get_global_transform();
    body_transform.basis = Basis(Vector3(0, 1, 0), get_rotation().y);
    skeleton->set_global_transform(body_transform);
}

void MMCharacter::sample_skeleton_state(Skeleton3D* p_skeleton, SkeletonState& p_state) {
    if (p_skeleton == nullptr) {
        return;
    }
    for (int b = 0; b < p_skeleton->get_bone_count(); ++b) {
        Transform3D bone_pose = p_skeleton->get_bone_global_pose(b);
        p_state[b].pos = bone_pose.origin;
        p_state[b].vel = Vector3();
        p_state[b].rot = bone_pose.basis.get_rotation_quaternion();
        p_state[b].ang_vel = Vector3();
        p_state[b].scl = bone_pose.basis.get_scale();
        p_state[b].scl_vel = Vector3();
    }
}

void MMCharacter::_fill_current_skeleton_state(SkeletonState& p_state) const {
    sample_skeleton_state(skeleton, p_state);
}

void MMCharacter::_reset_skeleton_state() {
    _fill_current_skeleton_state(_skeleton_state);
    _skeleton_state.reset_velocities();
    if (_raw_skeleton_state.bone_states.empty()) {
        _raw_skeleton_state = SkeletonState(skeleton);
        _fill_current_skeleton_state(_raw_skeleton_state);
        _raw_skeleton_state.reset_velocities();
    }
}

// Runs first on `mixer_applied` (the connection is made in ENTER_TREE, before
// the child presentation modifiers connect in their `_ready`): the skeleton
// holds the raw mixer output here, so this is the post-blend, pre-offset,
// pre-IK, pre-aim sample the query pose feature must use.
void MMCharacter::_capture_raw_pose() {
    if (!skeleton) {
        return;
    }
    const int32_t bone_count = skeleton->get_bone_count();
    if (_raw_skeleton_state.bone_states.size() != (size_t)bone_count) {
        _raw_skeleton_state = SkeletonState(skeleton);
    }
    _fill_current_skeleton_state(_raw_skeleton_state);
    _raw_pose_updates++;
    _raw_history_head = (int32_t)(_raw_pose_updates % RAW_HISTORY_SIZE);
    SkeletonState& slot = _raw_history[(size_t)_raw_history_head];
    if (slot.bone_states.size() != (size_t)bone_count) {
        slot = SkeletonState(skeleton);
    }
    slot = _raw_skeleton_state;
}

MMAnimationNode* MMCharacter::_resolve_motion_matching_node() {
    if (_motion_matching_node != nullptr) {
        return _motion_matching_node;
    }
    if (animation_tree == nullptr) {
        return nullptr;
    }
    const Ref<AnimationRootNode> root = animation_tree->get_tree_root();
    _motion_matching_node = find_motion_matching_node(root.ptr());
    return _motion_matching_node;
}

mm_inertialization::PoseSample MMCharacter::_read_local_pose(int32_t p_bone) const {
    mm_inertialization::PoseSample pose;
    if (skeleton == nullptr) {
        return pose;
    }
    const Vector3 position = skeleton->get_bone_pose_position(p_bone);
    const Quaternion rotation = skeleton->get_bone_pose_rotation(p_bone);
    const Vector3 scale = skeleton->get_bone_pose_scale(p_bone);
    pose.pos[0] = position.x;
    pose.pos[1] = position.y;
    pose.pos[2] = position.z;
    pose.rot[0] = rotation.x;
    pose.rot[1] = rotation.y;
    pose.rot[2] = rotation.z;
    pose.rot[3] = rotation.w;
    pose.scale[0] = scale.x;
    pose.scale[1] = scale.y;
    pose.scale[2] = scale.z;
    return pose;
}

void MMCharacter::_write_local_pose(int32_t p_bone, const mm_inertialization::PoseSample& p_pose) {
    if (skeleton == nullptr) {
        return;
    }
    skeleton->set_bone_pose_position(p_bone, Vector3(p_pose.pos[0], p_pose.pos[1], p_pose.pos[2]));
    skeleton->set_bone_pose_rotation(p_bone, Quaternion(p_pose.rot[0], p_pose.rot[1], p_pose.rot[2], p_pose.rot[3]));
    skeleton->set_bone_pose_scale(p_bone, Vector3(p_pose.scale[0], p_pose.scale[1], p_pose.scale[2]));
}

void MMCharacter::_refresh_animated_mask(const StringName& p_clip_name, int32_t p_bone_count) {
    if (_animated_mask_valid && _animated_mask_clip == p_clip_name &&
        static_cast<int32_t>(_position_bone_mask.size()) == p_bone_count) {
        return;
    }
    _position_bone_mask.assign(static_cast<size_t>(p_bone_count), false);
    _rotation_bone_mask.assign(static_cast<size_t>(p_bone_count), false);
    _scale_bone_mask.assign(static_cast<size_t>(p_bone_count), false);
    _animated_mask_clip = p_clip_name;
    _animated_mask_valid = true;
    if (p_clip_name.is_empty() || animation_tree == nullptr || skeleton == nullptr) {
        return;
    }
    const String full_name = String(p_clip_name);
    const int slash = full_name.find("/");
    const String clip_key = slash >= 0 ? full_name.substr(slash + 1) : full_name;
    const Ref<AnimationLibrary> library = animation_tree->get_animation_library(StringName("MotionMatching"));
    if (library.is_null()) {
        return;
    }
    const Ref<Animation> animation = library->get_animation(StringName(clip_key));
    if (animation.is_null()) {
        return;
    }
    const int32_t track_count = animation->get_track_count();
    for (int32_t track = 0; track < track_count; ++track) {
        const Animation::TrackType type = animation->track_get_type(track);
        if (type != Animation::TYPE_POSITION_3D && type != Animation::TYPE_ROTATION_3D && type != Animation::TYPE_SCALE_3D) {
            continue;
        }
        const NodePath path = animation->track_get_path(track);
        const StringName bone_name = path.get_concatenated_subnames();
        const int32_t bone = skeleton->find_bone(String(bone_name));
        if (bone < 0 || bone >= p_bone_count) {
            continue;
        }
        // The skeleton root carries root motion and the foot-lock body drop;
        // inertialization offsets presentation joints only.
        if (skeleton->get_bone_parent(bone) < 0) {
            continue;
        }
        const size_t slot = static_cast<size_t>(bone);
        if (type == Animation::TYPE_POSITION_3D) {
            _position_bone_mask[slot] = true;
        } else if (type == Animation::TYPE_ROTATION_3D) {
            _rotation_bone_mask[slot] = true;
        } else {
            _scale_bone_mask[slot] = true;
        }
    }
}

void MMCharacter::_record_final_pose() {
    if (skeleton == nullptr) {
        return;
    }
    const int32_t bone_count = skeleton->get_bone_count();
    if (bone_count <= 0) {
        return;
    }
    if (static_cast<int32_t>(_displayed_poses.size()) != bone_count) {
        _displayed_poses.assign(static_cast<size_t>(bone_count), mm_inertialization::PoseSample());
        _displayed_poses_previous.assign(static_cast<size_t>(bone_count), mm_inertialization::PoseSample());
        for (int32_t bone = 0; bone < bone_count; ++bone) {
            const mm_inertialization::PoseSample current = _read_local_pose(bone);
            _displayed_poses[static_cast<size_t>(bone)] = current;
            _displayed_poses_previous[static_cast<size_t>(bone)] = current;
        }
        return;
    }
    for (int32_t bone = 0; bone < bone_count; ++bone) {
        const size_t slot = static_cast<size_t>(bone);
        _displayed_poses_previous[slot] = _displayed_poses[slot];
        _displayed_poses[slot] = _read_local_pose(bone);
    }
}

void MMCharacter::_apply_inertialization_pose() {
    if (skeleton == nullptr) {
        return;
    }
    const int32_t bone_count = skeleton->get_bone_count();
    if (bone_count <= 0) {
        return;
    }
    if (static_cast<int32_t>(_displayed_poses.size()) != bone_count) {
        _displayed_poses.assign(static_cast<size_t>(bone_count), mm_inertialization::PoseSample());
        _displayed_poses_previous.assign(static_cast<size_t>(bone_count), mm_inertialization::PoseSample());
        for (int32_t bone = 0; bone < bone_count; ++bone) {
            const mm_inertialization::PoseSample current = _read_local_pose(bone);
            _displayed_poses[static_cast<size_t>(bone)] = current;
            _displayed_poses_previous[static_cast<size_t>(bone)] = current;
        }
        _inertialization_offsets.assign(static_cast<size_t>(bone_count), mm_inertialization::PoseOffset());
        _position_bone_mask.assign(static_cast<size_t>(bone_count), false);
        _rotation_bone_mask.assign(static_cast<size_t>(bone_count), false);
        _scale_bone_mask.assign(static_cast<size_t>(bone_count), false);
        _animated_mask_valid = false;
        _last_inertialization_serial = 0;
        _inertialization_state_initialized = false;
        _inertialization_active = false;
        _inertialization_elapsed = 0.0;
        _inertialization_end = 0.0;
    }
    double delta_time = static_cast<double>(get_physics_process_delta_time());
    if (!(delta_time > 0.0) || !std::isfinite(delta_time)) {
        delta_time = 1.0 / 60.0;
    }
    MMAnimationNode* node = _resolve_motion_matching_node();
    if (node != nullptr) {
        const int64_t serial = node->get_inertialization_serial();
        const bool inertialized = node->is_last_transition_inertialized();
        if (!_inertialization_state_initialized) {
            _inertialization_state_initialized = true;
            _last_inertialization_serial = serial;
        } else if (serial != _last_inertialization_serial) {
            _last_inertialization_serial = serial;
            if (inertialized) {
                double end = 0.0;
                for (int32_t bone = 0; bone < bone_count; ++bone) {
                    const size_t slot = static_cast<size_t>(bone);
                    const mm_inertialization::PoseSample target = _read_local_pose(bone);
                    const mm_inertialization::PoseOffset offset = mm_inertialization::capture_pose_offset(
                        _displayed_poses[slot],
                        _displayed_poses_previous[slot],
                        target,
                        delta_time,
                        mm_inertialization::DEFAULT_BLEND_TIME);
                    _inertialization_offsets[slot] = offset;
                    if (offset.end > end) {
                        end = offset.end;
                    }
                }
                _inertialization_elapsed = 0.0;
                _inertialization_end = end;
                _inertialization_active = end > 0.0;
            } else {
                // Below the population threshold the node keeps the existing
                // cross-fade mechanism; an older inertialization offset must not
                // ride on top of that full-weight cross-fade pose.
                _inertialization_active = false;
            }
        } else if (_inertialization_active) {
            _inertialization_elapsed += delta_time;
            if (_inertialization_elapsed >= _inertialization_end) {
                _inertialization_active = false;
            }
        }
        _refresh_animated_mask(node->get_current_animation_name(), bone_count);
    }
    if (!_inertialization_active) {
        return;
    }
    for (int32_t bone = 0; bone < bone_count; ++bone) {
        const size_t slot = static_cast<size_t>(bone);
        if (slot >= _position_bone_mask.size()) {
            continue;
        }
        const mm_inertialization::PoseSample target = _read_local_pose(bone);
        const mm_inertialization::PoseSample with_offset =
            mm_inertialization::apply_pose_offset(_inertialization_offsets[slot], _inertialization_elapsed, target);
        mm_inertialization::PoseSample output = target;
        bool wrote = false;
        if (_position_bone_mask[slot]) {
            for (int index = 0; index < 3; ++index) {
                output.pos[index] = with_offset.pos[index];
            }
            wrote = true;
        }
        if (_rotation_bone_mask[slot]) {
            for (int index = 0; index < 4; ++index) {
                output.rot[index] = with_offset.rot[index];
            }
            wrote = true;
        }
        if (_scale_bone_mask[slot]) {
            for (int index = 0; index < 3; ++index) {
                output.scale[index] = with_offset.scale[index];
            }
            wrote = true;
        }
        if (wrote) {
            _write_local_pose(bone, output);
        }
    }
}

PackedFloat32Array MMCharacter::get_raw_pose_sample() const {
    return _pose_sample(_raw_skeleton_state);
}

PackedFloat32Array MMCharacter::get_raw_pose_sample_at(int64_t p_updates) const {
    if (p_updates <= 0 || p_updates > _raw_pose_updates) {
        return PackedFloat32Array();
    }
    if (_raw_pose_updates - p_updates >= RAW_HISTORY_SIZE) {
        return PackedFloat32Array();
    }
    const int64_t slot_index = p_updates % RAW_HISTORY_SIZE;
    return _pose_sample(_raw_history[(size_t)slot_index]);
}

PackedFloat32Array MMCharacter::get_query_pose_sample() const {
    return _pose_sample(_query_pose_state);
}

// Flattens a skeleton state to pos(3) + rotation quaternion(4) per bone. The
// diagnostic surface the perturbation-invariance suite hashes: a raw and a
// query sample that must match prove the query never read a modified pose.
PackedFloat32Array MMCharacter::_pose_sample(const SkeletonState& p_state) const {
    PackedFloat32Array sample;
    if (p_state.bone_states.empty()) {
        return sample;
    }
    sample.resize((int64_t)p_state.bone_states.size() * 7);
    int64_t index = 0;
    for (const BoneState& state : p_state.bone_states) {
        sample[index++] = state.pos.x;
        sample[index++] = state.pos.y;
        sample[index++] = state.pos.z;
        sample[index++] = state.rot.x;
        sample[index++] = state.rot.y;
        sample[index++] = state.rot.z;
        sample[index++] = state.rot.w;
    }
    return sample;
}

void MMCharacter::_update_skeleton_state(double delta_t) {
    SkeletonState current_state(skeleton);
    _fill_current_skeleton_state(current_state);

    for (int b = 0; b < skeleton->get_bone_count(); ++b) {
        BoneState& state = _skeleton_state[b];
        const BoneState& current = current_state[b];

        state.vel = (current.pos - state.pos) / delta_t;
        state.ang_vel = Spring::quat_differentiate_angular_velocity(current.rot, state.rot, delta_t);
        state.scl_vel = (current.scl - state.scl) / delta_t;

        state.pos = current.pos;
        state.rot = current.rot;
        state.scl = current.scl;
    }
}

AnimationMixer* MMCharacter::get_animation_mixer() const {
    return animation_tree;
}

void MMCharacter::_bind_methods() {
    ClassDB::bind_method(D_METHOD("get_raw_pose_sample"), &MMCharacter::get_raw_pose_sample);
    ClassDB::bind_method(D_METHOD("get_raw_pose_sample_at", "updates"), &MMCharacter::get_raw_pose_sample_at);
    ClassDB::bind_method(D_METHOD("get_query_pose_sample"), &MMCharacter::get_query_pose_sample);
    ClassDB::bind_method(D_METHOD("get_query_pose_updates"), &MMCharacter::get_query_pose_updates);
    ClassDB::bind_method(D_METHOD("get_raw_pose_updates"), &MMCharacter::get_raw_pose_updates);
    ClassDB::bind_method(D_METHOD("get_last_root_motion_position"), &MMCharacter::get_last_root_motion_position);
    ClassDB::bind_method(D_METHOD("get_last_root_motion_rotation"), &MMCharacter::get_last_root_motion_rotation);

    ADD_GROUP("Motion Matching", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, skeleton, PROPERTY_HINT_NODE_TYPE, "Skeleton3D");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, animation_tree, PROPERTY_HINT_NODE_TYPE, "AnimationTree");

    ADD_GROUP("Presentation", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, skeleton_follow_body);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, use_raw_pose_snapshot);

    // Kept because the bake-time trajectory feature reads them
    // (MMTrajectoryFeature::setup_skeleton); they shape the query, they do not
    // select a movement mode.
    ADD_GROUP("Query Shape", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, trajectory_point_count);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, trajectory_delta_time);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, history_point_count);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, history_delta_time);
}

void MMCharacter::_notification(int p_what) {
    switch (p_what) {
    case NOTIFICATION_PHYSICS_PROCESS: {
        if (Engine::get_singleton()->is_editor_hint()) {
            return;
        }
        const double delta = get_physics_process_delta_time();

        if (!skeleton) {
            return;
        }

        // Order is load-bearing: track the skeleton, sample the root-motion
        // delta, then let the model follow the capsule. The query driver owns
        // submission and never moves the body (capsule authority).
        _update_skeleton_state(delta);
        _capture_root_motion();

        if (skeleton_follow_body) {
            _anchor_skeleton_to_body();
        }
    } break;
    case NOTIFICATION_ENTER_TREE: {
        // Connect before the child presentation modifiers connect in their
        // `_ready`: signal connections run in insertion order, so this handler
        // samples the raw mixer output before any bone-writing presentation
        // layer (KI-043, `movement-model-c` task 2.3).
        if (animation_tree) {
            const Callable raw_pose_callback = callable_mp(this, &MMCharacter::_capture_raw_pose);
            if (!animation_tree->is_connected("mixer_applied", raw_pose_callback)) {
                animation_tree->connect("mixer_applied", raw_pose_callback);
            }
        }
    } break;
    case NOTIFICATION_EXIT_TREE: {
        if (animation_tree && animation_tree->is_inside_tree()) {
            const Callable raw_pose_callback = callable_mp(this, &MMCharacter::_capture_raw_pose);
            if (animation_tree->is_connected("mixer_applied", raw_pose_callback)) {
                animation_tree->disconnect("mixer_applied", raw_pose_callback);
            }
            const Callable inertialization_callback = callable_mp(this, &MMCharacter::_apply_inertialization_pose);
            if (animation_tree->is_connected("mixer_applied", inertialization_callback)) {
                animation_tree->disconnect("mixer_applied", inertialization_callback);
            }
            const Callable final_pose_callback = callable_mp(this, &MMCharacter::_record_final_pose);
            if (animation_tree->is_connected("mixer_applied", final_pose_callback)) {
                animation_tree->disconnect("mixer_applied", final_pose_callback);
            }
        }
        _motion_matching_node = nullptr;
        _inertialization_state_initialized = false;
        _inertialization_active = false;
        _animated_mask_valid = false;
    } break;
    case NOTIFICATION_READY: {
        set_physics_process(true);

        if (Engine::get_singleton()->is_editor_hint()) {
            return;
        }

        if (animation_tree) {
            // The mixer must apply on the physics tick so the raw capture (and
            // the query) see a physics-order pose (KI-043).
            animation_tree->set_callback_mode_process(AnimationMixer::ANIMATION_CALLBACK_MODE_PROCESS_PHYSICS);
            // Inertialization is a post-process on the presented pose:
            // connected in READY after the child presentation modifiers
            // connected in their own READY, so it runs last on mixer_applied
            // while the raw query snapshot handler above still runs first. The
            // recorder runs after it and caches the final output.
            const Callable inertialization_callback = callable_mp(this, &MMCharacter::_apply_inertialization_pose);
            if (!animation_tree->is_connected("mixer_applied", inertialization_callback)) {
                animation_tree->connect("mixer_applied", inertialization_callback);
            }
            const Callable final_pose_callback = callable_mp(this, &MMCharacter::_record_final_pose);
            if (!animation_tree->is_connected("mixer_applied", final_pose_callback)) {
                animation_tree->connect("mixer_applied", final_pose_callback);
            }
        }

        if (skeleton && animation_tree) {
            StringName root_node_path = animation_tree->get_root_motion_track().get_concatenated_subnames();
            _root_bone_idx = skeleton->find_bone(root_node_path);

            skeleton->set_as_top_level(true);
            skeleton->reset_bone_poses();

            _skeleton_state = SkeletonState(skeleton);
            _reset_skeleton_state();
            _raw_skeleton_state = SkeletonState(skeleton);
            _fill_current_skeleton_state(_raw_skeleton_state);
            _raw_skeleton_state.reset_velocities();
        }

    } break;
    }
}
