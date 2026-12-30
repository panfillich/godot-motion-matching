#include "mm_character.h"

#include "math/spring.hpp"
#include "mm_animation_library.h"
#include "mm_animation_node.h"
#include "raw_pose_normalization.h"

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
#include <godot_cpp/core/error_macros.hpp>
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

// Property defaults are float (GETSET(float, ...)): widen them so the invalid
// fallback is byte-identical to the valid explicit default value.
double float_default(double value) {
    return static_cast<double>(static_cast<float>(value));
}

double sanitized_positive(double value, double fallback) {
    return (std::isfinite(value) && value > 0.0) ? value : fallback;
}

double sanitized_non_negative(double value, double fallback) {
    return (std::isfinite(value) && value >= 0.0) ? value : fallback;
}

// Builds the raw snapshot's global poses from the mixer-authored LOCAL poses
// (change fix-raw-pose-root-offset-leak, design D1 as reworked after the C2
// block and the oracle investigation; review round 1: the doctested policy unit
// is the single implementation). The mixer writes every clip's local pos/rot
// tracks for all 93 bones; the root's tracks are consumed as root motion (so
// the root BONE is never written by the mixer) and no clip carries SCALE_3D
// tracks (so leg-bone LOCAL SCALE persists from the foot lock's event-correction
// basis residue, KI_0068). The snapshot is recomputed as a global FK
// parents-first from the local pos/rot only: the root local pose is replaced by
// `get_bone_rest(root)` and the rest/unit scale is used (no local scale
// operand). The live skeleton is never mutated (`set_bone_pose_*` /
// `force_update_all_bone_transforms` are never called here), no
// `get_bone_global_pose` is read, there is no per-tick allocation (the staging
// buffers resize once per skeleton), and nothing depends on the filter path
// (the `inert_off` arm skips it). Root index is the existing `_root_bone_idx`
// (resolved from the tree's root-motion track), falling back to the first
// parentless bone when unresolved.
//
// This wrapper only stages the locals/parents and commits the unit's outputs on
// success: `mm_raw_pose::build_snapshot_globals` owns the validation order, the
// per-bone snapshot-precision staging and the parents-first composition. A
// refused build leaves `p_state` untouched and returns false: transient
// non-finite ticks stay silent (KI-036), a structural root/parent-layout
// refusal logs once.
bool build_raw_snapshot_from_locals(
    Skeleton3D* p_skeleton,
    int32_t p_root_bone_idx,
    SkeletonState& p_state,
    std::vector<double>& p_local_pos,
    std::vector<double>& p_local_rot,
    std::vector<int32_t>& p_parent_indices,
    std::vector<double>& p_global_pos,
    std::vector<double>& p_global_rot) {
    if (p_skeleton == nullptr) {
        return false;
    }
    const int32_t bone_count = static_cast<int32_t>(p_state.bone_states.size());
    if (bone_count <= 0) {
        return false;
    }
    int32_t root = p_root_bone_idx;
    if (root < 0 || root >= bone_count) {
        root = -1;
        for (int32_t bone = 0; bone < bone_count; ++bone) {
            if (p_skeleton->get_bone_parent(bone) < 0) {
                root = bone;
                break;
            }
        }
    }
    if (root < 0) {
        ERR_PRINT_ONCE(
            "MMCharacter: raw pose snapshot refused: no root bone (root motion track unresolved and no parentless bone found)");
        return false;
    }
    const Transform3D rest = p_skeleton->get_bone_rest(root);
    const Vector3 rest_pos = rest.origin;
    const Quaternion rest_rot = rest.basis.get_rotation_quaternion();
    const size_t bone_total = static_cast<size_t>(bone_count);
    const size_t pos_count = bone_total * 3;
    const size_t rot_count = bone_total * 4;
    if (p_local_pos.size() != pos_count || p_local_rot.size() != rot_count ||
        p_parent_indices.size() != bone_total || p_global_pos.size() != pos_count ||
        p_global_rot.size() != rot_count) {
        p_local_pos.assign(pos_count, 0.0);
        p_local_rot.assign(rot_count, 0.0);
        p_parent_indices.assign(bone_total, -1);
        p_global_pos.assign(pos_count, 0.0);
        p_global_rot.assign(rot_count, 0.0);
    }
    for (int32_t bone = 0; bone < bone_count; ++bone) {
        const Vector3 local_pos = p_skeleton->get_bone_pose_position(bone);
        const Quaternion local_rot = p_skeleton->get_bone_pose_rotation(bone);
        const size_t pos_slot = static_cast<size_t>(bone) * 3;
        const size_t rot_slot = static_cast<size_t>(bone) * 4;
        p_local_pos[pos_slot] = local_pos.x;
        p_local_pos[pos_slot + 1] = local_pos.y;
        p_local_pos[pos_slot + 2] = local_pos.z;
        p_local_rot[rot_slot] = local_rot.x;
        p_local_rot[rot_slot + 1] = local_rot.y;
        p_local_rot[rot_slot + 2] = local_rot.z;
        p_local_rot[rot_slot + 3] = local_rot.w;
        p_parent_indices[static_cast<size_t>(bone)] = p_skeleton->get_bone_parent(bone);
    }
    const double rest_root_pos[3] = { rest_pos.x, rest_pos.y, rest_pos.z };
    const double rest_root_rot[4] = { rest_rot.x, rest_rot.y, rest_rot.z, rest_rot.w };
    const mm_raw_pose::SnapshotStatus status = mm_raw_pose::build_snapshot_globals(
        p_local_pos.data(), p_local_rot.data(), p_parent_indices.data(), bone_count, root,
        rest_root_pos, rest_root_rot, p_global_pos.data(), p_global_rot.data());
    if (status != mm_raw_pose::SnapshotStatus::ok) {
        if (status == mm_raw_pose::SnapshotStatus::structural ||
            status == mm_raw_pose::SnapshotStatus::invalid_argument) {
            ERR_PRINT_ONCE(
                "MMCharacter: raw pose snapshot refused: bone layout is not parents-first (root must be parentless and every parent index smaller than its child)");
        }
        return false;
    }
    for (int32_t bone = 0; bone < bone_count; ++bone) {
        const size_t pos_slot = static_cast<size_t>(bone) * 3;
        const size_t rot_slot = static_cast<size_t>(bone) * 4;
        BoneState& bone_state = p_state.bone_states[static_cast<size_t>(bone)];
        bone_state.pos = Vector3(
            static_cast<real_t>(p_global_pos[pos_slot]), static_cast<real_t>(p_global_pos[pos_slot + 1]),
            static_cast<real_t>(p_global_pos[pos_slot + 2]));
        bone_state.rot = Quaternion(
            static_cast<real_t>(p_global_rot[rot_slot]), static_cast<real_t>(p_global_rot[rot_slot + 1]),
            static_cast<real_t>(p_global_rot[rot_slot + 2]), static_cast<real_t>(p_global_rot[rot_slot + 3]));
        bone_state.scl = Vector3(1.0, 1.0, 1.0);
        bone_state.vel = Vector3();
        bone_state.ang_vel = Vector3();
        bone_state.scl_vel = Vector3();
    }
    return true;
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
        build_raw_snapshot_from_locals(
            skeleton, _root_bone_idx, _raw_skeleton_state, _raw_local_pos, _raw_local_rot,
            _raw_parent_indices, _raw_global_pos, _raw_global_rot);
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
    // Build the snapshot from the mixer-authored LOCAL poses (root at rest,
    // rest scale) ONCE, before the ring copy: the ring copy carries the
    // recomputed state (the live skeleton is untouched). A refused build keeps
    // the previous snapshot AND does not advance the capture counter or the ring
    // copy, so a stale snapshot is never advertised as a fresh capture.
    if (!build_raw_snapshot_from_locals(
            skeleton, _root_bone_idx, _raw_skeleton_state, _raw_local_pos, _raw_local_rot,
            _raw_parent_indices, _raw_global_pos, _raw_global_rot)) {
        return;
    }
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
    // Finiteness guard (KI-029/KI-036): a poisoned offset must never reach a
    // bone write; leave the target pose animating instead.
    for (int index = 0; index < 3; ++index) {
        if (!std::isfinite(p_pose.pos[index]) || !std::isfinite(p_pose.scale[index])) {
            return;
        }
    }
    for (int index = 0; index < 4; ++index) {
        if (!std::isfinite(p_pose.rot[index])) {
            return;
        }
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
    Ref<Animation> animation;
    const TypedArray<StringName> library_names = animation_tree->get_animation_library_list();
    for (int32_t index = 0; index < library_names.size(); ++index) {
        const Ref<AnimationLibrary> library = animation_tree->get_animation_library(library_names[index]);
        if (library.is_null()) {
            continue;
        }
        animation = library->get_animation(StringName(clip_key));
        if (animation.is_valid()) {
            break;
        }
    }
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

void MMCharacter::_ensure_filter_layout(int32_t p_bone_count) {
    const size_t count = static_cast<size_t>(p_bone_count);
    if (_filter_target.size() == count && _filter_output.size() == count &&
        _filter_mask.size() == count && _filter_written.size() == count &&
        _position_bone_mask.size() == count) {
        return;
    }
    _filter_target.assign(count, mm_inertialization::PoseSample());
    _filter_output.assign(count, mm_inertialization::PoseSample());
    _filter_written.assign(count, false);
    _filter_mask.assign(count, false);
    for (int32_t bone = 0; bone < p_bone_count; ++bone) {
        // The skeleton root (no parent) carries root motion and the foot-lock
        // body drop: it is never offset by inertialization.
        _filter_mask[static_cast<size_t>(bone)] = skeleton != nullptr && skeleton->get_bone_parent(bone) >= 0;
    }
    _position_bone_mask.assign(count, false);
    _rotation_bone_mask.assign(count, false);
    _scale_bone_mask.assign(count, false);
    _animated_mask_valid = false;
    mm_inertialization::filter_point_reset(_filter_state);
    _filter_state.cache.assign(count, mm_inertialization::PoseSample());
    _filter_state.previous.assign(count, mm_inertialization::PoseSample());
    _filter_state.offsets.assign(count, mm_inertialization::PoseOffset());
    mm_dead_blending::dead_blend_reset(_dead_state);
    _dead_state.dead_pose.assign(count, mm_inertialization::PoseSample());
    _dead_state.last_output.assign(count, mm_inertialization::PoseSample());
    _dead_state.prev_output.assign(count, mm_inertialization::PoseSample());
    _dead_state.velocity.assign(count, mm_dead_blending::VelocitySample());
}

void MMCharacter::_apply_inertialization_pose() {
    _apply_transition_filter(false);
}

// Opt-in pose-level dead blending at the same single filter point. The shared
// transition-filter frame reads the target pose from the post-layer skeleton,
// the node's serial/seam flag drive the transition, masked bones only are
// written back, and the capsule/root are never touched.
void MMCharacter::_apply_dead_blending_pose() {
    _apply_transition_filter(true);
}

// Shared transition-filter frame for both filter entry points: layout, target
// capture, dt fallback (1/60), node resolution/mask refresh, policy step and
// masked write-back. Filter math and write conditions stay in the policy
// units and are unchanged. The four effective debug fields carry -1.0 when
// their filter did not run in this tick (the other filter, or none, ran).
void MMCharacter::_apply_transition_filter(bool p_dead_blending) {
    if (skeleton == nullptr) {
        return;
    }
    const int32_t bone_count = skeleton->get_bone_count();
    if (bone_count <= 0) {
        return;
    }
    if (static_cast<int32_t>(_filter_target.size()) != bone_count) {
        _ensure_filter_layout(bone_count);
    }
    double delta_time = static_cast<double>(get_physics_process_delta_time());
    if (!(delta_time > 0.0) || !std::isfinite(delta_time)) {
        delta_time = 1.0 / 60.0;
    }
    for (int32_t bone = 0; bone < bone_count; ++bone) {
        _filter_target[static_cast<size_t>(bone)] = _read_local_pose(bone);
    }
    int64_t serial = p_dead_blending ? _dead_state.last_serial : _filter_state.last_serial;
    bool triggered = false;
    MMAnimationNode* node = _resolve_motion_matching_node();
    if (node != nullptr) {
        serial = node->get_inertialization_serial();
        triggered = node->is_last_transition_inertialized();
        _refresh_animated_mask(node->get_current_animation_name(), bone_count);
    }
    bool wrote = false;
    if (p_dead_blending) {
        const double blend_time = sanitized_positive(
            static_cast<double>(dead_blending_blend_time),
            float_default(mm_dead_blending::DEFAULT_BLEND_TIME));
        const double halflife = sanitized_positive(
            static_cast<double>(dead_blending_velocity_decay_halflife),
            float_default(mm_dead_blending::DEFAULT_VELOCITY_DECAY_HALFLIFE));
        const double max_speed = sanitized_positive(
            static_cast<double>(dead_blending_max_speed),
            float_default(mm_dead_blending::DEFAULT_MAX_SPEED));
        _last_effective_dead_blending_blend_time = blend_time;
        _last_effective_dead_blending_velocity_decay_halflife = halflife;
        _last_effective_dead_blending_max_speed = max_speed;
        _last_effective_inertialization_blend_time = -1.0;
        wrote = mm_dead_blending::dead_blend_step(
            _dead_state,
            serial,
            triggered,
            delta_time,
            _filter_target,
            _filter_mask,
            blend_time,
            halflife,
            max_speed,
            _filter_output,
            _filter_written);
    } else {
        const double base_blend_time = sanitized_positive(
            static_cast<double>(inertialization_blend_time),
            float_default(mm_inertialization::DEFAULT_BLEND_TIME));
        double blend_time = base_blend_time;
        if (inertialization_gap_adaptive_enabled) {
            const double gap = node != nullptr ? node->get_last_transition_gap() : -1.0;
            const double gap_base = sanitized_non_negative(
                static_cast<double>(inertialization_gap_base), float_default(9.9));
            const double gap_max = sanitized_non_negative(
                static_cast<double>(inertialization_gap_max), float_default(10.2));
            const double time_max = sanitized_positive(
                static_cast<double>(inertialization_blend_time_max),
                float_default(mm_inertialization::DEFAULT_BLEND_TIME));
            blend_time = mm_inertialization::blend_time_for_gap(base_blend_time, gap, gap_base, gap_max, time_max);
        }
        _last_effective_inertialization_blend_time = blend_time;
        _last_effective_dead_blending_blend_time = -1.0;
        _last_effective_dead_blending_velocity_decay_halflife = -1.0;
        _last_effective_dead_blending_max_speed = -1.0;
        wrote = mm_inertialization::filter_point_step(
            _filter_state,
            serial,
            triggered,
            delta_time,
            _filter_target,
            _filter_mask,
            blend_time,
            _filter_output,
            _filter_written);
    }
    if (!wrote) {
        return;
    }
    for (int32_t bone = 0; bone < bone_count; ++bone) {
        const size_t slot = static_cast<size_t>(bone);
        if (slot >= _filter_written.size() || !_filter_written[slot]) {
            continue;
        }
        if (!_filter_mask[slot]) {
            continue;
        }
        _write_local_pose(bone, _filter_output[slot]);
    }
}

Dictionary MMCharacter::get_debug_transition_filter_state() const {
    Dictionary result;
    result["last_filter"] = _last_filter_applied;
    result["inertialization_active"] = _filter_state.active;
    result["dead_blending_active"] = _dead_state.active;
    result["effective_inertialization_blend_time"] = _last_effective_inertialization_blend_time;
    result["effective_dead_blending_blend_time"] = _last_effective_dead_blending_blend_time;
    result["effective_dead_blending_velocity_decay_halflife"] = _last_effective_dead_blending_velocity_decay_halflife;
    result["effective_dead_blending_max_speed"] = _last_effective_dead_blending_max_speed;
    return result;
}

// Every effective debug value is -1.0 until its filter actually runs in this
// tick (the other filter, none, or an early return without a skeleton/bones).
void MMCharacter::_mark_transition_filter_not_run() {
    _last_effective_inertialization_blend_time = -1.0;
    _last_effective_dead_blending_blend_time = -1.0;
    _last_effective_dead_blending_velocity_decay_halflife = -1.0;
    _last_effective_dead_blending_max_speed = -1.0;
}

// Sole `mixer_applied` subscriber (design D1): raw query snapshot first
// (KI-043), then the pose-space layers, the transition filter (opt-in dead
// blending overrides inertialization; one single record+apply point), and the
// world-space constraint solvers. Stage order is explicit here and never
// depends on connection order or process priority.
void MMCharacter::_on_mixer_applied() {
    _capture_raw_pose();
    emit_signal("pose_layer_stage_reached");
    _mark_transition_filter_not_run();
    if (dead_blending_enabled) {
        _last_filter_applied = 2;
        _apply_dead_blending_pose();
    } else if (inertialization_enabled) {
        _last_filter_applied = 1;
        _apply_inertialization_pose();
    } else {
        _last_filter_applied = 0;
    }
    emit_signal("pose_constraint_stage_reached");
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
    ClassDB::bind_method(
        D_METHOD("get_debug_transition_filter_state"), &MMCharacter::get_debug_transition_filter_state);

    ADD_GROUP("Motion Matching", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, skeleton, PROPERTY_HINT_NODE_TYPE, "Skeleton3D");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, animation_tree, PROPERTY_HINT_NODE_TYPE, "AnimationTree");

    ADD_SIGNAL(MethodInfo("pose_layer_stage_reached"));
    ADD_SIGNAL(MethodInfo("pose_constraint_stage_reached"));

    ADD_GROUP("Presentation", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, skeleton_follow_body);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, use_raw_pose_snapshot);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, inertialization_enabled);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, inertialization_blend_time);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, inertialization_gap_adaptive_enabled);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, inertialization_gap_base);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, inertialization_gap_max);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, inertialization_blend_time_max);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, dead_blending_enabled);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, dead_blending_blend_time);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, dead_blending_velocity_decay_halflife);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, dead_blending_max_speed);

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
        // The sole mixer_applied subscriber (design D1): one handler owns the
        // raw snapshot, the two stage emits and the filter point. No bone
        // writer depends on connection order or process priority.
        if (animation_tree) {
            const Callable mixer_callback = callable_mp(this, &MMCharacter::_on_mixer_applied);
            if (!animation_tree->is_connected("mixer_applied", mixer_callback)) {
                animation_tree->connect("mixer_applied", mixer_callback);
            }
        }
    } break;
    case NOTIFICATION_EXIT_TREE: {
        if (animation_tree && animation_tree->is_inside_tree()) {
            const Callable mixer_callback = callable_mp(this, &MMCharacter::_on_mixer_applied);
            if (animation_tree->is_connected("mixer_applied", mixer_callback)) {
                animation_tree->disconnect("mixer_applied", mixer_callback);
            }
        }
        _motion_matching_node = nullptr;
        mm_inertialization::filter_point_reset(_filter_state);
        mm_dead_blending::dead_blend_reset(_dead_state);
        _last_filter_applied = 0;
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
        }

        if (skeleton && animation_tree) {
            StringName root_node_path = animation_tree->get_root_motion_track().get_concatenated_subnames();
            _root_bone_idx = skeleton->find_bone(root_node_path);

            skeleton->set_as_top_level(true);
            skeleton->reset_bone_poses();

            _skeleton_state = SkeletonState(skeleton);
            // Also builds the initial raw snapshot (`_raw_skeleton_state` is
            // empty here): one build, not a second reassign/rebuild.
            _reset_skeleton_state();
        }

    } break;
    }
}
