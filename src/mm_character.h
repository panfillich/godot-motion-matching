#ifndef MM_CHARACTER_H
#define MM_CHARACTER_H

#include "common.h"
#include "dead_blending_policy.h"
#include "inertialization_policy.h"
#include "mm_bone_state.h"
#include "mm_trajectory_point.h"

#include <godot_cpp/classes/animation_tree.hpp>
#include <godot_cpp/classes/character_body3d.hpp>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/variant.hpp>

#include <array>
#include <vector>

using namespace godot;

class MMAnimationNode;

// The capsule the controller moves, plus the two things the matcher still
// needs from it (change `capsule-only-addon-rewrite`, design D1):
//
//   * the raw mixer-output pose capture (KI-043) the query pose feature reads,
//   * the read-only root-motion delta foot lock and the visual offset consume,
//   * the skeleton anchor that makes the visual model follow the capsule.
//
// It owns no movement: there is no spring velocity, rotation, gravity or
// `move_and_slide` path, no root-motion application to the skeleton and no
// movement-mode flag. The capsule's displacement comes only from the
// controller's own `move_and_slide()`.
class MMCharacter : public CharacterBody3D {
    GDCLASS(MMCharacter, CharacterBody3D)

public:
    MMCharacter();
    virtual ~MMCharacter();

    AnimationMixer* get_animation_mixer() const;

    Vector3 get_last_root_motion_position() const { return _last_root_motion_position; }
    Quaternion get_last_root_motion_rotation() const { return _last_root_motion_rotation; }

    // Raw mixer-output pose snapshot (KI-043): post-blend, pre-offset, pre-IK,
    // pre-aim. The intent query's pose feature reads this snapshot instead of
    // the live Skeleton3D that the presentation modifiers write.
    PackedFloat32Array get_raw_pose_sample() const;
    // Raw sample captured at a specific capture counter (exact comparison for
    // the query sample point; KI-043 diagnostic).
    PackedFloat32Array get_raw_pose_sample_at(int64_t p_updates) const;
    PackedFloat32Array get_query_pose_sample() const;
    int64_t get_raw_pose_updates() const { return _raw_pose_updates; }
    int64_t get_query_pose_updates() const { return _query_pose_updates; }

    // Additive read-only filter-point diagnostics (dead-blending-transition-
    // policy, design D2/D3): which transition filter ran last, each filter's
    // active flag and the sanitized effective durations. Existing node debug
    // keys are untouched.
    Dictionary get_debug_transition_filter_state() const;

    // Samples bone world poses from a skeleton into `p_state` (no velocities:
    // the caller resets them). Shared by the character's own pose tracking and
    // the query driver's proxy mode, so a proxy reads the same bone values.
    static void sample_skeleton_state(Skeleton3D* p_skeleton, SkeletonState& p_state);

    // Hands the query driver the exact pose sample the next query consumes and
    // binds its capture counter (KI-043). The sample point lives here because
    // the raw capture does; the driver does not own a skeleton.
    SkeletonState& prepare_query_pose() {
        _query_pose_state = _query_skeleton_state();
        _query_pose_updates = _raw_pose_updates;
        return _query_pose_state;
    }

    // Query shape. Kept because the bake-time trajectory feature reads them
    // (`MMTrajectoryFeature::setup_skeleton`); they are shape, not a mode.
    GETSET(float, trajectory_delta_time, 0.5f);
    GETSET(float, history_delta_time, 0.5f);
    GETSET(uint32_t, trajectory_point_count, 10);
    GETSET(uint32_t, history_point_count, 3);

    // Motion Matching references.
    GETSET(Skeleton3D*, skeleton);
    GETSET(AnimationTree*, animation_tree);

    // Presentation: the visual model follows the capsule, and the query pose
    // feature reads the raw mixer snapshot (KI-043; false is the legacy
    // rollback path only).
    GETSET(bool, skeleton_follow_body, false);
    GETSET(bool, use_raw_pose_snapshot, true);
    // Stage-order change A/B switch (design D4): false = exact pre-change pose
    // path (step-1 behavior-neutral gate), true = filter at the stage point.
    GETSET(bool, inertialization_enabled, true);
    // Parameterized inertialization window (dead-blending-transition-policy,
    // design D2): replaces the fixed 0.2 s default; gap-adaptive timing is
    // opt-in and varies duration only.
    GETSET(float, inertialization_blend_time, 0.2f);
    GETSET(bool, inertialization_gap_adaptive_enabled, false);
    GETSET(float, inertialization_gap_base, 9.9f);
    GETSET(float, inertialization_gap_max, 10.2f);
    GETSET(float, inertialization_blend_time_max, 0.2f);
    // Opt-in pose-level dead blending at the same single filter point. Enabled,
    // it replaces inertialization; all defaults preserve the published path.
    GETSET(bool, dead_blending_enabled, false);
    GETSET(float, dead_blending_blend_time, 0.2f);
    GETSET(float, dead_blending_velocity_decay_halflife, 0.1f);
    GETSET(float, dead_blending_max_speed, 10.0f);

protected:
    static void _bind_methods();

public:
    void _notification(int p_what);

private:
    void _capture_root_motion();
    void _anchor_skeleton_to_body();

    // Skeleton State
    void _fill_current_skeleton_state(SkeletonState& p_state) const;
    void _reset_skeleton_state();
    void _update_skeleton_state(double delta_t);
    // Captures the mixer-output pose (called first on `mixer_applied`, before
    // the GDScript presentation modifiers write the live skeleton).
    void _capture_raw_pose();
    // Single bone-pipeline subscriber and stage dispatcher (design D1):
    // raw snapshot first (KI-043), pose-layer stage, filter, constraint stage.
    void _on_mixer_applied();
    void _apply_inertialization_pose();
    void _apply_dead_blending_pose();
    // Shared transition-filter frame (target capture, dt fallback, node
    // resolution, masked write-back, effective debug values) used by both
    // filter entry points; the filter math itself stays in the policy units.
    void _apply_transition_filter(bool p_dead_blending);
    void _mark_transition_filter_not_run();
    void _ensure_filter_layout(int32_t p_bone_count);
    MMAnimationNode* _resolve_motion_matching_node();
    void _refresh_animated_mask(const StringName& p_clip_name, int32_t p_bone_count);
    mm_inertialization::PoseSample _read_local_pose(int32_t p_bone) const;
    void _write_local_pose(int32_t p_bone, const mm_inertialization::PoseSample& p_pose);
    PackedFloat32Array _pose_sample(const SkeletonState& p_state) const;
    const SkeletonState& _query_skeleton_state() const;

private:
    // Read-only root-motion delta (foot lock / visual offset reference).
    Vector3 _last_root_motion_position;
    Quaternion _last_root_motion_rotation;

    // Skeleton State
    SkeletonState _skeleton_state;
    // Raw mixer-output snapshot the query pose feature reads (KI-043).
    SkeletonState _raw_skeleton_state;
    // Recent raw captures, indexed by capture counter (fixed ring, no per-tick
    // allocation): lets a test compare the query sample exactly.
    static constexpr int RAW_HISTORY_SIZE{8};
    std::array<SkeletonState, RAW_HISTORY_SIZE> _raw_history;
    int64_t _raw_history_head{-1};
    // Exact pose sample the last query consumed (diagnostic: proves the sample
    // point is the raw snapshot, never the live post-modifier skeleton).
    SkeletonState _query_pose_state;
    int64_t _raw_pose_updates{0};
    int64_t _query_pose_updates{0};
    int32_t _root_bone_idx{-1};
    // Raw-snapshot local-pose FK staging scratch (fix-raw-pose-root-offset-leak
    // review round 1: the doctested policy unit is the single implementation):
    // local pos/rot and parent indices staged from the live skeleton, plus the
    // composed global outputs, committed to `_raw_skeleton_state` only on a
    // successful build (a refused build is a true no-op). Resized once per
    // skeleton, no per-tick allocation.
    std::vector<double> _raw_local_pos;
    std::vector<double> _raw_local_rot;
    std::vector<int32_t> _raw_parent_indices;
    std::vector<double> _raw_global_pos;
    std::vector<double> _raw_global_rot;

    // Inertialization filter-point state (pose-pipeline-stage-order): record ==
    // apply at the point between the layer and constraint stages. Fixed-size
    // buffers resized once per skeleton, no per-tick allocation.
    MMAnimationNode* _motion_matching_node{nullptr};
    mm_inertialization::FilterPointState _filter_state;
    mm_dead_blending::DeadBlendState _dead_state;
    int _last_filter_applied{0}; // 0 none, 1 inertialization, 2 dead blending.
    // -1.0 is the additive "this filter did not run in the current tick"
    // sentinel; any value >= 0.0 is a real effective value.
    double _last_effective_inertialization_blend_time{-1.0};
    double _last_effective_dead_blending_blend_time{-1.0};
    double _last_effective_dead_blending_velocity_decay_halflife{-1.0};
    double _last_effective_dead_blending_max_speed{-1.0};
    std::vector<mm_inertialization::PoseSample> _filter_target;
    std::vector<mm_inertialization::PoseSample> _filter_output;
    std::vector<bool> _filter_mask;
    std::vector<bool> _filter_written;
    std::vector<bool> _position_bone_mask;
    std::vector<bool> _rotation_bone_mask;
    std::vector<bool> _scale_bone_mask;
    StringName _animated_mask_clip;
    bool _animated_mask_valid{false};
};

#endif // MM_CHARACTER_H
