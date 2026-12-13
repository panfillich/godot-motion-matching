#ifndef MM_CHARACTER_H
#define MM_CHARACTER_H

#include "circular_buffer.h"
#include "common.h"
#include "mm_character.h"
#include "mm_query.h"
#include "mm_trajectory_point.h"
#include "synchronizers/mm_synchronizer.h"

#include <godot_cpp/classes/animation_tree.hpp>
#include <godot_cpp/classes/character_body3d.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/variant.hpp>

#include <array>

using namespace godot;

class MMCharacter : public CharacterBody3D {
    GDCLASS(MMCharacter, CharacterBody3D)

public:
    MMCharacter();
    virtual ~MMCharacter();

public:
    const std::vector<MMTrajectoryPoint>& get_trajectory() const {
        return _trajectory;
    }

    const std::vector<MMTrajectoryPoint>& get_trajectory_history() const {
        return _trajectory_history;
    }

    TypedArray<Dictionary> get_skeleton_state() const {
        TypedArray<Dictionary> result;
        for (const BoneState& state : _skeleton_state.bone_states) {
            Dictionary character_data;
            character_data.get_or_add("position", state.pos);
            character_data.get_or_add("velocity", state.vel);
            result.push_back(character_data);
        }
        return result;
    }

    TypedArray<Dictionary> get_trajectory_typed_array() const {
        return trajectory_to_dict(_trajectory);
    }

    TypedArray<Dictionary> get_trajectory_history_typed_array() const {
        return trajectory_to_dict(_trajectory_history);
    }

    TypedArray<Dictionary> trajectory_to_dict(const std::vector<MMTrajectoryPoint>& p_trajectory) const {
        TypedArray<Dictionary> result;
        for (const MMTrajectoryPoint& point : p_trajectory) {
            Dictionary trajectory_data;
            trajectory_data.get_or_add("position", point.position);
            trajectory_data.get_or_add("velocity", point.velocity);
            trajectory_data.get_or_add("facing", point.facing_angle);
            trajectory_data.get_or_add("on_floor", point.collision_state.on_floor);
            result.push_back(trajectory_data);
        }
        return result;
    }

    AnimationMixer* get_animation_mixer() const;

    // Capsule-authoritative movement (intent-query patch).
    enum MovementSource {
        MOVEMENT_SOURCE_BUILTIN = 0,
        MOVEMENT_SOURCE_EXTERNAL = 1,
    };
    enum QuerySource {
        QUERY_SOURCE_ACTUAL = 0,
        QUERY_SOURCE_INTENT = 1,
    };

    // Desired trajectory supplied by an external provider (intent query).
    void set_desired_trajectory(const TypedArray<Dictionary>& p_trajectory);
    TypedArray<Dictionary> get_desired_trajectory() const;
    void set_desired_trajectory_history(const TypedArray<Dictionary>& p_trajectory);
    TypedArray<Dictionary> get_desired_trajectory_history() const;

    Dictionary get_last_query_snapshot() const { return _last_query_snapshot; }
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

    // Trajectory
    GETSET(float, trajectory_delta_time, 0.5f);
    GETSET(float, history_delta_time, 0.5f);
    GETSET(uint32_t, trajectory_point_count, 10);
    GETSET(uint32_t, history_point_count, 3);
    GETSET(bool, check_environment, true);

    // Movement
    GETSET(float, halflife, 0.5f);
    GETSET(bool, is_strafing, false);
    GETSET(float, strafe_facing, 0.f);
    GETSET(Vector3, target_velocity);

    // Motion Matching
    GETSET(Skeleton3D*, skeleton);
    GETSET(AnimationTree*, animation_tree);
    GETSET(Ref<MMSynchronizer>, synchronizer);

    // Capsule-authoritative intent query (intent-query patch).
    GETSET(int, movement_source, MOVEMENT_SOURCE_BUILTIN);
    GETSET(int, query_source, QUERY_SOURCE_ACTUAL);
    GETSET(Transform3D, query_character_transform);
    GETSET(Vector3, query_controller_velocity);
    GETSET(bool, skeleton_follow_body, false);
    GETSET(bool, apply_root_motion_to_skeleton, false);
    GETSET(bool, synchronizer_enabled, false);
    // Zero-intent rest-class constraint (design D1). Runtime-only, bound for the
    // bridge; default false so an unconstrained query keeps the shipped surface.
    GETSET(bool, rest_class_constraint, false);
    // Query pose sample point (KI-043): true reads the raw mixer-output snapshot,
    // false the live post-modifier Skeleton3D (legacy rollback only).
    GETSET(bool, use_raw_pose_snapshot, true);

    // Debug
    GETSET(bool, emit_result_signal, false);

protected:
    static constexpr size_t HISTORY_BUFFER_SIZE{100}; // Around 1.6s
    static void _bind_methods();

public:
    void _notification(int p_what);

private:
    void _update_character(float delta_t);

    // Trajectory
    Vector3 _update_trajectory(float p_delta_t);
    MMTrajectoryPoint _get_current_trajectory_point() const;
    void _generate_trajectory(float delta_time);
    void _update_history(double delta_t);
    void _move_with_collisions(MMTrajectoryPoint& point, float delta_t);
    void _fill_collision_state(const Ref<PhysicsTestMotionResult3D> collision_result, MMCollisionState& state);
    void _fall_to_floor(MMTrajectoryPoint& point, float delta_t);

    // Motion Matching
    void _fill_query_input(MMQueryInput& input);
    const SkeletonState& _query_skeleton_state() const;
    void _update_query();
    void _apply_root_motion();
    void _record_query_snapshot(const MMQueryInput& p_input);
    void _capture_root_motion();
    void _anchor_skeleton_to_body();
    void _update_synchronizer(double delta_t);

    // Skeleton State
    void _fill_current_skeleton_state(SkeletonState& p_state) const;
    void _reset_skeleton_state();
    void _update_skeleton_state(double delta_t);
    // Captures the mixer-output pose (called first on `mixer_applied`, before
    // the GDScript presentation modifiers write the live skeleton).
    void _capture_raw_pose();
    PackedFloat32Array _pose_sample(const SkeletonState& p_state) const;

    void _on_query_result(const MMQueryOutput& output);

    static Dictionary _output_to_dict(const MMQueryOutput& output);

private:
    // Controller
    Vector3 _spring_acceleration;

    // Trajectory
    std::vector<MMTrajectoryPoint> _trajectory;
    std::vector<MMTrajectoryPoint> _trajectory_history;
    CircularBuffer<MMTrajectoryPoint> _history_buffer{HISTORY_BUFFER_SIZE};

    // Intent query supplied by an external provider.
    std::vector<MMTrajectoryPoint> _desired_trajectory;
    std::vector<MMTrajectoryPoint> _desired_trajectory_history;
    Dictionary _last_query_snapshot;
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

    // Motion Matching parameters
    List<StringName> _mm_input_params;
};

#endif // MM_CHARACTER_H
