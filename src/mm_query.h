#ifndef MM_QUERY_H
#define MM_QUERY_H

#include "mm_bone_state.h"
#include "mm_query.h"
#include "mm_query_diagnostics.h"
#include "mm_trajectory_point.h"

#include <functional>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

using namespace godot;

struct MMQueryOutput {
    int matched_pose_index = -1;
    String animation_match;
    float time_match;
    float cost;
    PackedFloat32Array matched_frame_data;
    // Normalized query vector the matcher compared against (fork change (a),
    // gap-adaptive transition halflife). Same layout as `matched_frame_data`.
    PackedFloat32Array query_vector;
    Dictionary feature_costs;
    // Read-only diagnostics (change instrument-motion-matching-query): which
    // search path the library took and how many poses the naive paths cost-
    // evaluated after the mask/exclusion. The KD path cannot skip poses, so it
    // leaves the sentinel in the count. Both fields stay at the sentinel until
    // the dispatch below assigns them.
    int search_path = mm_query_diag::CANDIDATES_NOT_APPLICABLE;
    int candidates_considered = mm_query_diag::CANDIDATES_NOT_APPLICABLE;
};

class MMQueryInput : public RefCounted {
    GDCLASS(MMQueryInput, RefCounted);

public:
    // Add data required for the query here
    Vector3 target_velocity;
    float current_rotation;
    Vector3 controller_velocity;
    Transform3D controller_transform;
    Transform3D character_transform;
    std::vector<MMTrajectoryPoint> trajectory;
    std::vector<MMTrajectoryPoint> trajectory_history;
    SkeletonState skeleton_state;
    // KI-023: while the intent is a steady moving hold (past the start handoff),
    // the one-shot transition takes (non-looping start/stop clips) must not be
    // selectable. Their long acceleration ramp contains a steady middle section
    // whose future trajectory matches the straight intent trajectory better than
    // the looping steady clip, so the matcher would hold the transition take
    // instead of promoting to walk/run/sprint. When set, the library excludes
    // non-looping clips from the search.
    bool exclude_transition_clips = false;
    // Zero-intent rest constraint (design D1): while the provider's idle gate is
    // active the query restricts the candidate set to the authored Rest-role
    // clips. The flag is rewritten on every submission, so it cannot stick when
    // the gate lifts.
    bool rest_class_constraint = false;
    // Command-level flip signal (presentation-side take selection only): true
    // on a physics tick whose commanded target direction crossed the frozen
    // sector threshold. Accumulated by the node and consumed by one query; it
    // never feeds gameplay or the capsule.
    bool command_flip = false;
    // Teleport/respawn reset request (transition-authority, D1): clears the
    // presentation matcher's carry history without touching gameplay state.
    bool reset_phase_carry = false;
    // Body orientation model of the authoritative capsule this tick
    // (mm_driver::RotationMode values: 0 orient_to_movement, 1 aim_lock).
    // Stamped by the driver from the policy result; the node uses it to scope
    // the orient handoff reopen and never feeds it back to gameplay.
    int rotation_mode = 0;
    std::function<void(const MMQueryOutput&)> on_query_result;

    bool is_valid() const {
        // Add validation logic here
        return !trajectory.empty();
    }

protected:
    static void _bind_methods() {
    }
};

#endif // MM_QUERY_H
