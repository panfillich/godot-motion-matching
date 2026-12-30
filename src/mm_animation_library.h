#pragma once

#include "algo/kd_tree.h"
#include "common.h"
#include "features/mm_feature.h"
#include "mm_query.h"
#include "selection_decision.h"

#include <godot_cpp/classes/animation_library.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/classes/ref.hpp>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <memory>
#include <map>
#include <string>
#include <vector>

class MMFeature;
class MMCharacter;

class MMAnimationLibrary : public AnimationLibrary {
    GDCLASS(MMAnimationLibrary, AnimationLibrary)

public:
    void bake_data(const MMCharacter* p_character, const AnimationMixer* p_player, const Skeleton3D* p_skeleton);
    MMQueryOutput query(const MMQueryInput& p_query_input);
    int64_t get_dim_count() const;
    // Fork change (a): [start, start+count) of the first MMBoneDataFeature in
    // the normalized feature vector; false when the library has none.
    bool get_bone_feature_span(int32_t& r_start, int32_t& r_count) const;
    // Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 1): lateral foot
    // coordinates (denormalized) of a database pose from the baked pose
    // feature; false when the pose or the foot bone features are unavailable.
    // `foot_l`/`foot_r` are resolved from the shipped bone_names once and cached.
    bool get_pose_foot_lateral(int32_t p_pose_index, float& r_left_x, float& r_right_x) const;
    // True when any pose in the active candidate set (same role scope as
    // query(): Rest-only under rest_class_constraint, Steady-only under
    // exclude_transition_clips, otherwise every pose) has lateral foot order
    // `p_order` (+1/-1). O(1) after a one-time lazily built order mask.
    // Over-approximation (fix-chaos-turn-leg-crossing, F3): the per-role order
    // masks cover every pose in the role scope, not the exact kd-tree top-k the
    // query returns, so this can report a same-order phase that the current
    // candidate list would not have offered. That is safe for deferral (it only
    // makes a deferral available and the D3 dwell is preserved across Keeps, so
    // there is no permanent hold — the acceptance resumes once the order aligns
    // or retime covers it); a false negative (a real same-order pose missed)
    // cannot happen because the mask is a superset of the candidate scope.
    bool has_order_in_candidate_set(
        int32_t p_order, bool p_rest_constraint, bool p_exclude_transition_clips) const;
    // True when the animation owning p_pose_index contains any pose with lateral
    // foot order p_order (+1/-1). O(1) after the same foot-order cache.
    bool animation_has_order(int32_t p_pose_index, int32_t p_order) const;
    // Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 2): true when the
    // lateral foot order at p_pose_index equals p_order and holds for the next
    // p_hold_poses samples of the same animation (looping clips wrap; a
    // non-looping clip that ends first counts as holding). False on any
    // out-of-range input or when the foot-order cache is unarmed.
    bool pose_order_stable(int32_t p_pose_index, int32_t p_order, int32_t p_hold_poses) const;
    // Nearest looping-animation pose (smallest wrapped phase distance) whose
    // lateral foot order is p_order and order-stable for p_hold_poses samples;
    // false when the take has no such phase (or the cache is unarmed).
    bool find_order_stable_time(
        int32_t p_pose_index, int32_t p_order, int32_t p_hold_poses, float& r_time) const;
    // Capability query (D2): the first feature that provides pose data, or null.
    Ref<MMFeature> find_pose_feature() const;
    // Length of the part of p_animation that goes into the database (see end_margin).
    double get_baked_length(const Ref<Animation>& p_animation) const;
    int64_t get_animation_pose_count(String p_animation_name) const;

    void display_data(const Ref<EditorNode3DGizmo>& p_gizmo, const Transform3D& p_transform, String p_animation_name, int32_t p_pose_index) const;

    // Movement class of a clip name: the suffix after `__` (empty if absent).
    // Single-sourced here; the animation node and the library both use it.
    static String animation_class(const String& p_animation);

    // Load-time caches (change `capsule-only-addon-rewrite`, TD-009): the class
    // id / transitional flag / loop flag per animation and the class strings are
    // resolved once per animation set instead of `find("__") + substr` per query.
    // Nothing here is serialized: the bake format and the library hashes are
    // unchanged.
    int32_t animation_class_id(const String& p_animation) const;
    int32_t animation_class_id_at_pose(int32_t p_pose_index) const;
    // Authored role id at a database pose; 0 (None) for an out-of-range index.
    int32_t role_at_pose(int32_t p_pose_index) const;
    bool is_transitional_animation(const String& p_animation) const;
    bool is_transitional_at_pose(int32_t p_pose_index) const;
    bool is_steady_at_pose(int32_t p_pose_index) const;
    // Authored role/flag reads at a database pose; false for an out-of-range
    // index (including -1, the empty match).
    bool is_rest_at_pose(int32_t p_pose_index) const;
    bool is_start_at_pose(int32_t p_pose_index) const;
    const std::vector<std::string>& animation_classes() const;
    const std::vector<bool>& animation_looping() const;

    int64_t compute_features_hash() const;

    bool needs_baking() const;

    GETSET(TypedArray<MMFeature>, features)
    GETSET(float, sampling_rate, 1.f)
    GETSET(bool, include_cost_results, false);
    // Seconds at the end of non-looping clips that are not added to the database. Those poses
    // have (almost) no future, and matching them leaves the character holding a clip's last
    // frame while it keeps moving.
    GETSET(float, end_margin, 0.f);

    // Database data
    GETSET(PackedFloat32Array, motion_data)
    GETSET(PackedInt32Array, db_anim_index)
    GETSET(PackedFloat32Array, db_time_index)
    GETSET(PackedInt32Array, db_pose_offset)
    GETSET(int64_t, schema_hash)

    // Baked class/role table (D8/TD-009): one class entry and one role entry
    // per animation, aligned with the animation list order.
    GETSET(PackedStringArray, baked_classes)
    GETSET(PackedInt32Array, baked_roles)
    // Authored per-clip flags aligned with the animation list order; bit 0 is
    // the Start take flag consumed by the decision gate.
    GETSET(PackedInt32Array, baked_clip_flags)

    // KD Tree data
    GETSET(PackedInt32Array, node_indices);

protected:
    static void _bind_methods();

private:
    void _ensure_animation_cache() const;
    void _ensure_foot_order_cache() const;
    int32_t _foot_order_at_pose(int32_t p_pose_index) const;
    void _normalize_data(PackedFloat32Array& p_data, size_t p_dim_count) const;
    float _compute_feature_costs(int p_pose_index, const PackedFloat32Array& p_query, Dictionary* p_feature_costs) const;

    MMQueryOutput _search_naive(
        const PackedFloat32Array& p_query,
        const std::vector<bool>* p_role_exclusion = nullptr,
        const std::vector<bool>* p_candidate_mask = nullptr) const;
    MMQueryOutput _search_kd_tree(const PackedFloat32Array& p_query);

    std::unique_ptr<KDTree> _kd_tree;

    // Per-animation cache (see the public accessors). Mutable because the
    // accessors are const and the library is immutable at query time.
    mutable size_t _cache_animation_count = static_cast<size_t>(-1);
    mutable std::vector<StringName> _cache_names;
    mutable std::vector<std::string> _cache_classes;
    mutable std::vector<int32_t> _cache_class_ids;
    mutable std::vector<mm_selection::ClassRole> _cache_roles;
    mutable std::vector<bool> _cache_steady_excluded;
    mutable std::vector<bool> _cache_transitional;
    mutable std::vector<bool> _cache_start_flags;
    mutable std::vector<bool> _cache_looping;
    mutable std::map<String, int32_t> _cache_class_id_by_name;
    mutable std::map<String, int32_t> _cache_animation_index_by_name;
    // Scratch buffers reused by `query()` (never serialized).
    mutable PackedFloat32Array _query_scratch;
    mutable std::vector<bool> _candidate_mask_scratch;
    mutable std::vector<float> _dimension_weights;
    // Fork (fix-chaos-turn-leg-crossing, design D3): cached lateral foot-order
    // readback (pose feature, foot X dimensions in the feature vector and the
    // one-time per-scope order masks). Never serialized; no bake/schema change.
    mutable bool _foot_order_cache_ready{false};
    mutable int64_t _foot_order_cache_data_size{-1};
    mutable Ref<MMFeature> _foot_order_feature;
    mutable int32_t _foot_order_left_dim{-1};
    mutable int32_t _foot_order_right_dim{-1};
    mutable int32_t _foot_order_left_local{-1};
    mutable int32_t _foot_order_right_local{-1};
    mutable int32_t _foot_order_all_mask{0};
    mutable int32_t _foot_order_steady_mask{0};
    mutable int32_t _foot_order_rest_mask{0};
    // Per-animation pose ranges aligned with the load-time animation index
    // (built with the foot-order cache; -1 when empty).
    mutable std::vector<int32_t> _pose_range_start;
    mutable std::vector<int32_t> _pose_range_end;
    // Per-animation lateral-order bitmask (bit 1 = +1, bit 2 = -1).
    mutable std::vector<int32_t> _pose_animation_order_mask;
};
