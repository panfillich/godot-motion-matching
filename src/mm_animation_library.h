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
};
