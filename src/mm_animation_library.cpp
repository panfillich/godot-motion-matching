#include "mm_animation_library.h"

#include "common.h"
#include "features/mm_bone_data_feature.h"
#include "features/mm_feature.h"
#include "math/hash.h"
#include "math/stats.hpp"
#include "mm_character.h"
#include "selection_decision.h"

#include <godot_cpp/classes/animation.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cmath>

String MMAnimationLibrary::animation_class(const String& p_animation) {
    const int separator = p_animation.find("__");
    if (separator < 0) {
        return p_animation;
    }
    return p_animation.substr(separator + 2);
}

void MMAnimationLibrary::_ensure_animation_cache() const {
    const TypedArray<StringName> animation_list = get_animation_list();
    const size_t count = static_cast<size_t>(animation_list.size());
    if (_cache_animation_count == count && !_cache_names.empty()) {
        return;
    }
    _cache_animation_count = count;
    _cache_names.clear();
    _cache_classes.clear();
    _cache_class_ids.clear();
    _cache_roles.clear();
    _cache_steady_excluded.clear();
    _cache_transitional.clear();
    _cache_start_flags.clear();
    _cache_looping.clear();
    _cache_class_id_by_name.clear();
    _cache_animation_index_by_name.clear();
    _cache_names.reserve(count);
    _cache_classes.reserve(count);
    _cache_class_ids.reserve(count);
    _cache_roles.reserve(count);
    _cache_steady_excluded.reserve(count);
    _cache_transitional.reserve(count);
    _cache_start_flags.reserve(count);
    _cache_looping.reserve(count);
    for (size_t index = 0; index < count; ++index) {
        const StringName animation_name = animation_list[static_cast<int64_t>(index)];
        const String movement_class = animation_class(String(animation_name));
        const std::string class_text(movement_class.utf8().get_data());
        const String class_key = movement_class;
        int32_t class_id = -1;
        const auto found = _cache_class_id_by_name.find(class_key);
        if (found == _cache_class_id_by_name.end()) {
            class_id = static_cast<int32_t>(_cache_class_id_by_name.size());
            _cache_class_id_by_name.emplace(class_key, class_id);
        } else {
            class_id = found->second;
        }
        _cache_names.push_back(animation_name);
        _cache_classes.push_back(class_text);
        _cache_class_ids.push_back(class_id);
        _cache_animation_index_by_name.emplace(String(animation_name), static_cast<int32_t>(index));
        const Ref<Animation> animation = get_animation(animation_name);
        _cache_looping.push_back(
            animation.is_valid() && animation->get_loop_mode() != Animation::LOOP_NONE);
    }
    // Baked class/role/flag table (D8/TD-009, bake-clip-roles D3): consume the
    // authored tables only when their lengths and every entry's class agree with
    // the current clip set; otherwise fail loud and degrade every role to None
    // (safe: None is transitional and excluded from steady candidates). The
    // fork never derives roles from clip names.
    bool baked_table_valid =
        static_cast<size_t>(baked_classes.size()) == count &&
        static_cast<size_t>(baked_roles.size()) == count &&
        static_cast<size_t>(baked_clip_flags.size()) == count;
    if (baked_table_valid) {
        for (size_t index = 0; index < count; ++index) {
            if (String(baked_classes[static_cast<int64_t>(index)]) !=
                String::utf8(_cache_classes[index].c_str())) {
                baked_table_valid = false;
                break;
            }
        }
    }
    if (!baked_table_valid) {
        ERR_PRINT(vformat(
            "MMAnimationLibrary: stale/missing role table in %s; roles default to None",
            get_path()));
    }
    constexpr int32_t BAKED_CLIP_FLAG_START = 1;
    for (size_t index = 0; index < count; ++index) {
        const mm_selection::ClassRole role = baked_table_valid
            ? static_cast<mm_selection::ClassRole>(baked_roles[static_cast<int64_t>(index)])
            : mm_selection::ClassRole::None;
        const bool is_start = baked_table_valid &&
            (baked_clip_flags[static_cast<int64_t>(index)] & BAKED_CLIP_FLAG_START) != 0;
        _cache_roles.push_back(role);
        _cache_steady_excluded.push_back(mm_selection::steady_hold_excluded(role));
        _cache_transitional.push_back(mm_selection::is_transitional_role(role));
        _cache_start_flags.push_back(is_start);
    }
}

int32_t MMAnimationLibrary::animation_class_id(const String& p_animation) const {
    _ensure_animation_cache();
    const auto found = _cache_class_id_by_name.find(animation_class(p_animation));
    return found == _cache_class_id_by_name.end() ? -1 : found->second;
}

int32_t MMAnimationLibrary::animation_class_id_at_pose(int32_t p_pose_index) const {
    _ensure_animation_cache();
    if (p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return -1;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_class_ids.size()) {
        return -1;
    }
    return _cache_class_ids[static_cast<size_t>(animation_index)];
}

int32_t MMAnimationLibrary::role_at_pose(int32_t p_pose_index) const {
    _ensure_animation_cache();
    if (p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return 0;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_roles.size()) {
        return 0;
    }
    return static_cast<int32_t>(_cache_roles[static_cast<size_t>(animation_index)]);
}

bool MMAnimationLibrary::is_transitional_animation(const String& p_animation) const {
    // The query result carries the library prefix; resolve the clip name through
    // the load-time cache instead of deriving a role from the name.
    _ensure_animation_cache();
    const auto found = _cache_animation_index_by_name.find(p_animation.get_file());
    if (found == _cache_animation_index_by_name.end()) {
        return true;
    }
    return _cache_transitional[static_cast<size_t>(found->second)];
}

bool MMAnimationLibrary::is_transitional_at_pose(int32_t p_pose_index) const {
    _ensure_animation_cache();
    if (p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return true;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_transitional.size()) {
        return true;
    }
    return _cache_transitional[static_cast<size_t>(animation_index)];
}

bool MMAnimationLibrary::is_steady_at_pose(int32_t p_pose_index) const {
    _ensure_animation_cache();
    if (p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return false;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_roles.size()) {
        return false;
    }
    return _cache_roles[static_cast<size_t>(animation_index)] == mm_selection::ClassRole::Steady;
}

bool MMAnimationLibrary::is_rest_at_pose(int32_t p_pose_index) const {
    _ensure_animation_cache();
    if (p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return false;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_roles.size()) {
        return false;
    }
    return _cache_roles[static_cast<size_t>(animation_index)] == mm_selection::ClassRole::Rest;
}

bool MMAnimationLibrary::is_start_at_pose(int32_t p_pose_index) const {
    _ensure_animation_cache();
    if (p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return false;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_start_flags.size()) {
        return false;
    }
    return _cache_start_flags[static_cast<size_t>(animation_index)];
}

const std::vector<std::string>& MMAnimationLibrary::animation_classes() const {
    _ensure_animation_cache();
    return _cache_classes;
}

const std::vector<bool>& MMAnimationLibrary::animation_looping() const {
    _ensure_animation_cache();
    return _cache_looping;
}

void MMAnimationLibrary::bake_data(const MMCharacter* p_character, const AnimationMixer* p_player, const Skeleton3D* p_skeleton) {
    ERR_FAIL_COND(features.is_empty());

    motion_data.clear();
    db_anim_index.clear();
    db_time_index.clear();
    db_pose_offset.clear();
    baked_classes.clear();

    int32_t dim_count = 0;
    for (auto i = 0; i < features.size(); ++i) {
        MMFeature* f = Object::cast_to<MMFeature>(features[i]);
        dim_count += f->get_dimension_count();
        f->setup_skeleton(p_character, p_player, p_skeleton);
    }

    TypedArray<StringName> animation_list = get_animation_list();

    // Normalization data
    std::vector<std::vector<StatsAccumulator>> stats(features.size());

    PackedFloat32Array data;
    int32_t current_pose_offset = 0;
    // For every animation
    for (int64_t animation_index = 0; animation_index < animation_list.size(); animation_index++) {
        const StringName& anim_name = animation_list[animation_index];
        Ref<Animation> animation = get_animation(anim_name);
        db_pose_offset.push_back(current_pose_offset);
        const String movement_class = animation_class(String(anim_name));
        baked_classes.push_back(movement_class);

        // Initialize features
        for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
            MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
            stats[feature_index].resize(feature->get_dimension_count());
            feature->setup_for_animation(animation);
        }

        const double animation_length = get_baked_length(animation);
        const double time_step = 1.0f / get_sampling_rate();
        int pose_count = 0;
        // Every time step
        for (double time = 0; time < animation_length; time += time_step) {
            PackedFloat32Array pose_data;
            // For every feature
            for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
                const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
                const PackedFloat32Array feature_data = feature->bake_animation_pose(animation, time);

                ERR_FAIL_COND(feature_data.size() != feature->get_dimension_count());

                // Update stats
                for (int64_t feature_element_index = 0; feature_element_index < feature_data.size(); feature_element_index++) {
                    stats[feature_index][feature_element_index].add_sample(feature_data[feature_element_index]);
                }

                pose_data.append_array(feature_data);
                current_pose_offset += feature->get_dimension_count();
            }

            ERR_FAIL_COND(pose_data.size() != dim_count);

            // Update dataset
            data.append_array(pose_data);
            db_anim_index.push_back(animation_index);
            db_time_index.push_back(time);
            pose_count++;
        }
    }

    // Authored role/flag tables (bake-clip-roles D1): the tooling authors them
    // before baking; bake preserves and validates them instead of deriving roles
    // from clip names. A missing/misaligned table refuses the bake loudly.
    const int64_t animation_count = animation_list.size();
    if (static_cast<int64_t>(baked_roles.size()) != animation_count ||
        static_cast<int64_t>(baked_clip_flags.size()) != animation_count) {
        ERR_PRINT(vformat(
            "MMAnimationLibrary: authored role/flag table missing or misaligned in %s "
            "(baked_roles=%d, baked_clip_flags=%d, animations=%d)",
            get_path(),
            baked_roles.size(),
            baked_clip_flags.size(),
            animation_count));
        ERR_FAIL();
    }

    // Compute mean and standard deviation
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);

        PackedFloat32Array feature_means;
        feature_means.resize(feature->get_dimension_count());
        PackedFloat32Array feature_std_devs;
        feature_std_devs.resize(feature->get_dimension_count());
        PackedFloat32Array feature_mins;
        feature_mins.resize(feature->get_dimension_count());
        PackedFloat32Array feature_maxes;
        feature_maxes.resize(feature->get_dimension_count());

        for (int64_t feature_element_index = 0; feature_element_index < feature->get_dimension_count(); feature_element_index++) {
            feature_means.set(feature_element_index, stats[feature_index][feature_element_index].get_mean());
            feature_std_devs.set(feature_element_index, stats[feature_index][feature_element_index].get_standard_deviation());
            feature_mins.set(feature_element_index, stats[feature_index][feature_element_index].get_min());
            feature_maxes.set(feature_element_index, stats[feature_index][feature_element_index].get_max());
        }

        feature->set_means(feature_means);
        feature->set_std_devs(feature_std_devs);
        feature->set_mins(feature_mins);
        feature->set_maxes(feature_maxes);
    }

    _normalize_data(data, dim_count);

    motion_data = data.duplicate();

    schema_hash = compute_features_hash();

    _kd_tree = std::make_unique<KDTree>(motion_data.ptr(), dim_count, ((int32_t)motion_data.size()) / dim_count);
    node_indices = PackedInt32Array(_kd_tree->get_node_indices());
}

MMQueryOutput MMAnimationLibrary::query(const MMQueryInput& p_query_input) {
    _ensure_animation_cache();
    // Scratch reuse: resize(0) keeps the reserved capacity, so the per-feature
    // appends below do not reallocate the query vector.
    _query_scratch.resize(0);
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        if (!feature) {
            continue;
        }
        PackedFloat32Array feature_data = feature->evaluate_runtime_data(p_query_input);
        feature->normalize(feature_data.ptrw());
        _query_scratch.append_array(feature_data);
    }
    const PackedFloat32Array& query_vector = _query_scratch;

    MMQueryOutput result;
    // Zero-intent rest (design D1): while the provider's idle gate is active,
    // restrict candidates to the class that owns rest. The pose feature alone
    // keeps the native one-shot stop take as the nearest match (KI-031), so the
    // class mask is the deterministic surface. The KD tree cannot skip poses,
    // so a constrained query scans the database linearly (a few dozen clips).
    if (p_query_input.rest_class_constraint) {
        const mm_selection::RestClassFilter filter =
            mm_selection::rest_class_filter(_cache_roles);
        if (filter.candidate_count == 0) {
            // Fail loud and return an empty match: the node keeps the incumbent
            // and never falls back to the KD tree or to the stop take.
            ERR_PRINT(vformat(
                "MMAnimationLibrary: rest class constraint active but no Rest-role clip is present in '%s'",
                get_path()));
            result.search_path = mm_query_diag::NAIVE_REST_MASK;
            result.candidates_considered = 0;
            return result;
        }
        // Reused mask: assign() keeps the capacity after the first query.
        _candidate_mask_scratch.assign(_cache_roles.size(), false);
        for (const int index : filter.admitted_indices) {
            _candidate_mask_scratch[static_cast<size_t>(index)] = true;
        }
        result = _search_naive(
            query_vector,
            p_query_input.exclude_transition_clips ? &_cache_steady_excluded : nullptr,
            &_candidate_mask_scratch);
        result.search_path = mm_query_diag::NAIVE_REST_MASK;
    } else if (p_query_input.exclude_transition_clips) {
        // KI-023 + D9: exclude every non-Steady role (rest/transition/none and
        // one-shot families) during a steady moving hold via the load-time role
        // mask; only Steady gait poses stay candidates. The KD tree cannot skip
        // poses, so this path scans the database linearly.
        result = _search_naive(query_vector, &_cache_steady_excluded);
        result.search_path = mm_query_diag::NAIVE_EXCLUDE;
    } else {
        result = _search_kd_tree(query_vector);
        result.search_path = mm_query_diag::KD_TREE;
    }
    // The search helpers return a fresh output; attach the normalized query
    // vector after the search so the node's gap-adaptive halflife can read it.
    result.query_vector = query_vector;
    return std::move(result);
}

int64_t MMAnimationLibrary::get_dim_count() const {
    int64_t dim_count = 0;
    for (auto i = 0; i < features.size(); ++i) {
        MMFeature* f = Object::cast_to<MMFeature>(features[i]);
        dim_count += f->get_dimension_count();
    }

    return dim_count;
}

bool MMAnimationLibrary::get_bone_feature_span(int32_t& r_start, int32_t& r_count) const {
    int32_t offset = 0;
    for (int64_t feature_index = 0; feature_index < features.size(); ++feature_index) {
        const Ref<MMFeature> feature = features[feature_index];
        if (feature.is_null()) {
            continue;
        }
        const int32_t dimension_count = static_cast<int32_t>(feature->get_dimension_count());
        if (feature->provides_pose_data()) {
            r_start = offset;
            r_count = dimension_count;
            return true;
        }
        offset += dimension_count;
    }
    r_start = 0;
    r_count = 0;
    return false;
}

// Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 1): builds the cached
// lateral foot-order readback once per baked data set. Resolves the foot bone
// indices from the shipped pose feature's bone_names, then ORs the pose orders
// into the per-role-scope masks the query dispatch uses. O(total poses) once,
// O(1) per query; nothing is serialized and the bake/schema stays untouched.
void MMAnimationLibrary::_ensure_foot_order_cache() const {
    const int64_t data_size = motion_data.size();
    if (_foot_order_cache_ready && _foot_order_cache_data_size == data_size) {
        return;
    }
    _foot_order_cache_ready = true;
    _foot_order_cache_data_size = data_size;
    _foot_order_feature.unref();
    _foot_order_left_dim = -1;
    _foot_order_right_dim = -1;
    _foot_order_left_local = -1;
    _foot_order_right_local = -1;
    _foot_order_all_mask = 0;
    _foot_order_steady_mask = 0;
    _foot_order_rest_mask = 0;
    if (data_size <= 0) {
        return;
    }
    _ensure_animation_cache();
    int32_t span_start = 0;
    int32_t span_count = 0;
    if (!get_bone_feature_span(span_start, span_count) || span_count <= 0) {
        return;
    }
    const Ref<MMFeature> pose_feature = find_pose_feature();
    if (pose_feature.is_null()) {
        return;
    }
    MMBoneDataFeature* bone_feature = Object::cast_to<MMBoneDataFeature>(pose_feature.ptr());
    if (bone_feature == nullptr) {
        return;
    }
    const PackedStringArray names = bone_feature->get_bone_names();
    int32_t left_bone = -1;
    int32_t right_bone = -1;
    int32_t left_matches = 0;
    int32_t right_matches = 0;
    for (int64_t bone_index = 0; bone_index < names.size(); ++bone_index) {
        const String name = names[bone_index];
        if (name == "foot_l") {
            left_bone = static_cast<int32_t>(bone_index);
            left_matches++;
        } else if (name == "foot_r") {
            right_bone = static_cast<int32_t>(bone_index);
            right_matches++;
        }
    }
    // The policy is humanoid-two-feet only and degrades to a no-op: an absent,
    // duplicated or out-of-range pair leaves the cache unarmed (order decode
    // false, masks zero) instead of reading a wrong bone entry.
    if (left_matches != 1 || right_matches != 1) {
        return;
    }
    const int32_t feature_dim_count = static_cast<int32_t>(pose_feature->get_dimension_count());
    if (left_bone < 0 || right_bone < 0 || left_bone * 3 + 2 >= feature_dim_count ||
        right_bone * 3 + 2 >= feature_dim_count || left_bone * 3 + 2 >= span_count ||
        right_bone * 3 + 2 >= span_count) {
        return;
    }
    const int32_t dim_count = static_cast<int32_t>(get_dim_count());
    if (dim_count <= 0 || data_size % dim_count != 0) {
        return;
    }
    const int32_t pose_count = static_cast<int32_t>(data_size / dim_count);
    if (db_anim_index.size() < pose_count) {
        return;
    }
    _foot_order_feature = pose_feature;
    _foot_order_left_local = left_bone * 3;
    _foot_order_right_local = right_bone * 3;
    _foot_order_left_dim = span_start + _foot_order_left_local;
    _foot_order_right_dim = span_start + _foot_order_right_local;
    const int32_t left_dim = _foot_order_left_dim;
    const int32_t right_dim = _foot_order_right_dim;
    if (left_dim < 0 || right_dim < 0 || left_dim + 2 >= dim_count || right_dim + 2 >= dim_count) {
        _foot_order_feature.unref();
        _foot_order_left_local = -1;
        _foot_order_right_local = -1;
        return;
    }
    _pose_range_start.assign(_cache_names.size(), -1);
    _pose_range_end.assign(_cache_names.size(), -1);
    _pose_animation_order_mask.assign(_cache_names.size(), 0);
    const float* data = data_size > 0 ? motion_data.ptr() : nullptr;
    for (int32_t pose_index = 0; pose_index < pose_count; ++pose_index) {
        const int32_t animation_index = db_anim_index[pose_index];
        if (animation_index >= 0 &&
            static_cast<size_t>(animation_index) < _pose_range_start.size()) {
            if (_pose_range_start[static_cast<size_t>(animation_index)] < 0) {
                _pose_range_start[static_cast<size_t>(animation_index)] = pose_index;
            }
            _pose_range_end[static_cast<size_t>(animation_index)] = pose_index + 1;
        }
        const float* pose_data = data + static_cast<int64_t>(pose_index) * dim_count;
        const int32_t order = mm_selection::lateral_order(
            pose_feature->denormalize_value(_foot_order_left_local, pose_data[left_dim]),
            pose_feature->denormalize_value(_foot_order_right_local, pose_data[right_dim]));
        if (order == 0) {
            continue;
        }
        const int32_t bit = order > 0 ? 1 : 2;
        _foot_order_all_mask |= bit;
        if (animation_index < 0 || static_cast<size_t>(animation_index) >= _cache_roles.size()) {
            continue;
        }
        _pose_animation_order_mask[static_cast<size_t>(animation_index)] |= bit;
        const mm_selection::ClassRole role = _cache_roles[static_cast<size_t>(animation_index)];
        if (role == mm_selection::ClassRole::Steady) {
            _foot_order_steady_mask |= bit;
        } else if (role == mm_selection::ClassRole::Rest) {
            _foot_order_rest_mask |= bit;
        }
    }
}

bool MMAnimationLibrary::get_pose_foot_lateral(
    int32_t p_pose_index, float& r_left_x, float& r_right_x) const {
    _ensure_foot_order_cache();
    if (_foot_order_feature.is_null() || _foot_order_left_local < 0 ||
        _foot_order_right_local < 0) {
        return false;
    }
    const int32_t dim_count = static_cast<int32_t>(get_dim_count());
    if (dim_count <= 0 || p_pose_index < 0 ||
        static_cast<int64_t>(p_pose_index + 1) * dim_count > motion_data.size()) {
        return false;
    }
    const float* pose_data = motion_data.ptr() + static_cast<int64_t>(p_pose_index) * dim_count;
    r_left_x = _foot_order_feature->denormalize_value(
        _foot_order_left_local, pose_data[_foot_order_left_dim]);
    r_right_x = _foot_order_feature->denormalize_value(
        _foot_order_right_local, pose_data[_foot_order_right_dim]);
    return true;
}

// F3 (fix-chaos-turn-leg-crossing): this is an over-approximation of the actual
// query candidate set — the role-scoped order masks cover every pose in the
// Rest/Steady/all scope rather than the query's exact kd-tree top-k. Safe for
// deferral: a false positive only makes a deferral available and preserves the
// D3 dwell progress across Keeps (no permanent hold — the acceptance resumes on
// alignment or retime), and the mask is a superset so no real same-order phase
// is missed.
bool MMAnimationLibrary::has_order_in_candidate_set(
    int32_t p_order, bool p_rest_constraint, bool p_exclude_transition_clips) const {
    if (p_order == 0) {
        return false;
    }
    _ensure_foot_order_cache();
    const int32_t bit = p_order > 0 ? 1 : 2;
    if (p_rest_constraint) {
        return (_foot_order_rest_mask & bit) != 0;
    }
    if (p_exclude_transition_clips) {
        return (_foot_order_steady_mask & bit) != 0;
    }
    return (_foot_order_all_mask & bit) != 0;
}

bool MMAnimationLibrary::animation_has_order(int32_t p_pose_index, int32_t p_order) const {
    if (p_order == 0 || p_pose_index < 0 || p_pose_index >= db_anim_index.size()) {
        return false;
    }
    _ensure_foot_order_cache();
    if (_foot_order_feature.is_null()) {
        return false;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 ||
        static_cast<size_t>(animation_index) >= _pose_animation_order_mask.size()) {
        return false;
    }
    const int32_t bit = p_order > 0 ? 1 : 2;
    return (_pose_animation_order_mask[static_cast<size_t>(animation_index)] & bit) != 0;
}

int32_t MMAnimationLibrary::_foot_order_at_pose(int32_t p_pose_index) const {
    float left_x = 0.0f;
    float right_x = 0.0f;
    if (!get_pose_foot_lateral(p_pose_index, left_x, right_x)) {
        return 0;
    }
    return mm_selection::lateral_order(left_x, right_x);
}

bool MMAnimationLibrary::pose_order_stable(
    int32_t p_pose_index, int32_t p_order, int32_t p_hold_poses) const {
    if (p_order == 0 || p_hold_poses < 0 || p_pose_index < 0 ||
        p_pose_index >= db_anim_index.size()) {
        return false;
    }
    _ensure_foot_order_cache();
    if (_foot_order_feature.is_null() || _foot_order_at_pose(p_pose_index) != p_order) {
        return false;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 ||
        static_cast<size_t>(animation_index) >= _pose_range_start.size() ||
        static_cast<size_t>(animation_index) >= _pose_range_end.size()) {
        return false;
    }
    const int32_t range_start = _pose_range_start[static_cast<size_t>(animation_index)];
    const int32_t range_end = _pose_range_end[static_cast<size_t>(animation_index)];
    const int32_t range_size = range_end - range_start;
    if (range_start < 0 || range_size <= 0) {
        return false;
    }
    const bool loops = static_cast<size_t>(animation_index) < _cache_looping.size() &&
        _cache_looping[static_cast<size_t>(animation_index)];
    for (int32_t step = 1; step <= p_hold_poses; ++step) {
        int32_t pose_index = p_pose_index + step;
        if (loops) {
            if (pose_index >= range_end) {
                pose_index = range_start + (pose_index - range_start) % range_size;
            }
        } else if (pose_index >= range_end) {
            break; // clip ends: no further authored motion to invert inside the window
        }
        if (_foot_order_at_pose(pose_index) != p_order) {
            return false;
        }
    }
    return true;
}

bool MMAnimationLibrary::find_order_stable_time(
    int32_t p_pose_index, int32_t p_order, int32_t p_hold_poses, float& r_time) const {
    if (p_order == 0 || p_hold_poses < 0 || p_pose_index < 0 ||
        p_pose_index >= db_anim_index.size()) {
        return false;
    }
    _ensure_foot_order_cache();
    if (_foot_order_feature.is_null()) {
        return false;
    }
    const int32_t animation_index = db_anim_index[p_pose_index];
    if (animation_index < 0 ||
        static_cast<size_t>(animation_index) >= _pose_range_start.size() ||
        static_cast<size_t>(animation_index) >= _pose_range_end.size() ||
        static_cast<size_t>(animation_index) >= _cache_looping.size() ||
        !_cache_looping[static_cast<size_t>(animation_index)]) {
        // Re-timing is a looping-take lever only: a one-shot's phase is its own
        // authored timeline and is not re-timed.
        return false;
    }
    const int32_t range_start = _pose_range_start[static_cast<size_t>(animation_index)];
    const int32_t range_end = _pose_range_end[static_cast<size_t>(animation_index)];
    const int32_t range_size = range_end - range_start;
    if (range_start < 0 || range_size <= 0 ||
        static_cast<int64_t>(range_end) > db_time_index.size()) {
        return false;
    }
    const double matched_time = db_time_index[p_pose_index];
    const double sampling_rate = static_cast<double>(get_sampling_rate());
    const double length = sampling_rate > 0.0 ? static_cast<double>(range_size) / sampling_rate : 0.0;
    int32_t best_pose = -1;
    double best_distance = 1.0e300;
    for (int32_t pose_index = range_start; pose_index < range_end; ++pose_index) {
        if (_foot_order_at_pose(pose_index) != p_order) {
            continue;
        }
        if (!pose_order_stable(pose_index, p_order, p_hold_poses)) {
            continue;
        }
        double distance = std::fabs(static_cast<double>(db_time_index[pose_index]) - matched_time);
        if (length > 0.0 && distance > length * 0.5) {
            distance = length - distance;
        }
        if (distance < best_distance) {
            best_distance = distance;
            best_pose = pose_index;
        }
    }
    if (best_pose < 0) {
        return false;
    }
    r_time = db_time_index[best_pose];
    return true;
}

Ref<MMFeature> MMAnimationLibrary::find_pose_feature() const {
    for (int64_t feature_index = 0; feature_index < features.size(); ++feature_index) {
        const Ref<MMFeature> feature = features[feature_index];
        if (feature.is_valid() && feature->provides_pose_data()) {
            return feature;
        }
    }
    return Ref<MMFeature>();
}

int64_t MMAnimationLibrary::get_animation_pose_count(String p_animation_name) const {
    TypedArray<StringName> animation_list = get_animation_list();
    Ref<Animation> animation = get_animation(p_animation_name);
    if (animation.is_null()) {
        return 0;
    };
    const double animation_length = get_baked_length(animation);
    const double time_step = 1.0f / get_sampling_rate();
    return static_cast<int32_t>(UtilityFunctions::ceil(animation_length / time_step - 1e-6));
}

double MMAnimationLibrary::get_baked_length(const Ref<Animation>& p_animation) const {
    const double length = p_animation->get_length();
    if (p_animation->get_loop_mode() != Animation::LOOP_NONE || end_margin <= 0.f) {
        return length;
    }
    return MAX(length - end_margin, 1.0 / get_sampling_rate());
}

void MMAnimationLibrary::display_data(const Ref<EditorNode3DGizmo>& p_gizmo, const Transform3D& p_transform, String p_animation_name, int32_t p_pose_index) const {
    const int32_t anim_index = get_animation_list().find(p_animation_name);
    const int32_t dim_count = get_dim_count();
    int32_t start_frame_index = db_pose_offset[anim_index];
    int32_t frame_index = start_frame_index + p_pose_index * dim_count;

    for (size_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        const float* frame_motion_data = motion_data.ptr() + frame_index;
        feature->display_data(p_gizmo, p_transform, frame_motion_data);
        frame_index += feature->get_dimension_count();
    }
}

int64_t MMAnimationLibrary::compute_features_hash() const {
    int64_t hash = 0;
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        TypedArray<Dictionary> feature_properties = feature->get_property_list();
        for (int64_t property_index = 0; property_index < feature_properties.size(); property_index++) {
            // TODO: This needs work, but works for now
            const Dictionary feature_property = Dictionary(feature_properties[property_index]);
            const String property_name = feature_property["name"];
            const uint32_t property_type = feature_property["type"];
            const bool property_is_stats =
                property_name == "means" ||
                property_name == "std_devs" ||
                property_name == "mins" ||
                property_name == "maxes";
            const bool is_resource_property = property_name.contains("resource");
            if (property_type != Variant::OBJECT &&
                property_type != Variant::NIL &&
                !property_is_stats &&
                !is_resource_property) {
                hash = hash_combine(hash, property_name.hash());
                hash = hash_combine(hash, feature->get(property_name).hash());
            }
        }
    }
    return hash;
}

bool MMAnimationLibrary::needs_baking() const {
    return schema_hash != compute_features_hash();
}

void MMAnimationLibrary::_normalize_data(PackedFloat32Array& p_data, size_t p_dim_count) const {
    ERR_FAIL_COND(p_data.is_empty() || (p_data.size() % p_dim_count != 0));

    for (int64_t frame_index = 0; frame_index < p_data.size(); frame_index += p_dim_count) {

        int dim_index = 0;
        for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
            const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
            feature->normalize(p_data.ptrw() + frame_index + dim_index);
            dim_index += feature->get_dimension_count();
        }
    }
}

float MMAnimationLibrary::_compute_feature_costs(int p_pose_index, const PackedFloat32Array& p_query, Dictionary* p_feature_costs) const {
    float pose_cost = 0.f;
    int start_frame_index = p_pose_index * p_query.size();
    int start_feature_index = 0;
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        if (!feature) {
            continue;
        }

        float feature_cost = 0.f;
        for (int64_t feature_dim_index = 0; feature_dim_index < feature->get_dimension_count(); feature_dim_index++) {
            feature_cost += distance_squared((motion_data.ptr() + start_frame_index + start_feature_index + feature_dim_index),
                                             (p_query.ptr() + start_feature_index + feature_dim_index),
                                             1) *
                feature->calculate_normalized_weight(feature_dim_index);
        }

        if (p_feature_costs) {
            p_feature_costs->get_or_add(feature->get_class(), feature_cost);
        }

        pose_cost += feature_cost;
        start_feature_index += feature->get_dimension_count();
    }
    return pose_cost;
}

MMQueryOutput MMAnimationLibrary::_search_naive(const PackedFloat32Array& p_query, const std::vector<bool>* p_role_exclusion, const std::vector<bool>* p_candidate_mask) const {
    float cost = FLT_MAX;
    MMQueryOutput result;
    TypedArray<StringName> animation_list = get_animation_list();
    int32_t dim_count = p_query.size();
    int64_t best_pose_index = -1;
    // Diagnostics: poses that pass the masks, i.e. the ones cost-evaluated
    // below. Incremented after the two guards so excluded poses are not counted.
    int admitted_poses = 0;

    for (int64_t start_frame_index = 0; start_frame_index < motion_data.size(); start_frame_index += dim_count) {
        const int32_t pose_index = static_cast<int32_t>(start_frame_index / dim_count);
        if (p_candidate_mask != nullptr && !(*p_candidate_mask)[db_anim_index[pose_index]]) {
            continue;
        }
        if (p_role_exclusion != nullptr && (*p_role_exclusion)[db_anim_index[pose_index]]) {
            continue;
        }
        admitted_poses++;
        // Frame-relative feature offset: the absolute pose offset is
        // start_frame_index, added below. (Was initialized to start_frame_index,
        // double-counting it; the naive path was never exercised because query()
        // used the KD tree.)
        int start_feature_index = 0;
        float pose_cost = 0.f;
        for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
            const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
            if (!feature) {
                continue;
            }

            float feature_cost = 0.f;
            for (int64_t feature_dim_index = 0; feature_dim_index < feature->get_dimension_count(); feature_dim_index++) {
                feature_cost += distance_squared((motion_data.ptr() + start_frame_index + start_feature_index + feature_dim_index),
                                                 (p_query.ptr() + start_feature_index + feature_dim_index),
                                                 1) *
                    feature->calculate_normalized_weight(feature_dim_index);
            }

            pose_cost += feature_cost;
            start_feature_index += feature->get_dimension_count();
        }

        if (pose_cost < cost) {
            cost = pose_cost;
            best_pose_index = start_frame_index / dim_count;
        }
    }

    String library_name = get_path().get_file().get_basename() + "/";
    if (library_name.is_empty()) {
        library_name = get_name() + "/";
    }

    if (best_pose_index < 0) {
        // No eligible pose (every clip excluded): return an empty match so the
        // node keeps its current animation.
        result.candidates_considered = admitted_poses;
        return result;
    }

    result.matched_pose_index = best_pose_index;
    result.animation_match = library_name + UtilityFunctions::str(animation_list[db_anim_index[best_pose_index]]);
    result.time_match = db_time_index[best_pose_index];
    result.candidates_considered = admitted_poses;
    // The matched frame vector is the gap-adaptive halflife input; fill it even
    // when the caller does not ask for the cost breakdown (fork change (a)).
    result.matched_frame_data = motion_data.slice(
        best_pose_index * dim_count,
        (best_pose_index + 1) * dim_count);

    if (include_cost_results) {
        result.cost = _compute_feature_costs(
            best_pose_index,
            p_query,
            &result.feature_costs);
    }

    return result;
}

MMQueryOutput MMAnimationLibrary::_search_kd_tree(const PackedFloat32Array& p_query) {
    if (!_kd_tree) {
        int32_t dim_count = p_query.size();
        _kd_tree = std::make_unique<KDTree>(dim_count);
        _kd_tree->rebuild_tree(((int32_t)motion_data.size()) / dim_count, node_indices);
    }

    // Dimension weights depend on the live feature weights (the driver biases
    // the pose feature), so they are refilled per query into a reused buffer.
    _dimension_weights.clear();
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        if (!feature) {
            continue;
        }
        for (int64_t feature_dim_index = 0; feature_dim_index < feature->get_dimension_count(); feature_dim_index++) {
            _dimension_weights.push_back(feature->calculate_normalized_weight(feature_dim_index));
        }
    }

    int nodes_visited = 0;
    int best_pose_index = _kd_tree->search_nn(
        motion_data.ptr(),
        p_query.ptr(),
        _dimension_weights);

    MMQueryOutput result;
    String library_name = get_path().get_file().get_basename() + "/";
    if (library_name.is_empty()) {
        library_name = get_name() + "/";
    }
    TypedArray<StringName> animation_list = get_animation_list();

    result.matched_pose_index = best_pose_index;
    result.animation_match = library_name + UtilityFunctions::str(animation_list[db_anim_index[best_pose_index]]);
    result.time_match = db_time_index[best_pose_index];
    // The matched frame vector is the gap-adaptive halflife input; fill it even
    // when the caller does not ask for the cost breakdown (fork change (a)).
    result.matched_frame_data = motion_data.slice(
        best_pose_index * p_query.size(),
        (best_pose_index + 1) * p_query.size());

    if (include_cost_results) {
        result.cost =
            _compute_feature_costs(
                best_pose_index,
                p_query,
                &result.feature_costs);
    }

    return result;
}

void MMAnimationLibrary::_bind_methods() {
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::ARRAY, features, PROPERTY_HINT_TYPE_STRING, UtilityFunctions::str(Variant::OBJECT) + '/' + UtilityFunctions::str(Variant::BASIS) + ":MMFeature");
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::FLOAT, sampling_rate);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::BOOL, include_cost_results);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::FLOAT, end_margin);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_FLOAT32_ARRAY, motion_data, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_INT32_ARRAY, db_anim_index, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_FLOAT32_ARRAY, db_time_index, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_FLOAT32_ARRAY, db_pose_offset, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::INT, schema_hash, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_STRING_ARRAY, baked_classes, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_INT32_ARRAY, baked_roles, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_INT32_ARRAY, baked_clip_flags, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_INT32_ARRAY, node_indices, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    ClassDB::bind_method(D_METHOD("bake_data", "character", "mixer", "skeleton"), &MMAnimationLibrary::bake_data);
    ClassDB::bind_method(D_METHOD("needs_baking"), &MMAnimationLibrary::needs_baking);
}
