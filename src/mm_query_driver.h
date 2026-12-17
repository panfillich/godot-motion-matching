#ifndef MM_QUERY_DRIVER_H
#define MM_QUERY_DRIVER_H

#include "features/mm_feature.h"
#include "mm_animation_library.h"
#include "mm_character.h"
#include "mm_query.h"
#include "query_driver_policy.h"

#include <godot_cpp/classes/animation_node.hpp>
#include <godot_cpp/classes/animation_tree.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <vector>

inline PackedFloat64Array default_past_point_ages() {
    PackedFloat64Array ages;
    ages.resize(mm_driver::PAST_POINT_COUNT);
    for (int index = 0; index < mm_driver::PAST_POINT_COUNT; ++index) {
        ages.set(index, mm_driver::PAST_POINT_AGES[index]);
    }
    return ages;
}

// Thin capsule query driver (change `capsule-only-addon-rewrite`, design D1/D2).
//
// The controller pushes capsule state once per physics tick; the driver records
// the history ring, runs the 30 Hz accumulator, builds the intent query from
// capsule state and submits it to the AnimationTree. It never writes capsule
// position, velocity or collision state: the capsule stays the only movement
// authority (the addon has no movement path at all).
//
// The decision policy lives in the engine-free `query_driver_policy` unit, which
// the doctest suite pins against golden vectors captured from the GDScript
// implementation this class replaces.
class MMQueryDriver : public Node {
    GDCLASS(MMQueryDriver, Node)

public:
    MMQueryDriver();
    virtual ~MMQueryDriver();

    // One typed call per physics tick from the controller, after
    // `move_and_slide()`. Records history and runs the accumulator.
    void submit_capsule_state(
        const Vector3& p_position,
        const Vector3& p_velocity,
        double p_body_yaw,
        double p_aim_yaw,
        int64_t p_rotation_mode,
        const Vector3& p_target_velocity,
        bool p_intent_zero,
        double p_delta);

    // Presentation-only offset (design D8). Shipped values are 0/0: the applied
    // offset is identically zero and parity is exact.
    void set_offset_params(float p_translation_radius, float p_yaw_limit_deg);
    Dictionary get_offset_params() const;

    // Read surface (diagnostics and presentation consumers). The trajectory
    // getters build dictionaries on demand; they are never used per-frame.
    TypedArray<Dictionary> get_last_query() const;
    TypedArray<Dictionary> get_last_past() const;
    Transform3D get_last_query_transform() const { return _last_query_transform; }
    Dictionary get_last_snapshot() const;
    Dictionary get_last_query_snapshot() const;
    int64_t get_query_count() const { return _query_count; }
    // Last submitted zero-intent rest constraint (the corpus row reads it; the
    // property moved off MMCharacter into the driver).
    bool get_rest_class_constraint() const { return _last_rest_class_constraint; }
    String get_matched_clip() const { return _matched_clip; }
    double get_matched_time() const { return _matched_time; }
    String get_current_animation_name() const;
    double get_current_animation_time() const;
    Dictionary get_debug_blend_state() const;

    PackedFloat32Array get_raw_pose_sample() const;
    PackedFloat32Array get_raw_pose_sample_at(int64_t p_updates) const;
    PackedFloat32Array get_query_pose_sample() const;
    int64_t get_raw_pose_updates() const;
    int64_t get_query_pose_updates() const;

    // Fail-loud configuration resolution, exposed for the surface tests: one
    // message per missing reference, naming the piece. Empty when resolvable.
    static PackedStringArray configuration_issues(
        MMCharacter* p_character,
        AnimationTree* p_tree,
        Skeleton3D* p_skeleton,
        const StringName& p_blend_node_name = StringName(),
        const StringName& p_library_name = StringName());

    GETSET(MMCharacter*, character);
    GETSET(AnimationTree*, animation_tree);
    // Scene-assigned resolution names (D1): the AnimationNode name inside the
    // blend-tree graph and the AnimationTree library name. Empty by default;
    // resolved once at ready, never per frame.
    GETSET(StringName, blend_node_name);
    GETSET(StringName, library_name);
    // Proxy mode (design D7): a skeleton and a tree with no CharacterBody3D.
    GETSET(Skeleton3D*, skeleton);

    // Debug gate: the corpus snapshot is built only when this is on, so the
    // production path never builds a per-query dictionary (TD-009).
    GETSET(bool, record_query_snapshot, false);

    // Query Policy (change `externalize-query-policy`, design D1/D2): the
    // runtime-tunable policy numbers. Defaults equal the published constants in
    // `query_driver_policy.h`; validated and resolved ONCE at ready into
    // `_params` / `_policy.configure` (never read per frame).
    GETSET(double, query_rate_hz, mm_driver::QUERY_RATE_HZ);
    GETSET(PackedFloat64Array, past_point_ages, default_past_point_ages());
    GETSET(double, idle_bias_rest_speed, mm_driver::IDLE_BIAS_REST_SPEED);
    GETSET(double, turn_in_place_aim_rate_deg, mm_driver::TURN_IN_PLACE_AIM_RATE_DEG);
    GETSET(double, trajectory_acceleration, mm_driver::ACCELERATION);
    GETSET(double, trajectory_deceleration, mm_driver::DECELERATION);

protected:
    static void _bind_methods();
    void _notification(int p_what);

private:
    void _resolve_configuration();
    void _on_exit_tree();
    void _apply_policy(const mm_driver::QueryResult& p_result);
    void _submit_query(const mm_driver::QueryResult& p_result);
    void _apply_pose_bias(bool p_idle_bias, bool p_phase_lock, bool p_handoff_bias, bool p_tier_change_bias);
    void _update_tier_change_bias(bool p_tier_changed, bool p_intent_moving, double p_step);
    void _restore_transition_halflife();
    void _arm_startup_pose_snap();
    void _update_offset(const mm_driver::QueryResult& p_result, double p_delta);
    void _apply_offset_to_skeleton();
    bool _is_transitional_clip(const String& p_clip) const;
    void _on_query_result(const MMQueryOutput& p_output);
    void _capture_snapshot(const mm_driver::QueryResult& p_result);
    static std::vector<MMTrajectoryPoint> _to_trajectory_points(
        const std::vector<mm_driver::TrajectoryPoint>& p_points);
    static TypedArray<Dictionary> _to_dict_array(const std::vector<mm_driver::TrajectoryPoint>& p_points);
    void _collect_input_params();
    String _pose_sample_label() const;
    static AnimationNode* _find_named_node(AnimationNode* p_root, const StringName& p_name);

    mm_driver::QueryPolicy _policy;
    mm_driver::PolicyParams _params;
    mm_driver::OffsetState _offset;
    mm_driver::OffsetParams _offset_params;
    AnimationTree* _animation_tree = nullptr;
    AnimationNode* _motion_node = nullptr;
    Ref<MMAnimationLibrary> _library;
    Ref<MMFeature> _pose_feature;
    SkeletonState _proxy_pose;
    List<StringName> _mm_input_params;
    Transform3D _last_query_transform;
    Dictionary _last_snapshot;
    Dictionary _last_query_snapshot;
    String _matched_clip;
    double _matched_time = 0.0;
    int64_t _query_count = 0;
    // Zero-intent idle gate phase hold and the tier-change demotion window.
    double _idle_bias_time = 0.0;
    bool _tier_change_bias = false;
    double _tier_change_bias_time = 0.0;
    Vector3 _prev_intent_tail;
    bool _has_prev_intent_tail = false;
    // Startup pose snap (transition_halflife 0 until the first match blended).
    float _baked_pose_weight = 0.0f;
    double _configured_transition_halflife = 0.0;
    bool _startup_snap_armed = false;
    bool _startup_snap_restore = false;
    bool _last_rest_class_constraint = false;
    bool _configured = false;
};

#endif // MM_QUERY_DRIVER_H
