#ifndef MM_ANIMATION_NODE_H
#define MM_ANIMATION_NODE_H

#include "common.h"
#include "mm_animation_library.h"
#include "intent_delta.h"
#include "selection_decision.h"
#include "transition_carry_policy.h"

#include <godot_cpp/classes/animation_node_extension.hpp>


class MMAnimationNode : public AnimationNodeExtension {
    GDCLASS(MMAnimationNode, AnimationNodeExtension);

public:
    GETSET(StringName, library);
    GETSET(real_t, query_frequency, 2.0f)
    // Compatibility readback only (transition-authority D3): no transition effect.
    GETSET(real_t, transition_halflife, 0.1f)
    GETSET(real_t, playback_scale, 1.0f)
    // Zero-intent phase continuity: when the same clip is re-matched at a far
    // time, keep playing the current phase instead of re-seeking to it.
    GETSET(bool, phase_continuity, false)
    // Class-change transition hysteresis (KI-018): a challenger of a different
    // movement class must beat the current class's last query cost by this margin
    // for this many consecutive queries. Same-class phase corrections and intent
    // changes (sector/tier/start/stop) bypass the dwell.
    GETSET(bool, class_change_hysteresis, true)
    GETSET(real_t, class_change_cost_margin, 0.05f)
    GETSET(int, class_change_dwell, 2)
    GETSET(float, velocity_change_threshold, 50.0f)
    GETSET(float, facing_change_threshold, 0.5f)
    // Selection windows (change `externalize-query-policy`, design D3/D4):
    // runtime-authored data, defaults = the published constants. Custom
    // accessors because the setters validate loudly (non-finite/negative
    // rejected; cross-field rule take_commitment_seconds <
    // transition_handoff_seconds) and keep the last valid value.
    float transition_handoff_seconds{mm_selection::TRANSITION_CLIP_HANDOFF_SECONDS};
    float get_transition_handoff_seconds() const { return transition_handoff_seconds; }
    void set_transition_handoff_seconds(float p_value);
    float take_commitment_seconds{mm_selection::TAKE_COMMITMENT_SECONDS};
    float get_take_commitment_seconds() const { return take_commitment_seconds; }
    void set_take_commitment_seconds(float p_value);

    // Compatibility readback only (transition-authority D3): no transition effect.
    bool blending_enabled{true};
    bool get_blending_enabled() const;

    void set_blending_enabled(bool value);
    // Clears the weightless phase-carry history (teleport/respawn reset).
    void reset_phase_carry();

    // Diagnostics + phase source: the clip the mixer is actually showing and its
    // live playback time (the query time_match jitters and must not drive the
    // foot-lock phase).
    StringName get_current_animation_name() const { return _current_animation_info.name; }
    double get_current_animation_time() const { return _current_animation_info.time; }
    Dictionary get_debug_blend_state() const;
    // Read-only query diagnostics (change instrument-motion-matching-query). They
    // describe the last query that actually executed; early returns before the
    // library query leave them untouched.
    int64_t get_last_query_search_usec() const { return _last_query_search_usec; }
    int64_t get_last_query_total_usec() const { return _last_query_total_usec; }
    int get_last_query_path() const { return _last_query_path; }
    int get_last_query_candidate_count() const { return _last_query_candidate_count; }
    // Read-only selection-gate diagnostics (change pivot-command-flip-cadence-
    // trigger): the last deciding executed query's reason and arm verdict.
    // SELECTION_NOT_APPLICABLE before the first deciding query.
    int get_last_decision_reason() const { return _last_decision_reason; }
    bool get_last_decision_armed() const { return _last_decision_armed; }
    // Fork (fix-ki018-pose-seam-blend): monotonic serial of applied clip
    // transitions and whether the latest transition selected inertialization
    // (pose assembly reads the raw mixer pose after the mixer applies).
    int64_t get_inertialization_serial() const { return _inertialization_serial; }
    bool is_last_transition_inertialized() const { return _last_transition_inertialized; }
    // Read-only gap recorded at the latest accepted clip switch (negative
    // when unavailable): the character's gap-adaptive duration reads it.
    double get_last_transition_gap() const { return _last_transition_gap; }

    virtual PackedFloat32Array _process_animation_node(const PackedFloat64Array& p_playback_info, bool p_test_only);
    virtual Array _get_parameter_list() const override;
    virtual Variant _get_parameter_default_value(const StringName& p_parameter) const override;
    virtual bool _is_parameter_read_only(const StringName& p_parameter) const override;
    virtual String _get_caption() const override;
    virtual bool _has_filter() const override;

protected:
    void _validate_property(PropertyInfo& p_property) const;
    static void _bind_methods();

private:
    static Dictionary _output_to_dict(const MMQueryOutput& output);
    bool _should_force_query(const MMQueryInput* p_input, double p_delta_time) const;
    // Steady intent velocity in the character/aim-local frame (trajectory tail).
    Vector3 _intent_local_velocity(const MMQueryInput* p_input) const;
    // True when the intent sector/tier started, stopped or changed between queries.
    bool _intent_changed(const MMQueryInput* p_input) const;
    // Full intent delta of this query vs the previous one (start/stop/sector/tier).
    mm_intent::Delta _intent_delta(const MMQueryInput* p_input) const;
    struct AnimationInfo {
        StringName name;
        double length = -1;
        bool loop = false; // LOOP_LINEAR clip: time wraps instead of ending
        double time = 0.0;
        double delta = 0.0;
        bool seeked = false;
        bool is_external_seeking = false;
        int32_t role = mm_carry::ROLE_NONE;
    };

    // Weightless phase-carry history owned by the presentation matcher
    // (transition-authority, D1). Presentation-only state; never gameplay.
    mm_carry::State _phase_carry;
    bool _last_carry_active{false};
    StringName _last_carry_from;
    double _last_carry_time{0.0};
    AnimationInfo _current_animation_info;

    void _start_transition(const StringName p_animation, float p_time, double p_gap, int32_t p_role);
    // Wraps looping clips; clamps the others to their length.
    static void _wrap_time(AnimationInfo& p_info);
    // Distance between two times of a clip, the short way round for looping clips.
    static double _time_distance(const AnimationInfo& p_info, double p_a, double p_b);
    PackedFloat32Array _update_current_animation(bool p_test_only);

    MMQueryOutput _last_query_output;
    // Diagnostics of the last executed query (change instrument-motion-
    // matching-query). Kept next to the read-mostly query state so they share a
    // cache line; plain ints because the pipeline writes and reads them on the
    // main thread.
    int64_t _last_query_search_usec{0};
    int64_t _last_query_total_usec{0};
    int _last_query_path{mm_query_diag::CANDIDATES_NOT_APPLICABLE};
    int _last_query_candidate_count{mm_query_diag::CANDIDATES_NOT_APPLICABLE};
    int _last_decision_reason{mm_query_diag::SELECTION_NOT_APPLICABLE};
    bool _last_decision_armed{false};
    float _time_since_last_query{0.f};
    // Last query's class-change dwell progress and the intent it was evaluated for.
    int _class_change_dwell_count{0};
    // Role-scoped take-commitment cadence (design D1/D2): remaining seconds of
    // the window armed by an accepted command-flip-driven Steady->Steady
    // transition, the latch for a command flip that landed during a hold, and
    // the per-tick command-flip accumulate/consume latch. State accumulated
    // from the fixed-tick delta; the pure gate decides.
    double _take_commitment_time{0.0};
    bool _deferred_command_flip{false};
    bool _pending_command_flip{false};
    // Fork (fix-chaos-turn-leg-crossing, design D3): cached bone indices for the
    // current-pose lateral foot read (resolved once per rig; no per-query
    // string lookup). -1 when the rig exposes no foot bones.
    int32_t _current_foot_l_index{-1};
    int32_t _current_foot_r_index{-1};
    int32_t _current_foot_bone_count{-1};
    Vector3 _query_intent_velocity;
    bool _has_query_intent{false};
    // Seconds the current intent has stayed steady (reset on every intent
    // change and when the intent stops). Gates the KI-023 start/stop exclusion.
    double _steady_intent_time{0.0};

    Vector3 _prev_requested_velocity;
    float _prev_facing;
    // Phase offset of the last returned (warped) time, so the query can compare
    // against the unwarped playback phase.
    double _last_warp_offset{0.0};
    // Inertialization seam selection state (fork, fix-ki018-pose-seam-blend):
    // the serial advances on every accepted clip switch; the flag records
    // whether that switch used the existing inertialization filter.
    int64_t _inertialization_serial{0};
    bool _last_transition_inertialized{false};
    double _last_transition_gap{-1.0};
};

#endif // MM_ANIMATION_NODE_H
