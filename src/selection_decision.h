#ifndef MM_SELECTION_DECISION_H
#define MM_SELECTION_DECISION_H

#include <string>
#include <vector>

// Godot-free decision gate (fork extraction, design D4).
//
// The moving-selection decision used to live inline in
// MMAnimationNode::_process_animation_node, entangled with AnimationTree and the
// mixer, so no unit test could reach it. This unit keeps the exact evaluation
// order of that block:
//
//   1. phase-continuity same-time forcing;
//   2. transitional-challenger steady-hold block;
//   3. zero-intent start block;
//   4. class hysteresis with the dwell counter and the transitional-incumbent
//      bypass, including the original dwell-reset branch order.
//
// Nothing here includes a Godot header: the input and the result are POD, so the
// test target builds without the engine.

namespace mm_selection {

enum class Decision {
    Keep = 0,            // stay on the current clip
    PhaseCorrection = 1, // same class, different time: transition without dwell
    Transition = 2,      // different class: transition
};

// Why the gate returned its decision. Diagnostic only: the node treats
// Keep as "do nothing" and both other values as "start a transition".
enum class Reason {
    None = 0,
    PhaseCorrection,
    ClassChange,
    IntentChangeBypass,
    HysteresisDwell,
    HysteresisSatisfied,
    SteadyHoldTransitionalChallenger,
    ZeroIntentStart,
    RestClassBypass,
    TakeCommitment,
    OrderDeferral,
    OrderRetime,
};

struct DecisionInput {
    // Query result vs the last accepted query.
    bool has_current_class = false;
    bool is_same_class = false;
    bool is_same_animation = false;
    // Raw time proximity of the query time to the live phase, before the
    // phase-continuity forcing is applied.
    bool is_same_time = false;
    bool phase_continuity = false;
    // Class roles.
    bool incumbent_transitional = false;
    bool challenger_transitional = false;
    bool challenger_is_start = false;
    // Intent.
    bool moving_intent = false;
    bool intent_changed = false;
    // Command-truth trigger basis: the command-level direction flip consumed
    // by this query (presentation-side take selection only). A tier-only
    // intent_changed (accel/decel ramp, pure tier change) leaves this false.
    bool command_flip = false;
    // Hysteresis configuration and state.
    bool hysteresis_enabled = true;
    float current_cost = 0.0f;
    float challenger_cost = 0.0f;
    float cost_margin = 0.05f;
    int dwell_count = 0;
    int dwell_required = 2;
    // Zero-intent rest constraint (design D1): the query was restricted to the
    // rest class and the challenger belongs to it. While these are true and the
    // incumbent is a different class, the gate forces the rest transition
    // regardless of cost margin/dwell, because a non-looping stop take must not
    // remain the resting clip.
    bool rest_class_constraint = false;
    bool challenger_is_rest = false;
    // Role-scoped take-commitment cadence (design D1/D2): an accepted
    // command-flip-driven Steady->Steady transition arms a node-owned clock;
    // while it is active a moving Steady->Steady class challenge that is itself
    // command-flip-driven (live command_flip or latched deferred_command_flip)
    // is held, and a command flip that lands during the hold is latched for the
    // first query after expiry. A cost-driven challenger under stable intent
    // and a tier-only intent change are never held. No settling sample exists:
    // every query inside the window sees the window active.
    bool commitment_active = false;
    bool incumbent_steady = false;
    bool challenger_steady = false;
    bool deferred_command_flip = false;
    // Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 1): the accepted
    // challenger's lateral foot order at the candidate target time opposes the
    // incumbent pose's order. The node decodes both from the pose channels
    // (current: the raw query pose; challenger: the baked bone feature); the
    // gate stays pure.
    bool order_opposed = false;
    // A same-order candidate phase exists in the current query's candidate set,
    // so deferring the accepted transition can resolve (never a permanent hold).
    bool order_deferral_available = false;
    // Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 2): the challenger
    // target pose's lateral order matches the incumbent order now but inverts
    // inside the stability window (it is about to cross the midline).
    bool order_target_inverts = false;
    // The matched take contains an order-stable same-order target phase the
    // node can re-time the accepted transition to.
    bool order_retime_available = false;
};

struct DecisionResult {
    Decision decision = Decision::Transition;
    Reason reason = Reason::None;
    // Dwell progress to store back: incremented, cleared or left untouched
    // exactly as the original branches did.
    int dwell_count = 0;
    // True when the accepted Transition must arm the commitment window.
    bool arm_commitment = false;
    // Latch to store back: set by a hold, persists across non-transition
    // decisions while the intent is moving, cleared on consumption or any
    // accepted transition.
    bool deferred_command_flip = false;
    // Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 2): the accepted
    // transition must use the order-stable same-order target time the node
    // resolves for the matched take.
    bool retime_target_order = false;
};

// Pure function: same inputs, same result, no globals, no engine.
DecisionResult decide(const DecisionInput& p_input);

// Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 1): lateral foot
// order from two foot X coordinates in one body-yaw frame. +1 when foot_l is on
// the +X side of foot_r, -1 when the opposite, 0 when the feet coincide or a
// coordinate is non-finite. No deadband constant.
int lateral_order(float p_foot_l_x, float p_foot_r_x);
// True when both lateral orders are defined and disagree.
bool lateral_order_opposed(
    float p_current_left_x, float p_current_right_x,
    float p_challenger_left_x, float p_challenger_right_x);

// KI-023 steady-hold handoff: the start handoff window. A one-shot transition
// take (start/stop) is selectable only inside this window after the intent
// becomes non-zero; after it elapses the steady hold must promote to the looping
// class, so the query excludes the transition takes (see MMQueryInput).
constexpr float TRANSITION_CLIP_HANDOFF_SECONDS = 0.5f;

// Role-scoped take-commitment cadence (design D1): after an accepted
// sector-driven Steady->Steady class transition the node owns a clock of this
// many seconds during which another sector-driven moving Steady->Steady class
// challenge is held. 0.3 s is longer than the longest rapid-series phase
// (220 ms) and shorter than the 0.5 s handoff window. Superseded as a compiled
// binding by roadmap phase 3 / TD_0015 (change `externalize-query-policy`): the
// constant stays as the published default of the `MMAnimationNode`
// `take_commitment_seconds` property, the ordering invariant
// `take_commitment_seconds < transition_handoff_seconds` is validated on the
// node setters, and the project authors both windows in
// `scripts/tools/query_policy.gd`.
constexpr float TAKE_COMMITMENT_SECONDS = 0.3f;

// Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 2): the window the
// accepted target pose's lateral foot order must hold after a switch. Not a new
// gate threshold: it is the already-published default inertialization blend
// duration on MMCharacter (0.2 s at the 60 Hz physics tick). This is one of
// three copies of the same 0.2 s blend window that must stay in sync when the
// blend is re-authored: (1) here (ORDER_STABLE_WINDOW_SECONDS), (2)
// mm_inertialization::DEFAULT_BLEND_TIME in inertialization_policy.h (the
// MMCharacter inertialization blend default), and (3) the pin suite's 12-tick
// switch-window docstring in scripts/tests/integration/test_turn_leg_crossing.gd.
constexpr float ORDER_STABLE_WINDOW_SECONDS = 0.2f;

struct SteadyIntentInput {
    bool moving_intent = false;
    // Seconds the current *moving* hold has lasted since the last start-from-rest
    // (a sector/tier change while already moving does not restart it, so the
    // transition takes stay excluded through direction changes).
    float steady_intent_seconds = 0.0f;
    float handoff_seconds = TRANSITION_CLIP_HANDOFF_SECONDS;
};

// True once a steady moving intent has outlived the handoff window: the query
// must then ignore the one-shot transition takes.
bool exclude_transition_clips(const SteadyIntentInput& p_input);

// Movement-class role (D8/TD-009 class/role table). Roles are authored data in
// the library (serialized per animation); this enum is the shared vocabulary
// between the bake tooling and the fork. The steady mask and the transitional
// flags intentionally diverge on OneShot (D9): one-shots are transition takes,
// not steady candidates.
enum class ClassRole {
    None = 0,   // unclassified / absent role
    Rest,       // the zero-intent resting pose family
    Transition, // entry/exit takes between rest and locomotion
    OneShot,    // one-shot take families (all variants)
    Steady,     // looping locomotion and unknown authored classes (admitted)
};

// Zero-intent rest-role candidate filter (design D1). The library builds the
// per-animation role mask once per constrained query, so the filter and the
// empty-set behavior are unit-tested with the decision instead of inside the
// Godot library. The returned indices are the positions whose authored role is
// Rest; candidate_count is zero when the library has no Rest-role clip.
struct RestClassFilter {
    std::vector<int> admitted_indices;
    int candidate_count = 0;
};

RestClassFilter rest_class_filter(const std::vector<ClassRole>& p_roles);

// True for None/Rest/Transition/OneShot: the steady-hold mask exclusion set
// (only Steady poses are candidates during a steady hold).
bool steady_hold_excluded(ClassRole p_role);
// True for None/Rest/Transition only: the unchanged transitional-flag set
// consumed by the decision gate, driver handoff bias and node phase helper.
bool is_transitional_role(ClassRole p_role);

struct SteadyHoldFilter {
    std::vector<int> admitted_indices;
    int candidate_count = 0;
};

SteadyHoldFilter steady_hold_filter(const std::vector<ClassRole>& p_roles);

} // namespace mm_selection

#endif // MM_SELECTION_DECISION_H