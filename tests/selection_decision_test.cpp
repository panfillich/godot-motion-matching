// Selection-decision contract (design D4/D5, spec `Selection decision coverage`).
//
// Each TEST_CASE pins one rule of mm_selection::decide and, where a threshold is
// involved, its boundary on both sides. The suite must not encode the KI-023
// defect ("start wins the run tier"): the gate is fed costs and asserts its
// response, it never asserts which class the matcher should have picked.

#include "vendor/doctest.h"

#include "selection_decision.h"

using namespace mm_selection;

namespace {

// A different-class challenger that wins on cost, with the dwell still unmet.
DecisionInput different_class_input() {
    DecisionInput input;
    input.has_current_class = true;
    input.is_same_class = false;
    input.is_same_animation = false;
    input.is_same_time = false;
    input.incumbent_transitional = false;
    input.challenger_transitional = false;
    input.challenger_is_start = false;
    input.moving_intent = true;
    input.intent_changed = false;
    input.hysteresis_enabled = true;
    input.current_cost = 1.0f;
    input.challenger_cost = 0.5f;
    input.cost_margin = 0.05f;
    input.dwell_count = 0;
    input.dwell_required = 2;
    return input;
}

} // namespace

TEST_CASE("a first query without an incumbent transitions immediately") {
    DecisionInput input = different_class_input();
    input.has_current_class = false;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::ClassChange);
}

TEST_CASE("a same-class correction transitions without the class dwell") {
    DecisionInput input = different_class_input();
    input.is_same_class = true;
    input.is_same_animation = false;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::PhaseCorrection);
    CHECK(result.reason == Reason::PhaseCorrection);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("phase continuity keeps the clip the query already chose") {
    DecisionInput input = different_class_input();
    input.is_same_class = true;
    input.is_same_animation = true;
    input.is_same_time = false;
    input.phase_continuity = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("a same clip at a far time cross-fades when phase continuity is off") {
    DecisionInput input = different_class_input();
    input.is_same_class = true;
    input.is_same_animation = true;
    input.is_same_time = false;
    input.phase_continuity = false;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::PhaseCorrection);
}

TEST_CASE("hysteresis is bypassed when it is disabled") {
    DecisionInput input = different_class_input();
    input.hysteresis_enabled = false;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
}

TEST_CASE("the challenger must hold the margin for the whole dwell") {
    DecisionInput input = different_class_input();
    input.dwell_required = 3;

    const DecisionResult first = decide(input);
    CHECK(first.decision == Decision::Keep);
    CHECK(first.reason == Reason::HysteresisDwell);
    CHECK(first.dwell_count == 1);

    input.dwell_count = first.dwell_count;
    const DecisionResult second = decide(input);
    CHECK(second.decision == Decision::Keep);
    CHECK(second.dwell_count == 2);

    input.dwell_count = second.dwell_count;
    const DecisionResult third = decide(input);
    CHECK(third.decision == Decision::Transition);
    CHECK(third.reason == Reason::HysteresisSatisfied);
    CHECK(third.dwell_count == 3);
}

TEST_CASE("a challenger that misses the margin resets the dwell") {
    DecisionInput input = different_class_input();
    input.challenger_cost = 0.99f; // needs < 0.95 to win the 5 % margin
    input.dwell_count = 5;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("the margin boundary is exclusive") {
    DecisionInput input = different_class_input();
    input.dwell_required = 1;

    input.challenger_cost = 0.9499f;
    CHECK(decide(input).decision == Decision::Transition);

    input.challenger_cost = 0.95f; // exactly current * (1 - margin)
    input.dwell_count = 0;
    CHECK(decide(input).decision == Decision::Keep);

    input.challenger_cost = 0.9501f;
    input.dwell_count = 0;
    CHECK(decide(input).decision == Decision::Keep);
}

TEST_CASE("a zero incumbent cost counts as a win regardless of the margin") {
    DecisionInput input = different_class_input();
    input.current_cost = 0.0f;
    input.challenger_cost = 100.0f;
    input.dwell_required = 1;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
}

TEST_CASE("an intent change bypasses the dwell immediately") {
    DecisionInput input = different_class_input();
    input.intent_changed = true;
    input.dwell_required = 10;
    input.dwell_count = 4;
    input.challenger_cost = 5.0f; // would lose on cost; the bypass wins

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::IntentChangeBypass);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("steady hold rejects a transitional challenger under moving intent") {
    DecisionInput input = different_class_input();
    input.challenger_transitional = true; // idle / start / stop
    input.dwell_required = 1;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::SteadyHoldTransitionalChallenger);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("an intent change lifts the steady hold") {
    DecisionInput input = different_class_input();
    input.challenger_transitional = true;
    input.intent_changed = true;
    input.dwell_required = 1;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
}

TEST_CASE("a transitional incumbent does not lock a transitional challenger") {
    DecisionInput input = different_class_input();
    input.incumbent_transitional = true;
    input.challenger_transitional = true;
    input.dwell_required = 5;
    input.dwell_count = 2;
    input.challenger_cost = 9.0f; // loses on cost; the bypass wins anyway

    // The steady hold cannot lock a transitional incumbent, and the hysteresis
    // branch is skipped entirely by the transitional-incumbent bypass, so the
    // challenger transitions and the dwell is left untouched.
    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.dwell_count == 2);
}

TEST_CASE("zero intent rejects a start take") {
    DecisionInput input = different_class_input();
    input.moving_intent = false;
    input.challenger_is_start = true;
    input.dwell_required = 1;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::ZeroIntentStart);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("zero intent still allows a non-start challenger") {
    DecisionInput input = different_class_input();
    input.moving_intent = false;
    input.challenger_is_start = false;
    input.dwell_required = 1;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
}

TEST_CASE("a transitional incumbent is bypassed only under moving intent") {
    DecisionInput input = different_class_input();
    input.incumbent_transitional = true;
    input.dwell_required = 10;
    input.dwell_count = 3;

    // Moving intent: the bypass skips the hysteresis branch and, importantly,
    // leaves the dwell counter untouched.
    const DecisionResult moving = decide(input);
    CHECK(moving.decision == Decision::Transition);
    CHECK(moving.dwell_count == 3);

    // Zero intent: the idle hold keeps the gate, so the dwell applies.
    input.moving_intent = false;
    input.challenger_cost = 0.99f;
    const DecisionResult still = decide(input);
    CHECK(still.decision == Decision::Keep);
    CHECK(still.dwell_count == 0);
}

TEST_CASE("a keep from the same-class path clears the dwell") {
    DecisionInput input = different_class_input();
    input.is_same_class = true;
    input.is_same_animation = true;
    input.is_same_time = true;
    input.dwell_count = 7;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.dwell_count == 0);
}

// --- Zero-intent rest-class constraint (design D1) -------------------------

namespace {

// Settled zero intent with the stop take as the incumbent and the rest-class
// (idle) challenger: exactly the KI-031 state. The idle pose is more expensive
// than the stop take, so a cost-margin-only gate would keep the stop take.
DecisionInput rest_constrained_input() {
    DecisionInput input = different_class_input();
    input.moving_intent = false;
    input.incumbent_transitional = true;
    input.challenger_transitional = true;
    input.challenger_is_rest = true;
    input.rest_class_constraint = true;
    input.current_cost = 0.00153f;
    input.challenger_cost = 0.00200f;
    input.dwell_required = 2;
    return input;
}

} // namespace

TEST_CASE("the rest filter admits only the rest class") {
    const RestClassFilter filter = rest_class_filter(
        {"walk", "idle", "stop", "idle"},
        "idle");

    CHECK(filter.candidate_count == 2);
    CHECK(filter.admitted_indices.size() == 2);
    if (filter.admitted_indices.size() == 2) {
        CHECK(filter.admitted_indices[0] == 1);
        CHECK(filter.admitted_indices[1] == 3);
    }
}

TEST_CASE("the rest filter reports an empty set when the library has no rest clip") {
    const RestClassFilter filter = rest_class_filter(
        {"walk", "stop"},
        "idle");

    CHECK(filter.candidate_count == 0);
    CHECK(filter.admitted_indices.empty());

    const RestClassFilter empty = rest_class_filter({}, "idle");
    CHECK(empty.candidate_count == 0);
}

TEST_CASE("the rest constraint forces the idle challenger despite the cost and dwell") {
    const DecisionInput input = rest_constrained_input();

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::RestClassBypass);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("the same settled input without the constraint keeps the stop take") {
    DecisionInput input = rest_constrained_input();
    input.rest_class_constraint = false;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::HysteresisDwell);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("a same-class rest correction stays a phase correction under the constraint") {
    DecisionInput input = rest_constrained_input();
    input.is_same_class = true;
    input.is_same_animation = false;
    input.challenger_cost = 0.5f;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::PhaseCorrection);
    CHECK(result.reason == Reason::PhaseCorrection);
}

TEST_CASE("the constraint does not force a non-rest challenger") {
    DecisionInput input = rest_constrained_input();
    input.challenger_is_rest = false;
    input.challenger_transitional = false;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::HysteresisDwell);
}

// --- KI-023 steady-hold transition-take exclusion -------------------------

TEST_CASE("a transition take is excluded once a steady move outlives the handoff") {
    SteadyIntentInput input;
    input.moving_intent = true;
    input.steady_intent_seconds = 0.5f;
    input.handoff_seconds = 0.5f;

    CHECK(exclude_transition_clips(input));
}

TEST_CASE("the handoff boundary is inclusive and the tick before is not") {
    SteadyIntentInput input;
    input.moving_intent = true;
    input.handoff_seconds = 0.5f;

    input.steady_intent_seconds = 0.4999f;
    CHECK_FALSE(exclude_transition_clips(input));

    input.steady_intent_seconds = 0.5f;
    CHECK(exclude_transition_clips(input));
}

TEST_CASE("a fresh start from rest keeps the transition take selectable") {
    SteadyIntentInput input;
    input.moving_intent = true;
    input.steady_intent_seconds = 0.0f; // timer reset by the start-from-rest

    CHECK_FALSE(exclude_transition_clips(input));
}

TEST_CASE("a sector change while already moving stays excluded") {
    // The node does not reset the steady clock on a sector/tier change, so the
    // timer is still past the handoff and the start take stays excluded.
    SteadyIntentInput input;
    input.moving_intent = true;
    input.steady_intent_seconds = 2.0f;
    input.handoff_seconds = 0.5f;

    CHECK(exclude_transition_clips(input));
}

TEST_CASE("a stopped intent keeps the stop take selectable") {
    SteadyIntentInput input;
    input.moving_intent = false;
    input.steady_intent_seconds = 2.0f;

    CHECK_FALSE(exclude_transition_clips(input));
}

// --- Class/role predicate and steady-hold mask (D8/TD-009, D9) -------------

TEST_CASE("class_role classifies the exact rest and transition names") {
    CHECK(class_role(nullptr) == ClassRole::None);
    CHECK(class_role("") == ClassRole::None);
    CHECK(class_role("idle") == ClassRole::Rest);
    CHECK(class_role("start") == ClassRole::Transition);
    CHECK(class_role("stop") == ClassRole::Transition);
}

TEST_CASE("class_role classifies one-shot family prefixes and every variant") {
    for (const char* name : {
             "turn", "turn_l", "turn_r", "pivot", "pivot_l_180",
             "spin", "spin_l", "reface", "reface_l", "gait",
             "gait_walk_run"}) {
        CAPTURE(name);
        CHECK(class_role(name) == ClassRole::OneShot);
    }
}

TEST_CASE("class_role defaults gait and unknown classes to steady") {
    for (const char* name : {
             "walk", "run", "sprint", "strafe_l", "run_backpedal",
             "unknown_future_class"}) {
        CAPTURE(name);
        CHECK(class_role(name) == ClassRole::Steady);
    }
}

TEST_CASE("steady_hold_excluded excludes every role except Steady") {
    CHECK(steady_hold_excluded(ClassRole::None));
    CHECK(steady_hold_excluded(ClassRole::Rest));
    CHECK(steady_hold_excluded(ClassRole::Transition));
    CHECK(steady_hold_excluded(ClassRole::OneShot));
    CHECK_FALSE(steady_hold_excluded(ClassRole::Steady));
}

TEST_CASE("is_transitional_role keeps the unchanged None/Rest/Transition set") {
    CHECK(is_transitional_role(ClassRole::None));
    CHECK(is_transitional_role(ClassRole::Rest));
    CHECK(is_transitional_role(ClassRole::Transition));
    CHECK_FALSE(is_transitional_role(ClassRole::OneShot));
    CHECK_FALSE(is_transitional_role(ClassRole::Steady));
}

TEST_CASE("steady_hold_filter admits only Steady roles by index") {
    const std::vector<ClassRole> roles = {
        ClassRole::Steady,
        ClassRole::Rest,
        ClassRole::OneShot,
        ClassRole::Transition,
        ClassRole::None,
        ClassRole::Steady,
    };
    const SteadyHoldFilter filter = steady_hold_filter(roles);

    CHECK(filter.candidate_count == 2);
    CHECK(filter.admitted_indices.size() == 2);
    if (filter.admitted_indices.size() == 2) {
        CHECK(filter.admitted_indices[0] == 0);
        CHECK(filter.admitted_indices[1] == 5);
    }
}

TEST_CASE("steady_hold_filter counts zero when every role is excluded") {
    const SteadyHoldFilter filter = steady_hold_filter(
        {ClassRole::Rest, ClassRole::Transition, ClassRole::OneShot, ClassRole::None});

    CHECK(filter.candidate_count == 0);
    CHECK(filter.admitted_indices.empty());
}

TEST_CASE("steady_hold_filter counts zero on an empty role vector") {
    const SteadyHoldFilter filter = steady_hold_filter({});

    CHECK(filter.candidate_count == 0);
    CHECK(filter.admitted_indices.empty());
}