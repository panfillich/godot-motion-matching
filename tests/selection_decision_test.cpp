// Selection-decision contract (design D4/D5, spec `Selection decision coverage`).
//
// Each TEST_CASE pins one rule of mm_selection::decide and, where a threshold is
// involved, its boundary on both sides. The suite must not encode the KI-023
// defect ("start wins the run tier"): the gate is fed costs and asserts its
// response, it never asserts which class the matcher should have picked.

#include "vendor/doctest.h"

#include "selection_decision.h"

#include <cmath>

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

TEST_CASE("the rest filter admits only Rest roles") {
    const RestClassFilter filter = rest_class_filter({
        ClassRole::Steady,
        ClassRole::Rest,
        ClassRole::Transition,
        ClassRole::Rest,
    });

    CHECK(filter.candidate_count == 2);
    CHECK(filter.admitted_indices.size() == 2);
    if (filter.admitted_indices.size() == 2) {
        CHECK(filter.admitted_indices[0] == 1);
        CHECK(filter.admitted_indices[1] == 3);
    }
}

TEST_CASE("the rest filter reports an empty set when the library has no Rest role") {
    const RestClassFilter filter = rest_class_filter({
        ClassRole::Steady,
        ClassRole::Transition,
        ClassRole::OneShot,
        ClassRole::None,
    });

    CHECK(filter.candidate_count == 0);
    CHECK(filter.admitted_indices.empty());

    const RestClassFilter empty = rest_class_filter({});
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

// --- Role predicates and steady-hold mask (D8/TD-009, D9) ------------------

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

// --- Role-scoped take-commitment cadence (design D1/D2) --------------------

namespace {

// A moving Steady->Steady class challenge inside an active commitment window.
DecisionInput committed_take_input() {
    DecisionInput input = different_class_input();
    input.commitment_active = true;
    input.incumbent_steady = true;
    input.challenger_steady = true;
    input.deferred_command_flip = false;
    return input;
}

} // namespace

TEST_CASE("the take commitment window is the named 0.3 s constant") {
    CHECK(TAKE_COMMITMENT_SECONDS == doctest::Approx(0.3));
}

TEST_CASE("hold fires on a live command flip inside the window") {
    DecisionInput input = committed_take_input();
    input.intent_changed = true;
    input.command_flip = true;
    input.dwell_count = 5;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::TakeCommitment);
    CHECK(result.dwell_count == 0);
    CHECK_FALSE(result.arm_commitment);
    CHECK(result.deferred_command_flip); // command flip latched during the hold
}

TEST_CASE("hold does not fire on a tier-only change inside the window") {
    DecisionInput input = committed_take_input();
    input.intent_changed = true;
    input.command_flip = false;
    input.deferred_command_flip = false;
    input.dwell_count = 5;
    input.dwell_required = 100;

    const DecisionResult active = decide(input);
    input.commitment_active = false;
    const DecisionResult inactive = decide(input);
    CHECK(active.decision == Decision::Transition);
    CHECK(active.reason == Reason::IntentChangeBypass); // branch 5 bypass is frozen
    CHECK(active.reason != Reason::TakeCommitment);
    CHECK(active.decision == inactive.decision);
    CHECK(active.reason == inactive.reason);
    CHECK(active.dwell_count == inactive.dwell_count);
    CHECK_FALSE(active.arm_commitment); // tier-only acceptance arms nothing
    CHECK_FALSE(inactive.arm_commitment);
}

TEST_CASE("hold does not fire on a cost-driven challenger inside the window") {
    DecisionInput input = committed_take_input();
    input.intent_changed = false;
    input.dwell_required = 100;

    // The cost-driven challenger is kept by hysteresis while the window is
    // active; the result must be exactly what commitment_active=false returns.
    const DecisionResult active = decide(input);
    input.commitment_active = false;
    const DecisionResult inactive = decide(input);
    CHECK(active.decision == Decision::Keep);
    CHECK(active.reason == Reason::HysteresisDwell);
    CHECK(active.reason != Reason::TakeCommitment);
    CHECK(active.decision == inactive.decision);
    CHECK(active.reason == inactive.reason);
    CHECK(active.dwell_count == inactive.dwell_count);
    CHECK(active.deferred_command_flip == inactive.deferred_command_flip);
    CHECK_FALSE(active.deferred_command_flip);

    // When the dwell completes inside the active window, the transition also
    // matches the commitment-inactive result (same decision, reason and arming).
    input.commitment_active = true;
    input.dwell_count = 1;
    input.dwell_required = 2;
    const DecisionResult active_win = decide(input);
    input.commitment_active = false;
    const DecisionResult inactive_win = decide(input);
    CHECK(active_win.decision == Decision::Transition);
    CHECK(active_win.decision == inactive_win.decision);
    CHECK(active_win.reason == inactive_win.reason);
    CHECK(active_win.arm_commitment == inactive_win.arm_commitment);
}

TEST_CASE("hold fires on a latched command flip with a quiet current query") {
    DecisionInput input = committed_take_input();
    input.intent_changed = false;
    input.command_flip = false;
    input.deferred_command_flip = true;
    input.dwell_count = 5;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::TakeCommitment);
    CHECK(result.dwell_count == 0);
    CHECK_FALSE(result.arm_commitment);
    CHECK(result.deferred_command_flip);
}

TEST_CASE("an inactive commitment window passes a command flip through and re-arms") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.intent_changed = true;
    input.command_flip = true;
    input.deferred_command_flip = false;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::IntentChangeBypass);
    CHECK(result.arm_commitment); // the command-flip-driven acceptance re-arms the window
    CHECK(result.dwell_count == 0);
}

TEST_CASE("an inactive commitment window lets the steady-to-steady take transition") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.intent_changed = true;
    input.dwell_required = 10;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::IntentChangeBypass);
}

TEST_CASE("zero intent bypasses the commitment hold") {
    DecisionInput input = committed_take_input();
    input.moving_intent = false;
    input.intent_changed = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::IntentChangeBypass);
}

TEST_CASE("the rest bypass takes precedence over the commitment hold") {
    DecisionInput input = committed_take_input();
    input.moving_intent = false;
    input.rest_class_constraint = true;
    input.challenger_is_rest = true;
    input.challenger_transitional = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::RestClassBypass);
}

TEST_CASE("a non-steady incumbent never holds the challenger") {
    DecisionInput input = committed_take_input();
    input.incumbent_steady = false;
    input.incumbent_transitional = true; // handoff path bypasses hysteresis too
    input.intent_changed = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::ClassChange);
}

TEST_CASE("a non-steady challenger is never held by the commitment window") {
    DecisionInput input = committed_take_input();
    input.challenger_steady = false;
    input.challenger_transitional = true; // stop/idle challenger under moving intent
    input.intent_changed = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::IntentChangeBypass);
}

TEST_CASE("a same-class correction is not held by the commitment window") {
    DecisionInput input = committed_take_input();
    input.is_same_class = true;
    input.is_same_animation = false;
    input.intent_changed = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::PhaseCorrection);
    CHECK(result.reason == Reason::PhaseCorrection);
    CHECK_FALSE(result.arm_commitment);
}

TEST_CASE("a command-flip-driven commitment hold resets dwell progress") {
    DecisionInput input = committed_take_input();
    input.intent_changed = true;
    input.command_flip = true;
    input.dwell_count = 7;
    input.dwell_required = 100;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::TakeCommitment);
    CHECK(result.dwell_count == 0);
}

TEST_CASE("arming happens only on an accepted command-flip-driven moving steady-to-steady class transition") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.intent_changed = true;
    input.command_flip = true;
    input.dwell_required = 1;

    const DecisionResult accepted = decide(input);
    CHECK(accepted.decision == Decision::Transition);
    CHECK(accepted.reason == Reason::IntentChangeBypass);
    CHECK(accepted.arm_commitment);
    CHECK_FALSE(accepted.deferred_command_flip);

    DecisionInput not_moving = input;
    not_moving.moving_intent = false;
    CHECK_FALSE(decide(not_moving).arm_commitment);

    DecisionInput non_steady_incumbent = input;
    non_steady_incumbent.incumbent_steady = false;
    CHECK_FALSE(decide(non_steady_incumbent).arm_commitment);

    DecisionInput non_steady_challenger = input;
    non_steady_challenger.challenger_steady = false;
    CHECK_FALSE(decide(non_steady_challenger).arm_commitment);

    DecisionInput held = committed_take_input();
    held.intent_changed = true;
    held.command_flip = true;
    const DecisionResult kept = decide(held);
    CHECK(kept.decision == Decision::Keep);
    CHECK(kept.reason == Reason::TakeCommitment);
    CHECK_FALSE(kept.arm_commitment);

    DecisionInput phase = committed_take_input();
    phase.is_same_class = true;
    phase.is_same_animation = false;
    phase.intent_changed = true;
    phase.command_flip = true;
    const DecisionResult correction = decide(phase);
    CHECK(correction.decision == Decision::PhaseCorrection);
    CHECK_FALSE(correction.arm_commitment);
}

TEST_CASE("arm requires a command-flip-driven acceptance") {
    // Cost-driven acceptance: hysteresis accepts, but nothing arms.
    DecisionInput cost = committed_take_input();
    cost.commitment_active = false;
    cost.intent_changed = false;
    cost.command_flip = false;
    cost.deferred_command_flip = false;
    cost.dwell_required = 1;
    const DecisionResult cost_accept = decide(cost);
    CHECK(cost_accept.decision == Decision::Transition);
    CHECK(cost_accept.reason == Reason::HysteresisSatisfied);
    CHECK_FALSE(cost_accept.arm_commitment);

    // Tier-only acceptance: branch 5 bypasses the dwell, but nothing arms.
    DecisionInput tier = cost;
    tier.intent_changed = true;
    tier.command_flip = false;
    const DecisionResult tier_accept = decide(tier);
    CHECK(tier_accept.decision == Decision::Transition);
    CHECK(tier_accept.reason == Reason::IntentChangeBypass);
    CHECK_FALSE(tier_accept.arm_commitment);

    // Live command-flip-driven acceptance arms.
    DecisionInput flip = tier;
    flip.command_flip = true;
    const DecisionResult flip_accept = decide(flip);
    CHECK(flip_accept.decision == Decision::Transition);
    CHECK(flip_accept.arm_commitment);

    // Latched command flip at expiry arms.
    DecisionInput latched = cost;
    latched.deferred_command_flip = true;
    const DecisionResult latched_accept = decide(latched);
    CHECK(latched_accept.decision == Decision::Transition);
    CHECK(latched_accept.reason == Reason::IntentChangeBypass);
    CHECK(latched_accept.arm_commitment);
}

TEST_CASE("the deferred command-flip latch sets, persists across holds and keeps while active") {
    DecisionInput input = committed_take_input();
    input.intent_changed = true;
    input.command_flip = true;
    const DecisionResult held = decide(input);
    CHECK(held.decision == Decision::Keep);
    CHECK(held.deferred_command_flip);

    // A later hold with no new command flip carries the latched flag forward.
    input.intent_changed = false;
    input.command_flip = false;
    input.deferred_command_flip = held.deferred_command_flip;
    const DecisionResult second_hold = decide(input);
    CHECK(second_hold.decision == Decision::Keep);
    CHECK(second_hold.deferred_command_flip);

    // A Keep inside the active window with no hold (same animation and time)
    // keeps the latch too.
    DecisionInput same_clip = committed_take_input();
    same_clip.is_same_class = true;
    same_clip.is_same_animation = true;
    same_clip.is_same_time = true;
    same_clip.deferred_command_flip = true;
    const DecisionResult kept = decide(same_clip);
    CHECK(kept.decision == Decision::Keep);
    CHECK(kept.deferred_command_flip);
}

TEST_CASE("the deferred latch is consumed as an intent bypass once the window expires") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.deferred_command_flip = true;
    input.intent_changed = false;
    input.dwell_required = 100;
    input.dwell_count = 4;
    input.challenger_cost = 9.0f; // would lose on cost; the latched bypass wins

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::IntentChangeBypass);
    CHECK(result.dwell_count == 0);
    CHECK_FALSE(result.deferred_command_flip);

    // With no latch left the next query falls back to the normal hysteresis.
    input.deferred_command_flip = result.deferred_command_flip;
    input.dwell_count = 0;
    const DecisionResult next = decide(input);
    CHECK(next.decision == Decision::Keep);
    CHECK(next.reason == Reason::HysteresisDwell);
}

TEST_CASE("a hold latch persists across an inactive same-class Keep until the steady transition consumes it") {
    // A command flip during an active hold sets the latch.
    DecisionInput held_flip = committed_take_input();
    held_flip.intent_changed = true;
    held_flip.command_flip = true;
    const DecisionResult held = decide(held_flip);
    CHECK(held.decision == Decision::Keep);
    CHECK(held.reason == Reason::TakeCommitment);
    CHECK(held.deferred_command_flip);

    // After the window expires a same-class Keep must not swallow the latch.
    DecisionInput same_class = committed_take_input();
    same_class.commitment_active = false;
    same_class.is_same_class = true;
    same_class.is_same_animation = true;
    same_class.is_same_time = true;
    same_class.deferred_command_flip = held.deferred_command_flip;
    const DecisionResult kept = decide(same_class);
    CHECK(kept.decision == Decision::Keep);
    CHECK(kept.deferred_command_flip);

    // The next class-different query consumes the pending flip through the
    // frozen intent bypass, arms the window and clears the latch.
    DecisionInput accepted = committed_take_input();
    accepted.commitment_active = false;
    accepted.dwell_count = 4;
    accepted.dwell_required = 100;
    accepted.deferred_command_flip = kept.deferred_command_flip;
    const DecisionResult transition = decide(accepted);
    CHECK(transition.decision == Decision::Transition);
    CHECK(transition.reason == Reason::IntentChangeBypass);
    CHECK(transition.arm_commitment);
    CHECK_FALSE(transition.deferred_command_flip);

    // The following live command flip inside the armed window is held.
    DecisionInput flip = committed_take_input();
    flip.commitment_active = true;
    flip.intent_changed = true;
    flip.command_flip = true;
    const DecisionResult held_again = decide(flip);
    CHECK(held_again.decision == Decision::Keep);
    CHECK(held_again.reason == Reason::TakeCommitment);
    CHECK(held_again.deferred_command_flip);
}

TEST_CASE("a non-moving intent drops a pending command-flip latch") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.moving_intent = false;
    input.deferred_command_flip = true;
    const DecisionResult result = decide(input);
    CHECK_FALSE(result.deferred_command_flip);
}

TEST_CASE("expiry acceptance holds the following live command flip through the window") {
    DecisionInput expiry = committed_take_input();
    expiry.commitment_active = false;
    expiry.deferred_command_flip = true;
    const DecisionResult accepted = decide(expiry);
    CHECK(accepted.decision == Decision::Transition);
    CHECK(accepted.reason == Reason::IntentChangeBypass);
    CHECK(accepted.arm_commitment);
    CHECK_FALSE(accepted.deferred_command_flip);

    DecisionInput flip = committed_take_input();
    flip.commitment_active = true;
    flip.intent_changed = true;
    flip.command_flip = true;
    flip.deferred_command_flip = accepted.deferred_command_flip;
    const DecisionResult held = decide(flip);
    CHECK(held.decision == Decision::Keep);
    CHECK(held.reason == Reason::TakeCommitment);
    CHECK(held.arm_commitment == false);
    CHECK(held.deferred_command_flip);

    // The latched flip stays held on subsequent in-window queries until expiry.
    DecisionInput quiet = committed_take_input();
    quiet.commitment_active = true;
    quiet.deferred_command_flip = held.deferred_command_flip;
    const DecisionResult still_held = decide(quiet);
    CHECK(still_held.decision == Decision::Keep);
    CHECK(still_held.reason == Reason::TakeCommitment);
    CHECK(still_held.deferred_command_flip);

    DecisionInput after_expiry = committed_take_input();
    after_expiry.commitment_active = false;
    after_expiry.deferred_command_flip = still_held.deferred_command_flip;
    const DecisionResult final_transition = decide(after_expiry);
    CHECK(final_transition.decision == Decision::Transition);
    CHECK(final_transition.reason == Reason::IntentChangeBypass);
    CHECK(final_transition.arm_commitment);
    CHECK_FALSE(final_transition.deferred_command_flip);
}

TEST_CASE("the deferred latch clears on an accepted transition") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.deferred_command_flip = true;
    input.dwell_required = 1;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.arm_commitment);
    CHECK_FALSE(result.deferred_command_flip);
}

TEST_CASE("stable intent invariance: cost-driven challengers never trigger TakeCommitment") {
    DecisionInput input = committed_take_input();
    input.dwell_required = 5;
    int dwell = 0;
    bool saw_transition = false;
    for (int tick = 0; tick < 8; ++tick) {
        input.dwell_count = dwell;
        input.commitment_active = true;
        const DecisionResult active = decide(input);
        input.commitment_active = false;
        const DecisionResult inactive = decide(input);
        CHECK(active.decision == inactive.decision);
        CHECK(active.reason == inactive.reason);
        CHECK(active.dwell_count == inactive.dwell_count);
        CHECK(active.arm_commitment == inactive.arm_commitment);
        CHECK(active.deferred_command_flip == inactive.deferred_command_flip);
        CHECK(active.reason != Reason::TakeCommitment);
        if (active.decision == Decision::Transition) {
            saw_transition = true;
            break;
        }
        dwell = active.dwell_count;
    }
    CHECK(saw_transition);
}

TEST_CASE("an isolated command flip outside an active window is transparent and leaves no latch") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.command_flip = true;
    input.deferred_command_flip = false;
    input.intent_changed = false;
    input.dwell_count = 1;
    input.dwell_required = 100;

    const DecisionResult kept = decide(input);
    CHECK(kept.decision == Decision::Keep);
    CHECK(kept.reason == Reason::HysteresisDwell);
    CHECK_FALSE(kept.arm_commitment);
    CHECK_FALSE(kept.deferred_command_flip);

    // Identical to the cadence-free gate (no flip, no latch).
    DecisionInput baseline = input;
    baseline.command_flip = false;
    const DecisionResult reference = decide(baseline);
    CHECK(kept.decision == reference.decision);
    CHECK(kept.reason == reference.reason);
    CHECK(kept.dwell_count == reference.dwell_count);
    CHECK(kept.arm_commitment == reference.arm_commitment);
    CHECK(kept.deferred_command_flip == reference.deferred_command_flip);
}

TEST_CASE("a handoff-consumed command flip is dropped without an active commitment and preserved while active") {
    DecisionInput input = different_class_input();
    input.moving_intent = true;
    input.incumbent_steady = false;
    input.incumbent_transitional = true;
    input.challenger_steady = true;
    input.commitment_active = false;
    input.command_flip = true;
    input.deferred_command_flip = false;

    const DecisionResult dropped = decide(input);
    CHECK(dropped.decision == Decision::Transition);
    CHECK_FALSE(dropped.arm_commitment);
    CHECK_FALSE(dropped.deferred_command_flip);

    input.commitment_active = true;
    const DecisionResult preserved = decide(input);
    CHECK(preserved.decision == Decision::Transition);
    CHECK_FALSE(preserved.arm_commitment);
    CHECK(preserved.deferred_command_flip);

    // A previously latched flip consumed by a non-arming handoff without an
    // active commitment is dropped too (no isolated carry-forward).
    DecisionInput latched = input;
    latched.commitment_active = false;
    latched.command_flip = false;
    latched.deferred_command_flip = true;
    const DecisionResult dropped_latched = decide(latched);
    CHECK(dropped_latched.decision == Decision::Transition);
    CHECK_FALSE(dropped_latched.deferred_command_flip);
}

TEST_CASE("the commitment inactive branch order is unchanged") {
    // With commitment_active=false, incumbent/challenger steady only affect the
    // arming output; every existing decision branch evaluates as before.
    DecisionInput input = different_class_input();
    input.incumbent_steady = true;
    input.challenger_steady = true;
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
    // R1 arm scoping: a cost-driven acceptance (no command flip) arms nothing.
    CHECK_FALSE(third.arm_commitment);
}

// --- Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 1) --------------
// Order-preserving switch deferral: an accepted different-class transition
// whose challenger target pose lateral foot order opposes the incumbent pose
// order is deferred while a same-order candidate phase exists. The new inputs
// default off, so every pre-existing vector above keeps its exact decision and
// reason.

TEST_CASE("OrderDeferral is the enum tail value") {
    CHECK(static_cast<int>(Reason::OrderDeferral) ==
        static_cast<int>(Reason::TakeCommitment) + 1);
}

TEST_CASE("lateral_order reports the sign of the foot X separation") {
    CHECK(lateral_order(0.20f, -0.20f) == 1);
    CHECK(lateral_order(-0.20f, 0.20f) == -1);
    CHECK(lateral_order(0.0f, 0.0f) == 0);
    CHECK(lateral_order(1.0f, 1.0f) == 0);
    CHECK(lateral_order(NAN, -0.20f) == 0);
}

TEST_CASE("lateral_order_opposed is true only when both orders are defined and disagree") {
    CHECK(lateral_order_opposed(0.20f, -0.20f, -0.10f, 0.30f));
    CHECK(lateral_order_opposed(-0.20f, 0.20f, 0.10f, -0.30f));
    CHECK_FALSE(lateral_order_opposed(0.20f, -0.20f, 0.10f, -0.30f));
    CHECK_FALSE(lateral_order_opposed(-0.20f, 0.20f, -0.10f, 0.30f));
    // Degenerate (zero separation) coordinates never count as opposed.
    CHECK_FALSE(lateral_order_opposed(0.0f, 0.0f, -0.10f, 0.30f));
    CHECK_FALSE(lateral_order_opposed(0.20f, -0.20f, 0.10f, 0.10f));
}

namespace {

// An accepted command-flip-driven transition (dwell bypassed, no active hold)
// — the decision the order policy must be able to defer.
DecisionInput accepted_flip_input() {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.intent_changed = true;
    input.command_flip = true;
    input.deferred_command_flip = false;
    input.dwell_required = 100;
    return input;
}

} // namespace

TEST_CASE("an order-opposed accepted transition is deferred while a same-order phase exists") {
    DecisionInput input = accepted_flip_input();
    input.order_opposed = true;
    input.order_deferral_available = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::OrderDeferral);
    CHECK(result.dwell_count == 0);
    CHECK_FALSE(result.arm_commitment);
    CHECK(result.deferred_command_flip); // the accepted flip stays latched
}

TEST_CASE("order deferral requires both the opposition and an available same-order phase") {
    DecisionInput opposed_only = accepted_flip_input();
    opposed_only.order_opposed = true;
    opposed_only.order_deferral_available = false;
    const DecisionResult undefarable = decide(opposed_only);
    CHECK(undefarable.decision == Decision::Transition);
    CHECK(undefarable.reason == Reason::IntentChangeBypass);
    CHECK(undefarable.arm_commitment);

    DecisionInput available_only = accepted_flip_input();
    available_only.order_opposed = false;
    available_only.order_deferral_available = true;
    const DecisionResult aligned = decide(available_only);
    CHECK(aligned.decision == Decision::Transition);
    CHECK(aligned.reason == Reason::IntentChangeBypass);
    CHECK(aligned.arm_commitment);
}

TEST_CASE("order deferral never converts a keep or a same-class correction") {
    DecisionInput dwell = committed_take_input();
    dwell.dwell_required = 100;
    dwell.order_opposed = true;
    dwell.order_deferral_available = true;
    const DecisionResult kept = decide(dwell);
    CHECK(kept.decision == Decision::Keep);
    CHECK(kept.reason == Reason::HysteresisDwell);

    DecisionInput correction = accepted_flip_input();
    correction.is_same_class = true;
    correction.is_same_animation = false;
    correction.order_opposed = true;
    correction.order_deferral_available = true;
    const DecisionResult phased = decide(correction);
    CHECK(phased.decision == Decision::PhaseCorrection);
    CHECK(phased.reason == Reason::PhaseCorrection);
}

TEST_CASE("order deferral also holds a non-moving opposed transition") {
    // A zero-intent release can blend across the midline when the incumbent is
    // on its crossover excursion: deferring until the source's order matches
    // the target order keeps release-to-idle going without a crossing.
    DecisionInput input = accepted_flip_input();
    input.moving_intent = false;
    input.challenger_is_start = false;
    input.command_flip = false;
    input.intent_changed = true;
    input.order_opposed = true;
    input.order_deferral_available = true;
    const DecisionResult result = decide(input);
    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::OrderDeferral);
    CHECK_FALSE(result.arm_commitment);
    CHECK_FALSE(result.deferred_command_flip);
}

TEST_CASE("order policy never fires without an incumbent class") {
    DecisionInput input = accepted_flip_input();
    input.has_current_class = false;
    input.order_opposed = true;
    input.order_deferral_available = true;
    input.order_target_inverts = true;
    input.order_retime_available = true;
    const DecisionResult result = decide(input);
    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::ClassChange);
    CHECK_FALSE(result.retime_target_order);
}

TEST_CASE("a deferred command-flip transition resumes with the latch once the order aligns") {
    DecisionInput deferred = accepted_flip_input();
    deferred.order_opposed = true;
    deferred.order_deferral_available = true;
    const DecisionResult held = decide(deferred);
    CHECK(held.decision == Decision::Keep);
    CHECK(held.reason == Reason::OrderDeferral);
    CHECK(held.deferred_command_flip);

    DecisionInput aligned = committed_take_input();
    aligned.commitment_active = false;
    aligned.intent_changed = false;
    aligned.command_flip = false;
    aligned.deferred_command_flip = held.deferred_command_flip;
    aligned.dwell_required = 100;
    aligned.dwell_count = 0;
    const DecisionResult transition = decide(aligned);
    CHECK(transition.decision == Decision::Transition);
    CHECK(transition.reason == Reason::IntentChangeBypass);
    CHECK(transition.arm_commitment);
    CHECK_FALSE(transition.deferred_command_flip);
}

TEST_CASE("a cost-driven order deferral keeps the earned dwell and resumes on alignment") {
    DecisionInput input = committed_take_input();
    input.commitment_active = false;
    input.dwell_required = 2;
    input.dwell_count = 1;
    input.order_opposed = true;
    input.order_deferral_available = true;
    const DecisionResult deferred = decide(input);
    CHECK(deferred.decision == Decision::Keep);
    CHECK(deferred.reason == Reason::OrderDeferral);
    CHECK(deferred.dwell_count == 2); // the earned acceptance is preserved
    CHECK_FALSE(deferred.arm_commitment);
    CHECK_FALSE(deferred.deferred_command_flip);

    input.order_opposed = false;
    input.dwell_count = deferred.dwell_count;
    const DecisionResult resumed = decide(input);
    CHECK(resumed.decision == Decision::Transition);
    CHECK(resumed.reason == Reason::HysteresisSatisfied);
    CHECK(resumed.dwell_count == 3);
    CHECK_FALSE(resumed.arm_commitment);
}

// --- Fork (fix-chaos-turn-leg-crossing, design D3 mechanism 2) --------------
// Order-matched target-time choice: when the accepted target pose's lateral
// order is opposed or is about to invert inside the stability window, the
// transition is re-timed to the matched take's order-stable same-order phase.

TEST_CASE("OrderRetime is the enum tail value and the window is the published blend default") {
    CHECK(static_cast<int>(Reason::OrderRetime) ==
        static_cast<int>(Reason::OrderDeferral) + 1);
    CHECK(ORDER_STABLE_WINDOW_SECONDS == doctest::Approx(0.2f));
}

TEST_CASE("an order-unstable accepted transition is re-timed when a stable same-order phase exists") {
    DecisionInput input = accepted_flip_input();
    input.order_target_inverts = true;
    input.order_retime_available = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::OrderRetime);
    CHECK(result.retime_target_order);
    CHECK(result.arm_commitment); // the command-flip acceptance still arms
    CHECK_FALSE(result.deferred_command_flip);
}

TEST_CASE("an opposed acceptance re-times when no deferral phase is available") {
    DecisionInput input = accepted_flip_input();
    input.order_opposed = true;
    input.order_deferral_available = false;
    input.order_retime_available = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::OrderRetime);
    CHECK(result.retime_target_order);
}

// Retime precedence (fix-chaos-turn-leg-crossing, design D3 oracle ruling
// 2026-12-31, candidate E): when both are available, retime resolves the same
// opposed acceptance in place without a hold; deferral is the fallback only.
TEST_CASE("order re-timing is preferred over deferral when both are available") {
    DecisionInput input = accepted_flip_input();
    input.order_opposed = true;
    input.order_deferral_available = true;
    input.order_retime_available = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Transition);
    CHECK(result.reason == Reason::OrderRetime);
    CHECK(result.retime_target_order);
}

TEST_CASE("order deferral remains the fallback when retime is unavailable") {
    DecisionInput input = accepted_flip_input();
    input.order_opposed = true;
    input.order_deferral_available = true;
    input.order_retime_available = false;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::OrderDeferral);
    CHECK_FALSE(result.retime_target_order);
}

TEST_CASE("order deferral remains for a non-moving opposed transition with retime available") {
    DecisionInput input = accepted_flip_input();
    input.moving_intent = false;
    input.challenger_is_start = false;
    input.command_flip = false;
    input.intent_changed = true;
    input.order_opposed = true;
    input.order_deferral_available = true;
    input.order_retime_available = true;

    const DecisionResult result = decide(input);

    CHECK(result.decision == Decision::Keep);
    CHECK(result.reason == Reason::OrderDeferral);
    CHECK_FALSE(result.retime_target_order);
}

TEST_CASE("order re-timing requires both the need and an available stable phase") {
    DecisionInput unstable_only = accepted_flip_input();
    unstable_only.order_target_inverts = true;
    unstable_only.order_retime_available = false;
    const DecisionResult unchanged = decide(unstable_only);
    CHECK(unchanged.decision == Decision::Transition);
    CHECK(unchanged.reason == Reason::IntentChangeBypass);
    CHECK_FALSE(unchanged.retime_target_order);

    DecisionInput available_only = accepted_flip_input();
    available_only.order_retime_available = true;
    const DecisionResult not_needed = decide(available_only);
    CHECK(not_needed.decision == Decision::Transition);
    CHECK(not_needed.reason == Reason::IntentChangeBypass);
    CHECK_FALSE(not_needed.retime_target_order);
}

TEST_CASE("order re-timing never converts a keep, a same-class correction or a non-moving transition") {
    DecisionInput dwell = committed_take_input();
    dwell.dwell_required = 100;
    dwell.order_target_inverts = true;
    dwell.order_retime_available = true;
    const DecisionResult kept = decide(dwell);
    CHECK(kept.decision == Decision::Keep);
    CHECK(kept.reason == Reason::HysteresisDwell);
    CHECK_FALSE(kept.retime_target_order);

    DecisionInput correction = accepted_flip_input();
    correction.is_same_class = true;
    correction.order_target_inverts = true;
    correction.order_retime_available = true;
    const DecisionResult phased = decide(correction);
    CHECK(phased.decision == Decision::PhaseCorrection);
    CHECK(phased.reason == Reason::PhaseCorrection);
    CHECK_FALSE(phased.retime_target_order);

    DecisionInput still = accepted_flip_input();
    still.moving_intent = false;
    still.challenger_is_start = false;
    still.command_flip = false;
    still.intent_changed = true;
    still.order_target_inverts = true;
    still.order_retime_available = true;
    const DecisionResult unmoved = decide(still);
    CHECK(unmoved.decision == Decision::Transition);
    CHECK(unmoved.reason == Reason::IntentChangeBypass);
    CHECK_FALSE(unmoved.retime_target_order);
}