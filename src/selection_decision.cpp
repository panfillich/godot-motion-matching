#include "selection_decision.h"

namespace mm_selection {

DecisionResult decide(const DecisionInput& p_input) {
    DecisionResult result;
    result.dwell_count = p_input.dwell_count;

    // 1. Phase continuity: a phase-independent time_match must not cross-fade the
    // clip the query already chose.
    bool is_same_time = p_input.is_same_time;
    if (p_input.phase_continuity && p_input.is_same_animation) {
        is_same_time = true;
    }
    bool should_transition = !p_input.is_same_animation || !is_same_time;

    // 2. Steady hold: once a steady class is established and the intent is
    // unchanged, an idle/start/stop challenger is rejected regardless of cost. A
    // real intent change (including the stop release) bypasses this, and a zero
    // intent must still be able to reach idle/stop.
    if (should_transition && p_input.has_current_class && !p_input.is_same_class &&
        p_input.challenger_transitional && !p_input.incumbent_transitional &&
        !p_input.intent_changed && p_input.moving_intent) {
        should_transition = false;
        result.reason = Reason::SteadyHoldTransitionalChallenger;
    }

    // 3. At zero intent a start-from-rest take must not replace a moving class:
    // the capsule is decelerating or stopped, so the stop take or idle owns the
    // pose.
    if (should_transition && p_input.has_current_class && !p_input.is_same_class &&
        !p_input.moving_intent && p_input.challenger_is_start) {
        should_transition = false;
        result.reason = Reason::ZeroIntentStart;
    }

    // 4. Class-change hysteresis: keep the selected class unless a challenger
    // beats its last query cost by the margin for the configured dwell.
    // Same-class phase corrections and a real intent change bypass the dwell. A
    // transitional incumbent is bypassed only while the intent is moving.
    if (should_transition && p_input.hysteresis_enabled && p_input.has_current_class &&
        !p_input.is_same_class &&
        !(p_input.incumbent_transitional && p_input.moving_intent)) {
        if (p_input.intent_changed) {
            result.dwell_count = 0;
            result.reason = Reason::IntentChangeBypass;
        } else {
            const bool challenger_wins =
                p_input.current_cost <= 0.000001f ||
                p_input.challenger_cost < p_input.current_cost * (1.0f - p_input.cost_margin);
            if (challenger_wins) {
                result.dwell_count++;
            } else {
                result.dwell_count = 0;
            }
            if (result.dwell_count < p_input.dwell_required) {
                should_transition = false;
                result.reason = Reason::HysteresisDwell;
            } else {
                result.reason = Reason::HysteresisSatisfied;
            }
        }
    } else if (!should_transition || p_input.is_same_class) {
        // Original dwell-reset branch: a keep or a same-class correction clears
        // the progress. The transitional-incumbent bypass deliberately leaves it
        // untouched, which is why this is an else-if and not an unconditional
        // reset.
        result.dwell_count = 0;
    }

    if (!should_transition) {
        result.decision = Decision::Keep;
    } else if (p_input.is_same_class) {
        result.decision = Decision::PhaseCorrection;
        if (result.reason == Reason::None) {
            result.reason = Reason::PhaseCorrection;
        }
    } else {
        result.decision = Decision::Transition;
        if (result.reason == Reason::None) {
            result.reason = Reason::ClassChange;
        }
    }

    return result;
}

bool exclude_transition_clips(const SteadyIntentInput& p_input) {
    return p_input.moving_intent &&
        p_input.steady_intent_seconds >= p_input.handoff_seconds;
}

} // namespace mm_selection