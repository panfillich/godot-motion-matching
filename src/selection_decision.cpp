#include "selection_decision.h"

#include <cstring>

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

    // 4. Zero-intent rest class (design D1): while the query is restricted to
    // the rest class and its challenger belongs to that class, leave a non-rest
    // incumbent (typically the one-shot stop take) deterministically. The stop
    // cost can win or tie at rest, so this bypasses the cost margin and dwell;
    // without it the restricted query would keep presenting the stop take.
    const bool rest_bypass = should_transition && p_input.rest_class_constraint &&
        p_input.challenger_is_rest && p_input.has_current_class && !p_input.is_same_class;

    // 4b. Role-scoped take-commitment hold (design D1/D2, command-truth trigger
    // basis): oscillation is the command-level direction flip, not the
    // aggregate intent_changed (which also fires on tier ramps and
    // trajectory-tail lag). Inside the window armed by an accepted
    // command-flip-driven Steady->Steady transition, hold only a challenger
    // that is itself command-flip-driven (live flip or latched flip); a
    // cost/hysteresis-driven challenger under a stable command and a tier-only
    // intent change are never held and are decided exactly as with the
    // commitment inactive. A command flip that lands during the hold is
    // latched and consumed as an IntentChangeBypass on the first query after
    // expiry.
    const bool hold_trigger =
        p_input.command_flip || p_input.deferred_command_flip;
    const bool effective_flip = hold_trigger;
    const bool commitment_hold = should_transition && p_input.commitment_active &&
        p_input.has_current_class && !p_input.is_same_class && p_input.moving_intent &&
        p_input.incumbent_steady && p_input.challenger_steady && !rest_bypass &&
        hold_trigger;
    if (commitment_hold) {
        DecisionResult hold;
        hold.decision = Decision::Keep;
        hold.reason = Reason::TakeCommitment;
        hold.dwell_count = 0;
        hold.arm_commitment = false;
        hold.deferred_command_flip =
            p_input.deferred_command_flip || p_input.command_flip;
        return hold;
    }

    const bool effective_intent_changed =
        p_input.intent_changed || p_input.deferred_command_flip;
    if (rest_bypass) {
        result.dwell_count = 0;
        result.reason = Reason::RestClassBypass;
    } else if (should_transition && p_input.hysteresis_enabled && p_input.has_current_class &&
        !p_input.is_same_class &&
        !(p_input.incumbent_transitional && p_input.moving_intent)) {
        // 5. Class-change hysteresis: keep the selected class unless a challenger
        // beats its last query cost by the margin for the configured dwell.
        // Same-class phase corrections and a real intent change bypass the dwell. A
        // transitional incumbent is bypassed only while the intent is moving.
        if (effective_intent_changed) {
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

    // R1 (arm scoping): only a transition that consumed a command-flip-driven
    // intent change arms the window; cost-driven and tier-driven acceptances
    // arm nothing.
    result.arm_commitment = (result.decision == Decision::Transition) &&
        p_input.moving_intent && p_input.incumbent_steady && p_input.challenger_steady &&
        effective_flip;
    // The latch is set by a command flip that lands while the commitment is
    // active (even on a same-class Keep where no hold fires), persists across
    // Keeps/same-class phase corrections until the class transition that
    // consumes it (steady->steady transitions then arm on it), and a
    // non-moving intent drops it. D3b (lifecycle transparency): a handoff-
    // consumed flip is preserved only while a commitment is active; an
    // isolated flip outside a rapid series is not carried forward.
    if (result.decision == Decision::Transition) {
        result.deferred_command_flip =
            (p_input.commitment_active && effective_flip && !result.arm_commitment &&
                p_input.moving_intent)
                ? (p_input.deferred_command_flip || p_input.command_flip)
                : false;
    } else if (p_input.moving_intent) {
        result.deferred_command_flip = p_input.deferred_command_flip ||
            (p_input.commitment_active && p_input.command_flip);
    } else {
        result.deferred_command_flip = false;
    }

    return result;
}

bool exclude_transition_clips(const SteadyIntentInput& p_input) {
    return p_input.moving_intent &&
        p_input.steady_intent_seconds >= p_input.handoff_seconds;
}

RestClassFilter rest_class_filter(
    const std::vector<std::string>& p_animation_classes,
    const std::string& p_rest_class) {
    RestClassFilter result;
    for (size_t index = 0; index < p_animation_classes.size(); ++index) {
        if (p_animation_classes[index] == p_rest_class) {
            result.admitted_indices.push_back(static_cast<int>(index));
            result.candidate_count++;
        }
    }
    return result;
}

ClassRole class_role(const char* p_movement_class) {
    if (p_movement_class == nullptr || p_movement_class[0] == '\0') {
        return ClassRole::None;
    }
    if (std::strcmp(p_movement_class, "idle") == 0) {
        return ClassRole::Rest;
    }
    if (std::strcmp(p_movement_class, "start") == 0 ||
        std::strcmp(p_movement_class, "stop") == 0) {
        return ClassRole::Transition;
    }
    static const char* const kOneShotPrefixes[] = {
        "turn", "pivot", "spin", "reface", "gait"};
    for (const char* prefix : kOneShotPrefixes) {
        if (std::strncmp(p_movement_class, prefix, std::strlen(prefix)) == 0) {
            return ClassRole::OneShot;
        }
    }
    return ClassRole::Steady;
}

bool steady_hold_excluded(ClassRole p_role) {
    return p_role != ClassRole::Steady;
}

bool is_transitional_role(ClassRole p_role) {
    return p_role == ClassRole::None || p_role == ClassRole::Rest ||
        p_role == ClassRole::Transition;
}

SteadyHoldFilter steady_hold_filter(const std::vector<ClassRole>& p_roles) {
    SteadyHoldFilter result;
    for (size_t index = 0; index < p_roles.size(); ++index) {
        if (!steady_hold_excluded(p_roles[index])) {
            result.admitted_indices.push_back(static_cast<int>(index));
            result.candidate_count++;
        }
    }
    return result;
}

} // namespace mm_selection