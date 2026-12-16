// Query-diagnostics contract (design D2, TECH_CONTEXT §3).
//
// The search-path enum values and the not-applicable sentinel are read by the
// project's GDScript probes (scripts/tools/addon_query_check.gd and
// scripts/tests/integration/test_motion_matching_query.gd) as plain integers.
// A renumbering would silently break those probes, so the values are pinned
// here. The header is engine-free, so this test needs no Godot instance.

#include "vendor/doctest.h"

#include "mm_query_diagnostics.h"
#include "selection_decision.h"

TEST_CASE("the search-path enum keeps its published values") {
    CHECK(static_cast<int>(mm_query_diag::KD_TREE) == 0);
    CHECK(static_cast<int>(mm_query_diag::NAIVE_EXCLUDE) == 1);
    CHECK(static_cast<int>(mm_query_diag::NAIVE_REST_MASK) == 2);
}

TEST_CASE("the candidate sentinel is minus one") {
    CHECK(mm_query_diag::CANDIDATES_NOT_APPLICABLE == -1);
}

// Pinned mirror of the gate's Reason enum (change
// `pivot-command-flip-cadence-trigger`, design D4). The GDScript diagnostics
// read these integer values; a renumbering of either side is a contract break.
static_assert(mm_query_diag::SELECTION_NOT_APPLICABLE == -1);
static_assert(
    mm_query_diag::SELECTION_NONE == static_cast<int>(mm_selection::Reason::None));
static_assert(
    mm_query_diag::SELECTION_PHASE_CORRECTION ==
    static_cast<int>(mm_selection::Reason::PhaseCorrection));
static_assert(
    mm_query_diag::SELECTION_CLASS_CHANGE ==
    static_cast<int>(mm_selection::Reason::ClassChange));
static_assert(
    mm_query_diag::SELECTION_INTENT_CHANGE_BYPASS ==
    static_cast<int>(mm_selection::Reason::IntentChangeBypass));
static_assert(
    mm_query_diag::SELECTION_HYSTERESIS_DWELL ==
    static_cast<int>(mm_selection::Reason::HysteresisDwell));
static_assert(
    mm_query_diag::SELECTION_HYSTERESIS_SATISFIED ==
    static_cast<int>(mm_selection::Reason::HysteresisSatisfied));
static_assert(
    mm_query_diag::SELECTION_STEADY_HOLD_TRANSITIONAL_CHALLENGER ==
    static_cast<int>(mm_selection::Reason::SteadyHoldTransitionalChallenger));
static_assert(
    mm_query_diag::SELECTION_ZERO_INTENT_START ==
    static_cast<int>(mm_selection::Reason::ZeroIntentStart));
static_assert(
    mm_query_diag::SELECTION_REST_CLASS_BYPASS ==
    static_cast<int>(mm_selection::Reason::RestClassBypass));
static_assert(
    mm_query_diag::SELECTION_TAKE_COMMITMENT ==
    static_cast<int>(mm_selection::Reason::TakeCommitment));

TEST_CASE("the selection-reason mirror keeps its published values") {
    CHECK(static_cast<int>(mm_selection::Reason::None) == 0);
    CHECK(static_cast<int>(mm_selection::Reason::TakeCommitment) == 9);
}
