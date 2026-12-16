#ifndef MM_QUERY_DIAGNOSTICS_H
#define MM_QUERY_DIAGNOSTICS_H

// Read-only diagnostics contract for the motion-matching query (change
// instrument-motion-matching-query). Pure header: no godot_cpp includes, so the
// engine-free doctest in tests/query_diagnostics_test.cpp can pin the values.
// GDScript probes compare the integer properties against these numbers, so the
// values must never silently renumber.

namespace mm_query_diag {

// Which search path MMAnimationLibrary::query() took for the last executed
// query. The naive paths scan the database linearly; the KD tree cannot skip
// poses and leaves the candidate count at CANDIDATES_NOT_APPLICABLE.
enum SearchPath {
    KD_TREE = 0,
    NAIVE_EXCLUDE = 1,
    NAIVE_REST_MASK = 2,
};

// "This measurement does not apply": the candidate count on the KD path and
// every diagnostic before the first executed query.
constexpr int CANDIDATES_NOT_APPLICABLE = -1;

// Pinned mirror of mm_selection::Reason (change
// `pivot-command-flip-cadence-trigger`, design D4). Explicit values match the
// gate's declaration order; a renumbering of either side is a contract break
// (the doctest static_asserts the pairing). Never renumber.
enum SelectionReason {
    SELECTION_NOT_APPLICABLE = -1,
    SELECTION_NONE = 0,
    SELECTION_PHASE_CORRECTION = 1,
    SELECTION_CLASS_CHANGE = 2,
    SELECTION_INTENT_CHANGE_BYPASS = 3,
    SELECTION_HYSTERESIS_DWELL = 4,
    SELECTION_HYSTERESIS_SATISFIED = 5,
    SELECTION_STEADY_HOLD_TRANSITIONAL_CHALLENGER = 6,
    SELECTION_ZERO_INTENT_START = 7,
    SELECTION_REST_CLASS_BYPASS = 8,
    SELECTION_TAKE_COMMITMENT = 9,
};

} // namespace mm_query_diag

#endif // MM_QUERY_DIAGNOSTICS_H
