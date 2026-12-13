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

} // namespace mm_query_diag

#endif // MM_QUERY_DIAGNOSTICS_H
