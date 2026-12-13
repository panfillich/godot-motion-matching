// Query-diagnostics contract (design D2, TECH_CONTEXT §3).
//
// The search-path enum values and the not-applicable sentinel are read by the
// project's GDScript probes (scripts/tools/addon_query_check.gd and
// scripts/tests/integration/test_motion_matching_query.gd) as plain integers.
// A renumbering would silently break those probes, so the values are pinned
// here. The header is engine-free, so this test needs no Godot instance.

#include "vendor/doctest.h"

#include "mm_query_diagnostics.h"

TEST_CASE("the search-path enum keeps its published values") {
    CHECK(static_cast<int>(mm_query_diag::KD_TREE) == 0);
    CHECK(static_cast<int>(mm_query_diag::NAIVE_EXCLUDE) == 1);
    CHECK(static_cast<int>(mm_query_diag::NAIVE_REST_MASK) == 2);
}

TEST_CASE("the candidate sentinel is minus one") {
    CHECK(mm_query_diag::CANDIDATES_NOT_APPLICABLE == -1);
}
