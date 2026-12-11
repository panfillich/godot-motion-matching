// Engine-free doctest for the blend policy math extracted from MMAnimationNode
// (fix-moving-idle-crossfade-pose, design D6/D7, task 2.5).
#include "vendor/doctest.h"

#include "blend_policy.h"

#include <cmath>

namespace {

bool close(double a, double b) {
    return std::abs(a - b) < 1e-6;
}

} // namespace

TEST_CASE("blend policy: wrapped shortest delta") {
    CHECK(close(mm_blend::wrapped_shortest_delta(true, 3.9, 0.1, 4.0), 0.2));
    CHECK(close(mm_blend::wrapped_shortest_delta(true, 0.1, 3.9, 4.0), -0.2));
    CHECK(close(mm_blend::wrapped_shortest_delta(true, 1.0, 2.0, 4.0), 1.0));
    // A non-looping clip uses the raw difference.
    CHECK(close(mm_blend::wrapped_shortest_delta(false, 3.9, 0.1, 4.0), -3.8));
    // An unknown length cannot wrap.
    CHECK(close(mm_blend::wrapped_shortest_delta(true, 3.9, 0.1, 0.0), -3.8));
}

TEST_CASE("blend policy: rest/transitional consolidation keeps the queued phase inside the guard") {
    // |0.2| <= 0.35 * 2.0 -> keep the queued phase.
    CHECK(close(mm_blend::consolidated_entry_time(true, 2.0, 1.0, 1.2, true), 1.0));
    // The wrapped short way round counts, not the raw difference.
    CHECK(close(mm_blend::consolidated_entry_time(true, 4.0, 3.9, 0.1, true), 3.9));
    // |0.9| > 0.35 * 2.0 -> the matcher phase wins.
    CHECK(close(mm_blend::consolidated_entry_time(true, 2.0, 1.0, 1.9, true), 1.9));
    // A custom fraction can widen the guard.
    CHECK(close(mm_blend::consolidated_entry_time(true, 2.0, 1.0, 1.9, true, 0.49), 1.0));
}

TEST_CASE("blend policy: steady locomotion always takes the matcher phase") {
    CHECK(close(mm_blend::consolidated_entry_time(true, 2.0, 1.0, 1.1, false), 1.1));
    CHECK(close(mm_blend::consolidated_entry_time(true, 4.0, 3.9, 0.1, false), 0.1));
}

TEST_CASE("blend policy: entry phase is wrapped or clamped") {
    // A looping matcher phase wraps into the clip range.
    CHECK(close(mm_blend::consolidated_entry_time(true, 4.0, 1.0, 4.2, false), 0.2));
    // A one-shot clamps instead.
    CHECK(close(mm_blend::consolidated_entry_time(false, 4.0, 1.0, 4.5, false), 4.0));
    CHECK(close(mm_blend::consolidated_entry_time(false, 4.0, 1.0, -0.5, false), 0.0));
}

TEST_CASE("blend policy: prune drops faded entries and over-cap guards") {
    // Below the visible weight: drop, but not a cap drop.
    mm_blend::PruneStep faded = mm_blend::next_prune(2, 0.01f, 6, 0.02f);
    CHECK(faded.drop);
    CHECK_FALSE(faded.cap_drop);

    // At the threshold the entry is still visible and is kept (`<`, not `<=`).
    mm_blend::PruneStep visible = mm_blend::next_prune(2, 0.02f, 6, 0.02f);
    CHECK_FALSE(visible.drop);
    CHECK_FALSE(visible.cap_drop);

    // Over the hard cap: drop and count it as a cap drop even when heavy.
    mm_blend::PruneStep over_cap = mm_blend::next_prune(7, 0.5f, 6, 0.02f);
    CHECK(over_cap.drop);
    CHECK(over_cap.cap_drop);

    // An empty queue never drops.
    mm_blend::PruneStep empty = mm_blend::next_prune(0, 0.0f, 6, 0.02f);
    CHECK_FALSE(empty.drop);
    CHECK_FALSE(empty.cap_drop);
}

TEST_CASE("blend policy: bone feature gap over a span") {
    const float query[6] = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f };
    const float matched[6] = { 0.0f, 0.0f, 3.0f, 0.0f, 0.0f, 0.0f };
    // Whole vector: sqrt(1 + 4 + 0 + 16 + 25 + 36) = sqrt(82).
    CHECK(close(mm_blend::feature_gap(query, matched, 6, 0, 6), std::sqrt(82.0)));
    // Bone span [2, 5): sqrt(0 + 16 + 25) = sqrt(41).
    CHECK(close(mm_blend::feature_gap(query, matched, 6, 2, 3), std::sqrt(41.0)));
    // Degenerate inputs fall back to zero.
    CHECK(close(mm_blend::feature_gap(nullptr, matched, 6, 0, 6), 0.0));
    CHECK(close(mm_blend::feature_gap(query, matched, 6, 4, 4), 0.0));
}

TEST_CASE("blend policy: gap-adaptive transition halflife") {
    const double base = 0.15;
    const double gap_base = 2.0;
    const double gap_max = 6.0;
    const double halflife_max = 0.2;
    // At/below the base gap the configured base wins.
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 1.0, gap_base, gap_max, halflife_max), base));
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 2.0, gap_base, gap_max, halflife_max), base));
    // Halfway between the thresholds is the midpoint.
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 4.0, gap_base, gap_max, halflife_max), 0.175));
    // At/above gap_max the cap wins.
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 6.0, gap_base, gap_max, halflife_max), halflife_max));
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 9.0, gap_base, gap_max, halflife_max), halflife_max));
    // Invalid ranges keep the legacy base.
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 9.0, 6.0, 2.0, halflife_max), base));
    CHECK(close(mm_blend::transition_halflife_for_gap(base, 9.0, gap_base, gap_max, 0.1), base));
}

TEST_CASE("blend policy: startup snap is never adapted") {
    // The startup pose snap sets the node-level halflife to 0; the gap policy
    // must keep it 0 even for a large gap.
    CHECK(close(mm_blend::transition_halflife_for_gap(0.0, 12.0, 2.0, 6.0, 0.2), 0.0));
}
