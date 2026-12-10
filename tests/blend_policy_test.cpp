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
