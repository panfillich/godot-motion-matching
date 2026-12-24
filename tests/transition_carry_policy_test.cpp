// Engine-free doctest for the weightless phase-carry transition policy.
#include "vendor/doctest.h"

#include "transition_carry_policy.h"

#include <cmath>
#include <type_traits>
#include <utility>

namespace {

bool close(double a, double b) {
    return std::abs(a - b) < 1e-6;
}

template <typename T, typename = void>
struct has_weight_member : std::false_type {};

template <typename T>
struct has_weight_member<T, std::void_t<decltype(std::declval<T>().weight)>> : std::true_type {};

mm_carry::Entry make_entry(
    const char* name,
    double time,
    double length = 2.0,
    bool loops = true,
    int32_t role = mm_carry::ROLE_STEADY) {
    mm_carry::Entry entry;
    entry.animation = name;
    entry.time = time;
    entry.length = length;
    entry.loops = loops;
    entry.role = role;
    return entry;
}

mm_carry::Entry make_query(
    const char* name,
    double time,
    double length = 2.0,
    bool loops = true,
    int32_t role = mm_carry::ROLE_STEADY) {
    return make_entry(name, time, length, loops, role);
}

} // namespace

TEST_CASE("carry policy: entry carries no weight field") {
    CHECK_FALSE(has_weight_member<mm_carry::Entry>::value);
    CHECK_FALSE(has_weight_member<mm_carry::State>::value);
}

TEST_CASE("carry policy: state starts empty and reset clears history") {
    mm_carry::State state;
    CHECK_FALSE(state.initialized);
    CHECK(state.entries.empty());
    CHECK_FALSE(mm_carry::has_entry(state, "idle"));

    mm_carry::record_outgoing(state, make_entry("walk", 0.5));
    CHECK(state.initialized);
    CHECK(mm_carry::has_entry(state, "walk"));

    mm_carry::reset(state);
    CHECK(state.initialized);
    CHECK(state.entries.empty());
    CHECK_FALSE(mm_carry::has_entry(state, "walk"));
}

TEST_CASE("carry policy: record updates the newest entry once per clip name") {
    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("walk", 0.25));
    mm_carry::record_outgoing(state, make_entry("run", 0.75));
    CHECK(state.entries.size() == 2u);
    CHECK(state.entries[0].animation == "run");
    CHECK(state.entries[1].animation == "walk");

    // Re-recording an existing clip moves it to the front, not a duplicate.
    mm_carry::record_outgoing(state, make_entry("walk", 1.25));
    CHECK(state.entries.size() == 2u);
    CHECK(state.entries[0].animation == "walk");
    CHECK(close(state.entries[0].time, 1.25));
    CHECK(state.entries[1].animation == "run");
}

TEST_CASE("carry policy: history is bounded by the relocated cap") {
    CHECK(mm_carry::MAX_PREVIOUS_ANIMATIONS == 6);
    mm_carry::State state;
    for (int index = 0; index < 9; ++index) {
        const std::string name = "clip_" + std::to_string(index);
        mm_carry::record_outgoing(state, make_entry(name.c_str(), 0.1 * index));
    }
    CHECK(state.entries.size() == static_cast<size_t>(mm_carry::MAX_PREVIOUS_ANIMATIONS));
    CHECK(state.entries[0].animation == "clip_8");
    CHECK(state.entries.back().animation == "clip_3");
    CHECK_FALSE(mm_carry::has_entry(state, "clip_2"));
}

TEST_CASE("carry policy: record ignores empty names and keeps deterministic order") {
    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("", 1.0));
    CHECK(state.entries.empty());
    mm_carry::record_outgoing(state, make_entry("stop", 0.4, 1.0, false, mm_carry::ROLE_TRANSITION));
    mm_carry::record_outgoing(state, make_entry("idle", 2.0, 8.0, true, mm_carry::ROLE_REST));
    CHECK(state.entries.size() == 2u);
    CHECK(state.entries[0].animation == "idle");
    CHECK(state.entries[1].animation == "stop");
    CHECK(state.entries[0].role == mm_carry::ROLE_REST);
    CHECK(state.entries[1].role == mm_carry::ROLE_TRANSITION);
}

TEST_CASE("carry policy: wrapped shortest-phase distance handles the loop seam") {
    CHECK(close(mm_carry::wrapped_phase_distance(true, 3.9, 0.1, 4.0), 0.2));
    CHECK(close(mm_carry::wrapped_phase_distance(true, 0.1, 3.9, 4.0), 0.2));
    CHECK(close(mm_carry::wrapped_phase_distance(true, 1.0, 2.0, 4.0), 1.0));
    // Non-looping clips use the absolute raw difference.
    CHECK(close(mm_carry::wrapped_phase_distance(false, 3.9, 0.1, 4.0), 3.8));
    // Unknown length cannot wrap.
    CHECK(close(mm_carry::wrapped_phase_distance(true, 3.9, 0.1, 0.0), 3.8));
}

TEST_CASE("carry policy: rest and transitional clips consolidate within 0.35") {
    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("idle", 1.0, 2.0, true, mm_carry::ROLE_REST));

    const mm_carry::Entry rest_query = make_query("idle", 1.2, 2.0, true, mm_carry::ROLE_REST);
    CHECK(close(mm_carry::resolve_entry_time(state, rest_query), 1.0));

    const mm_carry::Entry transition_query =
        make_query("idle", 1.2, 2.0, true, mm_carry::ROLE_TRANSITION);
    CHECK(close(mm_carry::resolve_entry_time(state, transition_query), 1.0));

    const mm_carry::Entry one_shot_query =
        make_query("idle", 1.2, 2.0, true, mm_carry::ROLE_ONESHOT);
    CHECK(close(mm_carry::resolve_entry_time(state, one_shot_query), 1.0));

    // Wrapped short way round, not the raw difference.
    mm_carry::State wrapped;
    mm_carry::record_outgoing(wrapped, make_entry("idle", 3.9, 4.0, true, mm_carry::ROLE_REST));
    CHECK(close(
        mm_carry::resolve_entry_time(
            wrapped, make_query("idle", 0.1, 4.0, true, mm_carry::ROLE_REST)),
        3.9));
}

TEST_CASE("carry policy: beyond the 0.35 boundary the query phase wins") {
    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("idle", 1.0, 2.0, true, mm_carry::ROLE_REST));
    // 0.35 * 2.0 = 0.7: inside consolidates, beyond it does not.
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("idle", 1.69, 2.0, true, mm_carry::ROLE_REST)),
        1.0));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("idle", 1.71, 2.0, true, mm_carry::ROLE_REST)),
        1.71));
}

TEST_CASE("carry policy: steady locomotion always takes the query phase") {
    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("walk", 1.0, 2.0, true, mm_carry::ROLE_STEADY));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("walk", 1.1, 2.0, true, mm_carry::ROLE_STEADY)),
        1.1));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("walk", 0.1, 2.0, true, mm_carry::ROLE_STEADY)),
        0.1));
}

TEST_CASE("carry policy: missing entry or invalid query keeps the query phase") {
    mm_carry::State empty;
    CHECK(close(
        mm_carry::resolve_entry_time(
            empty, make_query("idle", 0.9, 2.0, true, mm_carry::ROLE_REST)),
        0.9));

    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("idle", 1.0, 2.0, true, mm_carry::ROLE_REST));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("stop", 0.9, 2.0, true, mm_carry::ROLE_TRANSITION)),
        0.9));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("", 0.9, 2.0, true, mm_carry::ROLE_REST)),
        0.9));
    // A zero-length entry has no valid consolidation window.
    mm_carry::State zero_length;
    mm_carry::record_outgoing(zero_length, make_entry("idle", 0.0, 0.0, true, mm_carry::ROLE_REST));
    CHECK(close(
        mm_carry::resolve_entry_time(
            zero_length, make_query("idle", 0.1, 0.0, true, mm_carry::ROLE_REST)),
        0.1));
}

TEST_CASE("carry policy: non-looping clips consolidate by raw distance") {
    mm_carry::State state;
    mm_carry::record_outgoing(state, make_entry("stop", 0.4, 1.0, false, mm_carry::ROLE_TRANSITION));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("stop", 0.5, 1.0, false, mm_carry::ROLE_TRANSITION)),
        0.4));
    CHECK(close(
        mm_carry::resolve_entry_time(
            state, make_query("stop", 0.95, 1.0, false, mm_carry::ROLE_TRANSITION)),
        0.95));
}

TEST_CASE("carry policy: feature gap helper remains pure over a span") {
    const float query[6] = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f };
    const float matched[6] = { 0.0f, 0.0f, 3.0f, 0.0f, 0.0f, 0.0f };
    CHECK(close(mm_carry::feature_gap(query, matched, 6, 0, 6), std::sqrt(82.0)));
    CHECK(close(mm_carry::feature_gap(query, matched, 6, 2, 3), std::sqrt(41.0)));
    CHECK(close(mm_carry::feature_gap(nullptr, matched, 6, 0, 6), 0.0));
    CHECK(close(mm_carry::feature_gap(query, matched, 6, 4, 4), 0.0));
}
