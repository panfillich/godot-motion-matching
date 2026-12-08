// Intent-delta contract (design D4/D5, spec `Selection decision coverage`).
//
// Boundaries are pinned on both sides of every threshold: 0.05 m/s start/stop,
// > 20 deg sector, > 15 % tier (floored by the start/stop epsilon).

#include "vendor/doctest.h"

#include "intent_delta.h"

using namespace godot;

namespace {

constexpr float DEG = 0.017453292519943295f;

// Comfortably above the 0.05 m/s start/stop epsilon.
Vector3 moving(float p_speed, float p_degrees = 0.0f) {
    const float radians = p_degrees * DEG;
    return Vector3(Math::cos(radians) * p_speed, 0.0f, Math::sin(radians) * p_speed);
}

} // namespace

TEST_CASE("the first query of a session never reports a change") {
    const mm_intent::Delta delta = mm_intent::compute(Vector3(), moving(1.0f), false);

    CHECK_FALSE(delta.started);
    CHECK_FALSE(delta.stopped);
    CHECK_FALSE(delta.sector_changed);
    CHECK_FALSE(delta.tier_changed);
    CHECK_FALSE(delta.changed);
}

TEST_CASE("the start/stop boundary is 0.05 m/s") {
    // Below the epsilon on both sides: still.
    mm_intent::Delta still = mm_intent::compute(Vector3(0.04f, 0, 0), Vector3(0.03f, 0, 0), true);
    CHECK_FALSE(still.changed);

    // Crossing it upward is a start.
    mm_intent::Delta start = mm_intent::compute(Vector3(0.04f, 0, 0), Vector3(0.06f, 0, 0), true);
    CHECK(start.started);
    CHECK_FALSE(start.stopped);
    CHECK(start.changed);

    // Crossing it downward is a stop.
    mm_intent::Delta stop = mm_intent::compute(Vector3(0.06f, 0, 0), Vector3(0.04f, 0, 0), true);
    CHECK(stop.stopped);
    CHECK_FALSE(stop.started);
    CHECK(stop.changed);
}

TEST_CASE("a start or stop does not also report sector or tier") {
    const mm_intent::Delta delta = mm_intent::compute(Vector3(), moving(3.0f, 180.0f), true);

    CHECK(delta.started);
    CHECK(delta.changed);
    CHECK_FALSE(delta.sector_changed);
    CHECK_FALSE(delta.tier_changed);
}

TEST_CASE("the sector boundary is 20 degrees") {
    // 19 deg with an identical speed: below the sector limit.
    mm_intent::Delta inside = mm_intent::compute(moving(1.0f, 0.0f), moving(1.0f, 19.0f), true);
    CHECK_FALSE(inside.sector_changed);
    CHECK_FALSE(inside.changed);

    // 21 deg: above it.
    mm_intent::Delta outside = mm_intent::compute(moving(1.0f, 0.0f), moving(1.0f, 21.0f), true);
    CHECK(outside.sector_changed);
    CHECK(outside.changed);
}

TEST_CASE("a reversal is a sector change") {
    const mm_intent::Delta delta = mm_intent::compute(moving(1.0f, 0.0f), moving(1.0f, 180.0f), true);

    CHECK(delta.sector_changed);
    CHECK(delta.changed);
}

TEST_CASE("the tier boundary is 15 percent of the previous speed") {
    // 14 %: below the tier fraction.
    mm_intent::Delta inside = mm_intent::compute(moving(1.0f, 0.0f), moving(1.14f, 0.0f), true);
    CHECK_FALSE(inside.tier_changed);
    CHECK_FALSE(inside.changed);

    // 16 %: above it.
    mm_intent::Delta outside = mm_intent::compute(moving(1.0f, 0.0f), moving(1.16f, 0.0f), true);
    CHECK(outside.tier_changed);
    CHECK(outside.changed);
}

TEST_CASE("the tier threshold is floored by the start/stop epsilon") {
    // 10 % of 0.1 m/s is 0.01, below the 0.05 floor: the floor decides.
    mm_intent::Delta under_floor = mm_intent::compute(moving(0.10f, 0.0f), moving(0.14f, 0.0f), true);
    CHECK_FALSE(under_floor.tier_changed);

    mm_intent::Delta over_floor = mm_intent::compute(moving(0.10f, 0.0f), moving(0.16f, 0.0f), true);
    CHECK(over_floor.tier_changed);
    CHECK(over_floor.changed);
}

TEST_CASE("an unchanged intent reports nothing") {
    const mm_intent::Delta delta = mm_intent::compute(moving(2.0f, 35.0f), moving(2.0f, 35.0f), true);

    CHECK_FALSE(delta.started);
    CHECK_FALSE(delta.stopped);
    CHECK_FALSE(delta.sector_changed);
    CHECK_FALSE(delta.tier_changed);
    CHECK_FALSE(delta.changed);
}