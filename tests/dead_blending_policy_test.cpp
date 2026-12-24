// Engine-free doctest for the opt-in dead-blending transition policy
// (dead-blending-transition-policy, task 2.1). Written before the implementation.
#include "vendor/doctest.h"

#include "dead_blending_policy.h"

#include <cmath>
#include <vector>

namespace {

bool near(double a, double b, double eps = 1e-6) {
    return std::abs(a - b) <= eps;
}

mm_dead_blending::PoseSample rest_pose() {
    mm_dead_blending::PoseSample sample;
    sample.pos[0] = 0.0;
    sample.pos[1] = 1.0;
    sample.pos[2] = 0.0;
    sample.rot[0] = 0.0;
    sample.rot[1] = 0.0;
    sample.rot[2] = 0.0;
    sample.rot[3] = 1.0;
    sample.scale[0] = 1.0;
    sample.scale[1] = 1.0;
    sample.scale[2] = 1.0;
    return sample;
}

} // namespace

TEST_CASE("dead blending: smoothstep alpha clamps and hits 0, 0.5 and 1") {
    using namespace mm_dead_blending;
    CHECK(near(smoothstep01(0.0), 0.0));
    CHECK(near(smoothstep01(0.5), 0.5));
    CHECK(near(smoothstep01(1.0), 1.0));
    CHECK(near(smoothstep01(0.25), 0.15625));
    CHECK(near(smoothstep01(-1.0), 0.0));
    CHECK(near(smoothstep01(2.0), 1.0));
    CHECK(near(smoothstep01(std::nan("")), 0.0));
}

TEST_CASE("dead blending: velocity decay halves per halflife over the fixed tick") {
    using namespace mm_dead_blending;
    CHECK(near(decay_factor(0.1, 0.1), 0.5));
    CHECK(near(decay_factor(0.2, 0.1), 0.25));
    CHECK(near(decay_factor(0.0, 0.1), 1.0));
    // Invalid halflife falls back to 0.1 s; invalid dt is a zero step.
    CHECK(near(decay_factor(0.1, 0.0), 0.5));
    CHECK(near(decay_factor(0.1, -1.0), 0.5));
    CHECK(near(decay_factor(0.1, std::nan("")), 0.5));
    CHECK(near(decay_factor(0.1, INFINITY), 0.5));
    CHECK(near(decay_factor(-1.0, 0.1), 1.0));
    CHECK(near(decay_factor(std::nan(""), 0.1), 1.0));
}

TEST_CASE("dead blending: position and scale extrapolate from the previous displayed pose") {
    using namespace mm_dead_blending;
    DeadBlendState state;
    const std::vector<bool> mask = { false, true }; // bone 0 is the skeleton root.
    std::vector<PoseSample> target(2, rest_pose());
    target[1].pos[0] = 1.0;
    std::vector<PoseSample> out;
    std::vector<bool> written;
    const double dt = 0.1;
    // First match bypasses and records the current pose.
    CHECK_FALSE(dead_blend_step(state, 0, false, dt, target, mask, 0.2, 0.1, 10.0, out, written));
    // A normal tick records the displayed pose as the next velocity source.
    std::vector<PoseSample> moving = target;
    moving[1].pos[0] = 1.1;
    moving[1].scale[1] = 1.05;
    CHECK_FALSE(dead_blend_step(state, 0, false, dt, moving, mask, 0.2, 0.1, 10.0, out, written));
    // Switch: dead pose starts at last displayed (1.1 / 1.05), velocity is
    // (1.1 - 1.0) / 0.1 = 1.0 m/s and (1.05 - 1.0) / 0.1 = 0.5 scale/s.
    std::vector<PoseSample> switched = moving;
    switched[1].pos[0] = 2.0;
    switched[1].scale[1] = 2.0;
    const bool wrote = dead_blend_step(state, 1, true, dt, switched, mask, 0.2, 0.1, 10.0, out, written);
    REQUIRE(wrote);
    CHECK(written[1]);
    CHECK_FALSE(written[0]);
    // elapsed = 0.1 of 0.2 -> alpha = smoothstep(0.5) = 0.5.
    // dead position = 1.1 + 1.0 * 0.1 = 1.2; lerp to 2.0 at 0.5 = 1.6.
    // dead scale = 1.05 + 0.5 * 0.1 = 1.10; lerp to 2.0 at 0.5 = 1.55.
    CHECK(near(out[1].pos[0], 1.6, 1e-6));
    CHECK(near(out[1].scale[1], 1.55, 1e-6));
    CHECK(near(state.velocity[1].pos[0], 0.5, 1e-6));
    CHECK(near(state.velocity[1].scale[1], 0.25, 1e-6));
    // Root is masked: never written and never extrapolated.
    CHECK(near(out[0].pos[1], switched[0].pos[1], 1e-12));
}

TEST_CASE("dead blending: rotation slerps from the captured pose to target") {
    using namespace mm_dead_blending;
    DeadBlendState state;
    const std::vector<bool> mask = { false, true };
    std::vector<PoseSample> target(2, rest_pose());
    std::vector<PoseSample> out;
    std::vector<bool> written;
    const double dt = 0.1;
    REQUIRE_FALSE(dead_blend_step(state, 0, false, dt, target, mask, 0.2, 0.1, 10.0, out, written));
    // Displayed pose at the switch: 90 degrees about +Z.
    std::vector<PoseSample> rotated = target;
    rotated[1].rot[2] = std::sin(0.4);
    rotated[1].rot[3] = std::cos(0.4);
    REQUIRE_FALSE(dead_blend_step(state, 0, false, dt, rotated, mask, 0.2, 0.1, 10.0, out, written));
    // Incoming target is identity; at elapsed 0.1/0.2 (alpha 0.5) the output
    // rotation is the shortest-arc slerp halfway between 0.8 rad and 0 = 0.4
    // rad about +Z: half-angle 0.2 rad.
    std::vector<PoseSample> switched = target;
    const bool wrote = dead_blend_step(state, 1, true, dt, switched, mask, 0.2, 0.1, 10.0, out, written);
    REQUIRE(wrote);
    CHECK(near(out[1].rot[2], std::sin(0.2), 1e-5));
    CHECK(near(out[1].rot[3], std::cos(0.2), 1e-5));
    // A quaternion sign flip still takes the shortest arc to the target.
    std::vector<PoseSample> opposite = target;
    opposite[1].rot[2] = -rotated[1].rot[2];
    opposite[1].rot[3] = -rotated[1].rot[3];
    REQUIRE_FALSE(dead_blend_step(state, 1, false, dt * 4.0, opposite, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> flipped_target = target;
    const bool flipped_wrote = dead_blend_step(state, 2, true, dt, flipped_target, mask, 0.2, 0.1, 10.0, out, written);
    REQUIRE(flipped_wrote);
    CHECK(near(std::abs(out[1].rot[2]), std::sin(0.2), 1e-5));
    CHECK(near(std::abs(out[1].rot[3]), std::cos(0.2), 1e-5));
}

TEST_CASE("dead blending: speed cap clamps captured velocity and halflife guards decay") {
    using namespace mm_dead_blending;
    DeadBlendState state;
    const std::vector<bool> mask = { false, true };
    std::vector<PoseSample> target(2, rest_pose());
    target[1].pos[0] = 0.0;
    std::vector<PoseSample> out;
    std::vector<bool> written;
    const double dt = 0.1;
    REQUIRE_FALSE(dead_blend_step(state, 0, false, dt, target, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> moved = target;
    moved[1].pos[0] = 100.0;
    REQUIRE_FALSE(dead_blend_step(state, 0, false, dt, moved, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> switched = target;
    // Captured velocity would be 1000 m/s; max_speed 2.0 clamps it to 2.0.
    // halflife 0.0 falls back to 0.1 s, so the decay factor is 0.5.
    const bool wrote = dead_blend_step(state, 1, true, dt, switched, mask, 0.2, 0.0, 2.0, out, written);
    REQUIRE(wrote);
    // dead = 100 + 2.0 * 0.1 = 100.2; alpha 0.5; lerp to 0 = 50.1.
    CHECK(near(out[1].pos[0], 50.1, 1e-6));
    CHECK(near(state.velocity[1].pos[0], 1.0, 1e-6));
}

TEST_CASE("dead blending: non-finite inputs and invalid parameters stay finite") {
    using namespace mm_dead_blending;
    CHECK(near(sanitize_positive(0.3, 0.2), 0.3));
    CHECK(near(sanitize_positive(0.0, 0.2), 0.2));
    CHECK(near(sanitize_positive(-1.0, 0.2), 0.2));
    CHECK(near(sanitize_positive(std::nan(""), 0.2), 0.2));
    CHECK(near(sanitize_positive(INFINITY, 0.2), 0.2));

    DeadBlendState state;
    const std::vector<bool> mask = { false, true };
    std::vector<PoseSample> target(2, rest_pose());
    target[1].pos[0] = std::nan("");
    std::vector<PoseSample> out;
    std::vector<bool> written;
    // A non-finite target on the first match never produces a non-finite output.
    CHECK_FALSE(dead_blend_step(state, 0, false, 1.0 / 60.0, target, mask, 0.2, 0.1, 10.0, out, written));
    CHECK(std::isfinite(out[1].pos[0]));
    // Non-finite / zero / negative dt is a zero step (no NaN velocity).
    std::vector<PoseSample> clean = target;
    clean[1].pos[0] = 1.0;
    CHECK_FALSE(dead_blend_step(state, 0, false, std::nan(""), clean, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> moved = clean;
    moved[1].pos[0] = 2.0;
    CHECK_FALSE(dead_blend_step(state, 0, false, -1.0, moved, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> switched = clean;
    switched[1].pos[0] = 0.0;
    const bool wrote = dead_blend_step(
        state, 1, true, 1.0 / 60.0, switched, mask, std::nan(""), std::nan(""), -INFINITY, out, written);
    REQUIRE(wrote);
    for (int index = 0; index < 3; ++index) {
        CHECK(std::isfinite(out[1].pos[index]));
        CHECK(std::isfinite(out[1].scale[index]));
        CHECK(std::isfinite(state.velocity[1].pos[index]));
    }
    for (int index = 0; index < 4; ++index) {
        CHECK(std::isfinite(out[1].rot[index]));
    }
}

TEST_CASE("dead blending: first match, reset and untriggered switch bypass; expiry returns the target") {
    using namespace mm_dead_blending;
    DeadBlendState state;
    const std::vector<bool> mask = { false, true };
    std::vector<PoseSample> target(2, rest_pose());
    target[1].pos[0] = 1.0;
    std::vector<PoseSample> out;
    std::vector<bool> written;
    const double dt = 0.05;
    // First match bypasses and records the output.
    CHECK_FALSE(dead_blend_step(state, 0, false, dt, target, mask, 0.2, 0.1, 10.0, out, written));
    CHECK_FALSE(written[1]);
    CHECK(state.initialized);
    CHECK(near(out[1].pos[0], 1.0));
    std::vector<PoseSample> moved = target;
    moved[1].pos[0] = 1.2;
    CHECK_FALSE(dead_blend_step(state, 0, false, dt, moved, mask, 0.2, 0.1, 10.0, out, written));
    // A switch whose trigger is false hard-cuts to the target.
    std::vector<PoseSample> untriggered = target;
    untriggered[1].pos[0] = 5.0;
    CHECK_FALSE(dead_blend_step(state, 1, false, dt, untriggered, mask, 0.2, 0.1, 10.0, out, written));
    CHECK_FALSE(written[1]);
    CHECK(near(out[1].pos[0], 5.0, 1e-12));
    CHECK_FALSE(state.active);
    // Reset (teleport/respawn) bypasses even on a triggered serial.
    dead_blend_reset(state);
    CHECK_FALSE(state.initialized);
    CHECK_FALSE(dead_blend_step(state, 2, true, dt, target, mask, 0.2, 0.1, 10.0, out, written));
    CHECK_FALSE(written[1]);
    // A fresh triggered switch starts the window, then expires to pure target.
    std::vector<PoseSample> base = target;
    base[1].pos[0] = 1.0;
    CHECK_FALSE(dead_blend_step(state, 2, false, dt, base, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> prev = base;
    prev[1].pos[0] = 1.1;
    CHECK_FALSE(dead_blend_step(state, 2, false, dt, prev, mask, 0.2, 0.1, 10.0, out, written));
    std::vector<PoseSample> switched = base;
    switched[1].pos[0] = 2.0;
    const bool wrote = dead_blend_step(state, 3, true, dt, switched, mask, 0.2, 0.1, 10.0, out, written);
    REQUIRE(wrote);
    CHECK(state.active);
    bool expired = false;
    for (int step = 0; step < 10; ++step) {
        const bool still_writing = dead_blend_step(state, 3, false, dt, switched, mask, 0.2, 0.1, 10.0, out, written);
        if (!still_writing) {
            expired = true;
            CHECK_FALSE(state.active);
            CHECK_FALSE(written[1]);
            CHECK(out[1].pos[0] == switched[1].pos[0]);
            break;
        }
    }
    CHECK(expired);
}
