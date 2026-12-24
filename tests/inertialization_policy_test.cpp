// Engine-free doctest for the inertialization policy math
// (fix-ki018-pose-seam-blend, task 2B.2). Written before the implementation.
#include "vendor/doctest.h"

#include "inertialization_policy.h"

#include <algorithm>
#include <cmath>

namespace {

bool near(double a, double b, double eps = 1e-6) {
    return std::abs(a - b) <= eps;
}

mm_inertialization::PoseSample rest_pose() {
    mm_inertialization::PoseSample sample;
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

TEST_CASE("inertialization: scalar curve decays monotonically and settles at zero") {
    using namespace mm_inertialization;
    const ScalarCurve curve = make_scalar_curve(1.0, -0.5, DEFAULT_BLEND_TIME);
    REQUIRE(curve.active());
    CHECK(near(curve.value(0.0), 1.0));
    CHECK(curve.duration() <= DEFAULT_BLEND_TIME + 1e-12);
    double previous = curve.value(0.0);
    for (int step = 1; step <= 100; ++step) {
        const double t = curve.duration() * static_cast<double>(step) / 100.0;
        const double value = curve.value(t);
        CHECK(value >= -1e-9);
        CHECK(value <= previous + 1e-9);
        CHECK(curve.derivative(t) <= 1e-7);
        previous = value;
    }
    CHECK(near(curve.value(curve.duration()), 0.0));
    CHECK(near(curve.value(curve.duration() + 0.5), 0.0));
    CHECK(near(curve.derivative(curve.duration() + 0.5), 0.0));
}

TEST_CASE("inertialization: published overshoot guards clamp away velocity and shorten the window") {
    using namespace mm_inertialization;
    // Moving away from the target: velocity is clamped to zero, full window remains.
    const ScalarCurve away = make_scalar_curve(0.5, 4.0, DEFAULT_BLEND_TIME);
    CHECK(near(away.v0, 0.0));
    CHECK(near(away.duration(), DEFAULT_BLEND_TIME));
    double previous = away.value(0.0);
    for (int step = 1; step <= 50; ++step) {
        const double value = away.value(away.duration() * step / 50.0);
        CHECK(value <= previous + 1e-9);
        previous = value;
    }
    // Moving toward zero very fast: t1 = min(blend_time, -5*x0/v0) shortens the window.
    const ScalarCurve fast = make_scalar_curve(1.0, -100.0, DEFAULT_BLEND_TIME);
    CHECK(near(fast.duration(), 0.05));
    CHECK(near(fast.value(fast.duration()), 0.0));
    // Zero offset or non-positive window is inert.
    CHECK_FALSE(make_scalar_curve(0.0, 0.0, DEFAULT_BLEND_TIME).active());
    CHECK_FALSE(make_scalar_curve(1.0, -1.0, 0.0).active());
}

TEST_CASE("inertialization: vector channel keeps direction and decays magnitude") {
    using namespace mm_inertialization;
    const double offset[3] = { 3.0, 4.0, 0.0 };
    const double velocity[3] = { -1.5, -2.0, 0.0 };
    const VectorCurve curve = make_vector_curve(offset, velocity, DEFAULT_BLEND_TIME);
    REQUIRE(curve.magnitude.active());
    CHECK(near(curve.direction[0], 0.6));
    CHECK(near(curve.direction[1], 0.8));
    CHECK(near(curve.magnitude.x0, 5.0));
    double at_start[3];
    evaluate_vector(curve, 0.0, at_start);
    CHECK(near(at_start[0], 3.0));
    CHECK(near(at_start[1], 4.0));
    double previous = 5.0;
    for (int step = 1; step <= 50; ++step) {
        double result[3];
        const double t = curve.magnitude.duration() * step / 50.0;
        evaluate_vector(curve, t, result);
        const double length = std::sqrt(result[0] * result[0] + result[1] * result[1] + result[2] * result[2]);
        CHECK(length <= previous + 1e-9);
        previous = length;
    }
    double at_end[3];
    evaluate_vector(curve, curve.magnitude.duration(), at_end);
    CHECK(near(at_end[0], 0.0));
    CHECK(near(at_end[1], 0.0));
    CHECK(near(at_end[2], 0.0));
}

TEST_CASE("inertialization: quaternion offset rotates about the captured axis and expires to target") {
    using namespace mm_inertialization;
    const double s = std::sqrt(0.5);
    const double target[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double primary[4] = { 0.0, 0.0, s, s }; // 90 degrees about +Z.
    const double secondary[4] = { 0.0, 0.0, 0.0, 1.0 };
    const QuaternionCurve curve = make_quaternion_curve(primary, secondary, target, 1.0 / 60.0, DEFAULT_BLEND_TIME);
    REQUIRE(curve.angle.active());
    CHECK(curve.angle.x0 > 1.5);
    CHECK(curve.axis[2] > 0.99);
    double start[4];
    evaluate_quaternion(curve, 0.0, target, start);
    CHECK(near(start[2], primary[2], 1e-5));
    CHECK(near(start[3], primary[3], 1e-5));
    double middle[4];
    evaluate_quaternion(curve, curve.angle.duration() * 0.5, target, middle);
    // Shorter angle at mid-window, still composed on the target.
    const double mid_w = std::min(1.0, std::abs(middle[3]));
    const double mid_angle = 2.0 * std::acos(std::max(-1.0, std::min(1.0, mid_w)));
    CHECK(mid_angle < curve.angle.x0);
    CHECK(mid_angle > 0.0);
    double finish[4];
    evaluate_quaternion(curve, curve.angle.duration(), target, finish);
    CHECK(near(finish[0], target[0], 1e-9));
    CHECK(near(finish[1], target[1], 1e-9));
    CHECK(near(finish[2], target[2], 1e-9));
    CHECK(near(finish[3], target[3], 1e-9));
    // Degenerate zero quaternions stay inert and leave the target untouched.
    const double zero[4] = { 0.0, 0.0, 0.0, 0.0 };
    const QuaternionCurve inert = make_quaternion_curve(zero, zero, target, 1.0 / 60.0, DEFAULT_BLEND_TIME);
    CHECK_FALSE(inert.angle.active());
}

TEST_CASE("inertialization: pose offset captures the switch and returns the pure clip pose at expiry") {
    using namespace mm_inertialization;
    PoseSample primary = rest_pose();
    primary.pos[0] = 0.5;
    primary.rot[2] = std::sin(0.4);
    primary.rot[3] = std::cos(0.4);
    PoseSample secondary = primary;
    secondary.pos[0] = 0.4;
    PoseSample target = rest_pose();
    target.pos[0] = 0.1;
    target.scale[1] = 1.2;
    const PoseOffset offset = capture_pose_offset(primary, secondary, target, 1.0 / 60.0, DEFAULT_BLEND_TIME);
    REQUIRE(offset.active_at(0.0));
    CHECK(offset.end <= DEFAULT_BLEND_TIME + 1e-12);
    const PoseSample start = apply_pose_offset(offset, 0.0, target);
    CHECK(near(start.pos[0], primary.pos[0], 1e-6));
    CHECK(near(start.pos[1], primary.pos[1], 1e-6));
    CHECK(near(start.scale[1], primary.scale[1], 1e-6));
    CHECK(near(start.rot[2], primary.rot[2], 1e-5));
    CHECK(near(start.rot[3], primary.rot[3], 1e-5));
    const PoseSample finish = apply_pose_offset(offset, offset.end, target);
    for (int index = 0; index < 3; ++index) {
        CHECK(finish.pos[index] == target.pos[index]);
        CHECK(finish.scale[index] == target.scale[index]);
    }
    for (int index = 0; index < 4; ++index) {
        CHECK(finish.rot[index] == target.rot[index]);
    }
    CHECK_FALSE(offset.active_at(offset.end));
    // A non-finite source pose never produces a poisoned offset or output.
    PoseSample broken = primary;
    broken.pos[0] = std::nan("");
    const PoseOffset guarded = capture_pose_offset(broken, secondary, target, 1.0 / 60.0, DEFAULT_BLEND_TIME);
    const PoseSample safe = apply_pose_offset(guarded, 0.0, target);
    CHECK(std::isfinite(safe.pos[0]));
}

TEST_CASE("inertialization filter point: record and apply at the same point keep the switch continuous") {
    using namespace mm_inertialization;
    FilterPointState state;
    const size_t count = 2;
    const std::vector<bool> mask = { false, true }; // bone 0 is the skeleton root.
    std::vector<PoseSample> target(count);
    target[0] = rest_pose();
    target[1] = rest_pose();
    target[1].pos[0] = 1.0;
    target[1].rot[2] = std::sin(0.3);
    target[1].rot[3] = std::cos(0.3);
    std::vector<PoseSample> out;
    std::vector<bool> written;
    // First match: bypass, record the current filter-point pose.
    CHECK_FALSE(filter_point_step(state, 0, false, 1.0 / 60.0, target, mask, DEFAULT_BLEND_TIME, out, written));
    CHECK(state.initialized);
    CHECK(near(out[1].pos[0], 1.0));
    // A non-switch tick records the new post-layer pose (source for next tick).
    std::vector<PoseSample> moved = target;
    moved[1].pos[0] = 0.8;
    CHECK_FALSE(filter_point_step(state, 0, false, 1.0 / 60.0, moved, mask, DEFAULT_BLEND_TIME, out, written));
    // Switch tick: an inertialized switch starts the offset at the cached
    // previous filter-point pose, so at elapsed 0 the output equals the record
    // pose (record point == apply point, continuity preserved).
    std::vector<PoseSample> switched = target;
    switched[1].pos[0] = 0.2;
    switched[1].pos[1] = 1.3;
    const bool wrote = filter_point_step(state, 1, true, 1.0 / 60.0, switched, mask, DEFAULT_BLEND_TIME, out, written);
    CHECK(wrote);
    CHECK(written[1]);
    CHECK_FALSE(written[0]);
    CHECK(near(out[1].pos[0], 0.8, 1e-6));
    CHECK(near(out[1].pos[1], 1.0, 1e-6));
    // The output pose is what gets recorded for the next tick.
    CHECK(near(state.cache[1].pos[0], out[1].pos[0], 1e-12));
    // Root is excluded: never offset, never written, cache follows the target.
    CHECK(near(out[0].pos[0], target[0].pos[0], 1e-12));
    CHECK(near(state.cache[0].pos[0], target[0].pos[0], 1e-12));
    // The offset decays and expires back to the target pose.
    bool finished = false;
    for (int step = 0; step < 30; ++step) {
        const bool still_writing = filter_point_step(state, 1, true, 1.0 / 60.0, switched, mask, DEFAULT_BLEND_TIME, out, written);
        if (!still_writing) {
            finished = true;
            CHECK(near(out[1].pos[0], switched[1].pos[0], 1e-9));
            break;
        }
        CHECK(std::abs(out[1].pos[0] - switched[1].pos[0]) <= std::abs(state.cache[1].pos[0] - switched[1].pos[0]) + 0.5);
    }
    CHECK(finished);
}

TEST_CASE("inertialization filter point: first match, cross-fade switch and reset bypass the offset") {
    using namespace mm_inertialization;
    FilterPointState state;
    const std::vector<bool> mask = { true };
    std::vector<PoseSample> first(1, rest_pose());
    first[0].pos[0] = 0.5;
    std::vector<PoseSample> out;
    std::vector<bool> written;
    // First match bypasses: output is the target, nothing written.
    CHECK_FALSE(filter_point_step(state, 0, false, 1.0 / 60.0, first, mask, DEFAULT_BLEND_TIME, out, written));
    CHECK_FALSE(written[0]);
    CHECK(near(out[0].pos[0], 0.5));
    // A switch that selected the cross-fade path bypasses inertialization.
    std::vector<PoseSample> second(1, rest_pose());
    second[0].pos[0] = -1.0;
    CHECK_FALSE(filter_point_step(state, 1, false, 1.0 / 60.0, second, mask, DEFAULT_BLEND_TIME, out, written));
    CHECK_FALSE(written[0]);
    CHECK(near(out[0].pos[0], -1.0));
    CHECK(near(state.cache[0].pos[0], -1.0));
    // Teleport/respawn reset: next step bypasses even on a switch serial.
    filter_point_reset(state);
    CHECK_FALSE(state.initialized);
    std::vector<PoseSample> teleported(1, rest_pose());
    teleported[0].pos[0] = 12.0;
    CHECK_FALSE(filter_point_step(state, 2, true, 1.0 / 60.0, teleported, mask, DEFAULT_BLEND_TIME, out, written));
    CHECK_FALSE(written[0]);
    CHECK(near(out[0].pos[0], 12.0));
}

TEST_CASE("inertialization filter point: skeleton root is never offset or written") {
    using namespace mm_inertialization;
    FilterPointState state;
    const std::vector<bool> mask = { false, true };
    std::vector<PoseSample> pose(2, rest_pose());
    pose[1].pos[0] = 1.0;
    std::vector<PoseSample> out;
    std::vector<bool> written;
    filter_point_step(state, 0, false, 1.0 / 60.0, pose, mask, DEFAULT_BLEND_TIME, out, written);
    filter_point_step(state, 0, false, 1.0 / 60.0, pose, mask, DEFAULT_BLEND_TIME, out, written);
    std::vector<PoseSample> switched = pose;
    // A huge root jump (root motion / body drop) must not feed an offset.
    switched[0].pos[1] = 50.0;
    switched[0].rot[2] = std::sin(0.8);
    switched[0].rot[3] = std::cos(0.8);
    switched[1].pos[0] = 0.1;
    filter_point_step(state, 1, true, 1.0 / 60.0, switched, mask, DEFAULT_BLEND_TIME, out, written);
    CHECK_FALSE(written[0]);
    CHECK(out[0].pos[1] == switched[0].pos[1]);
    CHECK(out[0].rot[2] == switched[0].rot[2]);
    CHECK(out[0].rot[3] == switched[0].rot[3]);
    CHECK(written[1]);
}

TEST_CASE("inertialization: seam selector keeps low and unknown gaps on the cross-fade path") {
    using namespace mm_inertialization;
    CHECK_FALSE(should_inertialize(-1.0, 2.0));
    CHECK_FALSE(should_inertialize(0.0, 2.0));
    CHECK_FALSE(should_inertialize(1.999, 2.0));
    CHECK(should_inertialize(2.0, 2.0));
    CHECK(should_inertialize(8.27, 2.0));
    CHECK_FALSE(should_inertialize(std::nan(""), 2.0));
}


TEST_CASE("inertialization: gap-adaptive duration ramps between base and time_max") {
    using namespace mm_inertialization;
    const double base = 0.2;
    const double time_max = 0.4;
    const double gap_base = 9.9;
    const double gap_max = 10.2;
    CHECK(near(blend_time_for_gap(base, 9.0, gap_base, gap_max, time_max), base));
    CHECK(near(blend_time_for_gap(base, gap_base, gap_base, gap_max, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.0, gap_base, gap_max, time_max), 0.2 + 0.2 * (0.1 / 0.3)));
    CHECK(near(blend_time_for_gap(base, 10.05, gap_base, gap_max, time_max), 0.3));
    CHECK(near(blend_time_for_gap(base, gap_max, gap_base, gap_max, time_max), time_max));
    CHECK(near(blend_time_for_gap(base, 12.0, gap_base, gap_max, time_max), time_max));
    // Legacy defaults base == time_max == 0.2 are output-equal to the base.
    CHECK(near(blend_time_for_gap(0.2, 10.05, 9.9, 10.2, 0.2), 0.2));
    // Invalid or degenerate inputs fall back to the base duration.
    CHECK(near(blend_time_for_gap(base, -1.0, gap_base, gap_max, time_max), base));
    CHECK(near(blend_time_for_gap(base, std::nan(""), gap_base, gap_max, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.05, 10.5, 10.2, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.05, gap_base, gap_base, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.05, gap_base, gap_max, 0.1), base));
    CHECK(near(blend_time_for_gap(base, 10.05, gap_base, gap_max, base), base));
    CHECK(near(blend_time_for_gap(base, 10.05, std::nan(""), gap_max, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.05, -1.0, gap_max, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.05, gap_base, INFINITY, time_max), base));
    CHECK(near(blend_time_for_gap(base, 10.05, gap_base, gap_max, std::nan("")), base));
    CHECK(near(blend_time_for_gap(std::nan(""), 10.05, gap_base, gap_max, time_max), DEFAULT_BLEND_TIME));
    CHECK(near(blend_time_for_gap(0.0, 10.05, gap_base, gap_max, time_max), DEFAULT_BLEND_TIME));
    // Duration semantics: never below the base and never above time_max.
    CHECK(blend_time_for_gap(base, 10.0, gap_base, gap_max, time_max) >= base);
    CHECK(blend_time_for_gap(base, 10.0, gap_base, gap_max, time_max) <= time_max);
    CHECK(blend_time_for_gap(0.2, 12.0, 9.9, 10.2, 0.6) <= 0.6);
}
