// Engine-free doctest for the raw-snapshot local-pose FK policy unit
// (change fix-raw-pose-root-offset-leak, task 1.5: the snapshot's global poses
// are recomputed from the mixer-authored local pos/rot with the root at rest
// and the rest scale). Rewritten before the implementation.
#include "vendor/doctest.h"

#include "raw_pose_normalization.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace {

bool near(double a, double b, double eps = 1e-9) {
    return std::abs(a - b) <= eps;
}

double nan_value() {
    return std::numeric_limits<double>::quiet_NaN();
}

double inf_value() {
    return std::numeric_limits<double>::infinity();
}

// Independent quaternion helpers so the expected values are not produced by the
// unit under test (Hamilton product, q = [x, y, z, w]).
void quat_mul(const double a[4], const double b[4], double out[4]) {
    const double ax = a[0], ay = a[1], az = a[2], aw = a[3];
    const double bx = b[0], by = b[1], bz = b[2], bw = b[3];
    out[0] = aw * bx + ax * bw + ay * bz - az * by;
    out[1] = aw * by - ax * bz + ay * bw + az * bx;
    out[2] = aw * bz + ax * by - ay * bx + az * bw;
    out[3] = aw * bw - ax * bx - ay * by - az * bz;
}

void quat_normalize(const double q[4], double out[4]) {
    const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int index = 0; index < 4; ++index) {
        out[index] = q[index] / norm;
    }
}

void quat_rotate(const double q[4], const double v[3], double out[3]) {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    // t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    const double tx = 2.0 * (y * v[2] - z * v[1]);
    const double ty = 2.0 * (z * v[0] - x * v[2]);
    const double tz = 2.0 * (x * v[1] - y * v[0]);
    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

const double S = 0.7071067811865475244; // sin/cos of 45 degrees.

} // namespace

TEST_CASE("raw pose normalization: replaces the root local pose with rest and removes its offset from descendants") {
    using namespace mm_raw_pose;
    // Three-bone chain: root(0) -> child(1) -> grandchild(2). The root's local
    // pose carries the stale presentation drop; the rest root is identity.
    const double local_pos[9] = {
        0.0, -0.25, 0.0,            // root: stale drop, must be replaced by rest
        0.5, 0.75, -0.25,           // child
        0.0, 0.5, 0.1,              // grandchild (parent-relative)
    };
    const double local_rot[12] = {
        0.0, 0.0, 0.0, 1.0,
        0.0, 0.0, 0.0, 1.0,
        0.0, 0.0, 0.0, 1.0,
    };
    const int32_t parents[3] = { -1, 0, 1 };
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    double out_pos[9] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    double out_rot[12] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    REQUIRE(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot));
    // Root is at rest (no component of the stale drop).
    CHECK(out_pos[0] == rest_pos[0]);
    CHECK(out_pos[1] == rest_pos[1]);
    CHECK(out_pos[2] == rest_pos[2]);
    CHECK(near(out_rot[3], 1.0, 1e-12));
    // Descendants compose from the rest root: the drop never reaches them.
    CHECK(near(out_pos[3], 0.5));
    CHECK(near(out_pos[4], 0.75));
    CHECK(near(out_pos[5], -0.25));
    CHECK(near(out_pos[6], 0.5));
    CHECK(near(out_pos[7], 1.25));
    CHECK(near(out_pos[8], -0.15));
    // A non-zero rest root position shifts the whole chain; the drop is still
    // absent (any magnitude: terrain-composed drops reach > 0.3 m).
    const double rest_nonzero[3] = { 0.1, 0.9, -0.2 };
    const double dropped_local[3] = { 0.0, -0.32, 0.0 };
    REQUIRE(build_snapshot_globals(
        dropped_local, local_rot, parents, 1, 0, rest_nonzero, rest_rot, out_pos, out_rot));
    CHECK(out_pos[0] == rest_nonzero[0]);
    CHECK(out_pos[1] == rest_nonzero[1]);
    CHECK(out_pos[2] == rest_nonzero[2]);
}

TEST_CASE("raw pose normalization: the root global pose is its rest transform") {
    using namespace mm_raw_pose;
    // Rest root translated and rotated 90 degrees about +Z; the root's local
    // pose is arbitrary garbage and must be ignored.
    const double rest_pos[3] = { 0.25, 0.5, -0.125 };
    const double rest_rot[4] = { 0.0, 0.0, S, S };
    const double local_pos[6] = { 5.0, -0.3, 2.0, 1.0, 0.0, 0.0 };
    const double local_rot[8] = {
        0.1, 0.2, 0.3, 0.9273618495495703,
        0.0, 0.0, 0.0, 1.0,
    };
    const int32_t parents[2] = { -1, 0 };
    double out_pos[6];
    double out_rot[8];
    REQUIRE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    for (int index = 0; index < 3; ++index) {
        CHECK(out_pos[index] == rest_pos[index]);
    }
    double expected_root_rot[4];
    quat_normalize(rest_rot, expected_root_rot);
    for (int index = 0; index < 4; ++index) {
        CHECK(near(out_rot[index], expected_root_rot[index], 1e-12));
    }
    // Child at local (1, 0, 0): global = rest_pos + R(90 deg Z) * (1, 0, 0).
    CHECK(near(out_pos[3], 0.25));
    CHECK(near(out_pos[4], 1.5));
    CHECK(near(out_pos[5], -0.125));
}

TEST_CASE("raw pose normalization: rest scale - local offsets are never scaled and presentation scale is not an input") {
    using namespace mm_raw_pose;
    // Root at rest identity; child local (1, 0, 0) rotated 90 degrees about +Z;
    // grandchild local (1, 0, 0). A scaled FK would multiply the offsets; the
    // unit has no scale input at all (rest/unit scale), so the chain is:
    // child = (1, 0, 0), grandchild = child + R(90 Z) * (1, 0, 0) = (1, 1, 0).
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double local_pos[9] = {
        0.0, 0.0, 0.0,
        1.0, 0.0, 0.0,
        1.0, 0.0, 0.0,
    };
    const double local_rot[12] = {
        0.0, 0.0, 0.0, 1.0,
        0.0, 0.0, S, S,
        0.0, 0.0, 0.0, 1.0,
    };
    const int32_t parents[3] = { -1, 0, 1 };
    double out_pos[9];
    double out_rot[12];
    REQUIRE(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(near(out_pos[3], 1.0));
    CHECK(near(out_pos[4], 0.0));
    CHECK(near(out_pos[5], 0.0));
    CHECK(near(out_pos[6], 1.0));
    CHECK(near(out_pos[7], 1.0));
    CHECK(near(out_pos[8], 0.0));
    // The unit's public surface carries no scale operand at all (local pos/rot,
    // parents and rest pos/rot only): a scale residue has no path into the
    // snapshot.
}

TEST_CASE("raw pose normalization: rotation composes along the parent chain") {
    using namespace mm_raw_pose;
    // Root rest = 90 deg about Z; child local rot = 90 deg about Y at local
    // (1, 0, 0); grandchild local rot identity at local (0, 0, 1).
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, S, S };
    const double local_pos[9] = {
        0.0, 0.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0,
    };
    const double local_rot[12] = {
        0.0, 0.0, 0.0, 1.0,
        0.0, S, 0.0, S,
        0.0, 0.0, 0.0, 1.0,
    };
    const int32_t parents[3] = { -1, 0, 1 };
    double out_pos[9];
    double out_rot[12];
    REQUIRE(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot));
    // Child global position: R(90 Z) * (1, 0, 0) = (0, 1, 0).
    CHECK(near(out_pos[3], 0.0));
    CHECK(near(out_pos[4], 1.0));
    CHECK(near(out_pos[5], 0.0));
    // Child global rotation: q_root * q_child.
    double expected_child_rot[4];
    double child_product[4];
    quat_mul(rest_rot, &local_rot[4], child_product);
    quat_normalize(child_product, expected_child_rot);
    for (int index = 0; index < 4; ++index) {
        CHECK(near(out_rot[4 + index], expected_child_rot[index], 1e-12));
    }
    // Grandchild global position: child_pos + R(child_rot) * (0, 0, 1).
    double offset[3];
    const double grandchild_local[3] = { 0.0, 0.0, 1.0 };
    quat_rotate(expected_child_rot, grandchild_local, offset);
    CHECK(near(out_pos[6], out_pos[3] + offset[0]));
    CHECK(near(out_pos[7], out_pos[4] + offset[1]));
    CHECK(near(out_pos[8], out_pos[5] + offset[2]));
    // Grandchild rotation: child_rot * identity = child_rot.
    for (int index = 0; index < 4; ++index) {
        CHECK(near(out_rot[8 + index], expected_child_rot[index], 1e-12));
    }
}

namespace {

// Fills the output buffers with a sentinel so a refused call is proven to leave
// them untouched.
void fill_sentinel(double out_pos[6], double out_rot[8]) {
    for (int index = 0; index < 6; ++index) {
        out_pos[index] = 123.25;
    }
    for (int index = 0; index < 8; ++index) {
        out_rot[index] = -7.5;
    }
}

bool is_sentinel(const double out_pos[6], const double out_rot[8]) {
    double expected_pos[6];
    double expected_rot[8];
    fill_sentinel(expected_pos, expected_rot);
    return std::memcmp(out_pos, expected_pos, sizeof(expected_pos)) == 0 &&
           std::memcmp(out_rot, expected_rot, sizeof(expected_rot)) == 0;
}

} // namespace

TEST_CASE("raw pose normalization: parent order and parent chain are validated") {
    using namespace mm_raw_pose;
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double local_pos[6] = { 0.0, 0.0, 0.0, 0.5, 0.0, 0.0 };
    const double local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    double out_pos[6];
    double out_rot[8];

    // Parents-first (parent index < bone index) is the valid order.
    const int32_t valid_parents[2] = { -1, 0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, valid_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK_FALSE(is_sentinel(out_pos, out_rot));

    // A parent at or after its child (needs a forward pass past the child) is an
    // invalid chain: no-op, outputs untouched.
    const int32_t reversed_parents[2] = { -1, 1 };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, reversed_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Non-root bone with no parent (second parentless bone): invalid.
    const int32_t orphan_parents[2] = { -1, -1 };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, orphan_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Out-of-range parent index: invalid.
    const int32_t oob_parents[2] = { -1, 5 };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, oob_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // The root must be parentless: a root that claims a parent is invalid.
    const int32_t rooted_child_parents[2] = { 1, 0 };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, rooted_child_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));
}

TEST_CASE("raw pose normalization: empty, invalid-root and non-finite inputs are no-ops") {
    using namespace mm_raw_pose;
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double local_pos[6] = { 0.0, 0.0, 0.0, 0.5, 0.0, 0.0 };
    const double local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    const int32_t parents[2] = { -1, 0 };
    double out_pos[6];
    double out_rot[8];

    // Null pointers / empty or non-positive count.
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        nullptr, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 0, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, -1, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, nullptr, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Invalid root index: the chosen root must be the parentless bone.
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, -1, rest_pos, rest_rot, out_pos, out_rot));
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 2, rest_pos, rest_rot, out_pos, out_rot));
    // Root 1 has a parent in this layout: invalid.
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 1, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Non-finite local position / rotation.
    double nan_pos[6] = { 0.0, 0.0, 0.0, 0.5, 0.0, 0.0 };
    nan_pos[4] = nan_value();
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        nan_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));
    double inf_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    inf_rot[5] = inf_value();
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, inf_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Non-finite rest root.
    const double nan_rest_pos[3] = { 0.0, nan_value(), 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, nan_rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));
    const double inf_rest_rot[4] = { 0.0, 0.0, 0.0, inf_value() };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, inf_rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Degenerate (zero-norm) quaternions: no rotation can be composed.
    double zero_local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    zero_local_rot[4] = 0.0;
    zero_local_rot[5] = 0.0;
    zero_local_rot[6] = 0.0;
    zero_local_rot[7] = 0.0;
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, zero_local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));
    const double zero_rest_rot[4] = { 0.0, 0.0, 0.0, 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK_FALSE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, zero_rest_rot, out_pos, out_rot));
    CHECK(is_sentinel(out_pos, out_rot));

    // Sanity: the same valid input without the poison is built.
    fill_sentinel(out_pos, out_rot);
    REQUIRE(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot));
    CHECK(out_pos[0] == rest_pos[0]);
    CHECK(near(out_pos[3], 0.5));
}
