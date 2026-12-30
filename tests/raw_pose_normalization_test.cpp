// Engine-free doctest for the raw-snapshot local-pose FK policy unit
// (change fix-raw-pose-root-offset-leak; review round 1: the unit is the single
// snapshot implementation -- validation order, parents-first composition with
// per-bone snapshot-precision staging, structural / non-finite / overflow
// refusal statuses). Rewritten before the implementation.
#include "vendor/doctest.h"

#include "raw_pose_normalization.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace {

bool near(double a, double b, double eps = 1e-6) {
    return std::abs(a - b) <= eps;
}

double nan_value() {
    return std::numeric_limits<double>::quiet_NaN();
}

double inf_value() {
    return std::numeric_limits<double>::infinity();
}

// Snapshot storage precision (the addon builds single precision: Godot
// `real_t` is float32): the unit stages every bone's composed pose at this
// precision before it is used as a parent and before it is written out.
double fr(double value) {
    return static_cast<double>(static_cast<float>(value));
}

// Independent re-implementation of the documented arithmetic (same operation
// order as the contract: norm_sq sum, reciprocal sqrt multiply, Hamilton
// product, quaternion rotation, float32 staging).
void ref_normalize(const double q[4], double out[4]) {
    const double norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    const double inv_norm = 1.0 / std::sqrt(norm_sq);
    for (int index = 0; index < 4; ++index) {
        out[index] = q[index] * inv_norm;
    }
}

void ref_mul(const double a[4], const double b[4], double out[4]) {
    const double ax = a[0], ay = a[1], az = a[2], aw = a[3];
    const double bx = b[0], by = b[1], bz = b[2], bw = b[3];
    out[0] = aw * bx + ax * bw + ay * bz - az * by;
    out[1] = aw * by - ax * bz + ay * bw + az * bx;
    out[2] = aw * bz + ax * by - ay * bx + az * bw;
    out[3] = aw * bw - ax * bx - ay * by - az * bz;
}

void ref_rotate(const double q[4], const double v[3], double out[3]) {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    const double tx = 2.0 * (y * v[2] - z * v[1]);
    const double ty = 2.0 * (z * v[0] - x * v[2]);
    const double tz = 2.0 * (x * v[1] - y * v[0]);
    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

const double S = 0.7071067811865475244; // sin/cos of 45 degrees.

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

using mm_raw_pose::SnapshotStatus;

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
    double out_pos[9];
    double out_rot[12];
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
    // Root is at rest (no component of the stale drop).
    CHECK(out_pos[0] == rest_pos[0]);
    CHECK(out_pos[1] == rest_pos[1]);
    CHECK(out_pos[2] == rest_pos[2]);
    CHECK(out_rot[3] == 1.0);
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
    CHECK(build_snapshot_globals(
        dropped_local, local_rot, parents, 1, 0, rest_nonzero, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
    CHECK(out_pos[0] == fr(rest_nonzero[0]));
    CHECK(out_pos[1] == fr(rest_nonzero[1]));
    CHECK(out_pos[2] == fr(rest_nonzero[2]));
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
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
    // Root position: rest position, staged at snapshot precision.
    for (int index = 0; index < 3; ++index) {
        CHECK(out_pos[index] == fr(rest_pos[index]));
    }
    // Root rotation: normalized rest rotation, staged at snapshot precision.
    double normalized_rest[4];
    ref_normalize(rest_rot, normalized_rest);
    for (int index = 0; index < 4; ++index) {
        CHECK(out_rot[index] == fr(normalized_rest[index]));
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
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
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
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
    // Child global position: R(90 Z) * (1, 0, 0) = (0, 1, 0).
    CHECK(near(out_pos[3], 0.0));
    CHECK(near(out_pos[4], 1.0));
    CHECK(near(out_pos[5], 0.0));
    // Child global rotation: q_root * q_child.
    double root_normalized[4];
    double child_normalized[4];
    double child_product[4];
    double expected_child_rot[4];
    ref_normalize(rest_rot, root_normalized);
    ref_normalize(&local_rot[4], child_normalized);
    ref_mul(root_normalized, child_normalized, child_product);
    ref_normalize(child_product, expected_child_rot);
    for (int index = 0; index < 4; ++index) {
        CHECK(near(out_rot[4 + index], expected_child_rot[index]));
    }
    // Grandchild global position: child_pos + R(child_rot) * (0, 0, 1).
    double offset[3];
    const double grandchild_local[3] = { 0.0, 0.0, 1.0 };
    ref_rotate(expected_child_rot, grandchild_local, offset);
    CHECK(near(out_pos[6], out_pos[3] + offset[0]));
    CHECK(near(out_pos[7], out_pos[4] + offset[1]));
    CHECK(near(out_pos[8], out_pos[5] + offset[2]));
    // Grandchild rotation: child_rot * identity = child_rot.
    for (int index = 0; index < 4; ++index) {
        CHECK(near(out_rot[8 + index], expected_child_rot[index]));
    }
}

TEST_CASE("raw pose normalization: each bone is staged at snapshot (float32) precision before it is used as a parent") {
    using namespace mm_raw_pose;
    // Values chosen so a pure-double chain differs from the float32-staged one.
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.1, 0.2, 0.3, 0.4 };
    const double local_pos[9] = {
        0.0, 0.0, 0.0,
        1.234567, 0.000123, -5.6789,
        0.9876543, -0.1234567, 2.3456789,
    };
    const double local_rot[12] = {
        0.0, 0.0, 0.0, 1.0,
        0.31, -0.42, 0.53, 0.61,
        0.5, 0.5, 0.5, 0.5,
    };
    const int32_t parents[3] = { -1, 0, 1 };
    double out_pos[9];
    double out_rot[12];
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 3, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);

    // Expected: the documented per-bone staging (normalize in double, stage to
    // float32, compose the child from the staged parent pose, stage again).
    double exp_pos[9];
    double exp_rot[12];
    for (int index = 0; index < 3; ++index) {
        exp_pos[index] = fr(rest_pos[index]);
    }
    double normalized[4];
    ref_normalize(rest_rot, normalized);
    for (int index = 0; index < 4; ++index) {
        exp_rot[index] = fr(normalized[index]);
    }
    for (int bone = 1; bone < 3; ++bone) {
        const int32_t parent = parents[bone];
        double parent_rot[4];
        ref_normalize(&exp_rot[parent * 4], parent_rot);
        double bone_local_rot[4];
        ref_normalize(&local_rot[bone * 4], bone_local_rot);
        double rotated[3];
        ref_rotate(parent_rot, &local_pos[bone * 3], rotated);
        for (int index = 0; index < 3; ++index) {
            exp_pos[bone * 3 + index] = fr(exp_pos[parent * 3 + index] + rotated[index]);
        }
        double composed[4];
        ref_mul(parent_rot, bone_local_rot, composed);
        ref_normalize(composed, normalized);
        for (int index = 0; index < 4; ++index) {
            exp_rot[bone * 4 + index] = fr(normalized[index]);
        }
    }
    for (int index = 0; index < 9; ++index) {
        CHECK(out_pos[index] == exp_pos[index]);
    }
    for (int index = 0; index < 12; ++index) {
        CHECK(out_rot[index] == exp_rot[index]);
    }

    // A pure-double chain (no staging between bones) must NOT match: the
    // per-bone float32 staging is the pinned semantics, not an accident.
    double dbl_pos[9];
    double dbl_rot[12];
    for (int index = 0; index < 3; ++index) {
        dbl_pos[index] = rest_pos[index];
    }
    ref_normalize(rest_rot, normalized);
    for (int index = 0; index < 4; ++index) {
        dbl_rot[index] = normalized[index];
    }
    for (int bone = 1; bone < 3; ++bone) {
        const int32_t parent = parents[bone];
        double parent_rot[4];
        ref_normalize(&dbl_rot[parent * 4], parent_rot);
        double bone_local_rot[4];
        ref_normalize(&local_rot[bone * 4], bone_local_rot);
        double rotated[3];
        ref_rotate(parent_rot, &local_pos[bone * 3], rotated);
        for (int index = 0; index < 3; ++index) {
            dbl_pos[bone * 3 + index] = dbl_pos[parent * 3 + index] + rotated[index];
        }
        double composed[4];
        ref_mul(parent_rot, bone_local_rot, composed);
        ref_normalize(composed, normalized);
        for (int index = 0; index < 4; ++index) {
            dbl_rot[bone * 4 + index] = normalized[index];
        }
    }
    bool differs_from_double = false;
    for (int index = 0; index < 9; ++index) {
        differs_from_double = differs_from_double || out_pos[index] != dbl_pos[index];
    }
    for (int index = 0; index < 12; ++index) {
        differs_from_double = differs_from_double || out_rot[index] != dbl_rot[index];
    }
    CHECK(differs_from_double);
}

TEST_CASE("raw pose normalization: parent order and parent chain are validated (structural refusal)") {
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
        local_pos, local_rot, valid_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
    CHECK_FALSE(is_sentinel(out_pos, out_rot));

    // A parent at or after its child (needs a forward pass past the child) is a
    // structural refusal: outputs untouched.
    const int32_t reversed_parents[2] = { -1, 1 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, reversed_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::structural);
    CHECK(is_sentinel(out_pos, out_rot));

    // Non-root bone with no parent (second parentless bone): structural.
    const int32_t orphan_parents[2] = { -1, -1 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, orphan_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::structural);
    CHECK(is_sentinel(out_pos, out_rot));

    // Out-of-range parent index: structural.
    const int32_t oob_parents[2] = { -1, 5 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, oob_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::structural);
    CHECK(is_sentinel(out_pos, out_rot));

    // The root must be parentless: a root that claims a parent is structural.
    const int32_t rooted_child_parents[2] = { 1, 0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, rooted_child_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::structural);
    CHECK(is_sentinel(out_pos, out_rot));

    // Structural refusal wins over a non-finite input on the same bone
    // (pinned validation order: parent chain first, then finiteness).
    const double nan_local_pos[6] = { 0.0, 0.0, 0.0, nan_value(), 0.0, 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        nan_local_pos, local_rot, reversed_parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::structural);
    CHECK(is_sentinel(out_pos, out_rot));
}

TEST_CASE("raw pose normalization: invalid arguments and invalid root index are refused untouched") {
    using namespace mm_raw_pose;
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double local_pos[6] = { 0.0, 0.0, 0.0, 0.5, 0.0, 0.0 };
    const double local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    const int32_t parents[2] = { -1, 0 };
    double out_pos[6];
    double out_rot[8];

    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        nullptr, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, nullptr, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, nullptr, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, nullptr, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, nullptr) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 0, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, -1, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, -1, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 2, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::invalid_argument);
    // Root 1 has a parent in this layout: structural, not invalid_argument.
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 1, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::structural);
    CHECK(is_sentinel(out_pos, out_rot));
}

TEST_CASE("raw pose normalization: non-finite and degenerate inputs are no-ops (non_finite refusal)") {
    using namespace mm_raw_pose;
    const double rest_pos[3] = { 0.0, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double local_pos[6] = { 0.0, 0.0, 0.0, 0.5, 0.0, 0.0 };
    const double local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    const int32_t parents[2] = { -1, 0 };
    double out_pos[6];
    double out_rot[8];

    // Non-finite local position / rotation.
    double nan_pos[6] = { 0.0, 0.0, 0.0, 0.5, 0.0, 0.0 };
    nan_pos[4] = nan_value();
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        nan_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::non_finite);
    CHECK(is_sentinel(out_pos, out_rot));
    double inf_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    inf_rot[5] = inf_value();
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, inf_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::non_finite);
    CHECK(is_sentinel(out_pos, out_rot));

    // Non-finite rest root.
    const double nan_rest_pos[3] = { 0.0, nan_value(), 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, nan_rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::non_finite);
    CHECK(is_sentinel(out_pos, out_rot));
    const double inf_rest_rot[4] = { 0.0, 0.0, 0.0, inf_value() };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, inf_rest_rot, out_pos, out_rot) == SnapshotStatus::non_finite);
    CHECK(is_sentinel(out_pos, out_rot));

    // Degenerate (zero-norm) quaternions: no rotation can be composed.
    const double zero_local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, zero_local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::non_finite);
    CHECK(is_sentinel(out_pos, out_rot));
    const double zero_rest_rot[4] = { 0.0, 0.0, 0.0, 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, zero_rest_rot, out_pos, out_rot) == SnapshotStatus::non_finite);
    CHECK(is_sentinel(out_pos, out_rot));

    // Sanity: the same valid input without the poison is built.
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot) == SnapshotStatus::ok);
    CHECK(out_pos[0] == rest_pos[0]);
    CHECK(near(out_pos[3], 0.5));
}

TEST_CASE("raw pose normalization: a composed pose that leaves snapshot precision is an overflow refusal") {
    using namespace mm_raw_pose;
    // Float-representable finite inputs whose child composition exceeds the
    // float32 snapshot range: the double sum is still finite (6e38), the
    // rounded child pose is not. The root (already staged) is reported as a
    // partial output and MUST be discarded by the caller (never committed and
    // never non-finite).
    const double rest_pos[3] = { 3.0e38, 0.0, 0.0 };
    const double rest_rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    const double local_pos[6] = { 0.0, 0.0, 0.0, 3.0e38, 0.0, 0.0 };
    const double local_rot[8] = { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    const int32_t parents[2] = { -1, 0 };
    double out_pos[6];
    double out_rot[8];
    fill_sentinel(out_pos, out_rot);
    const SnapshotStatus status = build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, rest_pos, rest_rot, out_pos, out_rot);
    CHECK(status == SnapshotStatus::overflow);
    // Partial outputs: the root is written and finite; the child is not written
    // and no non-finite value ever appears in the output buffers.
    CHECK(std::isfinite(out_pos[0]));
    CHECK(out_pos[0] == fr(rest_pos[0]));
    CHECK(out_pos[3] == 123.25);
    CHECK(out_pos[4] == 123.25);
    CHECK(out_pos[5] == 123.25);
    for (int index = 0; index < 6; ++index) {
        CHECK(std::isfinite(out_pos[index]));
    }
    for (int index = 0; index < 8; ++index) {
        CHECK(std::isfinite(out_rot[index]));
    }
    // A root rest pose that itself leaves snapshot precision is refused before
    // anything is written.
    const double huge_rest[3] = { 1.0e300, 0.0, 0.0 };
    fill_sentinel(out_pos, out_rot);
    CHECK(build_snapshot_globals(
        local_pos, local_rot, parents, 2, 0, huge_rest, rest_rot, out_pos, out_rot) == SnapshotStatus::overflow);
    CHECK(is_sentinel(out_pos, out_rot));
}
