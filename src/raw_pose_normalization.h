#pragma once

// Engine-free raw-snapshot local-pose FK policy unit
// (change fix-raw-pose-root-offset-leak, design D1 as reworked after the C2
// block and the oracle investigation; review round 1 made this unit the SINGLE
// snapshot implementation).
//
// The raw mixer-output snapshot the intent query reads (KI-043) must carry only
// mixer-authored bone values. The mixer writes every clip's local POSITION_3D +
// ROTATION_3D tracks for all 93 bones (all 31 clips); the root's tracks are
// consumed as ROOT MOTION by the tree, so the mixer never writes the root BONE,
// and no clip carries SCALE_3D tracks. Two presentation-owned values therefore
// persist on the live skeleton at the capture point:
//   * the root bone local pose (the foot-lock body drop, its only runtime
//     writer), and
//   * the local SCALE of descendant bones (the foot lock's event-correction
//     basis residue, KI_0068; no clip animates scale, so the mixer never
//     resets it).
// The snapshot is therefore recomputed as a global FK from the mixer-authored
// local pos/rot only: the root local pose is replaced by the root's rest
// transform (`get_bone_rest(root)`) and every local scale is ignored (rest/unit
// scale). Post-processing the sampled engine global poses cannot be exact:
// those are float32 FK results that already carry the previous tick's drop, and
// the local scale is a real separate channel.
//
// The unit has NO scale operand at all: a presentation-owned scale residue has
// no path into the snapshot.
//
// Single implementation contract (review round 1): the runtime wrapper stages
// the mixer-authored local pos/rot + parent indices and calls
// `build_snapshot_globals`; it duplicates neither the validation nor the
// parents-first composition. Refusal statuses let the wrapper distinguish a
// structural rig/parent-layout failure (logged once) from a transient
// non-finite tick (silent, KI-036).
//
// Snapshot precision: the snapshot buffer holds Godot `real_t`, which is
// single precision (float32) in the addon's shipped single-precision builds.
// Every bone's composed pose is normalized in double, staged at that precision
// (float32) and only then written out AND used as the parent pose of its
// children. That per-bone staging is the pinned runtime's exact arithmetic
// (a child reads the parent's staged pose, not an unrounded double
// intermediate) and is doctest-pinned.
//
// Future caveats (design Risks):
//   * Root motion: if a future tree stopped consuming the root tracks as root
//     motion, the mixer would write the root bone and the root-at-rest override
//     would discard real clip data. `character_scene_check.gd`'s
//     `root_motion_track` pin and the integration root pin fail loud on such a
//     configuration change.
//   * SCALE_3D tracks: a future clip carrying scale tracks would have its scale
//     discarded (rest scale). No clip today has scale tracks (31/31 clips = 93
//     pos + 93 rot tracks); a clip-set change that adds them must revisit this
//     decision.
//
// Non-finite discipline (KI-036): a non-finite or degenerate input never enters
// a bone-affecting result, and no non-finite value is ever written into the
// output buffers.
//
// Parent order: globals are composed parents-first in one forward pass, so a
// parent index must be smaller than its child's index (verified on this rig: 0
// violations, single parentless root at index 0). An invalid parent chain (root
// not parentless, non-root parentless, parent at/after the child, out of range)
// is refused instead of composed in the wrong order.

#include <cmath>
#include <cstdint>
#include <cstddef>

namespace mm_raw_pose {

// Result of one snapshot build. Only `ok` means the output buffers hold a
// complete snapshot.
//   invalid_argument : null buffer, count <= 0, or root index out of range
//   structural       : the root bone is not parentless, a non-root bone has no
//                      parent, or a parent index is not smaller than its
//                      child's (the bone layout is not parents-first)
//   non_finite       : the rest root or a local pos/rot is non-finite or has a
//                      degenerate (zero-norm) quaternion (KI-036)
//   overflow         : fully validated finite inputs whose composed pose leaves
//                      the snapshot's real precision (or a double composition
//                      overflows)
enum class SnapshotStatus {
    ok = 0,
    invalid_argument,
    structural,
    non_finite,
    overflow,
};

namespace detail {

inline bool all_finite(const double* values, int count) {
    for (int index = 0; index < count; ++index) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    return true;
}

// A usable rotation input: finite components and a finite, non-zero norm.
inline bool valid_quat(const double rot[4]) {
    if (!all_finite(rot, 4)) {
        return false;
    }
    const double norm_sq = rot[0] * rot[0] + rot[1] * rot[1] + rot[2] * rot[2] + rot[3] * rot[3];
    return std::isfinite(norm_sq) && norm_sq > 0.0;
}

inline bool quat_normalize(double quat[4]) {
    const double norm_sq =
        quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3];
    if (!std::isfinite(norm_sq) || !(norm_sq > 0.0)) {
        return false;
    }
    const double inv_norm = 1.0 / std::sqrt(norm_sq);
    for (int index = 0; index < 4; ++index) {
        quat[index] *= inv_norm;
    }
    return true;
}

// Hamilton product a * b (q = [x, y, z, w]); out must not alias an input.
inline void quat_mul(const double a[4], const double b[4], double out[4]) {
    const double ax = a[0], ay = a[1], az = a[2], aw = a[3];
    const double bx = b[0], by = b[1], bz = b[2], bw = b[3];
    out[0] = aw * bx + ax * bw + ay * bz - az * by;
    out[1] = aw * by - ax * bz + ay * bw + az * bx;
    out[2] = aw * bz + ax * by - ay * bx + az * bw;
    out[3] = aw * bw - ax * bx - ay * by - az * bz;
}

// Rotates `v` by the unit quaternion `q`: v' = v + w*t + cross(q.xyz, t) with
// t = 2 * cross(q.xyz, v).
inline void quat_rotate(const double q[4], const double v[3], double out[3]) {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    const double tx = 2.0 * (y * v[2] - z * v[1]);
    const double ty = 2.0 * (z * v[0] - x * v[2]);
    const double tz = 2.0 * (x * v[1] - y * v[0]);
    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

// Snapshot storage precision (Godot `real_t` in the single-precision builds):
// a composed value is staged to float32 before it is written out or used as a
// parent pose.
inline double round_to_real(double value) {
    return static_cast<double>(static_cast<float>(value));
}

// The root's global pose: its local pose is replaced by the rest transform
// (`get_bone_rest(root)`), and the root is parentless, so its global pose IS
// the rest transform (position exact, rotation normalized in double).
inline bool root_global_pose(
    const double rest_root_pos[3],
    const double rest_root_rot[4],
    double out_pos[3],
    double out_rot[4]) {
    if (!all_finite(rest_root_pos, 3) || !valid_quat(rest_root_rot)) {
        return false;
    }
    double normalized[4] = { rest_root_rot[0], rest_root_rot[1], rest_root_rot[2], rest_root_rot[3] };
    if (!quat_normalize(normalized)) {
        return false;
    }
    out_pos[0] = rest_root_pos[0];
    out_pos[1] = rest_root_pos[1];
    out_pos[2] = rest_root_pos[2];
    for (int index = 0; index < 4; ++index) {
        out_rot[index] = normalized[index];
    }
    return true;
}

// One child bone's global pose from its parent's (staged) global pose and its
// own mixer-authored local pos/rot: pos = parent_pos + R(parent_rot) *
// local_pos, rot = normalize(parent_rot * local_rot). Local scale is not an
// operand (rest/unit scale).
inline bool compose_child_global(
    const double parent_pos[3],
    const double parent_rot[4],
    const double local_pos[3],
    const double local_rot[4],
    double out_pos[3],
    double out_rot[4]) {
    if (!all_finite(parent_pos, 3) || !valid_quat(parent_rot) ||
        !all_finite(local_pos, 3) || !valid_quat(local_rot)) {
        return false;
    }
    double parent_normalized[4] = { parent_rot[0], parent_rot[1], parent_rot[2], parent_rot[3] };
    double local_normalized[4] = { local_rot[0], local_rot[1], local_rot[2], local_rot[3] };
    if (!quat_normalize(parent_normalized) || !quat_normalize(local_normalized)) {
        return false;
    }
    double rotated[3];
    quat_rotate(parent_normalized, local_pos, rotated);
    double composed_pos[3];
    for (int index = 0; index < 3; ++index) {
        composed_pos[index] = parent_pos[index] + rotated[index];
    }
    if (!all_finite(composed_pos, 3)) {
        return false;
    }
    double composed_rot[4];
    quat_mul(parent_normalized, local_normalized, composed_rot);
    if (!quat_normalize(composed_rot)) {
        return false;
    }
    for (int index = 0; index < 3; ++index) {
        out_pos[index] = composed_pos[index];
    }
    for (int index = 0; index < 4; ++index) {
        out_rot[index] = composed_rot[index];
    }
    return true;
}

// Stages one bone's pose at snapshot precision: rounds to float32 and verifies
// every rounded component is finite BEFORE writing any of the seven values, so
// a non-finite value can never appear in the output buffers.
inline bool stage_bone_pose(
    const double pos[3],
    const double rot[4],
    double* out_pos,
    double* out_rot,
    size_t pos_offset,
    size_t rot_offset) {
    double rounded_pos[3];
    double rounded_rot[4];
    for (int index = 0; index < 3; ++index) {
        rounded_pos[index] = round_to_real(pos[index]);
        if (!std::isfinite(rounded_pos[index])) {
            return false;
        }
    }
    for (int index = 0; index < 4; ++index) {
        rounded_rot[index] = round_to_real(rot[index]);
        if (!std::isfinite(rounded_rot[index])) {
            return false;
        }
    }
    for (int index = 0; index < 3; ++index) {
        out_pos[pos_offset + static_cast<size_t>(index)] = rounded_pos[index];
    }
    for (int index = 0; index < 4; ++index) {
        out_rot[rot_offset + static_cast<size_t>(index)] = rounded_rot[index];
    }
    return true;
}

} // namespace detail

// Builds every bone's global pos/rot parents-first from the mixer-authored
// local pos/rot: `count` bones, the root bone's local pose replaced by
// `rest_root_pos`/`rest_root_rot`, rest/unit scale (no local scale operand).
// `local_pos`/`out_pos` are `count * 3` doubles, `local_rot`/`out_rot` are
// `count * 4` doubles (quaternion x, y, z, w), and `parent_indices` is `count`
// bone parent indices (-1 for a parentless bone).
//
// Validation order (the pinned order): arguments and root index first, then
// the rest root, then for each bone in index order the parent-chain check
// (structural) followed by that bone's local finiteness/degeneracy check
// (non_finite).
//
// Refusal contract:
//   * `invalid_argument`, `structural` and `non_finite` are pre-validation
//     refusals: the output buffers are left untouched (a true no-op).
//   * `overflow` is raised only after full validation, when a composed pose
//     leaves snapshot precision (or a double composition overflows). Bones
//     composed before the failing one may already be staged into the outputs,
//     so the caller MUST discard the outputs and keep its previous snapshot. No
//     non-finite value is ever written into the output buffers.
inline SnapshotStatus build_snapshot_globals(
    const double* local_pos,
    const double* local_rot,
    const int32_t* parent_indices,
    int32_t count,
    int32_t root_idx,
    const double rest_root_pos[3],
    const double rest_root_rot[4],
    double* out_pos,
    double* out_rot) {
    if (local_pos == nullptr || local_rot == nullptr || parent_indices == nullptr ||
        out_pos == nullptr || out_rot == nullptr) {
        return SnapshotStatus::invalid_argument;
    }
    if (count <= 0 || root_idx < 0 || root_idx >= count) {
        return SnapshotStatus::invalid_argument;
    }
    if (!detail::all_finite(rest_root_pos, 3) || !detail::valid_quat(rest_root_rot)) {
        return SnapshotStatus::non_finite;
    }
    for (int32_t bone = 0; bone < count; ++bone) {
        const int32_t parent = parent_indices[bone];
        if (bone == root_idx) {
            if (parent >= 0) {
                return SnapshotStatus::structural;
            }
        } else if (parent < 0 || parent >= bone) {
            return SnapshotStatus::structural;
        }
        if (!detail::all_finite(&local_pos[static_cast<size_t>(bone) * 3], 3) ||
            !detail::valid_quat(&local_rot[static_cast<size_t>(bone) * 4])) {
            return SnapshotStatus::non_finite;
        }
    }
    double root_pos[3];
    double root_rot[4];
    if (!detail::root_global_pose(rest_root_pos, rest_root_rot, root_pos, root_rot)) {
        return SnapshotStatus::non_finite; // unreachable after validation
    }
    if (!detail::stage_bone_pose(
            root_pos, root_rot, out_pos, out_rot, static_cast<size_t>(root_idx) * 3,
            static_cast<size_t>(root_idx) * 4)) {
        return SnapshotStatus::overflow;
    }
    for (int32_t bone = 0; bone < count; ++bone) {
        if (bone == root_idx) {
            continue;
        }
        // Parents-first: every parent index is smaller than its child's
        // (validated above), so the parent's staged pose is already an output.
        const size_t parent = static_cast<size_t>(parent_indices[bone]);
        double composed_pos[3];
        double composed_rot[4];
        if (!detail::compose_child_global(
                &out_pos[parent * 3], &out_rot[parent * 4],
                &local_pos[static_cast<size_t>(bone) * 3], &local_rot[static_cast<size_t>(bone) * 4],
                composed_pos, composed_rot)) {
            return SnapshotStatus::overflow;
        }
        if (!detail::stage_bone_pose(
                composed_pos, composed_rot, out_pos, out_rot, static_cast<size_t>(bone) * 3,
                static_cast<size_t>(bone) * 4)) {
            return SnapshotStatus::overflow;
        }
    }
    return SnapshotStatus::ok;
}

} // namespace mm_raw_pose
