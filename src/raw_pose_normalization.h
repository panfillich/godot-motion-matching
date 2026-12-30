#pragma once

// Engine-free raw-snapshot local-pose FK policy unit
// (change fix-raw-pose-root-offset-leak, design D1 as reworked after the C2
// block and the oracle investigation).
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
// a bone-affecting result - the call returns false and leaves the outputs
// untouched (the caller keeps its previous snapshot for that tick).
//
// Parent order: globals are composed parents-first in one forward pass, so a
// parent index must be smaller than its child's index (verified on this rig: 0
// violations, single parentless root at index 0). An invalid parent chain (root
// not parentless, non-root parentless, parent at/after the child, out of range)
// is refused instead of composed in the wrong order.

#include <cmath>
#include <cstdint>

namespace mm_raw_pose {

namespace detail {

inline bool all_finite(const double* values, int count) {
    for (int index = 0; index < count; ++index) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    return true;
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

// A usable rotation input: finite components and a finite, non-zero norm.
inline bool valid_quat(const double rot[4]) {
    if (!all_finite(rot, 4)) {
        return false;
    }
    const double norm_sq = rot[0] * rot[0] + rot[1] * rot[1] + rot[2] * rot[2] + rot[3] * rot[3];
    return std::isfinite(norm_sq) && norm_sq > 0.0;
}

} // namespace detail

// The root's global pose: its local pose is replaced by the rest transform
// (`get_bone_rest(root)`), and the root is parentless, so its global pose IS
// the rest transform (position exact, rotation normalized). Returns false on
// non-finite or degenerate input (outputs untouched).
inline bool root_global_pose(
    const double rest_root_pos[3],
    const double rest_root_rot[4],
    double out_pos[3],
    double out_rot[4]) {
    if (!detail::all_finite(rest_root_pos, 3) || !detail::valid_quat(rest_root_rot)) {
        return false;
    }
    double normalized[4] = { rest_root_rot[0], rest_root_rot[1], rest_root_rot[2], rest_root_rot[3] };
    if (!detail::quat_normalize(normalized)) {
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

// One child bone's global pose from its parent's global pose and its own
// mixer-authored local pos/rot: pos = parent_pos + R(parent_rot) * local_pos,
// rot = normalize(parent_rot * local_rot). Local scale is not an operand
// (rest/unit scale). Returns false on non-finite or degenerate input (outputs
// untouched).
inline bool compose_child_global(
    const double parent_pos[3],
    const double parent_rot[4],
    const double local_pos[3],
    const double local_rot[4],
    double out_pos[3],
    double out_rot[4]) {
    if (!detail::all_finite(parent_pos, 3) || !detail::valid_quat(parent_rot) ||
        !detail::all_finite(local_pos, 3) || !detail::valid_quat(local_rot)) {
        return false;
    }
    double parent_normalized[4] = { parent_rot[0], parent_rot[1], parent_rot[2], parent_rot[3] };
    double local_normalized[4] = { local_rot[0], local_rot[1], local_rot[2], local_rot[3] };
    if (!detail::quat_normalize(parent_normalized) || !detail::quat_normalize(local_normalized)) {
        return false;
    }
    double rotated[3];
    detail::quat_rotate(parent_normalized, local_pos, rotated);
    double composed_pos[3];
    for (int index = 0; index < 3; ++index) {
        composed_pos[index] = parent_pos[index] + rotated[index];
    }
    if (!detail::all_finite(composed_pos, 3)) {
        return false;
    }
    double composed_rot[4];
    detail::quat_mul(parent_normalized, local_normalized, composed_rot);
    if (!detail::quat_normalize(composed_rot)) {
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

// Container entry point: builds every bone's global pos/rot parents-first from
// the mixer-authored local pos/rot, `count` bones, with the root bone's local
// pose replaced by `rest_root_pos`/`rest_root_rot` and the rest/unit scale
// (no local scale operand). `local_pos`/`out_pos` are `count * 3` doubles,
// `local_rot`/`out_rot` are `count * 4` doubles (quaternion x, y, z, w), and
// `parent_indices` is `count` bone parent indices (-1 for a parentless bone).
// Returns false (no-op, outputs untouched) when the snapshot is empty, the root
// index is invalid, any input is non-finite or degenerate, or the parent chain
// is not parents-first (see the header comment).
inline bool build_snapshot_globals(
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
        return false;
    }
    if (count <= 0 || root_idx < 0 || root_idx >= count) {
        return false;
    }
    // Validate the whole input before writing anything: the rest root, the
    // parent chain (parents-first with the single parentless root at
    // `root_idx`) and every local pos/rot pair (finite with a non-degenerate
    // quaternion, KI-036).
    if (!detail::all_finite(rest_root_pos, 3) || !detail::valid_quat(rest_root_rot)) {
        return false;
    }
    for (int32_t bone = 0; bone < count; ++bone) {
        const int32_t parent = parent_indices[bone];
        if (bone == root_idx) {
            if (parent >= 0) {
                return false;
            }
        } else if (parent < 0 || parent >= bone) {
            return false;
        }
        if (!detail::all_finite(&local_pos[bone * 3], 3) || !detail::valid_quat(&local_rot[bone * 4])) {
            return false;
        }
    }
    double root_pos[3];
    double root_rot[4];
    if (!root_global_pose(rest_root_pos, rest_root_rot, root_pos, root_rot)) {
        return false;
    }
    for (int index = 0; index < 3; ++index) {
        out_pos[root_idx * 3 + index] = root_pos[index];
    }
    for (int index = 0; index < 4; ++index) {
        out_rot[root_idx * 4 + index] = root_rot[index];
    }
    for (int32_t bone = 0; bone < count; ++bone) {
        if (bone == root_idx) {
            continue;
        }
        const int32_t parent = parent_indices[bone];
        double composed_pos[3];
        double composed_rot[4];
        if (!compose_child_global(
                &out_pos[parent * 3], &out_rot[parent * 4], &local_pos[bone * 3], &local_rot[bone * 4],
                composed_pos, composed_rot)) {
            // Validated above; defensive only (a finite-overflow composition
            // leaves the caller's snapshot buffer to be discarded on false).
            return false;
        }
        for (int index = 0; index < 3; ++index) {
            out_pos[bone * 3 + index] = composed_pos[index];
        }
        for (int index = 0; index < 4; ++index) {
            out_rot[bone * 4 + index] = composed_rot[index];
        }
    }
    return true;
}

} // namespace mm_raw_pose
