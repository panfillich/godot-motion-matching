#pragma once

// Engine-free inertialization (pose-offset blending) policy math for the fork
// (fix-ki018-pose-seam-blend, design D3, task 2B.2).
//
// Published algorithm: David Bollo, "Inertialization: High-Performance Animation
// Transitions in Gears of War" (Microsoft / SIGGRAPH 2017 supplemental eq. 1-7).
// At a clip switch the source-to-target bone offset and its initial velocity are
// captured; the target clip alone plays and the offset decays on a quintic curve
// with zero value/velocity/acceleration at the end of the blend window. Kept out
// of the Godot nodes so the capture/decay/expiry contract is doctest-pinned.
#include <cstdint>
#include <vector>

namespace mm_inertialization {

// Published default transition duration (seconds); not tuned to regression cases.
// Cross-reference: this 0.2 s blend window is mirrored by
// mm_selection::ORDER_STABLE_WINDOW_SECONDS (selection_decision.h, change
// fix-chaos-turn-leg-crossing design D3) and by the pin suite's 12-tick
// switch-window docstring (scripts/tests/integration/test_turn_leg_crossing.gd);
// keep all three in sync if the blend is re-authored.
constexpr double DEFAULT_BLEND_TIME = 0.2;

// Smallest magnitude treated as degenerate (axis/direction extraction guard).
constexpr double MIN_OFFSET = 1e-6;
constexpr double MIN_AXIS = 1e-8;

// One scalar quintic inertialization curve (x0 >= 0, blends to 0 over [0, t1]).
struct ScalarCurve {
    double x0 = 0.0;
    double v0 = 0.0;
    double t1 = 0.0;
    double a0 = 0.0;
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;

    bool active() const { return t1 > 0.0; }
    double duration() const { return t1; }
    double value(double t) const;
    double derivative(double t) const;
};

// Vector channel: fixed offset direction and a scalar magnitude curve.
struct VectorCurve {
    double direction[3] = { 0.0, 0.0, 0.0 };
    ScalarCurve magnitude;
};

// Rotation channel: fixed axis and a scalar angle curve (radians).
struct QuaternionCurve {
    double axis[3] = { 0.0, 0.0, 1.0 };
    ScalarCurve angle;
};

// Local bone transform; quaternion layout is x, y, z, w.
struct PoseSample {
    double pos[3] = { 0.0, 0.0, 0.0 };
    double rot[4] = { 0.0, 0.0, 0.0, 1.0 };
    double scale[3] = { 1.0, 1.0, 1.0 };
};

struct PoseOffset {
    VectorCurve position;
    VectorCurve scale;
    QuaternionCurve rotation;
    double end = 0.0;

    bool active_at(double elapsed) const { return end > 0.0 && elapsed < end; }
};

// Build a scalar quintic for offset x0 >= 0 and initial velocity v0 (clamped to
// <= 0 when moving away; duration shortened by the published -5*x0/v0 guard).
ScalarCurve make_scalar_curve(double x0, double v0, double blend_time);

// Offset/velocity capture for a vector channel (translation or additive scale).
VectorCurve make_vector_curve(const double offset[3], const double source_velocity[3], double blend_time);

// Evaluate the vector offset at t seconds after the switch (zero at/after t1).
void evaluate_vector(const VectorCurve& curve, double t, double out[3]);

// Offset/velocity capture for a local rotation. `primary` is the last displayed
// source rotation, `secondary` the source rotation one frame earlier, `target`
// the incoming clip's rotation at the switch.
QuaternionCurve make_quaternion_curve(
    const double primary[4],
    const double secondary[4],
    const double target[4],
    double delta_time,
    double blend_time);

// Evaluate the decayed rotation offset and compose it onto the target rotation.
void evaluate_quaternion(const QuaternionCurve& curve, double t, const double target[4], double out[4]);

// Capture one bone's full transform offset at a switch.
PoseOffset capture_pose_offset(
    const PoseSample& primary,
    const PoseSample& secondary,
    const PoseSample& target,
    double delta_time,
    double blend_time);

// Apply the offset at `elapsed` seconds after the switch to the target pose.
// At/after the offset end the result is the pure target pose.
PoseSample apply_pose_offset(const PoseOffset& offset, double elapsed, const PoseSample& target);

// Seam selection predicate (pure): a non-negative gap at/above the documented
// population threshold uses inertialization; lower/unknown gaps keep cross-fade.
bool should_inertialize(double gap, double min_gap);

// Gap-adaptive blend duration (dead-blending-transition-policy, design D2c):
// varies only the inertialization window, never the seam rule. Returns `base`
// when the gap or parameters are invalid or degenerate (gap < 0,
// time_max <= base, gap_max <= gap_base, non-finite), `base` for
// gap <= gap_base, `time_max` for gap >= gap_max, and linear interpolation
// between. An invalid base falls back to DEFAULT_BLEND_TIME.
double blend_time_for_gap(double base, double gap, double gap_base, double gap_max, double time_max);

// Filter-point integration state (pose-pipeline-stage-order, design D3):
// owns the per-bone record cache and active offset decay. Both the record and
// the apply happen at this single filter point (post pose-space layers, pre
// world-space constraints), so the offset source is always the previous tick's
// filter-point pose and the output of this tick is what gets recorded next.
// Engine-free so the identity, first-tick/teleport bypass and root exclusion
// are doctest-pinned.
struct FilterPointState {
    bool initialized = false;
    bool active = false;
    int64_t last_serial = 0;
    double elapsed = 0.0;
    double end = 0.0;
    std::vector<PoseSample> cache;    // last filter-point pose (record)
    std::vector<PoseSample> previous; // one tick before `cache` (source velocity)
    std::vector<PoseOffset> offsets;
};

// Drops the cache (teleport / respawn / skeleton change): the next step
// bypasses inertialization and records the then-current pose.
void filter_point_reset(FilterPointState& state);

// Advances the filter point by one tick. `target` is the post-layer pose of
// every bone; `mask` is false for the skeleton root (never offset or written).
// `serial` advances on every accepted clip switch; `inertialized` says whether
// that switch uses the filter (the first match and non-inertialized switches
// bypass it). Returns true when at least one masked bone received a decayed
// offset; `out` always receives the filter-point pose to present and `written`
// flags the bones whose pose must be written back. Non-finite inputs or poses
// never produce a non-finite offset or output.
bool filter_point_step(
    FilterPointState& state,
    int64_t serial,
    bool inertialized,
    double delta_time,
    const std::vector<PoseSample>& target,
    const std::vector<bool>& mask,
    double blend_time,
    std::vector<PoseSample>& out,
    std::vector<bool>& written);

} // namespace mm_inertialization
