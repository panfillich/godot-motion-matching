#pragma once

// Engine-free dead-blending transition policy math
// (dead-blending-transition-policy, design D3). Opt-in pose-level dead
// blending at the same single filter point as inertialization: the previous
// displayed pose is extrapolated with decaying velocity and blended to the
// target with a smoothstep (3t^2 - 2t^3) alpha over the blend window. Kept out
// of the Godot nodes so the capture/step/expiry contract is doctest-pinned.

#include "inertialization_policy.h"

#include <cstdint>
#include <vector>

namespace mm_dead_blending {

using PoseSample = mm_inertialization::PoseSample;

// Documented property defaults (MMCharacter / design D2).
constexpr double DEFAULT_BLEND_TIME = 0.2;
constexpr double DEFAULT_VELOCITY_DECAY_HALFLIFE = 0.1;
constexpr double DEFAULT_MAX_SPEED = 10.0;

// Per-bone linear velocity for translation and scale. No angular-velocity
// extrapolation is performed in this prototype (design D3 limitation): the
// rotation dead pose is held and slerped toward the target, never advanced by
// an angular velocity. Expiry boundary: the last active tick has
// smoothstep(1 - dt/T) < 1, the next tick emits the pure target; the resulting
// step is bounded by ~3*(dt/T)^2 of the remaining offset.
struct VelocitySample {
    double pos[3] = { 0.0, 0.0, 0.0 };
    double scale[3] = { 0.0, 0.0, 0.0 };
};

struct DeadBlendState {
    bool initialized = false;
    int64_t last_serial = 0;
    bool active = false;
    double elapsed = 0.0;
    double duration = 0.0;
    std::vector<PoseSample> dead_pose;
    std::vector<PoseSample> last_output;
    std::vector<PoseSample> prev_output;
    std::vector<VelocitySample> velocity;
};

// Drops the per-bone state (teleport / respawn / skeleton change): the next
// step bypasses dead blending and records the then-current pose.
void dead_blend_reset(DeadBlendState& state);

// 3t^2 - 2t^3 on clamped [0, 1]; non-finite input maps to 0.
double smoothstep01(double t);

// Per-tick velocity decay: 0.5^(delta_time / halflife). Invalid halflife
// falls back to 0.1 s; invalid delta_time is a zero step.
double decay_factor(double delta_time, double halflife);

// Finite positive property fallback used before the math.
double sanitize_positive(double value, double fallback);

// Advances dead blending by one fixed tick. `target` is the post-layer pose of
// every bone; `mask` is false for the skeleton root (never blended or
// written). `serial` advances on every accepted clip switch; `trigger` gates
// the switch (the node's inertialization seam flag). Returns true when at
// least one masked bone received a blended pose. `out` always receives a
// finite pose for every bone (the pure target when nothing is written).
bool dead_blend_step(
    DeadBlendState& state,
    int64_t serial,
    bool trigger,
    double delta_time,
    const std::vector<PoseSample>& target,
    const std::vector<bool>& mask,
    double blend_time,
    double velocity_decay_halflife,
    double max_speed,
    std::vector<PoseSample>& out,
    std::vector<bool>& written);

} // namespace mm_dead_blending
