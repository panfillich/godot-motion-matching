#include "dead_blending_policy.h"

#include <algorithm>
#include <cmath>

namespace mm_dead_blending {

namespace {

bool finite_value(double value) {
    return std::isfinite(value);
}

bool finite_pose(const PoseSample& pose) {
    for (int index = 0; index < 3; ++index) {
        if (!finite_value(pose.pos[index]) || !finite_value(pose.scale[index])) {
            return false;
        }
    }
    for (int index = 0; index < 4; ++index) {
        if (!finite_value(pose.rot[index])) {
            return false;
        }
    }
    return true;
}

bool finite_velocity(const VelocitySample& velocity) {
    for (int index = 0; index < 3; ++index) {
        if (!finite_value(velocity.pos[index]) || !finite_value(velocity.scale[index])) {
            return false;
        }
    }
    return true;
}

bool normalize_quat(const double in[4], double out[4]) {
    if (!finite_value(in[0]) || !finite_value(in[1]) || !finite_value(in[2]) || !finite_value(in[3])) {
        return false;
    }
    const double norm = std::sqrt(in[0] * in[0] + in[1] * in[1] + in[2] * in[2] + in[3] * in[3]);
    if (!finite_value(norm) || norm < 1e-8) {
        return false;
    }
    for (int index = 0; index < 4; ++index) {
        out[index] = in[index] / norm;
    }
    return true;
}

PoseSample sanitize_pose(const PoseSample& in, const PoseSample& fallback) {
    PoseSample out = in;
    for (int index = 0; index < 3; ++index) {
        if (!finite_value(out.pos[index])) {
            out.pos[index] = fallback.pos[index];
        }
        if (!finite_value(out.scale[index])) {
            out.scale[index] = fallback.scale[index];
        }
    }
    double normalized[4];
    if (!normalize_quat(out.rot, normalized)) {
        if (normalize_quat(fallback.rot, normalized)) {
            for (int index = 0; index < 4; ++index) {
                out.rot[index] = normalized[index];
            }
        } else {
            out.rot[0] = 0.0;
            out.rot[1] = 0.0;
            out.rot[2] = 0.0;
            out.rot[3] = 1.0;
        }
    } else {
        for (int index = 0; index < 4; ++index) {
            out.rot[index] = normalized[index];
        }
    }
    return out;
}

void clamp_vector(double value[3], double max_speed) {
    if (!finite_value(value[0]) || !finite_value(value[1]) || !finite_value(value[2])) {
        value[0] = 0.0;
        value[1] = 0.0;
        value[2] = 0.0;
        return;
    }
    const double magnitude = std::sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
    if (!finite_value(magnitude) || magnitude <= max_speed || magnitude <= 0.0) {
        return;
    }
    const double scale = max_speed / magnitude;
    value[0] *= scale;
    value[1] *= scale;
    value[2] *= scale;
}

bool slerp_quat(const double a[4], const double b[4], double t, double out[4]) {
    double from[4];
    double to[4];
    if (!normalize_quat(a, from) || !normalize_quat(b, to)) {
        return false;
    }
    double dot = from[0] * to[0] + from[1] * to[1] + from[2] * to[2] + from[3] * to[3];
    if (dot < 0.0) {
        dot = -dot;
        for (int index = 0; index < 4; ++index) {
            to[index] = -to[index];
        }
    }
    if (dot > 1.0) {
        dot = 1.0;
    }
    // Shortest-arc slerp; near-parallel inputs use normalized linear blend.
    if (dot > 0.9995) {
        double linear[4];
        for (int index = 0; index < 4; ++index) {
            linear[index] = from[index] + (to[index] - from[index]) * t;
        }
        return normalize_quat(linear, out);
    }
    const double theta = std::acos(dot);
    const double sin_theta = std::sin(theta);
    if (!finite_value(sin_theta) || std::abs(sin_theta) < 1e-8) {
        for (int index = 0; index < 4; ++index) {
            out[index] = to[index];
        }
        return true;
    }
    const double w0 = std::sin((1.0 - t) * theta) / sin_theta;
    const double w1 = std::sin(t * theta) / sin_theta;
    double blended[4];
    for (int index = 0; index < 4; ++index) {
        blended[index] = from[index] * w0 + to[index] * w1;
    }
    return normalize_quat(blended, out);
}

void record_no_filter(DeadBlendState& state, size_t bone, const PoseSample& target) {
    state.prev_output[bone] = state.last_output[bone];
    state.last_output[bone] = target;
    state.dead_pose[bone] = target;
    state.velocity[bone] = VelocitySample();
}

} // namespace

void dead_blend_reset(DeadBlendState& state) {
    state.initialized = false;
    state.last_serial = 0;
    state.active = false;
    state.elapsed = 0.0;
    state.duration = 0.0;
    state.dead_pose.clear();
    state.last_output.clear();
    state.prev_output.clear();
    state.velocity.clear();
}

double smoothstep01(double t) {
    if (!finite_value(t)) {
        return 0.0;
    }
    const double clamped = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    return clamped * clamped * (3.0 - 2.0 * clamped);
}

double decay_factor(double delta_time, double halflife) {
    const double dt = (finite_value(delta_time) && delta_time >= 0.0) ? delta_time : 0.0;
    const double safe_halflife = (finite_value(halflife) && halflife > 0.0)
        ? halflife
        : DEFAULT_VELOCITY_DECAY_HALFLIFE;
    return std::pow(0.5, dt / safe_halflife);
}

double sanitize_positive(double value, double fallback) {
    return (finite_value(value) && value > 0.0) ? value : fallback;
}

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
    std::vector<bool>& written) {
    const size_t count = target.size();
    out = target;
    written.assign(count, false);
    if (count == 0 || mask.size() != count) {
        dead_blend_reset(state);
        return false;
    }
    const double dt = (finite_value(delta_time) && delta_time >= 0.0) ? delta_time : 0.0;
    const double duration_in = sanitize_positive(blend_time, DEFAULT_BLEND_TIME);
    const double halflife = sanitize_positive(velocity_decay_halflife, DEFAULT_VELOCITY_DECAY_HALFLIFE);
    const double speed_cap = sanitize_positive(max_speed, DEFAULT_MAX_SPEED);

    if (state.dead_pose.size() != count || state.last_output.size() != count ||
        state.prev_output.size() != count || state.velocity.size() != count) {
        // Skeleton/bone-count change is a reset: the next step bypasses.
        dead_blend_reset(state);
        state.dead_pose.assign(count, PoseSample());
        state.last_output.assign(count, PoseSample());
        state.prev_output.assign(count, PoseSample());
        state.velocity.assign(count, VelocitySample());
    }

    if (!state.initialized) {
        // First match / teleport: record the current pose and bypass.
        for (size_t bone = 0; bone < count; ++bone) {
            const PoseSample pose = sanitize_pose(target[bone], PoseSample());
            out[bone] = pose;
            written[bone] = false;
            state.dead_pose[bone] = pose;
            state.last_output[bone] = pose;
            state.prev_output[bone] = pose;
            state.velocity[bone] = VelocitySample();
        }
        state.initialized = true;
        state.active = false;
        state.last_serial = serial;
        state.elapsed = 0.0;
        state.duration = 0.0;
        return false;
    }

    if (serial != state.last_serial) {
        state.last_serial = serial;
        state.elapsed = 0.0;
        state.duration = 0.0;
        if (trigger) {
            state.duration = duration_in;
            state.active = state.duration > 0.0;
            for (size_t bone = 0; bone < count; ++bone) {
                const PoseSample last = sanitize_pose(state.last_output[bone], PoseSample());
                const PoseSample previous = sanitize_pose(state.prev_output[bone], last);
                const PoseSample pose = sanitize_pose(target[bone], last);
                out[bone] = pose;
                if (!mask[bone]) {
                    state.dead_pose[bone] = pose;
                    state.velocity[bone] = VelocitySample();
                    continue;
                }
                state.dead_pose[bone] = last;
                VelocitySample velocity;
                if (dt > 1e-9) {
                    for (int index = 0; index < 3; ++index) {
                        velocity.pos[index] = (last.pos[index] - previous.pos[index]) / dt;
                        velocity.scale[index] = (last.scale[index] - previous.scale[index]) / dt;
                    }
                }
                clamp_vector(velocity.pos, speed_cap);
                clamp_vector(velocity.scale, speed_cap);
                state.velocity[bone] = velocity;
            }
        } else {
            // Cross-fade / bypassed switch: no dead-blending window.
            state.active = false;
            for (size_t bone = 0; bone < count; ++bone) {
                const PoseSample pose = sanitize_pose(target[bone], state.last_output[bone]);
                out[bone] = pose;
                record_no_filter(state, bone, pose);
            }
            return false;
        }
    }

    if (!state.active) {
        for (size_t bone = 0; bone < count; ++bone) {
            const PoseSample pose = sanitize_pose(target[bone], state.last_output[bone]);
            out[bone] = pose;
            record_no_filter(state, bone, pose);
        }
        return false;
    }

    state.elapsed += dt;
    if (state.elapsed >= state.duration) {
        // Expiry boundary (documented contract, design D3): the last active
        // tick before this one had alpha = smoothstep(1 - dt/T) < 1; this tick
        // emits the pure target (written = false) and goes inactive. The
        // discontinuity is bounded by ~3*(dt/T)^2 of the remaining offset at
        // expiry (no quintic/C1 curve change in this prototype).
        state.active = false;
        for (size_t bone = 0; bone < count; ++bone) {
            const PoseSample pose = sanitize_pose(target[bone], state.last_output[bone]);
            out[bone] = pose;
            written[bone] = false;
            record_no_filter(state, bone, pose);
        }
        return false;
    }

    const double alpha = smoothstep01(state.elapsed / state.duration);
    const double decay = decay_factor(dt, halflife);
    bool wrote_any = false;
    for (size_t bone = 0; bone < count; ++bone) {
        const PoseSample pose = sanitize_pose(target[bone], state.last_output[bone]);
        out[bone] = pose;
        written[bone] = false;
        if (!mask[bone]) {
            state.dead_pose[bone] = pose;
            state.velocity[bone] = VelocitySample();
            continue;
        }
        PoseSample dead = state.dead_pose[bone];
        VelocitySample velocity = state.velocity[bone];
        if (!finite_pose(dead) || !finite_velocity(velocity)) {
            state.dead_pose[bone] = pose;
            state.velocity[bone] = VelocitySample();
            continue;
        }
        // Translation/scale only: no angular-velocity extrapolation in this
        // prototype (design D3 limitation); the rotation dead pose is held
        // and slerped toward the target below.
        for (int index = 0; index < 3; ++index) {
            dead.pos[index] += velocity.pos[index] * dt;
            dead.scale[index] += velocity.scale[index] * dt;
            velocity.pos[index] *= decay;
            velocity.scale[index] *= decay;
        }
        if (!finite_pose(dead)) {
            state.dead_pose[bone] = pose;
            state.velocity[bone] = VelocitySample();
            continue;
        }
        PoseSample blended = pose;
        for (int index = 0; index < 3; ++index) {
            blended.pos[index] = dead.pos[index] + (pose.pos[index] - dead.pos[index]) * alpha;
            blended.scale[index] = dead.scale[index] + (pose.scale[index] - dead.scale[index]) * alpha;
        }
        double rotation[4];
        if (slerp_quat(dead.rot, pose.rot, alpha, rotation)) {
            for (int index = 0; index < 4; ++index) {
                blended.rot[index] = rotation[index];
            }
        } else {
            for (int index = 0; index < 4; ++index) {
                blended.rot[index] = pose.rot[index];
            }
        }
        if (!finite_pose(blended)) {
            state.dead_pose[bone] = pose;
            state.velocity[bone] = VelocitySample();
            continue;
        }
        state.dead_pose[bone] = dead;
        state.velocity[bone] = velocity;
        out[bone] = blended;
        written[bone] = true;
        wrote_any = true;
    }
    // Record == apply: last_output is the pose emitted at this filter point;
    // it is the previous displayed pose the next switch extrapolates from.
    for (size_t bone = 0; bone < count; ++bone) {
        state.prev_output[bone] = state.last_output[bone];
        state.last_output[bone] = out[bone];
    }
    return wrote_any;
}

} // namespace mm_dead_blending
