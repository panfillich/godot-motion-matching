#include "inertialization_policy.h"

#include <algorithm>
#include <cmath>

namespace mm_inertialization {

namespace {

constexpr double PI = 3.14159265358979323846;

bool finite_value(double value) {
    return std::isfinite(value);
}

bool finite3(const double* value) {
    return finite_value(value[0]) && finite_value(value[1]) && finite_value(value[2]);
}

bool finite4(const double* value) {
    return finite_value(value[0]) && finite_value(value[1]) && finite_value(value[2]) && finite_value(value[3]);
}

bool finite_pose(const PoseSample& pose) {
    return finite3(pose.pos) && finite4(pose.rot) && finite3(pose.scale);
}

double length3(const double* value) {
    return std::sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
}

double dot3(const double* a, const double* b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double wrap_angle(double angle) {
    if (!finite_value(angle)) {
        return 0.0;
    }
    while (angle > PI) {
        angle -= 2.0 * PI;
    }
    while (angle < -PI) {
        angle += 2.0 * PI;
    }
    return angle;
}

void quat_conjugate(const double q[4], double out[4]) {
    out[0] = -q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = q[3];
}

void quat_mul(const double a[4], const double b[4], double out[4]) {
    const double ax = a[0];
    const double ay = a[1];
    const double az = a[2];
    const double aw = a[3];
    const double bx = b[0];
    const double by = b[1];
    const double bz = b[2];
    const double bw = b[3];
    out[0] = aw * bx + ax * bw + ay * bz - az * by;
    out[1] = aw * by - ax * bz + ay * bw + az * bx;
    out[2] = aw * bz + ax * by - ay * bx + az * bw;
    out[3] = aw * bw - ax * bx - ay * by - az * bz;
}

bool quat_normalize(const double in[4], double out[4]) {
    if (!finite4(in)) {
        return false;
    }
    const double norm = std::sqrt(in[0] * in[0] + in[1] * in[1] + in[2] * in[2] + in[3] * in[3]);
    if (!finite_value(norm) || norm < MIN_AXIS) {
        return false;
    }
    for (int index = 0; index < 4; ++index) {
        out[index] = in[index] / norm;
    }
    return true;
}

} // namespace

double ScalarCurve::value(double t) const {
    if (!active() || t >= t1) {
        return 0.0;
    }
    if (t <= 0.0) {
        return x0;
    }
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;
    return 0.5 * (-a * t5 + b * t4 - c * t3 + a0 * t2) + v0 * t + x0;
}

double ScalarCurve::derivative(double t) const {
    if (!active() || t >= t1) {
        return 0.0;
    }
    if (t <= 0.0) {
        return v0;
    }
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    return 0.5 * (-5.0 * a * t4 + 4.0 * b * t3 - 3.0 * c * t2 + 2.0 * a0 * t) + v0;
}

ScalarCurve make_scalar_curve(double x0, double v0, double blend_time) {
    ScalarCurve curve;
    if (!finite_value(x0) || !finite_value(v0) || !finite_value(blend_time)) {
        return curve;
    }
    if (blend_time <= 0.0 || x0 <= MIN_OFFSET) {
        return curve;
    }
    // Source velocity projected along the offset direction: positive means the
    // source is moving away from the target and is clamped to zero (Bollo eq. 2).
    const double clamped_v0 = v0 > 0.0 ? 0.0 : v0;
    double t1 = blend_time;
    if (clamped_v0 < 0.0) {
        const double guard = -5.0 * x0 / clamped_v0;
        if (finite_value(guard) && guard > 0.0 && guard < t1) {
            t1 = guard;
        }
    }
    if (t1 <= 1e-9) {
        return curve;
    }
    const double t2 = t1 * t1;
    // Initial acceleration that gives zero jerk at t1; negative values are
    // clamped to zero (the published zero-initial-acceleration choice).
    double a0 = (-8.0 * t1 * clamped_v0 - 20.0 * x0) / t2;
    if (!finite_value(a0) || a0 < 0.0) {
        a0 = 0.0;
    }
    const double t3 = t2 * t1;
    const double t4 = t2 * t2;
    const double t5 = t4 * t1;
    curve.x0 = x0;
    curve.v0 = clamped_v0;
    curve.t1 = t1;
    curve.a0 = a0;
    curve.a = (a0 * t2 + 6.0 * t1 * clamped_v0 + 12.0 * x0) / t5;
    curve.b = (3.0 * a0 * t2 + 16.0 * t1 * clamped_v0 + 30.0 * x0) / t4;
    curve.c = (3.0 * a0 * t2 + 12.0 * t1 * clamped_v0 + 20.0 * x0) / t3;
    return curve;
}

VectorCurve make_vector_curve(const double offset[3], const double source_velocity[3], double blend_time) {
    VectorCurve curve;
    if (!finite3(offset) || !finite3(source_velocity) || !finite_value(blend_time)) {
        return curve;
    }
    const double magnitude = length3(offset);
    if (magnitude <= MIN_OFFSET || blend_time <= 0.0) {
        return curve;
    }
    for (int index = 0; index < 3; ++index) {
        curve.direction[index] = offset[index] / magnitude;
    }
    const double velocity_along = dot3(source_velocity, curve.direction);
    curve.magnitude = make_scalar_curve(magnitude, velocity_along, blend_time);
    return curve;
}

void evaluate_vector(const VectorCurve& curve, double t, double out[3]) {
    const double scale = curve.magnitude.value(t);
    for (int index = 0; index < 3; ++index) {
        out[index] = curve.direction[index] * scale;
    }
}

QuaternionCurve make_quaternion_curve(
    const double primary[4],
    const double secondary[4],
    const double target[4],
    double delta_time,
    double blend_time) {
    QuaternionCurve curve;
    if (!finite4(primary) || !finite4(secondary) || !finite4(target) || !finite_value(delta_time) || !finite_value(blend_time)) {
        return curve;
    }
    double primary_unit[4];
    double secondary_unit[4];
    double target_unit[4];
    if (!quat_normalize(primary, primary_unit) || !quat_normalize(secondary, secondary_unit) || !quat_normalize(target, target_unit)) {
        return curve;
    }
    double target_inverse[4];
    quat_conjugate(target_unit, target_inverse);
    double relative_primary[4];
    quat_mul(primary_unit, target_inverse, relative_primary);
    if (relative_primary[3] < 0.0) {
        for (int index = 0; index < 4; ++index) {
            relative_primary[index] = -relative_primary[index];
        }
    }
    const double vector_length = length3(relative_primary);
    if (vector_length < MIN_AXIS) {
        return curve;
    }
    const double angle0 = 2.0 * std::atan2(vector_length, relative_primary[3]);
    if (angle0 <= MIN_OFFSET) {
        return curve;
    }
    for (int index = 0; index < 3; ++index) {
        curve.axis[index] = relative_primary[index] / vector_length;
    }
    double relative_secondary[4];
    quat_mul(secondary_unit, target_inverse, relative_secondary);
    double angle_previous = 0.0;
    const double w = relative_secondary[3];
    const double projected = dot3(relative_secondary, curve.axis);
    if (std::abs(w) > MIN_AXIS || std::abs(projected) > MIN_AXIS) {
        angle_previous = wrap_angle(2.0 * std::atan2(projected, w));
    }
    const double velocity = delta_time > 1e-9 ? wrap_angle(angle0 - angle_previous) / delta_time : 0.0;
    curve.angle = make_scalar_curve(angle0, velocity, blend_time);
    return curve;
}

void evaluate_quaternion(const QuaternionCurve& curve, double t, const double target[4], double out[4]) {
    for (int index = 0; index < 4; ++index) {
        out[index] = target[index];
    }
    if (!curve.angle.active() || t >= curve.angle.duration()) {
        return;
    }
    double target_unit[4];
    if (!quat_normalize(target, target_unit)) {
        return;
    }
    const double angle = curve.angle.value(t);
    if (std::abs(angle) < MIN_AXIS) {
        for (int index = 0; index < 4; ++index) {
            out[index] = target_unit[index];
        }
        return;
    }
    const double half = angle * 0.5;
    const double sine = std::sin(half);
    double axis_rotation[4] = {
        curve.axis[0] * sine,
        curve.axis[1] * sine,
        curve.axis[2] * sine,
        std::cos(half),
    };
    double result[4];
    quat_mul(axis_rotation, target_unit, result);
    double normalized[4];
    if (!quat_normalize(result, normalized)) {
        return;
    }
    for (int index = 0; index < 4; ++index) {
        out[index] = normalized[index];
    }
}

PoseOffset capture_pose_offset(
    const PoseSample& primary,
    const PoseSample& secondary,
    const PoseSample& target,
    double delta_time,
    double blend_time) {
    PoseOffset offset;
    if (!finite_pose(primary) || !finite_pose(secondary) || !finite_pose(target) || !finite_value(delta_time) || !finite_value(blend_time)) {
        return offset;
    }
    if (delta_time <= 0.0) {
        delta_time = 0.0;
    }
    double position_offset[3];
    double position_velocity[3];
    double scale_offset[3];
    double scale_velocity[3];
    for (int index = 0; index < 3; ++index) {
        position_offset[index] = primary.pos[index] - target.pos[index];
        position_velocity[index] = delta_time > 1e-9 ? (primary.pos[index] - secondary.pos[index]) / delta_time : 0.0;
        scale_offset[index] = primary.scale[index] - target.scale[index];
        scale_velocity[index] = delta_time > 1e-9 ? (primary.scale[index] - secondary.scale[index]) / delta_time : 0.0;
    }
    offset.position = make_vector_curve(position_offset, position_velocity, blend_time);
    offset.scale = make_vector_curve(scale_offset, scale_velocity, blend_time);
    offset.rotation = make_quaternion_curve(primary.rot, secondary.rot, target.rot, delta_time, blend_time);
    offset.end = 0.0;
    if (offset.position.magnitude.active()) {
        offset.end = std::max(offset.end, offset.position.magnitude.duration());
    }
    if (offset.scale.magnitude.active()) {
        offset.end = std::max(offset.end, offset.scale.magnitude.duration());
    }
    if (offset.rotation.angle.active()) {
        offset.end = std::max(offset.end, offset.rotation.angle.duration());
    }
    return offset;
}

PoseSample apply_pose_offset(const PoseOffset& offset, double elapsed, const PoseSample& target) {
    if (!offset.active_at(elapsed) || !finite_pose(target)) {
        return target;
    }
    const double t = elapsed < 0.0 ? 0.0 : elapsed;
    PoseSample out = target;
    if (offset.position.magnitude.active()) {
        double delta[3];
        evaluate_vector(offset.position, t, delta);
        for (int index = 0; index < 3; ++index) {
            out.pos[index] = target.pos[index] + delta[index];
        }
        if (!finite3(out.pos)) {
            for (int index = 0; index < 3; ++index) {
                out.pos[index] = target.pos[index];
            }
        }
    }
    if (offset.scale.magnitude.active()) {
        double delta[3];
        evaluate_vector(offset.scale, t, delta);
        for (int index = 0; index < 3; ++index) {
            out.scale[index] = target.scale[index] + delta[index];
        }
        if (!finite3(out.scale)) {
            for (int index = 0; index < 3; ++index) {
                out.scale[index] = target.scale[index];
            }
        }
    }
    if (offset.rotation.angle.active()) {
        double rotated[4];
        evaluate_quaternion(offset.rotation, t, target.rot, rotated);
        if (finite4(rotated)) {
            for (int index = 0; index < 4; ++index) {
                out.rot[index] = rotated[index];
            }
        }
    }
    return out;
}

bool should_inertialize(double gap, double min_gap) {
    if (!finite_value(gap) || !finite_value(min_gap)) {
        return false;
    }
    if (gap < 0.0 || min_gap < 0.0) {
        return false;
    }
    return gap >= min_gap;
}

double blend_time_for_gap(double base, double gap, double gap_base, double gap_max, double time_max) {
    if (!finite_value(base) || base <= 0.0) {
        return DEFAULT_BLEND_TIME;
    }
    if (!finite_value(gap) || gap < 0.0 ||
        !finite_value(gap_base) || !finite_value(gap_max) || !finite_value(time_max)) {
        return base;
    }
    if (gap_base < 0.0 || gap_max < 0.0 || time_max <= base || gap_max <= gap_base) {
        return base;
    }
    if (gap <= gap_base) {
        return base;
    }
    if (gap >= gap_max) {
        return time_max;
    }
    const double t = (gap - gap_base) / (gap_max - gap_base);
    return base + (time_max - base) * t;
}

void filter_point_reset(FilterPointState& state) {
    state.initialized = false;
    state.active = false;
    state.last_serial = 0;
    state.elapsed = 0.0;
    state.end = 0.0;
    state.cache.clear();
    state.previous.clear();
    state.offsets.clear();
}

bool filter_point_step(
    FilterPointState& state,
    int64_t serial,
    bool inertialized,
    double delta_time,
    const std::vector<PoseSample>& target,
    const std::vector<bool>& mask,
    double blend_time,
    std::vector<PoseSample>& out,
    std::vector<bool>& written) {
    const size_t count = target.size();
    out = target;
    written.assign(count, false);
    if (count == 0 || mask.size() != count) {
        filter_point_reset(state);
        return false;
    }
    if (!finite_value(delta_time) || delta_time < 0.0) {
        delta_time = 0.0;
    }
    if (state.cache.size() != count || state.previous.size() != count ||
        state.offsets.size() != count) {
        // Skeleton/bone-count change is a reset: the next step bypasses.
        filter_point_reset(state);
        state.cache.assign(count, PoseSample());
        state.previous.assign(count, PoseSample());
        state.offsets.assign(count, PoseOffset());
    }
    if (!state.initialized) {
        // First match / teleport: record the current pose and bypass any offset.
        for (size_t bone = 0; bone < count; ++bone) {
            state.cache[bone] = target[bone];
            state.previous[bone] = target[bone];
            state.offsets[bone] = PoseOffset();
        }
        state.initialized = true;
        state.active = false;
        state.last_serial = serial;
        state.elapsed = 0.0;
        state.end = 0.0;
        return false;
    }
    if (serial != state.last_serial) {
        state.last_serial = serial;
        state.elapsed = 0.0;
        state.end = 0.0;
        if (inertialized) {
            for (size_t bone = 0; bone < count; ++bone) {
                if (bone < mask.size() && mask[bone]) {
                    const PoseOffset offset = capture_pose_offset(
                        state.cache[bone],
                        state.previous[bone],
                        target[bone],
                        delta_time,
                        blend_time);
                    state.offsets[bone] = offset;
                    if (offset.end > state.end) {
                        state.end = offset.end;
                    }
                } else {
                    // The skeleton root is never offset.
                    state.offsets[bone] = PoseOffset();
                }
            }
            state.active = state.end > 0.0;
        } else {
            // Cross-fade / bypassed switch: no inertialization offset.
            for (size_t bone = 0; bone < count; ++bone) {
                state.offsets[bone] = PoseOffset();
            }
            state.active = false;
        }
    } else if (state.active) {
        state.elapsed += delta_time;
        if (state.elapsed >= state.end) {
            state.active = false;
        }
    }
    if (state.active) {
        for (size_t bone = 0; bone < count; ++bone) {
            if (bone >= mask.size() || !mask[bone]) {
                continue;
            }
            if (!state.offsets[bone].active_at(state.elapsed)) {
                continue;
            }
            const PoseSample filtered = apply_pose_offset(state.offsets[bone], state.elapsed, target[bone]);
            if (!finite_pose(filtered)) {
                out[bone] = target[bone];
                continue;
            }
            out[bone] = filtered;
            written[bone] = true;
        }
    }
    // Record == apply: the cache stores the pose emitted at this filter point.
    for (size_t bone = 0; bone < count; ++bone) {
        state.previous[bone] = state.cache[bone];
        state.cache[bone] = out[bone];
    }
    bool wrote_any = false;
    for (size_t bone = 0; bone < count; ++bone) {
        if (written[bone]) {
            wrote_any = true;
            break;
        }
    }
    return wrote_any;
}

} // namespace mm_inertialization
