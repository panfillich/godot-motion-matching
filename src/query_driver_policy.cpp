#include "query_driver_policy.h"

#include "intent_delta.h"

#include <godot_cpp/core/math.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace mm_driver {

namespace {

Vector3 _flat(const Vector3& p_value) {
    return Vector3(p_value.x, 0.f, p_value.z);
}

// Godot's `Vector3::move_toward`, re-stated here because the engine-free test
// target does not link godot-cpp's vector3.cpp (the header declares it only).
// The operation order (`vd / len * delta`) and the `CMP_EPSILON` snap are part
// of the parity: `vd * (delta / len)` rounds differently at the last bits.
Vector3 _move_toward(const Vector3& p_from, const Vector3& p_to, float p_delta) {
    const Vector3 difference = p_to - p_from;
    const float length = difference.length();
    if (length <= p_delta || length < 0.00001f) {
        return p_to;
    }
    return p_from + difference / length * p_delta;
}

// GDScript's `wrapf` runs in doubles; the godot-cpp `Math::wrapf` is a float
// overload here, so the port keeps the double arithmetic the source used.
double _wrap_angle(double p_value) {
    const double range = 2.0 * Math_PI;
    double result = std::fmod(p_value - (-Math_PI), range);
    if (result < 0.0) {
        result += range;
    }
    return result + (-Math_PI);
}

} // namespace

std::vector<TrajectoryPoint> build_future(const CapsuleState& p_state, const PolicyParams& p_params) {
    Vector3 velocity = _flat(p_state.velocity);
    const Vector3 target = _flat(p_state.target_velocity);
    // The provider picks the profile by whether the intent is moving at all.
    const double acceleration = target.length_squared() > 0.0 ? p_params.acceleration : p_params.deceleration;
    const float step_delta = static_cast<float>(acceleration * static_cast<double>(HORIZON_DELTA_TIME));
    Vector3 position = p_state.position;

    std::vector<TrajectoryPoint> points;
    points.reserve(static_cast<size_t>(HORIZON_POINTS) + 1);
    TrajectoryPoint current;
    current.position = position;
    current.velocity = velocity;
    // Aim-lock keeps the historical frozen facing; orient predicts the turn the
    // authority will perform on the predicted velocity (see the loop below).
    double facing = p_state.body_yaw;
    current.facing = static_cast<float>(facing);
    current.on_floor = true;
    points.push_back(current);
    const bool orient = p_state.rotation_mode == ROTATION_ORIENT_TO_MOVEMENT;
    for (int index = 0; index < HORIZON_POINTS; ++index) {
        velocity = _move_toward(velocity, target, step_delta);
        position += velocity * HORIZON_DELTA_TIME;
        if (orient) {
            // Mirror `PlayerLocomotionController._update_body_yaw` on the
            // predicted velocity: hold below the rest speed or at zero intent,
            // else rotate toward the velocity yaw at the speed-dependent rate.
            // The prediction is intent-based, like the trajectory itself: it
            // never models collision-resolved velocity (the query never
            // predicted collisions).
            const double speed = static_cast<double>(_flat(velocity).length());
            if (speed > p_params.orient_rest_speed && target.length_squared() > 0.0) {
                const double velocity_yaw =
                    std::atan2(static_cast<double>(-velocity.x), static_cast<double>(-velocity.z));
                const double t = std::clamp(
                    speed / p_params.orient_turn_rate_reference_speed, 0.0, 1.0);
                const double rate = p_params.orient_turn_rate_low_speed +
                    (p_params.orient_turn_rate_high_speed - p_params.orient_turn_rate_low_speed) * t;
                const double max_step = rate * static_cast<double>(HORIZON_DELTA_TIME);
                const double diff = _wrap_angle(velocity_yaw - facing);
                facing += std::clamp(diff, -max_step, max_step);
            }
        }
        TrajectoryPoint point;
        point.position = position;
        point.velocity = velocity;
        point.facing = static_cast<float>(facing);
        point.on_floor = true;
        points.push_back(point);
    }
    return points;
}

int sample_at_or_before(const HistorySample* p_ring, int p_capacity, double p_target_time) {
    int best = -1;
    double best_time = -INFINITY;
    for (int index = 0; index < p_capacity; ++index) {
        const double sample_time = static_cast<double>(p_ring[index].time);
        if (sample_time < 0.0 || sample_time > p_target_time) {
            continue;
        }
        if (sample_time > best_time) {
            best_time = sample_time;
            best = index;
        }
    }
    return best;
}

std::vector<TrajectoryPoint> build_past(
    const HistorySample* p_ring,
    int p_capacity,
    double p_clock,
    const CapsuleState& p_state,
    const PolicyParams& p_params) {
    std::vector<TrajectoryPoint> past;
    past.reserve(static_cast<size_t>(PAST_POINT_COUNT));
    for (int age_index = 0; age_index < PAST_POINT_COUNT; ++age_index) {
        const int index =
            sample_at_or_before(p_ring, p_capacity, p_clock - p_params.past_point_ages[age_index]);
        TrajectoryPoint point;
        if (index < 0) {
            point.position = p_state.position;
            point.velocity = p_state.velocity;
            point.facing = static_cast<float>(p_state.body_yaw);
            point.on_floor = true;
        } else {
            point.position = p_ring[index].position;
            point.velocity = p_ring[index].velocity;
            point.facing = p_ring[index].yaw;
            point.on_floor = p_ring[index].on_floor;
        }
        past.push_back(point);
    }
    return past;
}

Vector3 trajectory_tail_velocity(const std::vector<TrajectoryPoint>& p_points) {
    if (p_points.empty()) {
        return Vector3();
    }
    return p_points.back().velocity;
}

bool is_pure_tier_change(Vector3 p_previous, Vector3 p_current, bool p_has_previous) {
    if (!p_has_previous) {
        return false;
    }
    const Vector3 previous = _flat(p_previous);
    const Vector3 current = _flat(p_current);
    const double previous_speed = previous.length();
    const double current_speed = current.length();
    if (previous_speed <= INTENT_START_STOP_EPSILON || current_speed <= INTENT_START_STOP_EPSILON) {
        return false;
    }
    if (previous.normalized().angle_to(current.normalized()) > INTENT_SECTOR_CHANGE_RADIANS) {
        return false;
    }
    return std::abs(current_speed - previous_speed) / previous_speed > INTENT_TIER_CHANGE_FRACTION;
}

bool is_steady_phase_lock(bool p_intent_moving, bool p_handoff_bias, bool p_tier_change_bias) {
    return p_intent_moving && !p_handoff_bias && !p_tier_change_bias;
}

bool reopen_handoff(
    bool p_started,
    bool p_tier_changed,
    bool p_sector_changed,
    bool p_is_moving,
    int p_rotation_mode) {
    return p_started || (p_tier_changed && !p_sector_changed) ||
           (p_rotation_mode == ROTATION_ORIENT_TO_MOVEMENT && p_sector_changed && p_is_moving);
}

void OffsetState::reset() {
    _translation = Vector3();
    _yaw = 0.0;
}

void OffsetState::update(
    double p_delta,
    const Vector3& p_root_delta,
    double p_root_delta_yaw,
    bool p_moving,
    bool p_idle,
    bool p_teleport,
    const OffsetParams& p_params) {
    // Shipped R = 0: the offset is identically zero, so the presentation rows and
    // the decision corpus keep exact parity (spec `player-movement`).
    if (p_params.translation_radius <= 0.f && p_params.yaw_limit_deg <= 0.f) {
        reset();
        return;
    }
    if (p_teleport) {
        reset();
        return;
    }
    _translation += p_root_delta;
    const float radius = p_params.translation_radius;
    if (radius > 0.f && _translation.length() > radius) {
        _translation = _translation.normalized() * radius;
    }
    _yaw += p_root_delta_yaw;
    const double yaw_limit = static_cast<double>(p_params.yaw_limit_deg) * Math_PI / 180.0;
    if (yaw_limit > 0.0) {
        _yaw = std::fmin(std::fmax(_yaw, -yaw_limit), yaw_limit);
    } else {
        _yaw = 0.0;
    }
    // Spring back to the centre: the moving halflife is the shipped soft pull,
    // the stopped one releases faster; idle/stop releases immediately.
    const double halflife =
        p_moving ? OFFSET_SPRING_HALFLIFE_MOVING : OFFSET_SPRING_HALFLIFE_STOPPED;
    const double keep = std::pow(0.5, p_delta / halflife);
    _translation *= static_cast<float>(keep);
    _yaw *= keep;
    if (p_idle) {
        _translation = Vector3();
        _yaw = 0.0;
    }
}

QueryPolicy::QueryPolicy() {
    reset();
}

void QueryPolicy::reset() {
    for (HistorySample& sample : _ring) {
        sample = HistorySample();
    }
    _write = 0;
    _clock = 0.0;
    _accumulator = 0.0;
    _last_aim_yaw = 0.0;
    _turn_in_place = false;
    _aim_rate_deg = 0.0;
    _query_count = 0;
    _last = QueryResult();
    _prev_command_local = Vector3();
    _has_prev_command_local = false;
    _command_flip = false;
}

void QueryPolicy::_update_turn_in_place(const CapsuleState& p_state) {
    const double delta_aim = _wrap_angle(p_state.aim_yaw - _last_aim_yaw);
    const double step = 1.0 / _params.query_rate_hz;
    _aim_rate_deg = godot::Math::rad_to_deg(std::abs(delta_aim)) / step;
    _last_aim_yaw = p_state.aim_yaw;
    _turn_in_place =
        p_state.rotation_mode == ROTATION_AIM_LOCK && _aim_rate_deg >= _params.turn_in_place_aim_rate_deg;
}

const QueryResult& QueryPolicy::submit(const CapsuleState& p_state, double p_delta) {
    // History is recorded every physics tick, not at the query rate: the past
    // points are authoritative capsule samples, never interpolated animation.
    _clock += p_delta;
    HistorySample& sample = _ring[static_cast<size_t>(_write)];
    sample.time = static_cast<float>(_clock);
    sample.position = p_state.position;
    sample.velocity = p_state.velocity;
    sample.yaw = static_cast<float>(p_state.body_yaw);
    sample.on_floor = true;
    _write = (_write + 1) % HISTORY_CAPACITY;

    // Per-tick command-flip edge (design D1): the body-frame commanded target
    // direction, evaluated with the frozen mm_intent sector detector. Overwrite
    // per tick, never latch — the node accumulates and consumes on a query.
    // Equivalent to Basis(Vector3(0,1,0), body_yaw).transposed().xform(target)
    // without pulling Basis.cpp into the engine-free test target.
    const float yaw = static_cast<float>(p_state.body_yaw);
    const float cosine = static_cast<float>(std::cos(yaw));
    const float sine = static_cast<float>(std::sin(yaw));
    const Vector3& target = p_state.target_velocity;
    const Vector3 command_local(
        cosine * target.x - sine * target.z,
        target.y,
        sine * target.x + cosine * target.z);
    const mm_intent::Delta command_delta =
        mm_intent::compute(_prev_command_local, command_local, _has_prev_command_local);
    _command_flip = command_delta.sector_changed;
    _prev_command_local = command_local;
    _has_prev_command_local = true;

    const double step = 1.0 / _params.query_rate_hz;
    _accumulator += p_delta;
    if (_accumulator + ACCUMULATOR_EPSILON < step) {
        _last.fired = false;
        return _last;
    }
    _accumulator = std::fmod(_accumulator, step);

    const std::vector<TrajectoryPoint> future = build_future(p_state, _params);
    const std::vector<TrajectoryPoint> past = build_past(_ring.data(), HISTORY_CAPACITY, _clock, p_state, _params);
    const double horizontal_speed = _flat(p_state.velocity).length();
    _update_turn_in_place(p_state);
    const bool idle_bias =
        p_state.intent_zero && horizontal_speed < _params.idle_bias_rest_speed && !_turn_in_place;
    const bool intent_moving = !p_state.intent_zero;

    _query_count += 1;
    _last.fired = true;
    _last.future = future;
    _last.past = past;
    _last.capsule_position = p_state.position;
    _last.capsule_velocity = p_state.velocity;
    _last.body_yaw = p_state.body_yaw;
    _last.aim_yaw = p_state.aim_yaw;
    _last.rotation_mode = p_state.rotation_mode;
    _last.idle_bias = idle_bias;
    _last.intent_moving = intent_moving;
    _last.turn_in_place = _turn_in_place;
    _last.aim_rate_deg = _aim_rate_deg;
    _last.query_count = _query_count;
    return _last;
}

} // namespace mm_driver
