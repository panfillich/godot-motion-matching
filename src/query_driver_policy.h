#pragma once

// Godot-free query-driver policy (change `capsule-only-addon-rewrite`, design D2).
//
// Everything the GDScript intent provider and bridge did that can change a
// recorded decision lives here, ported operation-for-operation: the capsule
// history ring, the 30 Hz accumulator, the future/past trajectory builders, the
// aim-rate and idle gates, and the tier/phase predicates. The doctest suite
// pins it against golden vectors captured from the GDScript implementation
// before it was deleted (`tests/fixtures/query_driver_goldens.txt`).
//
// Type discipline mirrors the original exactly: positions/velocities are
// `godot::Vector3` (float components, so the same `move_toward`/`length` code
// runs), while yaw angles, the history clock, the accumulator and the aim rate
// are `double` because GDScript's `float` is a double.

#include "intent_delta.h"

#include <godot_cpp/core/math.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <array>
#include <vector>

namespace mm_driver {

using godot::Vector3;

// Query shape (was `MotionMatchingIntentProvider`).
constexpr double QUERY_RATE_HZ = 30.0;
constexpr int HORIZON_POINTS = 8;
constexpr float HORIZON_DELTA_TIME = 0.125f;
constexpr int PAST_POINT_COUNT = 3;
constexpr double PAST_POINT_AGES[PAST_POINT_COUNT] = {0.2, 0.4, 0.6};
constexpr int HISTORY_CAPACITY = 64;
constexpr double ACCUMULATOR_EPSILON = 0.000001;
// Zero-intent idle gate: the capsule must have settled below this speed.
constexpr double IDLE_BIAS_REST_SPEED = 0.05;
// Turn-in-place gate: an aim rotating faster than this at standstill lifts the
// idle gate so a turn/pivot class stays selectable.
constexpr double TURN_IN_PLACE_AIM_RATE_DEG = 30.0;

// Movement profile (was `PlayerLocomotionController.ACCELERATION/DECELERATION`).
constexpr double ACCELERATION = 6.0;
constexpr double DECELERATION = 8.0;

// Orient future-facing prediction (change `fix-orient-mode-selection-and-sector-speed`,
// design D3). Mirrors `PlayerLocomotionController.ORIENT_*`: the controller is the
// single source of truth for the authority turn model, and the doctests pin this
// mirror (the same two-place coupling as ACCELERATION/DECELERATION).
constexpr double ORIENT_REST_SPEED = 0.05;
constexpr double ORIENT_TURN_RATE_LOW_SPEED = 540.0 * Math_PI / 180.0;
constexpr double ORIENT_TURN_RATE_HIGH_SPEED = 180.0 * Math_PI / 180.0;
constexpr double ORIENT_TURN_RATE_REFERENCE_SPEED = 7.0;

// Intent tier/sector predicates (were `MotionMatchingBridge` statics).
constexpr double INTENT_START_STOP_EPSILON = 0.05;
constexpr double INTENT_SECTOR_CHANGE_RADIANS = 0.34906585;
constexpr double INTENT_TIER_CHANGE_FRACTION = 0.15;

enum RotationMode {
    ROTATION_ORIENT_TO_MOVEMENT = 0,
    ROTATION_AIM_LOCK = 1,
};

struct TrajectoryPoint {
    Vector3 position;
    Vector3 velocity;
    float facing = 0.f;
    bool on_floor = true;
};

// Runtime-tunable policy numbers (change `externalize-query-policy`, design D2).
// Every field defaults to its published named constant above; the types match
// the constants exactly (doubles stay double: the arithmetic/ULP parity in the
// file header is part of the contract). Structural constants (query shape,
// history capacity, accumulator epsilon, INTENT_* thresholds) are NOT here.
struct PolicyParams {
    double query_rate_hz = QUERY_RATE_HZ;
    std::array<double, PAST_POINT_COUNT> past_point_ages = {
        PAST_POINT_AGES[0],
        PAST_POINT_AGES[1],
        PAST_POINT_AGES[2],
    };
    double idle_bias_rest_speed = IDLE_BIAS_REST_SPEED;
    double turn_in_place_aim_rate_deg = TURN_IN_PLACE_AIM_RATE_DEG;
    double acceleration = ACCELERATION;
    double deceleration = DECELERATION;
    // Orient future-facing prediction fields: constant defaults mirroring the
    // controller model; no new driver exports (the controller constants are not
    // scene-authorable, so the driver never overrides them).
    double orient_rest_speed = ORIENT_REST_SPEED;
    double orient_turn_rate_low_speed = ORIENT_TURN_RATE_LOW_SPEED;
    double orient_turn_rate_high_speed = ORIENT_TURN_RATE_HIGH_SPEED;
    double orient_turn_rate_reference_speed = ORIENT_TURN_RATE_REFERENCE_SPEED;
};

struct CapsuleState {
    Vector3 position;
    Vector3 velocity;
    double body_yaw = 0.0;
    double aim_yaw = 0.0;
    int rotation_mode = ROTATION_ORIENT_TO_MOVEMENT;
    Vector3 target_velocity;
    bool intent_zero = true;
};

struct HistorySample {
    // `time` and `yaw` are float on purpose: the GDScript ring stored them in
    // `PackedFloat32Array`, so the at-or-before comparison and the historical
    // facing carry float32 precision. Reproducing that precision is part of the
    // parity (the corpus records the resulting past points).
    float time = -1.0f;
    Vector3 position;
    Vector3 velocity;
    float yaw = 0.0f;
    bool on_floor = true;
};

// The per-submission result the adapter submits.
struct QueryResult {
    bool fired = false;
    std::vector<TrajectoryPoint> future;
    std::vector<TrajectoryPoint> past;
    Vector3 capsule_position;
    Vector3 capsule_velocity;
    double body_yaw = 0.0;
    double aim_yaw = 0.0;
    int rotation_mode = ROTATION_ORIENT_TO_MOVEMENT;
    bool idle_bias = false;
    bool intent_moving = false;
    bool turn_in_place = false;
    double aim_rate_deg = 0.0;
    int query_count = 0;
};

// The capsule-derived future trajectory: index 0 is the capsule's current point
// (the feature ignores it but expects it), then HORIZON_POINTS steps whose
// velocity moves toward the flattened target at the controller's accel/decel.
std::vector<TrajectoryPoint> build_future(const CapsuleState& p_state, const PolicyParams& p_params);

// The capsule-derived past: PAST_POINT_COUNT points, nearest first, at the
// recorded sample at or before `p_clock - age`; before any history exists the
// current capsule point stands in so the shape stays stable.
std::vector<TrajectoryPoint> build_past(
    const HistorySample* p_ring,
    int p_capacity,
    double p_clock,
    const CapsuleState& p_state,
    const PolicyParams& p_params);

// Newest recorded sample at or before `p_target_time`, or -1.
int sample_at_or_before(const HistorySample* p_ring, int p_capacity, double p_target_time);

// The intent trajectory tail velocity (empty query = no intent).
Vector3 trajectory_tail_velocity(const std::vector<TrajectoryPoint>& p_points);

// Pure tier change: a speed change while both samples are moving and the sector
// is unchanged. A sector change or a start/stop is not a tier change.
bool is_pure_tier_change(Vector3 p_previous, Vector3 p_current, bool p_has_previous);

// True while a steady moving class owns the pose (no handoff, no tier window).
bool is_steady_phase_lock(bool p_intent_moving, bool p_handoff_bias, bool p_tier_change_bias);

// Start-handoff reopen predicate (prior KI-023 A->W guard plus the orient
// body-frame sector admission, design D4): starts and pure tier changes reopen
// in both modes; a moving sector change reopens only in `orient_to_movement`.
bool reopen_handoff(
    bool p_started,
    bool p_tier_changed,
    bool p_sector_changed,
    bool p_is_moving,
    int p_rotation_mode);

// Presentation-only visual-root offset (design D8). Bounded by the shipped
// translation radius and yaw limit, integrated from the read-only root-motion
// capture, spring-backed and released on stop/idle. R = 0 ships, and the
// mechanism is then identically zero (no drift, exact parity).
struct OffsetParams {
    float translation_radius = 0.f;
    float yaw_limit_deg = 0.f;
};

constexpr double OFFSET_SPRING_HALFLIFE_MOVING = 0.15;
constexpr double OFFSET_SPRING_HALFLIFE_STOPPED = 0.08;

class OffsetState {
public:
    void reset();

    // `p_root_delta`/`p_root_delta_yaw` are the read-only root-motion deltas of
    // this tick; `p_moving`/`p_idle` release the offset; `p_teleport` snaps it.
    void update(
        double p_delta,
        const Vector3& p_root_delta,
        double p_root_delta_yaw,
        bool p_moving,
        bool p_idle,
        bool p_teleport,
        const OffsetParams& p_params);

    Vector3 translation() const { return _translation; }
    double yaw() const { return _yaw; }

private:
    Vector3 _translation;
    double _yaw = 0.0;
};

// One driver instance's state machine: history ring + accumulator + gates.
class QueryPolicy {
public:
    QueryPolicy();

    void reset();

    // Stores the runtime policy numbers once (called by the driver at ready,
    // never per frame). Default-constructed policy == constants.
    void configure(const PolicyParams& p_params) { _params = p_params; }
    const PolicyParams& params() const { return _params; }

    // One physics tick. Records the history sample every call and returns
    // `fired` = true when the configured-rate accumulator ran a query.
    const QueryResult& submit(const CapsuleState& p_state, double p_delta);

    const QueryResult& last() const { return _last; }
    const HistorySample* history() const { return _ring.data(); }
    int history_capacity() const { return HISTORY_CAPACITY; }
    double history_clock() const { return _clock; }
    double accumulator() const { return _accumulator; }
    int query_count() const { return _query_count; }
    // Per-tick command-flip edge of the last submit (design D1/D2). Overwrite,
    // never latch: the node accumulates across ticks and consumes on query.
    bool command_flip() const { return _command_flip; }

private:
    void _update_turn_in_place(const CapsuleState& p_state);

    mm_driver::PolicyParams _params;
    std::array<HistorySample, HISTORY_CAPACITY> _ring;
    int _write = 0;
    double _clock = 0.0;
    double _accumulator = 0.0;
    double _last_aim_yaw = 0.0;
    bool _turn_in_place = false;
    double _aim_rate_deg = 0.0;
    int _query_count = 0;
    QueryResult _last;
    Vector3 _prev_command_local;
    bool _has_prev_command_local = false;
    bool _command_flip = false;
};

} // namespace mm_driver
