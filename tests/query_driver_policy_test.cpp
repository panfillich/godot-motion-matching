// Query-driver policy golden vectors (change `capsule-only-addon-rewrite`, tasks
// 2.1/2.2, design D2).
//
// The fixture is captured from the live GDScript intent provider and bridge
// before they were deleted (`tmp/capture_golden_vectors.gd` →
// `tests/fixtures/query_driver_goldens.txt`). Replaying it here proves the C++
// port reproduces the recorded trajectory, past fallback, accumulator fire
// ticks, idle/turn-in-place gates and the tier/phase statics operation-for-
// operation. Never hand-edit the fixture; recapture from the script header.

#include "vendor/doctest.h"

#include "query_driver_policy.h"

#include <godot_cpp/core/math.hpp>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using godot::Vector3;

constexpr const char* FIXTURE_PATH = "tests/fixtures/query_driver_goldens.txt";

struct Input {
    Vector3 position;
    Vector3 velocity;
    double body_yaw = 0.0;
    double aim_yaw = 0.0;
    int rotation_mode = mm_driver::ROTATION_ORIENT_TO_MOVEMENT;
    Vector3 target_velocity;
    bool intent_zero = true;
};

struct Point {
    Vector3 position;
    Vector3 velocity;
    double facing = 0.0;
    bool on_floor = true;
};

struct Tick {
    Input input;
    bool fire = false;
    int query = 0;
    double aim_rate = 0.0;
    bool turn_in_place = false;
    int idle_bias = -1;
    int intent_moving = -1;
    std::vector<Point> future;
    std::vector<Point> past;
};

struct Case {
    std::string name;
    double delta = 0.0;
    std::vector<Tick> ticks;
};

struct TierChangeGolden {
    Vector3 previous;
    Vector3 current;
    bool has_previous = false;
    bool expected = false;
};

struct PhaseLockGolden {
    bool intent_moving = false;
    bool handoff_bias = false;
    bool tier_change_bias = false;
    bool expected = false;
};

struct TailGolden {
    std::vector<Vector3> points;
    Vector3 expected;
};

struct Goldens {
    double query_rate_hz = 0.0;
    int horizon_points = 0;
    double horizon_delta_time = 0.0;
    std::vector<double> past_ages;
    int past_count = 0;
    int history_capacity = 0;
    double accumulator_epsilon = 0.0;
    double idle_rest_speed = 0.0;
    double turn_in_place_aim_rate_deg = 0.0;
    std::vector<Case> cases;
    std::vector<TierChangeGolden> tier_changes;
    std::vector<PhaseLockGolden> phase_locks;
    std::vector<TailGolden> tails;
};

Point read_point(std::istringstream& p_stream) {
    std::string token;
    Point point;
    p_stream >> token; // "pt"
    CHECK(token == "pt");
    float x = 0.f, y = 0.f, z = 0.f, vx = 0.f, vy = 0.f, vz = 0.f, facing = 0.f;
    int on_floor = 1;
    p_stream >> x >> y >> z >> vx >> vy >> vz >> facing >> on_floor;
    point.position = Vector3(x, y, z);
    point.velocity = Vector3(vx, vy, vz);
    point.facing = facing;
    point.on_floor = on_floor != 0;
    return point;
}

void load_goldens(const std::string& p_path, Goldens& goldens) {
    std::ifstream file(p_path);
    REQUIRE_MESSAGE(file.good(), "missing golden fixture: ", p_path);
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream stream(line);
        std::string kind;
        stream >> kind;
        if (kind == "shape") {
            std::string key;
            while (stream >> key) {
                if (key == "query_rate_hz") {
                    stream >> goldens.query_rate_hz;
                } else if (key == "horizon_points") {
                    stream >> goldens.horizon_points;
                } else if (key == "horizon_delta_time") {
                    stream >> goldens.horizon_delta_time;
                } else if (key == "past_ages") {
                    for (int index = 0; index < mm_driver::PAST_POINT_COUNT; ++index) {
                        double age = 0.0;
                        stream >> age;
                        goldens.past_ages.push_back(age);
                    }
                } else if (key == "past_count") {
                    stream >> goldens.past_count;
                } else if (key == "history_capacity") {
                    stream >> goldens.history_capacity;
                } else if (key == "accumulator_epsilon") {
                    stream >> goldens.accumulator_epsilon;
                } else if (key == "idle_rest_speed") {
                    stream >> goldens.idle_rest_speed;
                } else if (key == "turn_in_place_aim_rate_deg") {
                    stream >> goldens.turn_in_place_aim_rate_deg;
                }
            }
            continue;
        }
        if (kind == "case") {
            std::string name;
            stream >> name;
            if (name == "tier_change" || name == "phase_lock" || name == "tail_velocity") {
                int count = 0;
                stream >> count;
                for (int index = 0; index < count; ++index) {
                    REQUIRE(std::getline(file, line));
                    std::istringstream row(line);
                    std::string row_kind;
                    row >> row_kind;
                    if (name == "tier_change") {
                        REQUIRE(row_kind == "tc");
                        TierChangeGolden golden;
                        float px = 0.f, py = 0.f, pz = 0.f, cx = 0.f, cy = 0.f, cz = 0.f;
                        int has = 0;
                        int expected = 0;
                        row >> px >> py >> pz >> cx >> cy >> cz >> has >> expected;
                        golden.previous = Vector3(px, py, pz);
                        golden.current = Vector3(cx, cy, cz);
                        golden.has_previous = has != 0;
                        golden.expected = expected != 0;
                        goldens.tier_changes.push_back(golden);
                    } else if (name == "phase_lock") {
                        REQUIRE(row_kind == "pl");
                        PhaseLockGolden golden;
                        int moving = 0, handoff = 0, tier = 0, expected = 0;
                        row >> moving >> handoff >> tier >> expected;
                        golden.intent_moving = moving != 0;
                        golden.handoff_bias = handoff != 0;
                        golden.tier_change_bias = tier != 0;
                        golden.expected = expected != 0;
                        goldens.phase_locks.push_back(golden);
                    } else {
                        REQUIRE(row_kind == "tv");
                        TailGolden golden;
                        int points = 0;
                        row >> points;
                        for (int point = 0; point < points; ++point) {
                            float vx = 0.f, vy = 0.f, vz = 0.f;
                            row >> vx >> vy >> vz;
                            golden.points.push_back(Vector3(vx, vy, vz));
                        }
                        float ex = 0.f, ey = 0.f, ez = 0.f;
                        row >> ex >> ey >> ez;
                        golden.expected = Vector3(ex, ey, ez);
                        goldens.tails.push_back(golden);
                    }
                }
                continue;
            }
            std::string key;
            stream >> key;
            if (key == "ticks") {
                Case current;
                current.name = name;
                int tick_count = 0;
                stream >> tick_count;
                std::string delta_key;
                stream >> delta_key >> current.delta;
                // The next 2*tick_count lines are `in`/`tick` pairs, with the
                // point lines that follow each firing tick.
                goldens.cases.push_back(current);
                continue;
            }
            continue;
        }
        if (kind == "in") {
            REQUIRE(!goldens.cases.empty());
            Tick tick;
            int mode = 0;
            int intent_zero = 0;
            stream >> tick.input.position.x >> tick.input.position.y >> tick.input.position.z;
            stream >> tick.input.velocity.x >> tick.input.velocity.y >> tick.input.velocity.z;
            stream >> tick.input.body_yaw >> tick.input.aim_yaw;
            stream >> mode;
            stream >> tick.input.target_velocity.x >> tick.input.target_velocity.y >>
                tick.input.target_velocity.z;
            stream >> intent_zero;
            tick.input.rotation_mode = mode;
            tick.input.intent_zero = intent_zero != 0;
            goldens.cases.back().ticks.push_back(tick);
            continue;
        }
        if (kind == "tick") {
            REQUIRE(!goldens.cases.empty());
            REQUIRE(!goldens.cases.back().ticks.empty());
            Tick& tick = goldens.cases.back().ticks.back();
            std::string key;
            int index = 0;
            int fire = 0;
            stream >> index;
            stream >> key >> fire;
            tick.fire = fire != 0;
            stream >> key >> tick.query;
            stream >> key >> tick.aim_rate;
            stream >> key >> index;
            tick.turn_in_place = index != 0;
            stream >> key;
            std::string idle;
            std::string moving;
            stream >> idle >> moving;
            tick.idle_bias = idle == "-" ? -1 : (idle == "1" ? 1 : 0);
            tick.intent_moving = moving == "-" ? -1 : (moving == "1" ? 1 : 0);
            continue;
        }
        if (kind == "future" || kind == "past") {
            REQUIRE(!goldens.cases.empty());
            REQUIRE(!goldens.cases.back().ticks.empty());
            Tick& tick = goldens.cases.back().ticks.back();
            int count = 0;
            stream >> count;
            std::vector<Point>& points = kind == "future" ? tick.future : tick.past;
            for (int index = 0; index < count; ++index) {
                REQUIRE(std::getline(file, line));
                std::istringstream row(line);
                points.push_back(read_point(row));
            }
            continue;
        }
        if (kind == "end") {
            break;
        }
    }
}

namespace {
bool near_enough(float p_actual, float p_expected) {
    // The fixture carries the GDScript float32 value at nine significant
    // digits, so a faithful port lands inside this window; a drifted operation
    // order does not.
    return std::abs(p_actual - p_expected) <= 1e-5f + 1e-5f * std::abs(p_expected);
}
} // namespace

void check_vector(const Vector3& p_actual, const Vector3& p_expected, const char* p_label) {
    INFO(p_label);
    CHECK_MESSAGE(near_enough(p_actual.x, p_expected.x), p_actual.x, " != ", p_expected.x);
    CHECK_MESSAGE(near_enough(p_actual.y, p_expected.y), p_actual.y, " != ", p_expected.y);
    CHECK_MESSAGE(near_enough(p_actual.z, p_expected.z), p_actual.z, " != ", p_expected.z);
}

void check_point(
    const mm_driver::TrajectoryPoint& p_actual,
    const Point& p_expected,
    const std::string& p_case,
    int p_tick,
    int p_index) {
    INFO("case=", p_case, " tick=", p_tick, " point=", p_index);
    check_vector(p_actual.position, p_expected.position, "position");
    check_vector(p_actual.velocity, p_expected.velocity, "velocity");
    CHECK_MESSAGE(
        near_enough(p_actual.facing, static_cast<float>(p_expected.facing)),
        p_actual.facing,
        " != ",
        p_expected.facing);
    CHECK(p_actual.on_floor == p_expected.on_floor);
}

} // namespace

TEST_CASE("the policy constants match the captured query shape") {
    Goldens goldens;
    load_goldens(FIXTURE_PATH, goldens);
    CHECK(goldens.query_rate_hz == doctest::Approx(mm_driver::QUERY_RATE_HZ));
    CHECK(goldens.horizon_points == mm_driver::HORIZON_POINTS);
    CHECK(goldens.horizon_delta_time == doctest::Approx(mm_driver::HORIZON_DELTA_TIME));
    CHECK(goldens.past_count == mm_driver::PAST_POINT_COUNT);
    CHECK(goldens.history_capacity == mm_driver::HISTORY_CAPACITY);
    CHECK(goldens.accumulator_epsilon == doctest::Approx(mm_driver::ACCUMULATOR_EPSILON));
    CHECK(goldens.idle_rest_speed == doctest::Approx(mm_driver::IDLE_BIAS_REST_SPEED));
    CHECK(goldens.turn_in_place_aim_rate_deg == doctest::Approx(mm_driver::TURN_IN_PLACE_AIM_RATE_DEG));
    REQUIRE(goldens.past_ages.size() == static_cast<size_t>(mm_driver::PAST_POINT_COUNT));
    for (int index = 0; index < mm_driver::PAST_POINT_COUNT; ++index) {
        CHECK(goldens.past_ages[index] == doctest::Approx(mm_driver::PAST_POINT_AGES[index]));
    }
}

TEST_CASE("golden vectors: trajectory, past fallback, accumulator and gates") {
    Goldens goldens;
    load_goldens(FIXTURE_PATH, goldens);
    REQUIRE(goldens.cases.size() == 4);

    for (const Case& golden_case : goldens.cases) {
        CAPTURE(golden_case.name);
        mm_driver::QueryPolicy policy;
        REQUIRE(golden_case.ticks.size() > 0);
        for (size_t index = 0; index < golden_case.ticks.size(); ++index) {
            const Tick& tick = golden_case.ticks[index];
            mm_driver::CapsuleState state;
            state.position = tick.input.position;
            state.velocity = tick.input.velocity;
            state.body_yaw = tick.input.body_yaw;
            state.aim_yaw = tick.input.aim_yaw;
            state.rotation_mode = tick.input.rotation_mode;
            state.target_velocity = tick.input.target_velocity;
            state.intent_zero = tick.input.intent_zero;

            const mm_driver::QueryResult& result = policy.submit(state, golden_case.delta);
            CAPTURE(index);
            CHECK(result.fired == tick.fire);
            CHECK(policy.query_count() == tick.query);
            CHECK(result.turn_in_place == tick.turn_in_place);
            CHECK(result.aim_rate_deg == doctest::Approx(tick.aim_rate).epsilon(1e-6));
            if (!tick.fire) {
                CHECK(tick.future.empty());
                continue;
            }
            CHECK((result.idle_bias ? 1 : 0) == tick.idle_bias);
            CHECK((result.intent_moving ? 1 : 0) == tick.intent_moving);
            REQUIRE(result.future.size() == tick.future.size());
            REQUIRE(result.past.size() == tick.past.size());
            for (size_t point = 0; point < tick.future.size(); ++point) {
                check_point(result.future[point], tick.future[point], golden_case.name, index, point);
            }
            for (size_t point = 0; point < tick.past.size(); ++point) {
                check_point(result.past[point], tick.past[point], golden_case.name, index, point);
            }
        }
    }
}

TEST_CASE("golden vectors: bridge statics") {
    Goldens goldens;
    load_goldens(FIXTURE_PATH, goldens);
    REQUIRE(!goldens.tier_changes.empty());
    for (const TierChangeGolden& golden : goldens.tier_changes) {
        INFO(
            "previous=",
            golden.previous.x,
            ",",
            golden.previous.z,
            " current=",
            golden.current.x,
            ",",
            golden.current.z,
            " has=",
            golden.has_previous);
        CHECK(mm_driver::is_pure_tier_change(golden.previous, golden.current, golden.has_previous) == golden.expected);
    }
    REQUIRE(!goldens.phase_locks.empty());
    for (const PhaseLockGolden& golden : goldens.phase_locks) {
        CHECK(mm_driver::is_steady_phase_lock(
                  golden.intent_moving, golden.handoff_bias, golden.tier_change_bias) == golden.expected);
    }
    REQUIRE(!goldens.tails.empty());
    CHECK(goldens.tails[0].points.empty());
    CHECK(mm_driver::trajectory_tail_velocity({}) == goldens.tails[0].expected);
    for (size_t index = 1; index < goldens.tails.size(); ++index) {
        const TailGolden& golden = goldens.tails[index];
        std::vector<mm_driver::TrajectoryPoint> points;
        for (const Vector3& velocity : golden.points) {
            mm_driver::TrajectoryPoint point;
            point.velocity = velocity;
            points.push_back(point);
        }
        check_vector(mm_driver::trajectory_tail_velocity(points), golden.expected, "tail velocity");
    }
}

TEST_CASE("the accumulator fires on the epsilon boundary, not one tick early") {
    mm_driver::QueryPolicy policy;
    mm_driver::CapsuleState state;
    // 1/30 s minus just under the epsilon never fires; adding the epsilon does.
    const double step = 1.0 / mm_driver::QUERY_RATE_HZ;
    const double short_delta = step - 2.0 * mm_driver::ACCUMULATOR_EPSILON;
    CHECK_FALSE(policy.submit(state, short_delta).fired);
    CHECK(policy.query_count() == 0);
    // The next draw keeps the remainder: the fire test is on the sum.
    CHECK(policy.submit(state, 1.5 * mm_driver::ACCUMULATOR_EPSILON).fired);
    CHECK(policy.query_count() == 1);
}

TEST_CASE("the history ring keeps the newest 64 samples") {
    mm_driver::QueryPolicy policy;
    mm_driver::CapsuleState state;
    const double delta = 1.0 / 60.0;
    for (int index = 0; index < 80; ++index) {
        state.position = Vector3(static_cast<float>(index), 0.f, 0.f);
        state.target_velocity = Vector3(1.f, 0.f, 0.f);
        policy.submit(state, delta);
    }
    REQUIRE(policy.history_clock() == doctest::Approx(80.0 * delta));
    CHECK(static_cast<int>(mm_driver::HISTORY_CAPACITY) == policy.history_capacity());
    const mm_driver::HistorySample* ring = policy.history();
    // 80 samples written: slots hold ticks 16..79, and the sample that is 64
    // ticks old has been overwritten by tick 79's own ring position.
    int found = 0;
    for (int index = 0; index < mm_driver::HISTORY_CAPACITY; ++index) {
        if (ring[index].time >= 0.0) {
            ++found;
        }
    }
    CHECK(found == mm_driver::HISTORY_CAPACITY);
}

TEST_CASE("the turn-in-place gate wraps across the yaw seam") {
    mm_driver::QueryPolicy policy;
    mm_driver::CapsuleState state;
    state.rotation_mode = mm_driver::ROTATION_AIM_LOCK;
    state.intent_zero = true;
    // A full query step, so the gate (updated on the query tick) actually runs.
    const double delta = 1.0 / mm_driver::QUERY_RATE_HZ;
    state.aim_yaw = Math_PI - 0.0005;
    policy.submit(state, delta);
    // Crossing +PI -> -PI is a 0.001 rad turn, not almost a full revolution.
    state.aim_yaw = -Math_PI + 0.0005;
    policy.submit(state, delta);
    CHECK(policy.last().aim_rate_deg < mm_driver::TURN_IN_PLACE_AIM_RATE_DEG);
    CHECK_FALSE(policy.last().turn_in_place);
    CHECK(policy.last().idle_bias);
}


// Command-flip edge detection (change `pivot-command-flip-cadence-trigger`,
// design D1/D3): per-tick edge on the body-frame commanded target direction,
// reusing the frozen `mm_intent` sector thresholds. First submit never flips;
// the per-tick value is overwritten on every submit (never latched).

namespace {
mm_driver::CapsuleState command_state(float p_x, float p_z, double p_body_yaw = 0.0) {
    mm_driver::CapsuleState state;
    state.intent_zero = false;
    state.body_yaw = p_body_yaw;
    state.target_velocity = Vector3(p_x, 0.f, p_z);
    return state;
}
} // namespace

TEST_CASE("command flip fires on a threshold-exceeding one-tick direction step") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    policy.submit(command_state(0.f, 1.f), delta);
    CHECK_FALSE(policy.command_flip());
    // 30 degrees in one tick: above the frozen 20-degree sector limit.
    policy.submit(command_state(0.5f, 0.8660254f), delta);
    CHECK(policy.command_flip());
}

TEST_CASE("command flip does not fire on a sub-threshold direction step") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    policy.submit(command_state(0.f, 1.f), delta);
    // 10 degrees in one tick: below the frozen 20-degree sector limit.
    policy.submit(command_state(0.1736482f, 0.9848078f), delta);
    CHECK_FALSE(policy.command_flip());
}

TEST_CASE("command flip does not fire when either sample is below the start/stop epsilon") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    policy.submit(command_state(0.f, 1.f), delta);
    // Current sample below 0.05 m/s: stopped edge, not a direction flip.
    policy.submit(command_state(0.f, 0.04f), delta);
    CHECK_FALSE(policy.command_flip());
    // Previous sample below the epsilon: started edge, not a direction flip.
    policy.submit(command_state(1.f, 0.f), delta);
    CHECK_FALSE(policy.command_flip());
    // Previous sample exactly at the epsilon is not moving (strictly above).
    policy.submit(command_state(0.05f, 0.f), delta);
    CHECK_FALSE(policy.command_flip());
}

TEST_CASE("the first submit never reports a command flip") {
    mm_driver::QueryPolicy policy;
    policy.submit(command_state(0.f, 1.f), 1.0 / 60.0);
    CHECK_FALSE(policy.command_flip());
}

TEST_CASE("command flip is the edge of this tick and is overwritten every submit") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    policy.submit(command_state(0.f, 1.f), delta);
    CHECK_FALSE(policy.command_flip());
    policy.submit(command_state(1.f, 0.f), delta);
    CHECK(policy.command_flip());
    // The same command on the following tick is not a new flip.
    policy.submit(command_state(1.f, 0.f), delta);
    CHECK_FALSE(policy.command_flip());
    // A sub-threshold step does not latch the previous edge.
    policy.submit(command_state(0.9848078f, 0.1736482f), delta);
    CHECK_FALSE(policy.command_flip());
}

TEST_CASE("gradual body rotation at 9 degrees per tick never reports a command flip") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    const double step = 9.0 * Math_PI / 180.0;
    for (int tick = 0; tick < 40; ++tick) {
        const double yaw = static_cast<double>(tick) * step;
        policy.submit(command_state(0.f, 1.f, yaw), delta);
        CHECK_FALSE(policy.command_flip());
    }
}

TEST_CASE("an aim step that rotates the commanded direction reports one command flip") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    policy.submit(command_state(0.f, 1.f), delta);
    policy.submit(command_state(0.f, 1.f), delta);
    CHECK_FALSE(policy.command_flip());
    // A one-tick 180-degree commanded world direction step.
    policy.submit(command_state(0.f, -1.f), delta);
    CHECK(policy.command_flip());
    // Held after the step: the flip fires once, not on subsequent ticks.
    policy.submit(command_state(0.f, -1.f), delta);
    CHECK_FALSE(policy.command_flip());
}

TEST_CASE("reset clears the command-flip state and the previous sample") {
    mm_driver::QueryPolicy policy;
    const double delta = 1.0 / 60.0;
    policy.submit(command_state(0.f, 1.f), delta);
    policy.submit(command_state(1.f, 0.f), delta);
    CHECK(policy.command_flip());
    policy.reset();
    CHECK_FALSE(policy.command_flip());
    // After reset the next sample is a first submission again: never a flip.
    policy.submit(command_state(0.f, 1.f), delta);
    CHECK_FALSE(policy.command_flip());
}

TEST_CASE("the shipped offset params keep the offset identically zero") {
    mm_driver::OffsetState offset;
    mm_driver::OffsetParams params; // 0 radius, 0 yaw limit: the shipped values.
    for (int tick = 0; tick < 120; ++tick) {
        offset.update(1.0 / 60.0, Vector3(0.5f, 0.f, 0.5f), 0.2, true, false, false, params);
        CHECK(offset.translation() == Vector3());
        CHECK(offset.yaw() == 0.0);
    }
}

TEST_CASE("the offset clamps to R, releases on idle/stop and snaps on teleport") {
    mm_driver::OffsetState offset;
    mm_driver::OffsetParams params;
    params.translation_radius = 1.0f;
    params.yaw_limit_deg = 45.0f;
    const double step = 1.0 / 60.0;

    offset.update(step, Vector3(5.f, 0.f, 0.f), 2.0, true, false, false, params);
    CHECK(offset.translation().length() <= 1.0f + 1e-5f);
    CHECK(offset.translation().x > 0.9f);
    CHECK(offset.yaw() <= 45.0 * Math_PI / 180.0 + 1e-6);

    // Stopped: the same synthetic delta now springs back with the stopped halflife.
    const float before = offset.translation().length();
    offset.update(0.08, Vector3(), 0.0, false, false, false, params);
    CHECK(offset.translation().length() < before);
    CHECK(offset.translation().length() == doctest::Approx(before * 0.5f).epsilon(1e-3));

    // Idle releases immediately.
    offset.update(step, Vector3(), 0.0, false, true, false, params);
    CHECK(offset.translation() == Vector3());
    CHECK(offset.yaw() == 0.0);

    // Teleport snaps whatever the offset was.
    offset.update(step, Vector3(1.f, 0.f, 0.f), 0.5, true, false, false, params);
    CHECK(offset.translation().length() > 0.f);
    offset.update(step, Vector3(1.f, 0.f, 0.f), 0.5, true, false, true, params);
    CHECK(offset.translation() == Vector3());
    CHECK(offset.yaw() == 0.0);
}

// Runtime policy parameters (change `externalize-query-policy`, design D2/D6):
// the defaults equal the published constants, and each parameter is consumed as
// data - flipping one changes the observable result.

TEST_CASE("PolicyParams defaults equal the published constants") {
    const mm_driver::PolicyParams params;
    CHECK(params.query_rate_hz == mm_driver::QUERY_RATE_HZ);
    REQUIRE(static_cast<int>(params.past_point_ages.size()) == mm_driver::PAST_POINT_COUNT);
    for (int index = 0; index < mm_driver::PAST_POINT_COUNT; ++index) {
        CHECK(params.past_point_ages[static_cast<size_t>(index)] == mm_driver::PAST_POINT_AGES[index]);
    }
    CHECK(params.idle_bias_rest_speed == mm_driver::IDLE_BIAS_REST_SPEED);
    CHECK(params.turn_in_place_aim_rate_deg == mm_driver::TURN_IN_PLACE_AIM_RATE_DEG);
    CHECK(params.acceleration == mm_driver::ACCELERATION);
    CHECK(params.deceleration == mm_driver::DECELERATION);
    CHECK(params.orient_rest_speed == mm_driver::ORIENT_REST_SPEED);
    CHECK(params.orient_turn_rate_low_speed == mm_driver::ORIENT_TURN_RATE_LOW_SPEED);
    CHECK(params.orient_turn_rate_high_speed == mm_driver::ORIENT_TURN_RATE_HIGH_SPEED);
    CHECK(params.orient_turn_rate_reference_speed == mm_driver::ORIENT_TURN_RATE_REFERENCE_SPEED);
}

TEST_CASE("half the configured query rate fires half the queries over the same tick script") {
    auto fired_queries = [](const mm_driver::PolicyParams& p_params, int p_ticks) {
        mm_driver::QueryPolicy policy;
        policy.configure(p_params);
        mm_driver::CapsuleState state;
        const double delta = 1.0 / 60.0;
        for (int tick = 0; tick < p_ticks; ++tick) {
            policy.submit(state, delta);
        }
        return policy.query_count();
    };
    const int default_fired = fired_queries(mm_driver::PolicyParams(), 120);
    CHECK(default_fired == 60);
    mm_driver::PolicyParams half_rate;
    half_rate.query_rate_hz = mm_driver::QUERY_RATE_HZ * 0.5;
    CHECK(fired_queries(half_rate, 120) == 30);
}

TEST_CASE("a shifted past age selects a different ring sample") {
    mm_driver::HistorySample ring[8];
    for (int index = 0; index < 5; ++index) {
        ring[index].time = static_cast<float>(index);
        ring[index].position = Vector3(static_cast<float>(index), 0.f, 0.f);
    }
    mm_driver::CapsuleState state;
    mm_driver::PolicyParams shifted;
    shifted.past_point_ages = {1.5, 2.5, 3.5};
    const std::vector<mm_driver::TrajectoryPoint> defaults =
        mm_driver::build_past(ring, 8, 4.5, state, mm_driver::PolicyParams());
    const std::vector<mm_driver::TrajectoryPoint> changed =
        mm_driver::build_past(ring, 8, 4.5, state, shifted);
    REQUIRE(defaults.size() == 3);
    REQUIRE(changed.size() == 3);
    // clock - 0.2 / 0.4 / 0.6 land at 4.3 / 4.1 / 3.9 -> sample times 4 / 4 / 3.
    CHECK(defaults[0].position.x == doctest::Approx(4.f));
    CHECK(defaults[1].position.x == doctest::Approx(4.f));
    CHECK(defaults[2].position.x == doctest::Approx(3.f));
    // clock - 1.5 / 2.5 / 3.5 fall at sample times 3 / 2 / 1.
    CHECK(changed[0].position.x == doctest::Approx(3.f));
    CHECK(changed[1].position.x == doctest::Approx(2.f));
    CHECK(changed[2].position.x == doctest::Approx(1.f));
}

TEST_CASE("configured acceleration and deceleration change the trajectory tail") {
    mm_driver::CapsuleState moving;
    moving.velocity = Vector3();
    moving.target_velocity = Vector3(10.f, 0.f, 0.f);
    const std::vector<mm_driver::TrajectoryPoint> default_future =
        mm_driver::build_future(moving, mm_driver::PolicyParams());
    mm_driver::PolicyParams faster;
    faster.acceleration = mm_driver::ACCELERATION * 2.0;
    const std::vector<mm_driver::TrajectoryPoint> faster_future =
        mm_driver::build_future(moving, faster);
    REQUIRE(!default_future.empty());
    REQUIRE(!faster_future.empty());
    CHECK(default_future.back().velocity.x == doctest::Approx(6.0f));
    CHECK(faster_future.back().velocity.x > default_future.back().velocity.x);

    mm_driver::CapsuleState stopping;
    stopping.velocity = Vector3(10.f, 0.f, 0.f);
    stopping.target_velocity = Vector3();
    const std::vector<mm_driver::TrajectoryPoint> default_decel_future =
        mm_driver::build_future(stopping, mm_driver::PolicyParams());
    mm_driver::PolicyParams gentler;
    gentler.deceleration = mm_driver::DECELERATION * 0.5;
    const std::vector<mm_driver::TrajectoryPoint> gentler_future =
        mm_driver::build_future(stopping, gentler);
    CHECK(default_decel_future.back().velocity.x == doctest::Approx(2.0f));
    CHECK(gentler_future.back().velocity.x > default_decel_future.back().velocity.x);
}

TEST_CASE("a configured idle rest speed flips the idle gate") {
    auto idle_bias_for = [](double p_rest_speed) {
        mm_driver::QueryPolicy policy;
        mm_driver::PolicyParams params;
        params.idle_bias_rest_speed = p_rest_speed;
        policy.configure(params);
        mm_driver::CapsuleState state;
        state.intent_zero = true;
        state.velocity = Vector3(0.1f, 0.f, 0.f);
        policy.submit(state, 1.0 / mm_driver::QUERY_RATE_HZ);
        return policy.last().idle_bias;
    };
    CHECK_FALSE(idle_bias_for(mm_driver::IDLE_BIAS_REST_SPEED));
    CHECK(idle_bias_for(0.2));
}

TEST_CASE("a configured turn-in-place aim rate flips the turn-in-place gate") {
    auto turn_in_place_for = [](double p_rate_deg) {
        mm_driver::QueryPolicy policy;
        mm_driver::PolicyParams params;
        params.turn_in_place_aim_rate_deg = p_rate_deg;
        policy.configure(params);
        mm_driver::CapsuleState state;
        state.intent_zero = false;
        state.rotation_mode = mm_driver::ROTATION_AIM_LOCK;
        // 0.5 deg per query at 30 Hz = 15 deg/s.
        state.aim_yaw = 0.5 * Math_PI / 180.0;
        policy.submit(state, 1.0 / mm_driver::QUERY_RATE_HZ);
        return policy.last().turn_in_place;
    };
    CHECK_FALSE(turn_in_place_for(mm_driver::TURN_IN_PLACE_AIM_RATE_DEG));
    CHECK(turn_in_place_for(10.0));
}

// Orient future-facing prediction (change `fix-orient-mode-selection-and-sector-speed`,
// design D3): `build_future` predicts the authority's orient turn model on the
// predicted velocity; `aim_lock` keeps the frozen facing unchanged.

namespace {
mm_driver::CapsuleState orient_state(
    Vector3 p_velocity, Vector3 p_target, double p_body_yaw = 0.0) {
    mm_driver::CapsuleState state;
    state.rotation_mode = mm_driver::ROTATION_ORIENT_TO_MOVEMENT;
    state.body_yaw = p_body_yaw;
    state.velocity = p_velocity;
    state.target_velocity = p_target;
    state.intent_zero = p_target.length_squared() <= 0.f;
    return state;
}
} // namespace

TEST_CASE("orient prediction rotates toward the velocity at the speed-dependent rate") {
    // body_yaw 0, velocity +Z (world yaw PI), walk speed 2.2 m/s: the turn rate
    // is lerp(540, 180, 2.2 / 7) deg/s and each 0.125 s point advances by that
    // rate * 0.125, clamped to the remaining angle so the tail converges to PI.
    const mm_driver::CapsuleState walk = orient_state(Vector3(0.f, 0.f, 2.2f), Vector3(0.f, 0.f, 2.2f));
    const std::vector<mm_driver::TrajectoryPoint> walk_future =
        mm_driver::build_future(walk, mm_driver::PolicyParams());
    REQUIRE(walk_future.size() == static_cast<size_t>(mm_driver::HORIZON_POINTS) + 1);
    CHECK(walk_future[0].facing == doctest::Approx(0.f));
    const double walk_rate = 540.0 + (180.0 - 540.0) * (2.2 / 7.0);
    const float walk_step = static_cast<float>(walk_rate * Math_PI / 180.0 * 0.125);
    // atan2(-0.0, -2.2) is -PI, so the turn goes the other way round the circle.
    CHECK(walk_future[1].facing == doctest::Approx(-walk_step).epsilon(1e-5));
    CHECK(walk_future[2].facing == doctest::Approx(-2.f * walk_step).epsilon(1e-5));
    CHECK(walk_future[3].facing == doctest::Approx(-3.f * walk_step).epsilon(1e-5));
    // Point 4 clamps to the remaining angle: the facing lands on -PI and holds.
    CHECK(walk_future[4].facing == doctest::Approx(-static_cast<float>(Math_PI)).epsilon(1e-5));
    CHECK(walk_future.back().facing == doctest::Approx(-static_cast<float>(Math_PI)).epsilon(1e-5));

    // Sprint speed 7.7 m/s: t clamps to 1, so the rate is the low-speed end
    // 180 deg/s -> 22.5 deg = PI / 8 rad per 0.125 s step.
    const mm_driver::CapsuleState sprint = orient_state(Vector3(0.f, 0.f, 7.7f), Vector3(0.f, 0.f, 7.7f));
    const std::vector<mm_driver::TrajectoryPoint> sprint_future =
        mm_driver::build_future(sprint, mm_driver::PolicyParams());
    CHECK(sprint_future[0].facing == doctest::Approx(0.f));
    CHECK(sprint_future[1].facing == doctest::Approx(-static_cast<float>(Math_PI / 8.0)).epsilon(1e-5));
    CHECK(sprint_future[2].facing == doctest::Approx(-static_cast<float>(Math_PI / 4.0)).epsilon(1e-5));
    // Slower than walk: rate rises toward 540 deg/s (67.5 deg = 3 * PI / 8).
    const mm_driver::CapsuleState slow = orient_state(Vector3(0.f, 0.f, 0.2f), Vector3(0.f, 0.f, 0.2f));
    const std::vector<mm_driver::TrajectoryPoint> slow_future =
        mm_driver::build_future(slow, mm_driver::PolicyParams());
    const double slow_rate = 540.0 + (180.0 - 540.0) * (0.2 / 7.0);
    const float slow_step = static_cast<float>(slow_rate * Math_PI / 180.0 * 0.125);
    CHECK(slow_future[1].facing == doctest::Approx(-slow_step).epsilon(1e-5));
}

TEST_CASE("orient prediction holds the last facing below the rest speed or at zero intent") {
    mm_driver::PolicyParams params;
    // Velocity below the rest speed: every future facing holds the current yaw.
    const mm_driver::CapsuleState resting = orient_state(
        Vector3(0.f, 0.f, 0.04f), Vector3(0.f, 0.f, 0.04f), 0.7);
    REQUIRE(0.04f <= params.orient_rest_speed);
    const std::vector<mm_driver::TrajectoryPoint> resting_future =
        mm_driver::build_future(resting, params);
    for (const mm_driver::TrajectoryPoint& point : resting_future) {
        CHECK(point.facing == doctest::Approx(0.7f));
    }
    // Zero target (braking): the facing holds even while the speed is high.
    const mm_driver::CapsuleState braking = orient_state(Vector3(0.f, 0.f, 2.2f), Vector3(), 0.7);
    const std::vector<mm_driver::TrajectoryPoint> braking_future =
        mm_driver::build_future(braking, params);
    for (const mm_driver::TrajectoryPoint& point : braking_future) {
        CHECK(point.facing == doctest::Approx(0.7f));
    }
}

TEST_CASE("orient prediction wraps across the yaw seam") {
    // body_yaw +3.0 and velocity yaw -3.0 are 0.283 rad apart across the seam,
    // not 6.0 rad: the first step lands on the velocity yaw.
    const double velocity_yaw = -3.0;
    const float speed = 0.1f;
    const Vector3 velocity(
        static_cast<float>(-std::sin(velocity_yaw) * speed),
        0.f,
        static_cast<float>(-std::cos(velocity_yaw) * speed));
    const mm_driver::CapsuleState state = orient_state(velocity, velocity, 3.0);
    const std::vector<mm_driver::TrajectoryPoint> future =
        mm_driver::build_future(state, mm_driver::PolicyParams());
    // The authority adds the clamped shortest difference without re-wrapping
    // the accumulated yaw, so the converged value is -3 + 2*PI (equivalent to
    // the velocity yaw, not the long 6.0 rad way around).
    const float converged = static_cast<float>(3.0 + (2.0 * Math_PI - 6.0));
    CHECK(future[0].facing == doctest::Approx(3.0f));
    CHECK(future[1].facing == doctest::Approx(converged).epsilon(1e-5));
    CHECK(future.back().facing == doctest::Approx(converged).epsilon(1e-5));
    const double seam_diff = std::remainder(
        static_cast<double>(future.back().facing) - velocity_yaw, 2.0 * Math_PI);
    CHECK(std::abs(seam_diff) < 1e-4);
}

TEST_CASE("aim_lock future facing stays frozen at body_yaw") {
    mm_driver::CapsuleState state = orient_state(
        Vector3(0.f, 0.f, 2.2f), Vector3(0.f, 0.f, 2.2f), 0.7);
    state.rotation_mode = mm_driver::ROTATION_AIM_LOCK;
    const std::vector<mm_driver::TrajectoryPoint> future =
        mm_driver::build_future(state, mm_driver::PolicyParams());
    for (const mm_driver::TrajectoryPoint& point : future) {
        CHECK(point.facing == doctest::Approx(0.7f));
    }
    // The orient path on the same state does move: the mode branch is live.
    state.rotation_mode = mm_driver::ROTATION_ORIENT_TO_MOVEMENT;
    const std::vector<mm_driver::TrajectoryPoint> orient_future =
        mm_driver::build_future(state, mm_driver::PolicyParams());
    CHECK(orient_future[1].facing != doctest::Approx(0.7f));
}

TEST_CASE("orient prediction reads the PolicyParams orient fields") {
    mm_driver::CapsuleState walk = orient_state(
        Vector3(0.f, 0.f, 2.2f), Vector3(0.f, 0.f, 2.2f));
    mm_driver::PolicyParams params;
    // Raising the rest speed above the walk speed holds the facing.
    params.orient_rest_speed = 2.5;
    const std::vector<mm_driver::TrajectoryPoint> held =
        mm_driver::build_future(walk, params);
    for (const mm_driver::TrajectoryPoint& point : held) {
        CHECK(point.facing == doctest::Approx(0.f));
    }
    // Pinning both rates at 360 deg/s gives 45 deg = PI / 4 per step.
    mm_driver::PolicyParams pinned;
    pinned.orient_turn_rate_low_speed = 360.0 * Math_PI / 180.0;
    pinned.orient_turn_rate_high_speed = 360.0 * Math_PI / 180.0;
    const std::vector<mm_driver::TrajectoryPoint> pinned_future =
        mm_driver::build_future(walk, pinned);
    CHECK(pinned_future[1].facing == doctest::Approx(-static_cast<float>(Math_PI / 4.0)).epsilon(1e-5));
    // Moving the reference speed changes the interpolation weight.
    mm_driver::PolicyParams slower_reference;
    slower_reference.orient_turn_rate_reference_speed = 4.4;
    const std::vector<mm_driver::TrajectoryPoint> slower_future =
        mm_driver::build_future(walk, slower_reference);
    const double t = 2.2 / 4.4;
    const float expected = static_cast<float>(
        (540.0 + (180.0 - 540.0) * t) * Math_PI / 180.0 * 0.125);
    CHECK(slower_future[1].facing == doctest::Approx(-expected).epsilon(1e-5));
}

TEST_CASE("reopen_handoff truth table") {
    struct Row {
        bool started;
        bool tier_changed;
        bool sector_changed;
        bool is_moving;
        int mode;
        bool expected;
    };
    const Row rows[] = {
        {true, false, false, false, mm_driver::ROTATION_AIM_LOCK, true},
        {true, false, false, false, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, true},
        {false, true, false, true, mm_driver::ROTATION_AIM_LOCK, true},
        {false, true, false, true, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, true},
        {false, false, true, true, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, true},
        {false, false, true, true, mm_driver::ROTATION_AIM_LOCK, false},
        {false, false, true, false, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, false},
        {false, false, false, true, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, false},
        {false, true, true, true, mm_driver::ROTATION_AIM_LOCK, false},
        {false, true, true, true, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, true},
        {false, false, false, false, mm_driver::ROTATION_AIM_LOCK, false},
        {false, false, false, false, mm_driver::ROTATION_ORIENT_TO_MOVEMENT, false},
    };
    for (const Row& row : rows) {
        // doctest's CAPTURE macro is single-argument (multi-argument use is a hard
        // GCC/MinGW compile error), so capture each row field separately.
        CAPTURE(row.started);
        CAPTURE(row.tier_changed);
        CAPTURE(row.sector_changed);
        CAPTURE(row.is_moving);
        CAPTURE(row.mode);
        CHECK(mm_driver::reopen_handoff(
                  row.started,
                  row.tier_changed,
                  row.sector_changed,
                  row.is_moving,
                  row.mode) == row.expected);
    }
}

TEST_CASE("aim_lock golden rows keep the frozen future facing") {
    Goldens goldens;
    load_goldens(FIXTURE_PATH, goldens);
    int checked = 0;
    for (const Case& golden_case : goldens.cases) {
        for (const Tick& tick : golden_case.ticks) {
            if (tick.input.rotation_mode != mm_driver::ROTATION_AIM_LOCK || tick.future.empty()) {
                continue;
            }
            for (const Point& point : tick.future) {
                CHECK(point.facing == doctest::Approx(static_cast<float>(tick.input.body_yaw)));
                ++checked;
            }
        }
    }
    CHECK(checked > 0);
}
