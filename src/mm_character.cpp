#include "mm_character.h"

#include "math/spring.hpp"
#include "mm_animation_library.h"
#include "mm_animation_node.h"

#include <godot_cpp/classes/animation_root_node.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_test_motion_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_result3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/property_info.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cstdint>

MMCharacter::MMCharacter()
    : CharacterBody3D() {
}

MMCharacter::~MMCharacter() {
}

void MMCharacter::_update_character(float delta_t) {
    Vector3 new_velocity = _update_trajectory(delta_t);
    set_velocity(new_velocity);

    // Rotate the character to face the direction of velocity
    if (!is_strafing) {
        Vector3 direction = new_velocity.normalized();
        set_rotation(Vector3(0.0f, Math::atan2(direction.x, direction.z), 0.0f));
    } else {
        set_rotation(Vector3(0.0f, strafe_facing, 0.0f));
    }
    move_and_slide();
}

Vector3 MMCharacter::_update_trajectory(float delta_t) {
    Vector3 current_velocity = get_velocity();
    Vector3 current_up_direction = get("up_direction");

    // Update the velocity.
    const Vector3 up_velocity = current_velocity.dot(current_up_direction) * current_up_direction;
    Vector3 ground_velocity = current_velocity - up_velocity;
    Array result = Spring::simple_spring_damper_exact(
        ground_velocity,
        _spring_acceleration,
        target_velocity,
        halflife,
        delta_t);
    Vector3 new_velocity = (Vector3)result[0] + up_velocity;
    _spring_acceleration = result[1];

    if (!is_on_floor()) {
        new_velocity += get_gravity() * delta_t;
    }

    _generate_trajectory(delta_t);

    _update_history(delta_t);

    return new_velocity;
}

MMTrajectoryPoint MMCharacter::_get_current_trajectory_point() const {
    MMTrajectoryPoint point;
    point.position = get_global_position();
    point.velocity = get_velocity();
    point.collision_state.on_floor = is_on_floor();
    point.collision_state.against_wall = is_on_wall();
    point.collision_state.floor_normal = get_floor_normal();
    point.collision_state.wall_normal = get_wall_normal();

    if (get_velocity().length_squared() > SMALL_NUMBER && !is_strafing) {
        Vector3 direction = get_velocity().normalized();
        point.facing_angle = Math::atan2(direction.x, direction.z);
    } else {
        point.facing_angle = strafe_facing;
    }
    return point;
}

void MMCharacter::_generate_trajectory(float delta_time) {
    const float delta_t = trajectory_delta_time;

    MMTrajectoryPoint point = _get_current_trajectory_point();

    Vector3 spring_acceleration = _spring_acceleration;

    // The first point represents the player's current position, and is not considered part
    // of the trajectory for motion matching
    for (size_t i = 0; i < trajectory_point_count + 1; i++) {
        _trajectory[i] = point;

        Vector3 current_up_direction = get("up_direction");

        // Update velocity
        const Vector3 up_velocity = point.velocity.dot(current_up_direction) * current_up_direction;
        Vector3 ground_velocity = point.velocity - up_velocity;
        Array result = Spring::simple_spring_damper_exact(ground_velocity, spring_acceleration, target_velocity, halflife, delta_t);
        point.velocity = (Vector3)result[0] + up_velocity;
        spring_acceleration = result[1];

        // Update facing
        if (point.velocity.length_squared() > SMALL_NUMBER && !is_strafing) {
            Vector3 direction = point.velocity.normalized();
            point.facing_angle = Math::atan2(direction.x, direction.z);
        } else {
            point.facing_angle = strafe_facing;
        }

        if (check_environment) {
            // Update point with environment
            _move_with_collisions(point, delta_t);
            _fall_to_floor(point, delta_t);
        } else {
            point.position += point.velocity * delta_t;
        }
    }
}

void MMCharacter::_update_history(double delta_t) {
    if (!_history_buffer.is_empty()) {
        float time_in_past = 0.f;
        uint32_t current_index = 0;
        for (int i = _history_buffer.size() - 1; i >= 0; --i) {
            if (time_in_past >= history_delta_time) {
                _trajectory_history[current_index] = _history_buffer[i];
                time_in_past = 0.f;
                current_index++;
            }

            if (current_index >= history_point_count) {
                break;
            }

            time_in_past += delta_t;
        }
    }

    _history_buffer.push(_get_current_trajectory_point());
}

void MMCharacter::_move_with_collisions(MMTrajectoryPoint& point, float delta_t) {
    const Vector3 motion = point.velocity * delta_t;

    Ref<PhysicsTestMotionParameters3D> params;
    params.instantiate();
    Vector3 current_up_direction = get("up_direction");
    params->set_from(point.get_transform(current_up_direction));
    params->set_motion(motion);
    params->set_max_collisions(6);
    params->set_recovery_as_collision_enabled(false);

    Ref<PhysicsTestMotionResult3D> collision_result;
    collision_result.instantiate();

    bool is_colliding = PhysicsServer3D::get_singleton()->body_test_motion(
        get_rid(),
        params,
        collision_result);

    if (!is_colliding) {
        // We move in the direction of motion as usual
        point.position += motion;

        // We reset the collision state
        point.collision_state.reset();
        return;
    }

    _fill_collision_state(collision_result, point.collision_state);

    // Update final position
    Vector3 result_velocity = point.velocity;
    point.position += collision_result->get_travel();

    if (point.collision_state.against_wall) {

        result_velocity = result_velocity.slide(point.collision_state.wall_normal);
        // Slide must be horizontal, no climbing walls!
        // Note: This would be a good place to add a climbing feature
        result_velocity.y = 0.0;
    }

    if (point.collision_state.on_floor) {
        result_velocity = result_velocity.slide(point.collision_state.floor_normal);
    }

    point.velocity = result_velocity;
    // Move the remaining part of motion
    point.position += point.velocity * delta_t * (1.0 - collision_result->get_collision_safe_fraction());
}

void MMCharacter::_fill_collision_state(const Ref<PhysicsTestMotionResult3D> collision_result, MMCollisionState& state) {
    real_t wall_depth = -1.0;
    real_t floor_depth = -1.0;

    state.on_floor = false;
    for (int i = collision_result->get_collision_count() - 1; i >= 0; i--) {
        Vector3 current_up_direction = get("up_direction");
        real_t floor_angle = Math::acos(collision_result->get_collision_normal(i).dot(current_up_direction));
        if (floor_angle <= get_floor_max_angle() && collision_result->get_collision_depth(i) > floor_depth) {
            state.on_floor = true;
            state.floor_normal = collision_result->get_collision_normal(i);
            state.floor_position = collision_result->get_collision_point(i);
            floor_depth = collision_result->get_collision_depth(i);
            continue;
        }

        state.against_wall = true;
        if (collision_result->get_collision_depth(i) > wall_depth) {
            state.against_wall = true;
            state.wall_normal = collision_result->get_collision_normal(i);
            wall_depth = collision_result->get_collision_depth(i);
        }
    }
}

void MMCharacter::_fall_to_floor(MMTrajectoryPoint& point, float delta_t) {
    const Vector3 motion = get_gravity() * delta_t * delta_t;
    Ref<PhysicsTestMotionParameters3D> params;
    params.instantiate();
    Vector3 current_up_direction = get("up_direction");
    params->set_from(point.get_transform(current_up_direction));
    params->set_motion(motion);

    Ref<PhysicsTestMotionResult3D> collision_result;
    collision_result.instantiate();

    if (PhysicsServer3D::get_singleton()->body_test_motion(
            get_rid(),
            params,
            collision_result)) {
        point.position += collision_result->get_travel();
        point.velocity.y = 0.0;
        point.collision_state.on_floor = true;
        point.collision_state.floor_normal = collision_result->get_collision_normal();
    } else {
        point.position += motion;
        point.velocity += get_gravity() * delta_t;
        point.collision_state.on_floor = false;
    }
}

void MMCharacter::_fill_query_input(MMQueryInput& input) {
    input.rest_class_constraint = rest_class_constraint;
    if (query_source == QUERY_SOURCE_INTENT) {
        // Capsule-authoritative intent query: the provider supplies the
        // future-only trajectory; no actual body/root-motion history is read.
        input.controller_velocity = query_controller_velocity;
        input.trajectory = _desired_trajectory;
        input.trajectory_history = _desired_trajectory_history;
        input.controller_transform = query_character_transform;
        input.character_transform = query_character_transform;
        _query_pose_state = _query_skeleton_state();
        _query_pose_updates = _raw_pose_updates;
        input.skeleton_state = _query_pose_state;
        input.on_query_result = std::bind(&MMCharacter::_on_query_result, this, std::placeholders::_1);
        return;
    }

    input.controller_velocity = get_velocity();
    input.trajectory = get_trajectory();
    input.trajectory_history = get_trajectory_history();
    input.controller_transform = get_global_transform();
    input.character_transform = skeleton->get_global_transform();
    _query_pose_state = _query_skeleton_state();
    _query_pose_updates = _raw_pose_updates;
    input.skeleton_state = _query_pose_state;
    input.on_query_result = std::bind(&MMCharacter::_on_query_result, this, std::placeholders::_1);
}

// The query pose feature reads the raw mixer-output snapshot (post-blend,
// pre-offset, pre-IK, pre-aim; KI-043) so presentation modifiers cannot feed
// selection. The legacy live sample stays available for rollback.
const SkeletonState& MMCharacter::_query_skeleton_state() const {
    if (use_raw_pose_snapshot && !_raw_skeleton_state.bone_states.empty()) {
        return _raw_skeleton_state;
    }
    return _skeleton_state;
}

void MMCharacter::_record_query_snapshot(const MMQueryInput& p_input) {
    _last_query_snapshot.clear();
    _last_query_snapshot.get_or_add("trajectory", trajectory_to_dict(p_input.trajectory));
    _last_query_snapshot.get_or_add("trajectory_history", trajectory_to_dict(p_input.trajectory_history));
    _last_query_snapshot.get_or_add("character_transform", p_input.character_transform);
    _last_query_snapshot.get_or_add("controller_transform", p_input.controller_transform);
    _last_query_snapshot.get_or_add("query_source", query_source);
    _last_query_snapshot.get_or_add("pose_sample", use_raw_pose_snapshot ? "raw" : "live");
    _last_query_snapshot.get_or_add("raw_pose_updates", _raw_pose_updates);
}
void MMCharacter::_update_query() {
    // Fill query_input with data from the controller
    if (animation_tree) {
        Ref<MMQueryInput> query_input;
        query_input.instantiate();
        _fill_query_input(**query_input);
        _record_query_snapshot(**query_input);
        for (const StringName& param : _mm_input_params) {
            animation_tree->set(param, query_input);
        }
    }
}

void MMCharacter::_apply_root_motion() {
    skeleton->set_quaternion(
        skeleton->get_quaternion() * animation_tree->get_root_motion_rotation());

    const Vector3 movement_delta = (animation_tree->get_root_motion_rotation_accumulator().inverse() *
                                    skeleton->get_quaternion())
                                       .xform(animation_tree->get_root_motion_position());

    skeleton->set_global_position(skeleton->get_global_position() + movement_delta);
}

void MMCharacter::_capture_root_motion() {
    if (!animation_tree) {
        return;
    }
    _last_root_motion_position = animation_tree->get_root_motion_position();
    _last_root_motion_rotation = animation_tree->get_root_motion_rotation();
}

// Re-anchor the top-level skeleton to the capsule (position + aim yaw, no
// root-motion offset). This is a visual anchor: it never moves the body.
void MMCharacter::_anchor_skeleton_to_body() {
    if (!skeleton) {
        return;
    }
    Transform3D body_transform = get_global_transform();
    body_transform.basis = Basis(Vector3(0, 1, 0), get_rotation().y);
    skeleton->set_global_transform(body_transform);
}

void MMCharacter::set_desired_trajectory(const TypedArray<Dictionary>& p_trajectory) {
    _desired_trajectory.clear();
    for (int i = 0; i < p_trajectory.size(); i++) {
        Dictionary data = p_trajectory[i];
        MMTrajectoryPoint point;
        point.position = (Vector3)data.get("position", Vector3());
        point.velocity = (Vector3)data.get("velocity", Vector3());
        point.facing_angle = (float)data.get("facing", 0.0);
        point.collision_state.on_floor = (bool)data.get("on_floor", true);
        _desired_trajectory.push_back(point);
    }
}

TypedArray<Dictionary> MMCharacter::get_desired_trajectory() const {
    return trajectory_to_dict(_desired_trajectory);
}

void MMCharacter::set_desired_trajectory_history(const TypedArray<Dictionary>& p_trajectory) {
    _desired_trajectory_history.clear();
    for (int i = 0; i < p_trajectory.size(); i++) {
        Dictionary data = p_trajectory[i];
        MMTrajectoryPoint point;
        point.position = (Vector3)data.get("position", Vector3());
        point.velocity = (Vector3)data.get("velocity", Vector3());
        point.facing_angle = (float)data.get("facing", 0.0);
        _desired_trajectory_history.push_back(point);
    }
}

TypedArray<Dictionary> MMCharacter::get_desired_trajectory_history() const {
    return trajectory_to_dict(_desired_trajectory_history);
}

void MMCharacter::_update_synchronizer(double delta_t) {
    if (synchronizer.is_null()) {
        return;
    }

    synchronizer->sync(this, skeleton, delta_t);
}

void MMCharacter::_fill_current_skeleton_state(SkeletonState& p_state) const {
    for (int b = 0; b < skeleton->get_bone_count(); ++b) {
        Transform3D bone_pose = skeleton->get_bone_global_pose(b);
        p_state[b].pos = bone_pose.origin;
        p_state[b].vel = Vector3();
        p_state[b].rot = bone_pose.basis.get_rotation_quaternion();
        p_state[b].ang_vel = Vector3();
        p_state[b].scl = bone_pose.basis.get_scale();
        p_state[b].scl_vel = Vector3();
    }
}

void MMCharacter::_reset_skeleton_state() {
    _fill_current_skeleton_state(_skeleton_state);
    _skeleton_state.reset_velocities();
    if (_raw_skeleton_state.bone_states.empty()) {
        _raw_skeleton_state = SkeletonState(skeleton);
        _fill_current_skeleton_state(_raw_skeleton_state);
        _raw_skeleton_state.reset_velocities();
    }
}

// Runs first on `mixer_applied` (the connection is made in ENTER_TREE, before
// the child presentation modifiers connect in their `_ready`): the skeleton
// holds the raw mixer output here, so this is the post-blend, pre-offset,
// pre-IK, pre-aim sample the query pose feature must use.
void MMCharacter::_capture_raw_pose() {
    if (!skeleton) {
        return;
    }
    const int32_t bone_count = skeleton->get_bone_count();
    if (_raw_skeleton_state.bone_states.size() != (size_t)bone_count) {
        _raw_skeleton_state = SkeletonState(skeleton);
    }
    _fill_current_skeleton_state(_raw_skeleton_state);
    _raw_pose_updates++;
    _raw_history_head = (int32_t)(_raw_pose_updates % RAW_HISTORY_SIZE);
    SkeletonState& slot = _raw_history[(size_t)_raw_history_head];
    if (slot.bone_states.size() != (size_t)bone_count) {
        slot = SkeletonState(skeleton);
    }
    slot = _raw_skeleton_state;
}

PackedFloat32Array MMCharacter::get_raw_pose_sample() const {
    return _pose_sample(_raw_skeleton_state);
}

PackedFloat32Array MMCharacter::get_raw_pose_sample_at(int64_t p_updates) const {
    if (p_updates <= 0 || p_updates > _raw_pose_updates) {
        return PackedFloat32Array();
    }
    if (_raw_pose_updates - p_updates >= RAW_HISTORY_SIZE) {
        return PackedFloat32Array();
    }
    const int64_t slot_index = p_updates % RAW_HISTORY_SIZE;
    return _pose_sample(_raw_history[(size_t)slot_index]);
}

PackedFloat32Array MMCharacter::get_query_pose_sample() const {
    return _pose_sample(_query_pose_state);
}

// Flattens a skeleton state to pos(3) + rotation quaternion(4) per bone. The
// diagnostic surface the perturbation-invariance suite hashes: a raw and a
// query sample that must match prove the query never read a modified pose.
PackedFloat32Array MMCharacter::_pose_sample(const SkeletonState& p_state) const {
    PackedFloat32Array sample;
    if (p_state.bone_states.empty()) {
        return sample;
    }
    sample.resize((int64_t)p_state.bone_states.size() * 7);
    int64_t index = 0;
    for (const BoneState& state : p_state.bone_states) {
        sample[index++] = state.pos.x;
        sample[index++] = state.pos.y;
        sample[index++] = state.pos.z;
        sample[index++] = state.rot.x;
        sample[index++] = state.rot.y;
        sample[index++] = state.rot.z;
        sample[index++] = state.rot.w;
    }
    return sample;
}

void MMCharacter::_update_skeleton_state(double delta_t) {
    SkeletonState current_state(skeleton);
    _fill_current_skeleton_state(current_state);

    for (int b = 0; b < skeleton->get_bone_count(); ++b) {
        BoneState& state = _skeleton_state[b];
        const BoneState& current = current_state[b];

        state.vel = (current.pos - state.pos) / delta_t;
        state.ang_vel = Spring::quat_differentiate_angular_velocity(current.rot, state.rot, delta_t);
        state.scl_vel = (current.scl - state.scl) / delta_t;

        state.pos = current.pos;
        state.rot = current.rot;
        state.scl = current.scl;
    }
}

void MMCharacter::_on_query_result(const MMQueryOutput& output) {
    if (emit_result_signal) {
        emit_signal("on_query_result", _output_to_dict(output));
    }
}

Dictionary MMCharacter::_output_to_dict(const MMQueryOutput& output) {
    Dictionary result;

    result.get_or_add("animation", output.animation_match);
    result.get_or_add("time", output.time_match);
    result.get_or_add("frame_data", output.matched_frame_data);
    result.merge(output.feature_costs);
    result.get_or_add("total_cost", output.cost);

    return result;
}

AnimationMixer* MMCharacter::get_animation_mixer() const {
    return animation_tree;
}

void MMCharacter::_bind_methods() {
    ClassDB::bind_method(D_METHOD("get_trajectory"), &MMCharacter::get_trajectory_typed_array);
    ClassDB::bind_method(D_METHOD("get_trajectory_history"), &MMCharacter::get_trajectory_history_typed_array);
    ClassDB::bind_method(D_METHOD("get_skeleton_state"), &MMCharacter::get_skeleton_state);

    ADD_SIGNAL(MethodInfo("on_query_result", PropertyInfo(Variant::DICTIONARY, "data")));

    ClassDB::bind_method(D_METHOD("set_desired_trajectory", "trajectory"), &MMCharacter::set_desired_trajectory);
    ClassDB::bind_method(D_METHOD("get_desired_trajectory"), &MMCharacter::get_desired_trajectory);
    ClassDB::bind_method(D_METHOD("set_desired_trajectory_history", "trajectory"), &MMCharacter::set_desired_trajectory_history);
    ClassDB::bind_method(D_METHOD("get_desired_trajectory_history"), &MMCharacter::get_desired_trajectory_history);
    ClassDB::add_property(
        get_class_static(),
        PropertyInfo(Variant::ARRAY, "desired_trajectory", PROPERTY_HINT_ARRAY_TYPE, "Dictionary"),
        "set_desired_trajectory",
        "get_desired_trajectory");
    ClassDB::add_property(
        get_class_static(),
        PropertyInfo(Variant::ARRAY, "desired_trajectory_history", PROPERTY_HINT_ARRAY_TYPE, "Dictionary"),
        "set_desired_trajectory_history",
        "get_desired_trajectory_history");
    ClassDB::bind_method(D_METHOD("get_last_query_snapshot"), &MMCharacter::get_last_query_snapshot);
    ClassDB::bind_method(D_METHOD("get_raw_pose_sample"), &MMCharacter::get_raw_pose_sample);
    ClassDB::bind_method(D_METHOD("get_raw_pose_sample_at", "updates"), &MMCharacter::get_raw_pose_sample_at);
    ClassDB::bind_method(D_METHOD("get_query_pose_sample"), &MMCharacter::get_query_pose_sample);
    ClassDB::bind_method(D_METHOD("get_query_pose_updates"), &MMCharacter::get_query_pose_updates);
    ClassDB::bind_method(D_METHOD("get_raw_pose_updates"), &MMCharacter::get_raw_pose_updates);
    ClassDB::bind_method(D_METHOD("get_last_root_motion_position"), &MMCharacter::get_last_root_motion_position);
    ClassDB::bind_method(D_METHOD("get_last_root_motion_rotation"), &MMCharacter::get_last_root_motion_rotation);

    BIND_CONSTANT(MOVEMENT_SOURCE_BUILTIN);
    BIND_CONSTANT(MOVEMENT_SOURCE_EXTERNAL);
    BIND_CONSTANT(QUERY_SOURCE_ACTUAL);
    BIND_CONSTANT(QUERY_SOURCE_INTENT);

    ADD_GROUP("Motion Matching", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, skeleton, PROPERTY_HINT_NODE_TYPE, "Skeleton3D");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, animation_tree, PROPERTY_HINT_NODE_TYPE, "AnimationTree");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, synchronizer, PROPERTY_HINT_RESOURCE_TYPE, "MMSynchronizer");

    ADD_GROUP("Capsule Authority", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, movement_source, PROPERTY_HINT_ENUM, "BUILTIN,EXTERNAL");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, query_source, PROPERTY_HINT_ENUM, "ACTUAL,INTENT");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::TRANSFORM3D, query_character_transform);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::VECTOR3, query_controller_velocity);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, skeleton_follow_body);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, apply_root_motion_to_skeleton);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, synchronizer_enabled);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, rest_class_constraint);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, use_raw_pose_snapshot);

    ADD_GROUP("Movement", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, halflife, PROPERTY_HINT_RANGE, "0.0,1.0,0.01,or_greater");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, is_strafing);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, strafe_facing, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::VECTOR3, target_velocity, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE);

    ADD_GROUP("Trajectory", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, check_environment);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, trajectory_point_count);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, trajectory_delta_time);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, history_point_count);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, history_delta_time);

    ADD_GROUP("Debug", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, emit_result_signal);
}

void MMCharacter::_notification(int p_what) {
    switch (p_what) {
    case NOTIFICATION_PHYSICS_PROCESS: {
        if (Engine::get_singleton()->is_editor_hint()) {
            return;
        }
        double delta = get_physics_process_delta_time();

        // EXTERNAL movement: an external controller owns velocity and
        // move_and_slide(); the addon must not move the body a second time.
        if (movement_source == MOVEMENT_SOURCE_BUILTIN) {
            _update_character(delta);
        }

        if (!skeleton) {
            return;
        }

        _update_skeleton_state(delta);

        _capture_root_motion();

        if (skeleton_follow_body) {
            _anchor_skeleton_to_body();
        }

        _update_query();

        if (apply_root_motion_to_skeleton) {
            _apply_root_motion();
        }

        if (synchronizer_enabled) {
            _update_synchronizer(delta);
        }
    } break;
    case NOTIFICATION_ENTER_TREE: {
        // Connect before the child presentation modifiers connect in their
        // `_ready`: signal connections run in insertion order, so this handler
        // samples the raw mixer output before any bone-writing presentation
        // layer (KI-043, `movement-model-c` task 2.3).
        if (animation_tree) {
            const Callable raw_pose_callback = callable_mp(this, &MMCharacter::_capture_raw_pose);
            if (!animation_tree->is_connected("mixer_applied", raw_pose_callback)) {
                animation_tree->connect("mixer_applied", raw_pose_callback);
            }
        }
    } break;
    case NOTIFICATION_EXIT_TREE: {
        if (animation_tree && animation_tree->is_inside_tree()) {
            const Callable raw_pose_callback = callable_mp(this, &MMCharacter::_capture_raw_pose);
            if (animation_tree->is_connected("mixer_applied", raw_pose_callback)) {
                animation_tree->disconnect("mixer_applied", raw_pose_callback);
            }
        }
    } break;
    case NOTIFICATION_READY: {
        set_physics_process(true);

        if (Engine::get_singleton()->is_editor_hint()) {
            return;
        }

        while (!_history_buffer.is_full()) {
            _history_buffer.push(_get_current_trajectory_point());
        }

        _trajectory.resize(trajectory_point_count + 1);
        _trajectory_history.resize(history_point_count);

        if (animation_tree) {
            animation_tree->set_callback_mode_process(AnimationMixer::ANIMATION_CALLBACK_MODE_PROCESS_PHYSICS);

            TypedArray<Dictionary> properties = animation_tree->get_property_list();
            for (int property_idx = 0; property_idx < properties.size(); ++property_idx) {
                const Dictionary& prop = properties[property_idx];
                const bool is_mm_input = prop["hint_string"] == "MMQueryInput";
                if (is_mm_input) {
                    _mm_input_params.push_back(prop["name"]);
                }
            }
        }

        if (skeleton && animation_tree) {
            StringName root_node_path = animation_tree->get_root_motion_track().get_concatenated_subnames();
            _root_bone_idx = skeleton->find_bone(root_node_path);

            skeleton->set_as_top_level(true);
            skeleton->reset_bone_poses();

            _skeleton_state = SkeletonState(skeleton);
            _reset_skeleton_state();
            _raw_skeleton_state = SkeletonState(skeleton);
            _fill_current_skeleton_state(_raw_skeleton_state);
            _raw_skeleton_state.reset_velocities();
        }

    } break;
    }
}
