#include "mission_processor.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>

#include <nlohmann/json.hpp>

constexpr int kNumTimeApproximationSteps = 10;
constexpr float kPi = 3.14159265358979323846f;

struct PlanResult {
    float attack_time = 0.0f;
    Coord predicted_target{};
    Coord fire_point{};
    float desired_direction = 0.0f;
};

static float length(Coord value)
{
    return std::hypot(value.x, value.y);
}

static Coord normalize(Coord value)
{
    const float value_length = length(value);
    if (value_length < 1e-6f) {
        return {};
    }

    return value / value_length;
}

static Coord directionFromAngle(float angle)
{
    return {std::cos(angle), std::sin(angle)};
}

static float normalizeAngle(float angle)
{
    while (angle > kPi) {
        angle -= 2.0f * kPi;
    }

    while (angle < -kPi) {
        angle += 2.0f * kPi;
    }

    return angle;
}

static Coord getTargetPositionAtTime(const ITargetProvider& provider,
                                     int target_idx,
                                     int time_steps,
                                     float time,
                                     float array_time_step)
{
    const TargetTrack& target = provider.getTarget(target_idx);

    const float scaled_time = time / array_time_step;
    const int raw_index = static_cast<int>(std::floor(scaled_time));
    int index = raw_index % time_steps;
    if (index < 0) {
        index += time_steps;
    }

    const int next_index = (index + 1) % time_steps;
    const float fraction = scaled_time - std::floor(scaled_time);

    const Coord current = target.positions[index];
    const Coord next = target.positions[next_index];
    return current + (next - current) * fraction;
}

static Coord predictTargetPosition(const ITargetProvider& provider,
                                   int target_idx,
                                   int time_steps,
                                   float current_time,
                                   float prediction_time,
                                   float target_array_time_step,
                                   float target_velocity_time_step)
{
    const Coord current = getTargetPositionAtTime(
        provider, target_idx, time_steps, current_time, target_array_time_step);
    const Coord next = getTargetPositionAtTime(provider,
                                               target_idx,
                                               time_steps,
                                               current_time + target_velocity_time_step,
                                               target_array_time_step);
    const Coord velocity = (next - current) / target_velocity_time_step;
    return current + velocity * prediction_time;
}

static void getIntermediateAndDropPoint(Coord current_drone_pos,
                                        Coord predicted_target,
                                        float bomb_horizontal_distance,
                                        float drone_acceleration_path,
                                        Coord& out_intermediate_point,
                                        Coord& out_fire_point,
                                        bool& out_has_intermediate_point)
{
    float distance_to_target = length(predicted_target - current_drone_pos);
    out_has_intermediate_point =
        bomb_horizontal_distance + drone_acceleration_path > distance_to_target;

    Coord start_point = current_drone_pos;
    if (out_has_intermediate_point) {
        if (distance_to_target < 1e-6f) {
            start_point.x = predicted_target.x - (bomb_horizontal_distance + drone_acceleration_path);
            start_point.y = predicted_target.y;
            distance_to_target = bomb_horizontal_distance + drone_acceleration_path;
        } else {
            start_point = predicted_target -
                          normalize(predicted_target - current_drone_pos) *
                              (bomb_horizontal_distance + drone_acceleration_path);
            distance_to_target = length(predicted_target - start_point);
        }
    }

    out_intermediate_point = start_point;
    const float ratio = (distance_to_target - bomb_horizontal_distance) / distance_to_target;
    out_fire_point = start_point + (predicted_target - start_point) * ratio;
}

static float accelTime(float speed, float acceleration)
{
    return speed / acceleration;
}

static float accelTimeFromDist(float distance, float acceleration)
{
    if (distance <= 0.0f) {
        return 0.0f;
    }

    return std::sqrt(2.0f * distance / acceleration);
}

static float accelPathFromSpeed(float speed, float acceleration)
{
    return (speed * speed) / (2.0f * acceleration);
}

static bool needStopForTurn(float desired_dir, float current_dir, float turn_threshold)
{
    return std::fabs(normalizeAngle(desired_dir - current_dir)) > turn_threshold;
}

static float calcTimeOfFlight(Coord current_drone_pos,
                              Coord destination_point,
                              float current_drone_direction,
                              float drone_turn_threshold,
                              float drone_angular_speed,
                              float current_drone_speed,
                              float drone_max_speed,
                              float drone_acceleration_path,
                              bool need_to_stop_at_destination)
{
    float total_flight_time = 0.0f;
    const float desired_dir = std::atan2(destination_point.y - current_drone_pos.y,
                                         destination_point.x - current_drone_pos.x);
    const float acceleration =
        (drone_max_speed * drone_max_speed) / (2.0f * drone_acceleration_path);

    if (needStopForTurn(desired_dir, current_drone_direction, drone_turn_threshold)) {
        total_flight_time += accelTime(current_drone_speed, acceleration);
        total_flight_time +=
            std::fabs(normalizeAngle(desired_dir - current_drone_direction)) / drone_angular_speed;
        current_drone_speed = 0.0f;
    }

    float distance_to_target = length(destination_point - current_drone_pos);
    float decelerate_distance = 0.0f;
    if (need_to_stop_at_destination) {
        decelerate_distance =
            std::min(accelPathFromSpeed(drone_max_speed, acceleration), distance_to_target);
    }

    distance_to_target -= decelerate_distance;
    total_flight_time += accelTimeFromDist(decelerate_distance, acceleration);

    const float remaining_accel_distance =
        accelPathFromSpeed(drone_max_speed, acceleration) -
        accelPathFromSpeed(current_drone_speed, acceleration);
    const float accel_distance = std::min(remaining_accel_distance, distance_to_target);
    total_flight_time += accelTimeFromDist(accel_distance, acceleration);
    distance_to_target -= accel_distance;

    if (distance_to_target > 0.0f) {
        total_flight_time += distance_to_target / drone_max_speed;
    }

    return total_flight_time;
}

static float estimateStopDelay(DroneState state,
                               float speed,
                               float acceleration,
                               float remaining_turn_angle,
                               float angular_speed)
{
    switch (state) {
        case DroneState::STOPPED:
            return 0.0f;
        case DroneState::ACCELERATING:
        case DroneState::DECELERATING:
        case DroneState::MOVING:
            return speed / acceleration;
        case DroneState::TURNING:
            return remaining_turn_angle / angular_speed;
    }

    return 0.0f;
}

static PlanResult buildTargetPlan(const ITargetProvider& provider,
                                  int target_id,
                                  float current_time,
                                  Coord current_drone_pos,
                                  float current_drone_direction,
                                  float current_drone_speed,
                                  int current_target,
                                  DroneState current_drone_state,
                                  const BallisticSolution& ballistic_solution,
                                  const DroneConfig& config)
{
    const int time_steps = provider.getTimeSteps();
    const float target_velocity_time_step = config.sim_time_step;

    PlanResult result{};
    result.predicted_target = current_drone_pos;
    result.fire_point = current_drone_pos;

    for (int iteration = 0; iteration < kNumTimeApproximationSteps; ++iteration) {
        result.predicted_target = predictTargetPosition(provider,
                                                        target_id,
                                                        time_steps,
                                                        current_time,
                                                        result.attack_time + ballistic_solution.flight_time,
                                                        config.array_time_step,
                                                        target_velocity_time_step);

        Coord intermediate_point = current_drone_pos;
        bool has_intermediate_point = false;
        getIntermediateAndDropPoint(current_drone_pos,
                                    result.predicted_target,
                                    ballistic_solution.horizontal_distance,
                                    config.accel_path,
                                    intermediate_point,
                                    result.fire_point,
                                    has_intermediate_point);

        if (has_intermediate_point && target_id == current_target &&
            (current_drone_state == DroneState::MOVING ||
             current_drone_state == DroneState::ACCELERATING)) {
            has_intermediate_point = false;
        }

        result.attack_time = 0.0f;
        if (has_intermediate_point) {
            result.attack_time += calcTimeOfFlight(current_drone_pos,
                                                   intermediate_point,
                                                   current_drone_direction,
                                                   config.turn_threshold,
                                                   config.angular_speed,
                                                   current_drone_speed,
                                                   config.attack_speed,
                                                   config.accel_path,
                                                   true);

            const float direction_to_fire =
                std::atan2(result.fire_point.y - intermediate_point.y,
                           result.fire_point.x - intermediate_point.x);
            result.attack_time +=
                std::fabs(normalizeAngle(direction_to_fire - current_drone_direction)) /
                config.angular_speed;
            result.attack_time += calcTimeOfFlight(intermediate_point,
                                                   result.fire_point,
                                                   direction_to_fire,
                                                   config.turn_threshold,
                                                   config.angular_speed,
                                                   config.attack_speed,
                                                   config.attack_speed,
                                                   config.accel_path,
                                                   false);
        } else {
            result.attack_time = calcTimeOfFlight(current_drone_pos,
                                                  result.fire_point,
                                                  current_drone_direction,
                                                  config.turn_threshold,
                                                  config.angular_speed,
                                                  current_drone_speed,
                                                  config.attack_speed,
                                                  config.accel_path,
                                                  false);
        }
    }

    result.desired_direction =
        std::atan2(result.fire_point.y - current_drone_pos.y,
                   result.fire_point.x - current_drone_pos.x);
    return result;
}

MissionProcessor::MissionProcessor(ITargetProvider* target_provider,
                                   IBallisticSolver* solver,
                                   IConfigLoader* config_loader)
    : target_provider(target_provider), solver(solver), config_loader(config_loader)
{
}

MissionProcessor::~MissionProcessor()
{
    clearSteps();
}

bool MissionProcessor::init(const char* config_source)
{
    if (!hasValidComponents()) {
        return false;
    }

    if (target_provider->getTargetCount() <= 0 || target_provider->getTimeSteps() <= 0) {
        return false;
    }

    if (!config_loader->load(config_source)) {
        return false;
    }

    config = config_loader->getConfig();
    ammo = config_loader->getAmmoParams();
    ballistic_solution = solver->solve(config, ammo);
    initialized = true;
    reset();
    return true;
}

bool MissionProcessor::hasNext() const
{
    return initialized && !target_hit && step_count < kMaxSteps;
}

void MissionProcessor::step()
{
    if (!hasNext()) {
        return;
    }

    const float acceleration =
        config.attack_speed * config.attack_speed / (2.0f * config.accel_path);

    float switch_penalty = 0.0f;
    if (runtime.current_target >= 0) {
        const PlanResult current_plan = buildTargetPlan(*target_provider,
                                                        runtime.current_target,
                                                        runtime.time,
                                                        runtime.position,
                                                        runtime.direction,
                                                        runtime.speed,
                                                        runtime.current_target,
                                                        runtime.state,
                                                        ballistic_solution,
                                                        config);

        float remaining_turn_angle = 0.0f;
        if (runtime.state == DroneState::TURNING) {
            remaining_turn_angle =
                std::fabs(normalizeAngle(current_plan.desired_direction - runtime.direction));
        }

        switch_penalty = estimateStopDelay(runtime.state,
                                           runtime.speed,
                                           acceleration,
                                           remaining_turn_angle,
                                           config.angular_speed);
    }

    float best_plan_attack_time = 1e30f;
    Coord best_fire_point = runtime.position;
    float best_desired_direction = runtime.direction;
    int best_target = 0;

    for (int target_id = 0; target_id < target_provider->getTargetCount(); ++target_id) {
        PlanResult plan = buildTargetPlan(*target_provider,
                                          target_id,
                                          runtime.time,
                                          runtime.position,
                                          runtime.direction,
                                          runtime.speed,
                                          runtime.current_target,
                                          runtime.state,
                                          ballistic_solution,
                                          config);

        if (runtime.current_target >= 0 && target_id != runtime.current_target) {
            plan.attack_time += switch_penalty;
        }

        if (plan.attack_time < best_plan_attack_time) {
            best_plan_attack_time = plan.attack_time;
            best_fire_point = plan.fire_point;
            best_desired_direction = plan.desired_direction;
            best_target = target_id;
        }
    }

    runtime.current_target = best_target;

    const Coord aim_point =
        runtime.position +
        directionFromAngle(runtime.direction) * ballistic_solution.horizontal_distance;
    const Coord predicted_target_now = predictTargetPosition(*target_provider,
                                                             runtime.current_target,
                                                             target_provider->getTimeSteps(),
                                                             runtime.time,
                                                             ballistic_solution.flight_time,
                                                             config.array_time_step,
                                                             config.sim_time_step);

    steps[step_count].pos = runtime.position;
    steps[step_count].direction = runtime.direction;
    steps[step_count].state = runtime.state;
    steps[step_count].target_idx = runtime.current_target;
    steps[step_count].drop_point = best_fire_point;
    steps[step_count].aim_point = aim_point;
    steps[step_count].predicted_target = predicted_target_now;
    ++step_count;

    if (length(aim_point - predicted_target_now) <= config.hit_radius) {
        target_hit = true;
        return;
    }

    const float desired_direction = best_desired_direction;
    const float delta_angle = normalizeAngle(desired_direction - runtime.direction);
    float delta_path = 0.0f;

    switch (runtime.state) {
        case DroneState::STOPPED:
            if (std::fabs(delta_angle) > config.turn_threshold) {
                runtime.state = DroneState::TURNING;
            } else {
                runtime.direction = desired_direction;
                runtime.state = DroneState::ACCELERATING;
            }
            break;

        case DroneState::ACCELERATING: {
            if (std::fabs(delta_angle) > config.turn_threshold && runtime.speed > 0.01f) {
                runtime.state = DroneState::DECELERATING;
                const float previous_speed = runtime.speed;
                runtime.speed -= acceleration * config.sim_time_step;
                if (runtime.speed <= 0.0f) {
                    runtime.speed = 0.0f;
                    runtime.state = DroneState::STOPPED;
                }
                delta_path = (previous_speed + runtime.speed) * 0.5f * config.sim_time_step;
            } else {
                if (std::fabs(delta_angle) > config.turn_threshold) {
                    runtime.speed = 0.0f;
                    runtime.state = DroneState::TURNING;
                } else {
                    runtime.direction = desired_direction;
                    const float previous_speed = runtime.speed;
                    runtime.speed += acceleration * config.sim_time_step;
                    if (runtime.speed >= config.attack_speed) {
                        runtime.speed = config.attack_speed;
                        runtime.state = DroneState::MOVING;
                    }
                    delta_path = (previous_speed + runtime.speed) * 0.5f * config.sim_time_step;
                }
            }
            break;
        }

        case DroneState::DECELERATING: {
            const float previous_speed = runtime.speed;
            runtime.speed -= acceleration * config.sim_time_step;
            if (runtime.speed <= 0.0f) {
                runtime.speed = 0.0f;
                runtime.state = DroneState::STOPPED;
            }
            delta_path = (previous_speed + runtime.speed) * 0.5f * config.sim_time_step;
            break;
        }

        case DroneState::TURNING: {
            const float turn_angle = normalizeAngle(desired_direction - runtime.direction);
            const float max_turn = config.angular_speed * config.sim_time_step;
            if (std::fabs(turn_angle) <= max_turn) {
                runtime.direction = desired_direction;
                runtime.state = DroneState::ACCELERATING;
            } else {
                runtime.direction += (turn_angle > 0.0f ? 1.0f : -1.0f) * max_turn;
                runtime.direction = normalizeAngle(runtime.direction);
            }
            break;
        }

        case DroneState::MOVING:
            if (std::fabs(delta_angle) > config.turn_threshold) {
                runtime.state = DroneState::DECELERATING;
                const float previous_speed = runtime.speed;
                runtime.speed -= acceleration * config.sim_time_step;
                if (runtime.speed <= 0.0f) {
                    runtime.speed = 0.0f;
                    runtime.state = DroneState::STOPPED;
                }
                delta_path = (previous_speed + runtime.speed) * 0.5f * config.sim_time_step;
            } else {
                runtime.direction = desired_direction;
                delta_path = runtime.speed * config.sim_time_step;
            }
            break;
    }

    runtime.position = runtime.position + directionFromAngle(runtime.direction) * delta_path;
    runtime.time += config.sim_time_step;
}

void MissionProcessor::reset()
{
    if (!initialized) {
        return;
    }

    clearSteps();
    steps = new SimStep[kMaxSteps];
    step_count = 0;
    runtime.position = config.start_pos;
    runtime.direction = config.initial_dir;
    runtime.speed = 0.0f;
    runtime.state = DroneState::STOPPED;
    runtime.time = 0.0f;
    runtime.current_target = -1;
    target_hit = false;
}

void MissionProcessor::changeSolver(IBallisticSolver* new_solver)
{
    if (new_solver == nullptr) {
        return;
    }

    solver = new_solver;
    if (initialized) {
        ballistic_solution = solver->solve(config, ammo);
    }
}

bool MissionProcessor::isInitialized() const
{
    return initialized;
}

bool MissionProcessor::targetHit() const
{
    return target_hit;
}

int MissionProcessor::getStepCount() const
{
    return step_count;
}

const SimStep& MissionProcessor::getStep(int index) const
{
    return steps[index];
}

bool MissionProcessor::writeSimulation(const char* output_path) const
{
    nlohmann::json output;
    output["totalSteps"] = step_count;
    output["steps"] = nlohmann::json::array();

    for (int i = 0; i < step_count; ++i) {
        const SimStep& step = steps[i];
        nlohmann::json item;
        item["position"] = {{"x", step.pos.x}, {"y", step.pos.y}};
        item["direction"] = step.direction;
        item["state"] = static_cast<int>(step.state);
        item["targetIndex"] = step.target_idx;
        item["dropPoint"] = {{"x", step.drop_point.x}, {"y", step.drop_point.y}};
        item["aimPoint"] = {{"x", step.aim_point.x}, {"y", step.aim_point.y}};
        item["predictedTarget"] = {{"x", step.predicted_target.x},
                                    {"y", step.predicted_target.y}};
        output["steps"].push_back(item);
    }

    std::ofstream destination(output_path);
    if (!destination.is_open()) {
        return false;
    }

    destination << output.dump(2);
    return true;
}

bool MissionProcessor::hasValidComponents() const
{
    return target_provider != nullptr && solver != nullptr && config_loader != nullptr;
}

void MissionProcessor::clearSteps()
{
    delete[] steps;
    steps = nullptr;
    step_count = 0;
}
