#include "mission_processor.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <fstream>
#include <memory>
#include <thread>

#include <nlohmann/json.hpp>

constexpr int kNumTimeApproximationSteps = 10;
constexpr float kPi = 3.14159265358979323846f;

struct PlanResult {
    float attack_time = 0.0f;
    Coord predicted_target{};
    Coord fire_point{};
    float desired_direction = 0.0f;
};

class IDroneState {
public:
    virtual ~IDroneState() = default;
    virtual std::unique_ptr<IDroneState> execute(const DroneContext& ctx,
                                                 DroneCommand& out_command) const = 0;
    virtual float estimateStopDelay(const DroneContext& ctx) const = 0;
    virtual bool isForwardMovingState() const
    {
        return false;
    }
    virtual const char* name() const = 0;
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

class StateStopped : public IDroneState {
public:
    std::unique_ptr<IDroneState> execute(const DroneContext& ctx,
                                         DroneCommand& out_command) const override;
    float estimateStopDelay(const DroneContext& ctx) const override;
    const char* name() const override;
};

class StateAccelerating : public IDroneState {
public:
    std::unique_ptr<IDroneState> execute(const DroneContext& ctx,
                                         DroneCommand& out_command) const override;
    float estimateStopDelay(const DroneContext& ctx) const override;
    bool isForwardMovingState() const override;
    const char* name() const override;
};

class StateDecelerating : public IDroneState {
public:
    std::unique_ptr<IDroneState> execute(const DroneContext& ctx,
                                         DroneCommand& out_command) const override;
    float estimateStopDelay(const DroneContext& ctx) const override;
    const char* name() const override;
};

class StateTurning : public IDroneState {
public:
    std::unique_ptr<IDroneState> execute(const DroneContext& ctx,
                                         DroneCommand& out_command) const override;
    float estimateStopDelay(const DroneContext& ctx) const override;
    const char* name() const override;
};

class StateMoving : public IDroneState {
public:
    std::unique_ptr<IDroneState> execute(const DroneContext& ctx,
                                         DroneCommand& out_command) const override;
    float estimateStopDelay(const DroneContext& ctx) const override;
    bool isForwardMovingState() const override;
    const char* name() const override;
};

std::unique_ptr<IDroneState> StateStopped::execute(const DroneContext& ctx,
                                                   DroneCommand& out_command) const
{
    const float delta_angle = normalizeAngle(ctx.desired_direction - ctx.direction);
    if (std::fabs(delta_angle) > ctx.config->turn_threshold) {
        const float sign = delta_angle > 0.0f ? 1.0f : -1.0f;
        out_command = DroneCommand{DroneMode::Turning, sign * ctx.config->angular_speed};
        return std::make_unique<StateTurning>();
    }

    out_command = DroneCommand{DroneMode::Accelerating, 0.0f};
    return std::make_unique<StateAccelerating>();
}

float StateStopped::estimateStopDelay(const DroneContext&) const
{
    return 0.0f;
}

const char* StateStopped::name() const
{
    return "Stopped";
}

std::unique_ptr<IDroneState> StateAccelerating::execute(const DroneContext& ctx,
                                                        DroneCommand& out_command) const
{
    const float delta_angle = normalizeAngle(ctx.desired_direction - ctx.direction);
    if (std::fabs(delta_angle) > ctx.config->turn_threshold && ctx.speed > 0.01f) {
        out_command = DroneCommand{DroneMode::Decelerating, 0.0f};
        return std::make_unique<StateDecelerating>();
    }

    if (std::fabs(delta_angle) > ctx.config->turn_threshold) {
        const float sign = delta_angle > 0.0f ? 1.0f : -1.0f;
        out_command = DroneCommand{DroneMode::Turning, sign * ctx.config->angular_speed};
        return std::make_unique<StateTurning>();
    }

    if (ctx.speed >= ctx.config->attack_speed * 0.999f) {
        out_command = DroneCommand{DroneMode::Moving, 0.0f};
        return std::make_unique<StateMoving>();
    }

    out_command = DroneCommand{DroneMode::Accelerating, 0.0f};
    return nullptr;
}

float StateAccelerating::estimateStopDelay(const DroneContext& ctx) const
{
    return ctx.speed / ctx.acceleration;
}

bool StateAccelerating::isForwardMovingState() const
{
    return true;
}

const char* StateAccelerating::name() const
{
    return "Accelerating";
}

std::unique_ptr<IDroneState> StateDecelerating::execute(const DroneContext& ctx,
                                                        DroneCommand& out_command) const
{
    if (ctx.speed <= 0.01f) {
        out_command = DroneCommand{DroneMode::Stopped, 0.0f};
        return std::make_unique<StateStopped>();
    }

    out_command = DroneCommand{DroneMode::Decelerating, 0.0f};
    return nullptr;
}

float StateDecelerating::estimateStopDelay(const DroneContext& ctx) const
{
    return ctx.speed / ctx.acceleration;
}

const char* StateDecelerating::name() const
{
    return "Decelerating";
}

std::unique_ptr<IDroneState> StateTurning::execute(const DroneContext& ctx,
                                                   DroneCommand& out_command) const
{
    const float turn_angle = normalizeAngle(ctx.desired_direction - ctx.direction);
    if (std::fabs(turn_angle) <= ctx.config->turn_threshold) {
        out_command = DroneCommand{DroneMode::Accelerating, 0.0f};
        return std::make_unique<StateAccelerating>();
    }

    const float sign = turn_angle > 0.0f ? 1.0f : -1.0f;
    out_command = DroneCommand{DroneMode::Turning, sign * ctx.config->angular_speed};
    return nullptr;
}

float StateTurning::estimateStopDelay(const DroneContext& ctx) const
{
    return std::fabs(normalizeAngle(ctx.desired_direction - ctx.direction)) /
           ctx.config->angular_speed;
}

const char* StateTurning::name() const
{
    return "Turning";
}

std::unique_ptr<IDroneState> StateMoving::execute(const DroneContext& ctx,
                                                  DroneCommand& out_command) const
{
    const float delta_angle = normalizeAngle(ctx.desired_direction - ctx.direction);
    if (std::fabs(delta_angle) > ctx.config->turn_threshold) {
        out_command = DroneCommand{DroneMode::Decelerating, 0.0f};
        return std::make_unique<StateDecelerating>();
    }

    out_command = DroneCommand{DroneMode::Moving, 0.0f};
    return nullptr;
}

float StateMoving::estimateStopDelay(const DroneContext& ctx) const
{
    return ctx.speed / ctx.acceleration;
}

bool StateMoving::isForwardMovingState() const
{
    return true;
}

const char* StateMoving::name() const
{
    return "Moving";
}

static const char* modeName(DroneMode mode)
{
    switch (mode) {
        case DroneMode::Stopped:
            return "Stopped";
        case DroneMode::Turning:
            return "Turning";
        case DroneMode::Accelerating:
            return "Accelerating";
        case DroneMode::Decelerating:
            return "Decelerating";
        case DroneMode::Moving:
            return "Moving";
    }
    return "Stopped";
}

static Coord predictTargetPosition(const ThreadSafeTargetProvider& provider,
                                   int target_id,
                                   float current_time,
                                   float prediction_time)
{
    return provider.getPositionAtTime(target_id, current_time + prediction_time);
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
            start_point.x =
                predicted_target.x - (bomb_horizontal_distance + drone_acceleration_path);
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

static PlanResult buildTargetPlan(const ThreadSafeTargetProvider& provider,
                                  int target_id,
                                  const DroneContext& drone,
                                  const IDroneState& current_state,
                                  const BallisticSolution& ballistic_solution,
                                  const DroneConfig& config)
{
    PlanResult result{};
    result.predicted_target = drone.position;
    result.fire_point = drone.position;

    for (int iteration = 0; iteration < kNumTimeApproximationSteps; ++iteration) {
        result.predicted_target =
            predictTargetPosition(provider,
                                  target_id,
                                  drone.time,
                                  result.attack_time + ballistic_solution.flight_time);

        Coord intermediate_point = drone.position;
        bool has_intermediate_point = false;
        getIntermediateAndDropPoint(drone.position,
                                    result.predicted_target,
                                    ballistic_solution.horizontal_distance,
                                    config.accel_path,
                                    intermediate_point,
                                    result.fire_point,
                                    has_intermediate_point);

        if (has_intermediate_point && target_id == drone.current_target &&
            current_state.isForwardMovingState()) {
            has_intermediate_point = false;
        }

        result.attack_time = 0.0f;
        if (has_intermediate_point) {
            result.attack_time += calcTimeOfFlight(drone.position,
                                                   intermediate_point,
                                                   drone.direction,
                                                   config.turn_threshold,
                                                   config.angular_speed,
                                                   drone.speed,
                                                   config.attack_speed,
                                                   config.accel_path,
                                                   true);

            const float direction_to_fire =
                std::atan2(result.fire_point.y - intermediate_point.y,
                           result.fire_point.x - intermediate_point.x);
            result.attack_time +=
                std::fabs(normalizeAngle(direction_to_fire - drone.direction)) /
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
            result.attack_time = calcTimeOfFlight(drone.position,
                                                  result.fire_point,
                                                  drone.direction,
                                                  config.turn_threshold,
                                                  config.angular_speed,
                                                  drone.speed,
                                                  config.attack_speed,
                                                  config.accel_path,
                                                  false);
        }
    }

    result.desired_direction =
        std::atan2(result.fire_point.y - drone.position.y, result.fire_point.x - drone.position.x);
    return result;
}

MissionProcessor::MissionProcessor(ThreadSafeTargetProvider* target_provider,
                                   DronePhysics* physics,
                                   std::unique_ptr<IBallisticSolver> solver,
                                   std::unique_ptr<IConfigLoader> config_loader)
    : target_provider(target_provider),
      physics(physics),
      solver(std::move(solver)),
      config_loader(std::move(config_loader))
{
}

MissionProcessor::~MissionProcessor() = default;

void MissionProcessor::readTelemetry()
{
    const DroneTelemetry telemetry = physics->getTelemetry();
    drone.position = telemetry.pos;
    drone.direction = telemetry.direction;
    drone.speed = length(telemetry.speed);
    drone.time = telemetry.timeSecSinceStart;
    drone.config = &config;
}

bool MissionProcessor::init(const std::string& config_source)
{
    if (!hasValidComponents()) {
        return false;
    }

    if (target_provider->getTargetCount() <= 0) {
        return false;
    }

    if (!config_loader->load(config_source)) {
        return false;
    }

    config = config_loader->getConfig();
    ammo = config_loader->getAmmoParams();
    ballistic_solution = solver->solve(config, ammo);

    target_provider->setTiming(
        config.target_time_step, config.array_time_step, config.time_scale);
    physics->setConfig(config);

    initialized = true;
    reset();
    return true;
}

bool MissionProcessor::hasNext() const
{
    return initialized && !target_hit && static_cast<int>(steps.size()) < kMaxSteps &&
           !stop_flag.load();
}

void MissionProcessor::step()
{
    if (!hasNext()) {
        return;
    }

    readTelemetry();

    const float acceleration =
        config.attack_speed * config.attack_speed / (2.0f * config.accel_path);
    drone.acceleration = acceleration;

    float switch_penalty = 0.0f;
    if (drone.current_target >= 0) {
        const PlanResult current_plan = buildTargetPlan(*target_provider,
                                                        drone.current_target,
                                                        drone,
                                                        *state,
                                                        ballistic_solution,
                                                        config);

        DroneContext penalty_context = drone;
        penalty_context.desired_direction = current_plan.desired_direction;
        switch_penalty = state->estimateStopDelay(penalty_context);
    }

    float best_plan_attack_time = 1e30f;
    Coord best_fire_point = drone.position;
    float best_desired_direction = drone.direction;
    int best_target = 0;

    for (int target_id = 0; target_id < target_provider->getTargetCount(); ++target_id) {
        PlanResult plan = buildTargetPlan(*target_provider,
                                          target_id,
                                          drone,
                                          *state,
                                          ballistic_solution,
                                          config);

        if (drone.current_target >= 0 && target_id != drone.current_target) {
            plan.attack_time += switch_penalty;
        }

        if (plan.attack_time < best_plan_attack_time) {
            best_plan_attack_time = plan.attack_time;
            best_fire_point = plan.fire_point;
            best_desired_direction = plan.desired_direction;
            best_target = target_id;
        }
    }

    drone.current_target = best_target;
    drone.desired_direction = best_desired_direction;

    const DroneTelemetry telemetry = physics->getTelemetry();
    drone.position = telemetry.pos;
    drone.direction = telemetry.direction;
    drone.speed = length(telemetry.speed);
    drone.time = telemetry.timeSecSinceStart;

    const Coord aim_point =
        telemetry.pos +
        directionFromAngle(telemetry.direction) * ballistic_solution.horizontal_distance;
    const Coord predicted_target_now =
        predictTargetPosition(*target_provider,
                              drone.current_target,
                              telemetry.timeSecSinceStart,
                              ballistic_solution.flight_time);

    SimStep current_step{};
    current_step.pos = telemetry.pos;
    current_step.direction = telemetry.direction;
    current_step.state = modeName(telemetry.mode);
    current_step.target_idx = drone.current_target;
    current_step.drop_point = best_fire_point;
    current_step.aim_point = aim_point;
    current_step.predicted_target = predicted_target_now;
    current_step.time_sec_since_start = telemetry.timeSecSinceStart;
    steps.push_back(current_step);

    const float aim_error = length(aim_point - predicted_target_now);
    const bool ready_to_drop = telemetry.mode == DroneMode::Moving ||
                               drone.speed >= config.attack_speed * 0.98f;
    if (ready_to_drop && aim_error <= config.hit_radius) {
        target_hit = true;
        return;
    }

    DroneCommand command{};
    std::unique_ptr<IDroneState> next_state = state->execute(drone, command);
    if (next_state) {
        state = std::move(next_state);
    }
    physics->addCommand(command);
}

void MissionProcessor::reset()
{
    if (!initialized) {
        return;
    }

    steps.clear();
    steps.reserve(kMaxSteps);
    physics->reset();
    readTelemetry();
    drone.desired_direction = config.initial_dir;
    drone.acceleration = 0.0f;
    drone.current_target = -1;
    state = std::make_unique<StateStopped>();
    target_hit = false;
    physics->addCommand(DroneCommand{DroneMode::Stopped, 0.0f});
}

void MissionProcessor::changeSolver(std::unique_ptr<IBallisticSolver> new_solver)
{
    if (new_solver == nullptr) {
        return;
    }

    solver = std::move(new_solver);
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
    return static_cast<int>(steps.size());
}

const SimStep& MissionProcessor::getStep(int index) const
{
    return steps[index];
}

bool MissionProcessor::writeSimulation(const std::string& output_path) const
{
    nlohmann::json output;
    output["totalSteps"] = static_cast<int>(steps.size());
    output["steps"] = nlohmann::json::array();

    for (const SimStep& step : steps) {
        nlohmann::json item;
        item["position"] = {{"x", step.pos.x}, {"y", step.pos.y}};
        item["direction"] = step.direction;
        item["state"] = step.state;
        item["targetIndex"] = step.target_idx;
        item["dropPoint"] = {{"x", step.drop_point.x}, {"y", step.drop_point.y}};
        item["aimPoint"] = {{"x", step.aim_point.x}, {"y", step.aim_point.y}};
        item["predictedTarget"] = {{"x", step.predicted_target.x}, {"y", step.predicted_target.y}};
        item["timeSecSinceStart"] = step.time_sec_since_start;
        output["steps"].push_back(item);
    }

    std::ofstream destination(output_path);
    if (!destination.is_open()) {
        return false;
    }

    destination << output.dump(2);
    return true;
}

bool MissionProcessor::isThreadReady() const
{
    return thread_ready.load();
}

void MissionProcessor::start()
{
    started.store(true);
}

void MissionProcessor::stop()
{
    stop_flag.store(true);
}

void MissionProcessor::run()
{
    stop_flag.store(false);
    started.store(false);
    thread_ready.store(true);

    while (!started.load() && !stop_flag.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    while (hasNext()) {
        step();
        const float scale = config.time_scale > 0.0f ? config.time_scale : 1.0f;
        std::this_thread::sleep_for(
            std::chrono::duration<float>(config.sim_time_step / scale));
    }

    thread_ready.store(false);
}

bool MissionProcessor::hasValidComponents() const
{
    return target_provider != nullptr && physics != nullptr && solver != nullptr &&
           config_loader != nullptr;
}
