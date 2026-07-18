#include "drone_physics.h"

#include <cmath>
#include <chrono>
#include <thread>

constexpr float kPi = 3.14159265358979323846f;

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

static Coord directionFromAngle(float angle)
{
    return {std::cos(angle), std::sin(angle)};
}

void DronePhysics::setConfig(const DroneConfig& new_config)
{
    std::lock_guard<std::mutex> lock(mutex);
    config = new_config;
    if (config.accel_path > 0.0f) {
        acceleration =
            (config.attack_speed * config.attack_speed) / (2.0f * config.accel_path);
    } else {
        acceleration = 0.0f;
    }
}

void DronePhysics::reset()
{
    commands.clear();
    std::lock_guard<std::mutex> lock(mutex);
    pos = config.start_pos;
    speed = 0.0f;
    direction = config.initial_dir;
    mode = DroneMode::Stopped;
    angle_speed = 0.0f;
    time_sec_since_start = 0.0f;
    published_sim_time.store(0.0f);
}

std::atomic<float>* DronePhysics::simTimeClock()
{
    return &published_sim_time;
}

void DronePhysics::addCommand(const DroneCommand& command)
{
    commands.push(command);
}

DroneTelemetry DronePhysics::getTelemetry() const
{
    std::lock_guard<std::mutex> lock(mutex);
    DroneTelemetry telemetry{};
    telemetry.pos = pos;
    telemetry.speed = directionFromAngle(direction) * speed;
    telemetry.direction = direction;
    telemetry.mode = mode;
    telemetry.timeSecSinceStart = time_sec_since_start;
    return telemetry;
}

bool DronePhysics::isThreadReady() const
{
    return thread_ready.load();
}

void DronePhysics::start()
{
    started.store(true);
}

void DronePhysics::stop()
{
    stop_flag.store(true);
}

void DronePhysics::update(float dt)
{
    DroneCommand command;
    while (commands.try_pop(command)) {
        mode = command.state;
        angle_speed = command.angleSpeed;
    }

    const float previous_speed = speed;

    switch (mode) {
        case DroneMode::Stopped:
            speed = 0.0f;
            break;
        case DroneMode::Turning:
            speed = 0.0f;
            direction = normalizeAngle(direction + angle_speed * dt);
            break;
        case DroneMode::Accelerating:
            speed += acceleration * dt;
            if (speed >= config.attack_speed) {
                speed = config.attack_speed;
            }
            break;
        case DroneMode::Decelerating:
            speed -= acceleration * dt;
            if (speed <= 0.0f) {
                speed = 0.0f;
            }
            break;
        case DroneMode::Moving:
            speed = config.attack_speed;
            break;
    }

    const float path = (previous_speed + speed) * 0.5f * dt;
    if (path > 0.0f && mode != DroneMode::Turning && mode != DroneMode::Stopped) {
        pos = pos + directionFromAngle(direction) * path;
    }

    time_sec_since_start += dt;
    published_sim_time.store(time_sec_since_start);
}

void DronePhysics::run()
{
    stop_flag.store(false);
    started.store(false);
    thread_ready.store(true);

    while (!started.load() && !stop_flag.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    while (!stop_flag.load()) {
        float dt = 0.01f;
        float scale = 10.0f;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (config.physics_time_step > 0.0f) {
                dt = config.physics_time_step;
            }
            if (config.time_scale > 0.0f) {
                scale = config.time_scale;
            }
            update(dt);
        }

        std::this_thread::sleep_for(std::chrono::duration<float>(dt / scale));
    }

    thread_ready.store(false);
}
