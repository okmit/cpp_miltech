#include "drone_physics.h"

#include "drone_link.h"
#include "uart.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>

static Coord directionFromAngle(float angle)
{
    return {std::cos(angle), std::sin(angle)};
}

void DronePhysics::setUart(UartLink* uart)
{
    uart_ = uart;
}

void DronePhysics::setConfig(const DroneConfig& new_config)
{
    std::lock_guard<std::mutex> lock(mutex);
    config = new_config;
}

void DronePhysics::reset()
{
    commands.clear();
    std::lock_guard<std::mutex> lock(mutex);
    pos = config.start_pos;
    speed = 0.0f;
    direction = config.initial_dir;
    mode = DroneMode::Stopped;
    time_sec_since_start = 0.0f;
    published_sim_time.store(0.0f);
    last_command = {};
}

void DronePhysics::feedTelemetry(float x,
                                 float y,
                                 float dir,
                                 float speed_value,
                                 float time_sec,
                                 uint8_t state)
{
    std::lock_guard<std::mutex> lock(mutex);
    pos = {x, y};
    direction = dir;
    speed = speed_value;
    mode = mapMode(state);
    time_sec_since_start = time_sec;
    published_sim_time.store(time_sec);
}

DroneMode DronePhysics::mapMode(uint8_t state)
{
    switch (state) {
        case 0:
            return DroneMode::Stopped;
        case 1:
            return DroneMode::Turning;
        case 2:
            return DroneMode::Accelerating;
        case 3:
            return DroneMode::Decelerating;
        case 4:
            return DroneMode::Moving;
        default:
            return DroneMode::Stopped;
    }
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

static dlink::Control toControl(const DroneCommand& command, const DroneConfig& cfg)
{
    dlink::Control out{0.0f, 0.0f};
    const float omega = cfg.angular_speed > 1e-6f ? cfg.angular_speed : 1.0f;

    switch (command.state) {
        case DroneMode::Accelerating:
            out.accel = 1.0f;
            break;
        case DroneMode::Decelerating:
            out.accel = -1.0f;
            break;
        case DroneMode::Turning:
            out.turnRate = std::clamp(command.angleSpeed / omega, -1.0f, 1.0f);
            break;
        case DroneMode::Moving:
        case DroneMode::Stopped:
            break;
    }

    return out;
}

void DronePhysics::sendPendingCommand()
{
    if (uart_ == nullptr) {
        return;
    }

    DroneCommand command;
    while (commands.try_pop(command)) {
        last_command = command;
    }

    DroneConfig cfg;
    {
        std::lock_guard<std::mutex> lock(mutex);
        cfg = config;
    }

    const dlink::Control ctrl = toControl(last_command, cfg);
    uart_->sendControl(ctrl.accel, ctrl.turnRate);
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
        }

        sendPendingCommand();
        std::this_thread::sleep_for(std::chrono::duration<float>(dt / scale));
    }

    thread_ready.store(false);
}
