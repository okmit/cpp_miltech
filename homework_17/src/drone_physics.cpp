#include "drone_physics.h"

#include "drone_link.h"
#include "mavlink_udp.h"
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

void DronePhysics::setMavlink(MavlinkUdp* mavlink)
{
    mavlink_ = mavlink;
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
    last_telem_ = {};
    drop_req_.store(false);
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
    last_telem_.x = x;
    last_telem_.y = y;
    last_telem_.dir = dir;
    last_telem_.speed = speed_value;
    last_telem_.t_ms = (uint32_t)(time_sec * 1000.0f);
    last_telem_.state = state;
}

void DronePhysics::feedTelemetry(const dlink::Telemetry& telem)
{
    feedTelemetry(telem.x, telem.y, telem.dir, telem.speed, telem.t_ms * 1e-3f, telem.state);
    std::lock_guard<std::mutex> lock(mutex);
    last_telem_ = telem;
}

void DronePhysics::requestDrop(float x, float y, float alt)
{
    std::lock_guard<std::mutex> lock(mutex);
    drop_x_ = x;
    drop_y_ = y;
    drop_alt_ = alt;
    drop_req_.store(true);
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

void DronePhysics::sendMavlink()
{
    if (mavlink_ == nullptr) {
        return;
    }

    using clock = std::chrono::steady_clock;
    const auto now = clock::now();

    if (mav_hb_.time_since_epoch().count() == 0 || now - mav_hb_ >= std::chrono::seconds(1)) {
        mavlink_->sendHeartbeat();
        mav_hb_ = now;
    }

    dlink::Telemetry telem;
    {
        std::lock_guard<std::mutex> lock(mutex);
        telem = last_telem_;
    }
    if (mav_pos_.time_since_epoch().count() == 0 || now - mav_pos_ >= std::chrono::milliseconds(50)) {
        mavlink_->sendTelemetry(telem);
        mav_pos_ = now;
    }

    if (drop_req_.exchange(false)) {
        float x = 0;
        float y = 0;
        float alt = 0;
        {
            std::lock_guard<std::mutex> lock(mutex);
            x = drop_x_;
            y = drop_y_;
            alt = drop_alt_;
        }
        mavlink_->sendDrop(x, y, alt);
    }

    mavlink_->poll();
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
        sendMavlink();
        std::this_thread::sleep_for(std::chrono::duration<float>(dt / scale));
    }

    thread_ready.store(false);
}
