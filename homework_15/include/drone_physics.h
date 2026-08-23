#pragma once

#include "mission_types.h"
#include "thread_safe_queue.h"
#include <atomic>
#include <mutex>

class DronePhysics {
public:
    void setConfig(const DroneConfig& config);
    void reset();

    void addCommand(const DroneCommand& command);
    DroneTelemetry getTelemetry() const;
    std::atomic<float>* simTimeClock();

    bool isThreadReady() const;
    void start();
    void stop();
    void run();

private:
    void update(float dt);

    DroneConfig config{};
    float acceleration = 0.0f;

    Coord pos{};
    float speed = 0.0f;
    float direction = 0.0f;
    DroneMode mode = DroneMode::Stopped;
    float angle_speed = 0.0f;
    float time_sec_since_start = 0.0f;
    std::atomic<float> published_sim_time{0.0f};

    ThreadSafeQueue<DroneCommand> commands;
    mutable std::mutex mutex;

    std::atomic<bool> thread_ready{false};
    std::atomic<bool> started{false};
    std::atomic<bool> stop_flag{false};
};
