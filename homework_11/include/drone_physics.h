#pragma once

#include "mission_types.h"
#include "thread_safe_queue.h"
#include <atomic>
#include <mutex>

class UartLink;

class DronePhysics {
public:
    void setUart(UartLink* uart);
    void setConfig(const DroneConfig& config);
    void reset();

    void feedTelemetry(float x, float y, float dir, float speed, float time_sec, uint8_t state);

    void addCommand(const DroneCommand& command);
    DroneTelemetry getTelemetry() const;
    std::atomic<float>* simTimeClock();

    bool isThreadReady() const;
    void start();
    void stop();
    void run();

private:
    static DroneMode mapMode(uint8_t state);
    void sendPendingCommand();

    UartLink* uart_ = nullptr;
    DroneConfig config{};

    Coord pos{};
    float speed = 0.0f;
    float direction = 0.0f;
    DroneMode mode = DroneMode::Stopped;
    float time_sec_since_start = 0.0f;
    std::atomic<float> published_sim_time{0.0f};

    ThreadSafeQueue<DroneCommand> commands;
    DroneCommand last_command{};
    mutable std::mutex mutex;

    std::atomic<bool> thread_ready{false};
    std::atomic<bool> started{false};
    std::atomic<bool> stop_flag{false};
};
