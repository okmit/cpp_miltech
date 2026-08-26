#pragma once

#include "drone_link.h"
#include "mission_types.h"
#include "thread_safe_queue.h"
#include <atomic>
#include <chrono>
#include <mutex>

class UartLink;
class MavlinkUdp;

class DronePhysics {
public:
    void setUart(UartLink* uart);
    void setMavlink(MavlinkUdp* mavlink);
    void setConfig(const DroneConfig& config);
    void reset();

    void feedTelemetry(float x, float y, float dir, float speed, float time_sec, uint8_t state);
    void feedTelemetry(const dlink::Telemetry& telem);
    void requestDrop(float x, float y, float alt);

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
    void sendMavlink();

    UartLink* uart_ = nullptr;
    MavlinkUdp* mavlink_ = nullptr;
    DroneConfig config{};

    dlink::Telemetry last_telem_{};
    Coord pos{};
    float speed = 0.0f;
    float direction = 0.0f;
    DroneMode mode = DroneMode::Stopped;
    float time_sec_since_start = 0.0f;
    std::atomic<float> published_sim_time{0.0f};

    ThreadSafeQueue<DroneCommand> commands;
    DroneCommand last_command{};
    mutable std::mutex mutex;

    std::atomic<bool> drop_req_{false};
    float drop_x_ = 0;
    float drop_y_ = 0;
    float drop_alt_ = 0;
    std::chrono::steady_clock::time_point mav_hb_{};
    std::chrono::steady_clock::time_point mav_pos_{};

    std::atomic<bool> thread_ready{false};
    std::atomic<bool> started{false};
    std::atomic<bool> stop_flag{false};
};
