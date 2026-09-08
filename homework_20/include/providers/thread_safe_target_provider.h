#pragma once

#include "guidance.h"
#include "interfaces/mission_interfaces.h"
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

class ThreadSafeTargetProvider : public ITargetProvider {
public:
    bool load(const std::string& source);
    void setTargetCount(int count);
    void feedTarget(uint8_t id, float x, float y, float time_sec, float health, float health_max);
    void applyResult(uint8_t id, float health, float health_max);
    void setTiming(float target_time_step, float array_time_step, float time_scale);
    void setSimClock(std::atomic<float>* clock);

    int getTargetCount() const override;
    Target getTarget(int index) const override;
    Coord getPositionAtTime(int index, float time) const;

    bool isThreadReady() const;
    void start();
    void stop();
    void run();

    std::vector<TargetTrack> trajectories;
    std::vector<Target> current_targets;
    int time_steps = 0;

    float target_time_step = 0.05f;
    float array_time_step = 10.0f;
    float time_scale = 10.0f;

private:
    void updateTargets(float time);

    mutable std::mutex mutex;
    std::vector<float> target_time;
    std::vector<std::vector<TrackSample>> history;
    std::atomic<float>* sim_clock = nullptr;
    std::atomic<bool> thread_ready{false};
    std::atomic<bool> started{false};
    std::atomic<bool> stop_flag{false};
};
