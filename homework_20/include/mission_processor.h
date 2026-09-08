#pragma once

#include "drone_link.h"
#include "drone_physics.h"
#include "guidance.h"
#include "interfaces/mission_interfaces.h"
#include "providers/thread_safe_target_provider.h"
#include <atomic>
#include <memory>
#include <string>
#include <vector>

class IDroneState;

class MissionProcessor {
public:
    MissionProcessor(ThreadSafeTargetProvider* target_provider,
                     DronePhysics* physics,
                     std::unique_ptr<IBallisticSolver> solver,
                     std::unique_ptr<IConfigLoader> config_loader);
    ~MissionProcessor();

    bool init(const std::string& config_source);
    bool hasNext() const;
    void step();
    void reset();
    void changeSolver(std::unique_ptr<IBallisticSolver> solver);

    bool isInitialized() const;
    bool targetHit() const;
    bool consumeDropRequest(dlink::DropEvent& out);
    void feedResult(const dlink::Result& result);
    int getStepCount() const;
    const SimStep& getStep(int index) const;
    const std::vector<DropRecord>& drops() const;
    bool writeSimulation(const std::string& output_path) const;

    bool isThreadReady() const;
    void start();
    void stop();
    void run();

private:
    void readTelemetry();
    bool hasValidComponents() const;

    ThreadSafeTargetProvider* target_provider = nullptr;
    DronePhysics* physics = nullptr;
    std::unique_ptr<IBallisticSolver> solver;
    std::unique_ptr<IConfigLoader> config_loader;

    DroneConfig config{};
    AmmoParams ammo{};
    BallisticSolution ballistic_solution{};
    DroneContext drone{};
    std::unique_ptr<IDroneState> state;
    std::vector<SimStep> steps;

    std::vector<DropRecord> drop_log;
    bool initialized = false;
    bool target_hit = false;
    bool drop_pending = false;
    bool waiting_result = false;
    dlink::DropEvent pending_drop{};
    float last_drop_time = -100.0f;
    bool breakaway_ = false;
    bool reacquire_ = false;

    std::atomic<bool> thread_ready{false};
    std::atomic<bool> started{false};
    std::atomic<bool> stop_flag{false};
};
