#pragma once

#include "interfaces/mission_interfaces.h"
#include <string>
#include <vector>

class MissionProcessor {
public:
    MissionProcessor(ITargetProvider* target_provider,
                     IBallisticSolver* solver,
                     IConfigLoader* config_loader);

    bool init(const std::string& config_source);
    bool hasNext() const;
    void step();
    void reset();
    void changeSolver(IBallisticSolver* solver);

    bool isInitialized() const;
    bool targetHit() const;
    int getStepCount() const;
    const SimStep& getStep(int index) const;
    bool writeSimulation(const std::string& output_path) const;

private:
    struct RuntimeState {
        Coord position{};
        float direction = 0.0f;
        float speed = 0.0f;
        DroneState state = DroneState::STOPPED;
        float time = 0.0f;
        int current_target = -1;
    };

    bool hasValidComponents() const;

    ITargetProvider* target_provider = nullptr;
    IBallisticSolver* solver = nullptr;
    IConfigLoader* config_loader = nullptr;

    DroneConfig config{};
    AmmoParams ammo{};
    BallisticSolution ballistic_solution{};
    RuntimeState runtime{};
    std::vector<SimStep> steps;

    bool initialized = false;
    bool target_hit = false;
};
