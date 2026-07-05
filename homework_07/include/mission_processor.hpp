#pragma once

#include "mission_interfaces.hpp"

class MissionProcessor {
public:
    MissionProcessor(ITargetProvider* target_provider,
                     IBallisticSolver* solver,
                     IConfigLoader* config_loader);

    bool init(const char* config_source);
    bool hasNext() const;
    void step();
    void reset();
    void changeSolver(IBallisticSolver* solver);
    ~MissionProcessor();

    bool isInitialized() const;
    bool targetHit() const;
    int getStepCount() const;
    const SimStep& getStep(int index) const;
    bool writeSimulation(const char* output_path) const;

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
    void clearSteps();

    ITargetProvider* target_provider = nullptr;
    IBallisticSolver* solver = nullptr;
    IConfigLoader* config_loader = nullptr;

    DroneConfig config{};
    AmmoParams ammo{};
    BallisticSolution ballistic_solution{};
    RuntimeState runtime{};
    SimStep* steps = nullptr;
    int step_count = 0;

    bool initialized = false;
    bool target_hit = false;
};
