#pragma once

#include "interfaces/mission_interfaces.h"
#include <memory>
#include <string>
#include <vector>

class IDroneState;

class MissionProcessor {
public:
    MissionProcessor(std::unique_ptr<ITargetProvider> target_provider,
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
    int getStepCount() const;
    const SimStep& getStep(int index) const;
    bool writeSimulation(const std::string& output_path) const;

private:
    struct RuntimeState {
        DroneContext drone{};
        std::unique_ptr<IDroneState> state;
    };

    bool hasValidComponents() const;

    std::unique_ptr<ITargetProvider> target_provider;
    std::unique_ptr<IBallisticSolver> solver;
    std::unique_ptr<IConfigLoader> config_loader;

    DroneConfig config{};
    AmmoParams ammo{};
    BallisticSolution ballistic_solution{};
    RuntimeState runtime{};
    std::vector<SimStep> steps;

    bool initialized = false;
    bool target_hit = false;
};
