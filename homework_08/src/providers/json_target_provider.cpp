#include "providers/json_target_provider.h"

#include <fstream>
#include <iostream>
#include <utility>

#include <nlohmann/json.hpp>

bool JsonTargetProvider::load(const std::string& source)
{
    targets.clear();
    time_steps = 0;

    std::ifstream input(source);
    if (!input.is_open()) {
        std::cerr << "Cannot open " << source << '\n';
        return false;
    }

    nlohmann::json payload = nlohmann::json::parse(input, nullptr, false);
    if (payload.is_discarded()) {
        std::cerr << "Invalid JSON in " << source << '\n';
        return false;
    }

    if (!payload.contains("targetCount") || !payload.contains("timeSteps") ||
        !payload.contains("targets") || !payload["targets"].is_array()) {
        std::cerr << "Missing fields in " << source << '\n';
        return false;
    }

    const int targetCount = payload["targetCount"].get<int>();
    const int timeSteps = payload["timeSteps"].get<int>();

    if (targetCount <= 0 || timeSteps <= 0) {
        std::cerr << "Invalid target sizes in " << source << '\n';
        return false;
    }

    if (static_cast<int>(payload["targets"].size()) != targetCount) {
        std::cerr << "Target count mismatch in " << source << '\n';
        return false;
    }

    std::vector<TargetTrack> loaded_targets(targetCount);

    for (int target_index = 0; target_index < targetCount; ++target_index) {
        const nlohmann::json& target_json = payload["targets"][target_index];
        if (!target_json.is_object() || !target_json.contains("positions") ||
            !target_json["positions"].is_array()) {
            std::cerr << "Invalid target entry in " << source << '\n';
            return false;
        }

        const nlohmann::json& positions = target_json["positions"];
        if (static_cast<int>(positions.size()) != timeSteps) {
            std::cerr << "Time steps mismatch for target " << target_index << " in " << source
                      << '\n';
            return false;
        }

        loaded_targets[target_index].positions.resize(timeSteps);

        for (int step_index = 0; step_index < timeSteps; ++step_index) {
            const nlohmann::json& point = positions[step_index];
            if (!point.is_object() || !point.contains("x") || !point.contains("y")) {
                std::cerr << "Invalid position entry in " << source << '\n';
                return false;
            }

            loaded_targets[target_index].positions[step_index].x = point["x"].get<float>();
            loaded_targets[target_index].positions[step_index].y = point["y"].get<float>();
        }
    }

    targets = std::move(loaded_targets);
    time_steps = timeSteps;
    return true;
}

int JsonTargetProvider::getTargetCount() const
{
    return static_cast<int>(targets.size());
}

int JsonTargetProvider::getTimeSteps() const
{
    return time_steps;
}

const TargetTrack& JsonTargetProvider::getTarget(int index) const
{
    return targets[index];
}
