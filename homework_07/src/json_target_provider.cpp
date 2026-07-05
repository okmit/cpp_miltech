#include "json_target_provider.hpp"

#include <fstream>
#include <iostream>

#include <nlohmann/json.hpp>

JsonTargetProvider::JsonTargetProvider()
{
}

JsonTargetProvider::~JsonTargetProvider()
{
    clear();
}

void JsonTargetProvider::clear()
{
    if (targets == nullptr) {
        target_count = 0;
        time_steps = 0;
        return;
    }

    for (int i = 0; i < target_count; ++i) {
        delete[] targets[i].positions;
        targets[i].positions = nullptr;
        targets[i].position_count = 0;
    }

    delete[] targets;
    targets = nullptr;
    target_count = 0;
    time_steps = 0;
}

bool JsonTargetProvider::load(const char* source)
{
    clear();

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

    TargetTrack* loaded_targets = new TargetTrack[targetCount];

    for (int target_index = 0; target_index < targetCount; ++target_index) {
        const nlohmann::json& target_json = payload["targets"][target_index];
        if (!target_json.is_object() || !target_json.contains("positions") ||
            !target_json["positions"].is_array()) {
            std::cerr << "Invalid target entry in " << source << '\n';
            for (int i = 0; i < targetCount; ++i) {
                delete[] loaded_targets[i].positions;
            }
            delete[] loaded_targets;
            return false;
        }

        const nlohmann::json& positions = target_json["positions"];
        if (static_cast<int>(positions.size()) != timeSteps) {
            std::cerr << "Time steps mismatch for target " << target_index << " in " << source
                      << '\n';
            for (int i = 0; i < targetCount; ++i) {
                delete[] loaded_targets[i].positions;
            }
            delete[] loaded_targets;
            return false;
        }

        loaded_targets[target_index].positions = new Coord[timeSteps];
        loaded_targets[target_index].position_count = timeSteps;

        for (int step_index = 0; step_index < timeSteps; ++step_index) {
            const nlohmann::json& point = positions[step_index];
            if (!point.is_object() || !point.contains("x") || !point.contains("y")) {
                std::cerr << "Invalid position entry in " << source << '\n';
                for (int i = 0; i < targetCount; ++i) {
                    delete[] loaded_targets[i].positions;
                }
                delete[] loaded_targets;
                return false;
            }

            loaded_targets[target_index].positions[step_index].x = point["x"].get<float>();
            loaded_targets[target_index].positions[step_index].y = point["y"].get<float>();
        }
    }

    targets = loaded_targets;
    target_count = targetCount;
    time_steps = timeSteps;
    return true;
}

int JsonTargetProvider::getTargetCount() const
{
    return target_count;
}

int JsonTargetProvider::getTimeSteps() const
{
    return time_steps;
}

const TargetTrack& JsonTargetProvider::getTarget(int index) const
{
    return targets[index];
}
