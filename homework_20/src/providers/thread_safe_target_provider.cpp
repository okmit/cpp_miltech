#include "providers/thread_safe_target_provider.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <thread>
#include <utility>

#include <nlohmann/json.hpp>

bool ThreadSafeTargetProvider::load(const std::string& source)
{
    trajectories.clear();
    current_targets.clear();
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

    const int target_count = payload["targetCount"].get<int>();
    const int loaded_time_steps = payload["timeSteps"].get<int>();

    if (target_count <= 0 || loaded_time_steps <= 0) {
        std::cerr << "Invalid target sizes in " << source << '\n';
        return false;
    }

    if (static_cast<int>(payload["targets"].size()) != target_count) {
        std::cerr << "Target count mismatch in " << source << '\n';
        return false;
    }

    std::vector<TargetTrack> loaded_targets(target_count);

    for (int target_index = 0; target_index < target_count; ++target_index) {
        const nlohmann::json& target_json = payload["targets"][target_index];
        if (!target_json.is_object() || !target_json.contains("positions") ||
            !target_json["positions"].is_array()) {
            std::cerr << "Invalid target entry in " << source << '\n';
            return false;
        }

        const nlohmann::json& positions = target_json["positions"];
        if (static_cast<int>(positions.size()) != loaded_time_steps) {
            std::cerr << "Time steps mismatch for target " << target_index << " in " << source
                      << '\n';
            return false;
        }

        loaded_targets[target_index].health = 100.0f;
        if (target_json.contains("health")) {
            loaded_targets[target_index].health = target_json["health"].get<float>();
        }
        loaded_targets[target_index].health_max = loaded_targets[target_index].health;

        loaded_targets[target_index].positions.resize(loaded_time_steps);

        for (int step_index = 0; step_index < loaded_time_steps; ++step_index) {
            const nlohmann::json& point = positions[step_index];
            if (!point.is_object() || !point.contains("x") || !point.contains("y")) {
                std::cerr << "Invalid position entry in " << source << '\n';
                return false;
            }

            loaded_targets[target_index].positions[step_index].x = point["x"].get<float>();
            loaded_targets[target_index].positions[step_index].y = point["y"].get<float>();
        }
    }

    {
        std::lock_guard<std::mutex> lock(mutex);
        trajectories = std::move(loaded_targets);
        time_steps = loaded_time_steps;
        current_targets.assign(trajectories.size(), Target{});
        for (size_t i = 0; i < trajectories.size(); ++i) {
            current_targets[i].health = trajectories[i].health;
            current_targets[i].health_max = trajectories[i].health_max;
        }
        updateTargets(0.0f);
    }

    return true;
}

void ThreadSafeTargetProvider::setTargetCount(int count)
{
    if (count <= 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex);
    current_targets.assign(static_cast<size_t>(count), Target{});
    target_time.assign(static_cast<size_t>(count), 0.0f);
    history.assign(static_cast<size_t>(count), {});
    for (Target& target : current_targets) {
        target.health = 100.0f;
        target.health_max = 100.0f;
    }
}

void ThreadSafeTargetProvider::feedTarget(uint8_t id,
                                          float x,
                                          float y,
                                          float time_sec,
                                          float health,
                                          float health_max)
{
    std::lock_guard<std::mutex> lock(mutex);
    if (id >= current_targets.size()) {
        return;
    }

    Target& target = current_targets[id];
    const float dt = time_sec - target_time[id];
    if (dt > 1e-4f) {
        target.velocity.x = (x - target.pos.x) / dt;
        target.velocity.y = (y - target.pos.y) / dt;
    }

    target.pos.x = x;
    target.pos.y = y;
    if (health_max > 0.0f) {
        target.health_max = health_max;
    }
    if (health >= 0.0f) {
        target.health = health;
    }
    target_time[id] = time_sec;

    if (id >= history.size()) {
        history.resize(current_targets.size());
    }
    std::vector<TrackSample>& track = history[id];
    if (track.empty() || time_sec - track.back().t > 1e-3f) {
        track.push_back({time_sec, x, y});
        if (static_cast<int>(track.size()) > kTrackHistory) {
            track.erase(track.begin());
        }
    }
}

void ThreadSafeTargetProvider::applyResult(uint8_t id, float health, float health_max)
{
    std::lock_guard<std::mutex> lock(mutex);
    if (id >= current_targets.size()) {
        return;
    }
    current_targets[id].health = health;
    if (health_max > 0.0f) {
        current_targets[id].health_max = health_max;
    }
}

void ThreadSafeTargetProvider::setTiming(float new_target_time_step,
                                         float new_array_time_step,
                                         float new_time_scale)
{
    std::lock_guard<std::mutex> lock(mutex);
    if (new_target_time_step > 0.0f) {
        target_time_step = new_target_time_step;
    }
    if (new_array_time_step > 0.0f) {
        array_time_step = new_array_time_step;
    }
    if (new_time_scale > 0.0f) {
        time_scale = new_time_scale;
    }
}

void ThreadSafeTargetProvider::setSimClock(std::atomic<float>* clock)
{
    sim_clock = clock;
}

int ThreadSafeTargetProvider::getTargetCount() const
{
    std::lock_guard<std::mutex> lock(mutex);
    return static_cast<int>(current_targets.size());
}

Target ThreadSafeTargetProvider::getTarget(int index) const
{
    std::lock_guard<std::mutex> lock(mutex);
    if (index < 0 || index >= static_cast<int>(current_targets.size())) {
        return {};
    }
    return current_targets[index];
}

Coord ThreadSafeTargetProvider::getPositionAtTime(int index, float time) const
{
    std::lock_guard<std::mutex> lock(mutex);
    if (index < 0 || index >= static_cast<int>(current_targets.size())) {
        return {};
    }

    if (trajectories.empty()) {
        if (index < static_cast<int>(history.size()) && !history[index].empty()) {
            return predictFromTrack(history[index].data(),
                                    static_cast<int>(history[index].size()),
                                    time);
        }
        const Target& target = current_targets[index];
        const float dt = time - target_time[index];
        return {target.pos.x + target.velocity.x * dt, target.pos.y + target.velocity.y * dt};
    }

    if (time_steps <= 0 || array_time_step <= 0.0f) {
        return {};
    }

    const float scaled_time = time / array_time_step;
    int node = static_cast<int>(std::floor(scaled_time)) % time_steps;
    if (node < 0) {
        node += time_steps;
    }
    const int next_node = (node + 1) % time_steps;
    const float fraction = scaled_time - std::floor(scaled_time);

    const Coord current = trajectories[index].positions[node];
    const Coord next = trajectories[index].positions[next_node];
    return current + (next - current) * fraction;
}

bool ThreadSafeTargetProvider::isThreadReady() const
{
    return thread_ready.load();
}

void ThreadSafeTargetProvider::start()
{
    started.store(true);
}

void ThreadSafeTargetProvider::stop()
{
    stop_flag.store(true);
}

void ThreadSafeTargetProvider::updateTargets(float time)
{
    if (trajectories.empty() || time_steps <= 0 || array_time_step <= 0.0f) {
        return;
    }

    const float scaled_time = time / array_time_step;
    int index = static_cast<int>(std::floor(scaled_time)) % time_steps;
    if (index < 0) {
        index += time_steps;
    }
    const int next_index = (index + 1) % time_steps;
    const float fraction = scaled_time - std::floor(scaled_time);

    for (int i = 0; i < static_cast<int>(trajectories.size()); ++i) {
        const Coord current = trajectories[i].positions[index];
        const Coord next = trajectories[i].positions[next_index];
        current_targets[i].pos = current + (next - current) * fraction;
        current_targets[i].velocity = (next - current) / array_time_step;
    }
}

void ThreadSafeTargetProvider::run()
{
    stop_flag.store(false);
    started.store(false);
    thread_ready.store(true);

    while (!started.load() && !stop_flag.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    float local_elapsed = 0.0f;

    while (!stop_flag.load()) {
        float dt = 0.05f;
        float scale = 10.0f;
        {
            std::lock_guard<std::mutex> lock(mutex);
            dt = target_time_step;
            scale = time_scale;
        }

        std::this_thread::sleep_for(std::chrono::duration<float>(dt / scale));
        if (stop_flag.load()) {
            break;
        }

        float time = local_elapsed + dt;
        if (sim_clock != nullptr) {
            time = sim_clock->load();
        } else {
            local_elapsed = time;
        }

        {
            std::lock_guard<std::mutex> lock(mutex);
            updateTargets(time);
        }
    }

    thread_ready.store(false);
}
