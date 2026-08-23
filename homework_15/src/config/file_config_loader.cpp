#include "config/file_config_loader.h"

#include <fstream>
#include <iostream>
#include <unordered_map>

#include <nlohmann/json.hpp>

static std::string buildAmmoPath(const std::string& config_path)
{
    const std::size_t slash_pos = config_path.find_last_of("/\\");
    if (slash_pos == std::string::npos) {
        return "ammo.json";
    }

    return config_path.substr(0, slash_pos + 1) + "ammo.json";
}

static bool readJsonFile(const std::string& path, nlohmann::json& out_json)
{
    std::ifstream input(path);
    if (!input.is_open()) {
        std::cerr << "Cannot open " << path << '\n';
        return false;
    }

    out_json = nlohmann::json::parse(input, nullptr, false);
    if (out_json.is_discarded()) {
        std::cerr << "Invalid JSON in " << path << '\n';
        return false;
    }

    return true;
}

bool FileConfigLoader::load(const std::string& config_source)
{
    nlohmann::json config_json;
    if (!readJsonFile(config_source, config_json)) {
        return false;
    }

    if (!config_json.contains("drone") || !config_json["drone"].is_object() ||
        !config_json["drone"].contains("position") || !config_json["drone"]["position"].is_object() ||
        !config_json["drone"]["position"].contains("x") || !config_json["drone"]["position"].contains("y") ||
        !config_json["drone"].contains("altitude") || !config_json["drone"].contains("initialDirection") ||
        !config_json["drone"].contains("attackSpeed") || !config_json["drone"].contains("accelerationPath") ||
        !config_json["drone"].contains("angularSpeed") || !config_json["drone"].contains("turnThreshold") ||
        !config_json.contains("targetArrayTimeStep") || !config_json.contains("simulation") ||
        !config_json["simulation"].is_object() || !config_json["simulation"].contains("timeStep") ||
        !config_json["simulation"].contains("hitRadius") || !config_json.contains("ammo") ||
        !config_json["ammo"].is_string()) {
        std::cerr << "Missing fields in " << config_source << '\n';
        return false;
    }

    const nlohmann::json& drone_json = config_json["drone"];
    const nlohmann::json& position_json = drone_json["position"];
    const nlohmann::json& simulation_json = config_json["simulation"];

    DroneConfig loaded_config{};
    loaded_config.start_pos.x = position_json["x"].get<float>();
    loaded_config.start_pos.y = position_json["y"].get<float>();
    loaded_config.altitude = drone_json["altitude"].get<float>();
    loaded_config.initial_dir = drone_json["initialDirection"].get<float>();
    loaded_config.attack_speed = drone_json["attackSpeed"].get<float>();
    loaded_config.accel_path = drone_json["accelerationPath"].get<float>();
    loaded_config.angular_speed = drone_json["angularSpeed"].get<float>();
    loaded_config.turn_threshold = drone_json["turnThreshold"].get<float>();
    loaded_config.array_time_step = config_json["targetArrayTimeStep"].get<float>();
    loaded_config.sim_time_step = simulation_json["timeStep"].get<float>();
    loaded_config.hit_radius = simulation_json["hitRadius"].get<float>();
    loaded_config.ammo_name = config_json["ammo"].get<std::string>();

    loaded_config.physics_time_step = 0.01f;
    if (simulation_json.contains("physicsTimeStep")) {
        loaded_config.physics_time_step = simulation_json["physicsTimeStep"].get<float>();
    }

    loaded_config.target_time_step = 0.05f;
    if (simulation_json.contains("targetTimeStep")) {
        loaded_config.target_time_step = simulation_json["targetTimeStep"].get<float>();
    }

    loaded_config.time_scale = 10.0f;
    if (simulation_json.contains("timeScale")) {
        loaded_config.time_scale = simulation_json["timeScale"].get<float>();
    }

    if (loaded_config.altitude < 0.0f || loaded_config.attack_speed <= 0.0f ||
        loaded_config.accel_path <= 0.0f || loaded_config.array_time_step <= 0.0f ||
        loaded_config.sim_time_step <= 0.0f || loaded_config.hit_radius < 0.0f ||
        loaded_config.angular_speed <= 0.0f || loaded_config.turn_threshold < 0.0f ||
        loaded_config.physics_time_step <= 0.0f || loaded_config.target_time_step <= 0.0f ||
        loaded_config.time_scale <= 0.0f) {
        std::cerr << "Invalid simulation parameters in " << config_source << '\n';
        return false;
    }

    const std::string ammo_source = buildAmmoPath(config_source);
    nlohmann::json ammo_json;
    if (!readJsonFile(ammo_source, ammo_json)) {
        return false;
    }

    if (!ammo_json.is_array() || ammo_json.empty()) {
        std::cerr << "Ammo list is empty in " << ammo_source << '\n';
        return false;
    }

    std::unordered_map<std::string, AmmoParams> ammo_by_name;
    for (const nlohmann::json& item : ammo_json) {
        if (!item.is_object() || !item.contains("name") || !item["name"].is_string() ||
            !item.contains("mass") || !item.contains("drag") || !item.contains("lift")) {
            std::cerr << "Invalid ammo entry in " << ammo_source << '\n';
            return false;
        }

        AmmoParams loaded_item{};
        loaded_item.name = item["name"].get<std::string>();
        loaded_item.mass = item["mass"].get<float>();
        loaded_item.drag = item["drag"].get<float>();
        loaded_item.lift = item["lift"].get<float>();
        ammo_by_name[loaded_item.name] = loaded_item;
    }

    const auto ammo_it = ammo_by_name.find(loaded_config.ammo_name);
    if (ammo_it == ammo_by_name.end()) {
        std::cerr << "Unknown ammo: " << loaded_config.ammo_name << '\n';
        return false;
    }

    config = loaded_config;
    ammo = ammo_it->second;
    return true;
}

const DroneConfig& FileConfigLoader::getConfig() const
{
    return config;
}

const AmmoParams& FileConfigLoader::getAmmoParams() const
{
    return ammo;
}
