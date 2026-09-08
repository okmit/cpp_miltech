#pragma once

#include <string>
#include <vector>

constexpr int kMaxSteps = 10000;

struct Coord {
    float x = 0.0f;
    float y = 0.0f;

    Coord operator+(const Coord& other) const
    {
        return {x + other.x, y + other.y};
    }

    Coord operator-(const Coord& other) const
    {
        return {x - other.x, y - other.y};
    }

    Coord operator*(float scalar) const
    {
        return {x * scalar, y * scalar};
    }

    Coord operator/(float scalar) const
    {
        return {x / scalar, y / scalar};
    }
};

struct AmmoParams {
    std::string name;
    float mass = 0.0f;
    float drag = 0.0f;
    float lift = 0.0f;
};

struct DroneConfig {
    Coord start_pos{};
    float altitude = 0.0f;
    float initial_dir = 0.0f;
    float attack_speed = 0.0f;
    float accel_path = 0.0f;
    std::string ammo_name;
    float array_time_step = 0.0f;
    float sim_time_step = 0.0f;
    float physics_time_step = 0.01f;
    float target_time_step = 0.05f;
    float time_scale = 10.0f;
    float hit_radius = 0.0f;
    float angular_speed = 0.0f;
    float turn_threshold = 0.0f;
};

struct Target {
    Coord pos{};
    Coord velocity{};
    float health = 100.0f;
    float health_max = 100.0f;
};

struct DropRecord {
    int target_idx = -1;
    float miss_m = 0.0f;
    float damage = 0.0f;
    float health_left = 0.0f;
    bool hit = false;
    bool down = false;
    float time_sec = 0.0f;
};

struct TargetTrack {
    std::vector<Coord> positions;
    float health = 100.0f;
    float health_max = 100.0f;
};

struct BallisticSolution {
    float flight_time = 0.0f;
    float horizontal_distance = 0.0f;
};

enum class DroneMode {
    Stopped,
    Turning,
    Accelerating,
    Decelerating,
    Moving
};

struct DroneCommand {
    DroneMode state = DroneMode::Stopped;
    float angleSpeed = 0.0f;
};

struct DroneTelemetry {
    Coord pos{};
    Coord speed{};
    float direction = 0.0f;
    DroneMode mode = DroneMode::Stopped;
    float timeSecSinceStart = 0.0f;
};

struct DroneContext {
    Coord position{};
    float direction = 0.0f;
    float speed = 0.0f;
    float time = 0.0f;
    float desired_direction = 0.0f;
    float acceleration = 0.0f;
    float aim_range = 1.0f;
    bool coarse_heading = false;
    int current_target = -1;
    const DroneConfig* config = nullptr;
};

struct SimStep {
    Coord pos{};
    float direction = 0.0f;
    std::string state;
    int target_idx = -1;
    Coord drop_point{};
    Coord aim_point{};
    Coord predicted_target{};
    float time_sec_since_start = 0.0f;
};
