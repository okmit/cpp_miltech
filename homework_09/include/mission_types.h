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
    float hit_radius = 0.0f;
    float angular_speed = 0.0f;
    float turn_threshold = 0.0f;
};

struct TargetTrack {
    std::vector<Coord> positions;
};

struct BallisticSolution {
    float flight_time = 0.0f;
    float horizontal_distance = 0.0f;
};

struct DroneContext {
    Coord position{};
    float direction = 0.0f;
    float speed = 0.0f;
    float time = 0.0f;
    float desired_direction = 0.0f;
    float delta_path = 0.0f;
    float acceleration = 0.0f;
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
};

