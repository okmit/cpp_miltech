#pragma once

#include <string>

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

enum class DroneState {
    STOPPED = 0,
    ACCELERATING = 1,
    DECELERATING = 2,
    TURNING = 3,
    MOVING = 4,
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
    Coord* positions = nullptr;
    int position_count = 0;
};

struct BallisticSolution {
    float flight_time = 0.0f;
    float horizontal_distance = 0.0f;
};

struct SimStep {
    Coord pos{};
    float direction = 0.0f;
    DroneState state = DroneState::STOPPED;
    int target_idx = -1;
    Coord drop_point{};
    Coord aim_point{};
    Coord predicted_target{};
};

