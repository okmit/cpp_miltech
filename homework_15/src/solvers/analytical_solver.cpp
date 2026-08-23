#include "solvers/analytical_solver.h"

#include <cmath>

constexpr float kGravity = 9.81f;
constexpr float kPi = 3.14159265358979323846f;

static float calcTimeOfFall(float z0, float v0, float mass, float drag, float lift)
{
    const float a = drag * kGravity * mass - 2.0f * drag * drag * lift * v0;
    const float b = -3.0f * kGravity * mass * mass + 3.0f * drag * lift * mass * v0;
    const float c = 6.0f * mass * mass * z0;

    if (std::fabs(a) < 1e-12f) {
        return std::sqrt(2.0f * z0 / kGravity);
    }

    const float p = -b * b / (3.0f * a * a);
    const float q = (2.0f * b * b * b) / (27.0f * a * a * a) + c / a;

    if (p >= 0.0f) {
        return std::sqrt(2.0f * z0 / kGravity);
    }

    const float arg = 3.0f * q / (2.0f * p) * std::sqrt(-3.0f / p);
    if (std::fabs(arg) > 1.0f) {
        return std::sqrt(2.0f * z0 / kGravity);
    }

    const float phi = std::acos(arg);
    const float t = 2.0f * std::sqrt(-p / 3.0f) *
                        std::cos((phi + 4.0f * kPi) / 3.0f) -
                    b / (3.0f * a);

    return t > 0.0f ? t : std::sqrt(2.0f * z0 / kGravity);
}

static float calcHorizontalDistance(float time, float v0, float mass, float drag, float lift)
{
    const float lift2 = lift * lift;
    const float lift4 = lift2 * lift2;

    const float term1 = time * v0;
    const float term2 = (std::pow(time, 2.0f) * drag * v0) / (2.0f * mass);

    const float term3_part1 = 6.0f * drag * kGravity * lift * mass;
    const float term3_part2 = 6.0f * std::pow(drag, 2.0f) * (-1.0f + lift2) * v0;
    const float term3 = std::pow(time, 3.0f) * (term3_part1 - term3_part2) /
                        (36.0f * std::pow(mass, 2.0f));

    const float term4_part1 =
        -6.0f * std::pow(drag, 2.0f) * kGravity * lift * (1.0f + lift2 + lift4) * mass;
    const float term4_part2 = 3.0f * std::pow(drag, 3.0f) * lift2 * (1.0f + lift2) * v0;
    const float term4_part3 = 6.0f * std::pow(drag, 3.0f) * lift4 * (1.0f + lift2) * v0;
    const float term4 =
        std::pow(time, 4.0f) * (term4_part1 + term4_part2 + term4_part3) /
        (36.0f * std::pow(1.0f + lift2, 2.0f) * std::pow(mass, 3.0f));

    const float term5_part1 = 3.0f * std::pow(drag, 3.0f) * kGravity * std::pow(lift, 3.0f) * mass;
    const float term5_part2 = 3.0f * std::pow(drag, 4.0f) * lift2 * (1.0f + lift2) * v0;
    const float term5 =
        std::pow(time, 5.0f) * (term5_part1 - term5_part2) /
        (36.0f * (1.0f + lift2) * std::pow(mass, 4.0f));

    return term1 - term2 + term3 + term4 + term5;
}

BallisticSolution AnalyticalSolver::solve(const DroneConfig& config, const AmmoParams& ammo) const
{
    const float flight_time =
        calcTimeOfFall(config.altitude, config.attack_speed, ammo.mass, ammo.drag, ammo.lift);
    const float horizontal_distance =
        calcHorizontalDistance(flight_time, config.attack_speed, ammo.mass, ammo.drag, ammo.lift);

    return {flight_time, horizontal_distance};
}
