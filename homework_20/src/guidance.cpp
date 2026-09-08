#include "guidance.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kStraightOmega = 0.12f;

float wrapAngle(float angle)
{
    while (angle > kPi) {
        angle -= 2.0f * kPi;
    }
    while (angle < -kPi) {
        angle += 2.0f * kPi;
    }
    return angle;
}

}  // namespace

float dropDamage(float miss_m, float hit_radius)
{
    if (hit_radius <= 1e-6f) {
        return miss_m <= 1e-6f ? 100.0f : 0.0f;
    }
    return 100.0f * std::max(0.0f, 1.0f - miss_m / hit_radius);
}

bool targetDown(float health, float health_max)
{
    const float max_hp = health_max > 1e-6f ? health_max : 100.0f;
    return (health / max_hp) + 1e-6f < kKillHealthRatio;
}

float targetScore(float health, float attack_time)
{
    const float time = std::max(attack_time, 0.0f);
    return health / (time + 1.0f);
}

Coord predictFromTrack(const TrackSample* samples, int count, float time)
{
    if (samples == nullptr || count <= 0) {
        return {};
    }

    const TrackSample& last = samples[count - 1];
    if (count == 1) {
        return {last.x, last.y};
    }

    const TrackSample& prev = samples[count - 2];
    const float dt_last = last.t - prev.t;
    float vx = 0.0f;
    float vy = 0.0f;
    if (dt_last > 1e-4f) {
        vx = (last.x - prev.x) / dt_last;
        vy = (last.y - prev.y) / dt_last;
    }
    const float lead = time - last.t;

    float omega = 0.0f;
    int omega_n = 0;
    for (int i = 2; i < count; ++i) {
        const TrackSample& a = samples[i - 2];
        const TrackSample& b = samples[i - 1];
        const TrackSample& c = samples[i];
        const float dt0 = b.t - a.t;
        const float dt1 = c.t - b.t;
        if (dt0 <= 1e-4f || dt1 <= 1e-4f) {
            continue;
        }
        const float h0 = std::atan2(b.y - a.y, b.x - a.x);
        const float h1 = std::atan2(c.y - b.y, c.x - b.x);
        omega += wrapAngle(h1 - h0) / dt1;
        ++omega_n;
    }
    if (omega_n > 0) {
        omega /= static_cast<float>(omega_n);
    }

    if (std::fabs(omega) < kStraightOmega) {
        return {last.x + vx * lead, last.y + vy * lead};
    }

    const float heading = std::atan2(vy, vx);
    const float speed = std::hypot(vx, vy);
    return {last.x + (speed / omega) * (std::sin(heading + omega * lead) - std::sin(heading)),
            last.y + (speed / omega) * (-std::cos(heading + omega * lead) + std::cos(heading))};
}

float fireHeading(Coord pos, Coord fire_point, Coord predicted_target, float on_station_m,
                 float aim_range)
{
    const float to_fire = std::hypot(fire_point.x - pos.x, fire_point.y - pos.y);
    const float to_target =
        std::hypot(predicted_target.x - pos.x, predicted_target.y - pos.y);
    if (aim_range > 1.0f && to_target < 0.9f * aim_range) {
        if (to_fire < on_station_m) {
            return std::atan2(pos.y - predicted_target.y, pos.x - predicted_target.x);
        }
        return std::atan2(fire_point.y - pos.y, fire_point.x - pos.x);
    }
    const Coord aim = to_fire < on_station_m ? predicted_target : fire_point;
    return std::atan2(aim.y - pos.y, aim.x - pos.x);
}

float headingAlignLimit(float turn_threshold, float hit_radius, float aim_range)
{
    const float range = std::max(aim_range, 1.0f);
    const float from_range = hit_radius / range;
    return std::min(turn_threshold, from_range);
}

int dropsOnTarget(const std::vector<DropRecord>& drops, int target_id)
{
    int n = 0;
    for (const auto& d : drops) {
        if (d.target_idx == target_id) {
            ++n;
        }
    }
    return n;
}

bool wastedLastDrops(const std::vector<DropRecord>& drops, int target_id, int need)
{
    int seen = 0;
    for (int i = static_cast<int>(drops.size()) - 1; i >= 0; --i) {
        if (drops[i].target_idx != target_id) {
            continue;
        }
        if (drops[i].damage > 1e-3f) {
            return false;
        }
        ++seen;
        if (seen >= need) {
            return true;
        }
    }
    return false;
}
