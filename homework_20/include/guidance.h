#pragma once

#include "mission_types.h"

constexpr float kKillHealthRatio = 0.30f;
constexpr int kMaxDrops = 8;
constexpr int kMaxDropsPerTarget = 8;
constexpr float kReloadSec = 1.5f;
constexpr int kTrackHistory = 8;

struct TrackSample {
    float t = 0.0f;
    float x = 0.0f;
    float y = 0.0f;
};

float dropDamage(float miss_m, float hit_radius);
bool targetDown(float health, float health_max);
float targetScore(float health, float attack_time);

// Прогноз з історії UART: пряма, якщо розворот малий, інакше дуга.
Coord predictFromTrack(const TrackSample* samples, int count, float time);

// На точці скиду курс на ціль, інакше на fire point (atan2(0,0) інакше стрибає).
float fireHeading(Coord pos, Coord fire_point, Coord predicted_target, float on_station_m,
                 float aim_range = 0.0f);

// На дальньому кидку turnThreshold завеликий: 0.1 рад * 120 м ≈ 12 м промах.
float headingAlignLimit(float turn_threshold, float hit_radius, float aim_range);

int dropsOnTarget(const std::vector<DropRecord>& drops, int target_id);

// Не брати ціль, якщо по ній уже kMaxDropsPerTarget порожніх скидів.
bool wastedLastDrops(const std::vector<DropRecord>& drops, int target_id, int need = kMaxDropsPerTarget);
