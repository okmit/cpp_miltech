#include "ballistics.hpp"

#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>

const float g_gravity = 9.81F;
const int BOMB_COUNT = 5;

char bombNames[][15] = {
  "VOG-17",
  "M67",
  "RKG-3",
  "GLIDING-VOG",
  "GLIDING-RKG",
};

float bombM[] = {0.35F, 0.6F, 1.2F, 0.45F, 1.4F};
float bombD[] = {0.07F, 0.10F, 0.10F, 0.10F, 0.10F};
float bombL[] = {0.0F, 0.0F, 0.0F, 1.0F, 1.0F};

float calcTimeOfFall(float Z0, float V0, float m, float d, float l)
{
  float a = d * g_gravity * m - 2 * d * d * l * V0;
  float b = -3 * g_gravity * m * m + 3 * d * l * m * V0;
  float c = 6 * m * m * Z0;

  if (std::fabs(a) < 1e-12F) {
    return std::sqrt(2.0F * Z0 / g_gravity);
  }

  float p = -b * b / (3 * a * a);
  float q = (2 * b * b * b) / (27 * a * a * a) + c / a;

  if (p >= 0) {
    return std::sqrt(2.0F * Z0 / g_gravity);
  }

  float arg = 3 * q / (2 * p) * std::sqrt(-3 / p);
  if (std::fabs(arg) > 1) {
    return std::sqrt(2.0F * Z0 / g_gravity);
  }

  float phi = std::acos(arg);
  float t = 2 * std::sqrt(-p / 3) * std::cos((phi + 4 * static_cast<float>(std::acos(-1.0F))) / 3) - b / (3 * a);

  return t > 0 ? t : std::sqrt(2.0F * Z0 / g_gravity);
}

float calcHDistance(float t, float V0, float m, float d, float l)
{
  float l2 = l * l;
  float l4 = l2 * l2;

  float term1 = t * V0;
  float term2 = static_cast<float>((std::pow(t, 2) * d * V0) / (2 * m));

  float term3Part1 = 6 * d * g_gravity * l * m;
  float term3Part2 = static_cast<float>(6 * std::pow(d, 2) * (-1 + l2) * V0);
  float term3Numerator = static_cast<float>(std::pow(t, 3) * (term3Part1 - term3Part2));
  float term3Denominator = static_cast<float>(36 * std::pow(m, 2));
  float term3 = term3Numerator / term3Denominator;

  float term4Part1 = static_cast<float>(-6 * std::pow(d, 2) * g_gravity * l * (1 + l2 + l4) * m);
  float term4Part2 = static_cast<float>(3 * std::pow(d, 3) * l2 * (1 + l2) * V0);
  float term4Part3 = static_cast<float>(6 * std::pow(d, 3) * l4 * (1 + l2) * V0);
  float term4Numerator = static_cast<float>(std::pow(t, 4) * (term4Part1 + term4Part2 + term4Part3));
  float term4Denominator = static_cast<float>(36 * std::pow(1 + l2, 2) * std::pow(m, 3));
  float term4 = term4Numerator / term4Denominator;

  float term5Part1 = static_cast<float>(3 * std::pow(d, 3) * g_gravity * std::pow(l, 3) * m);
  float term5Part2 = static_cast<float>(3 * std::pow(d, 4) * l2 * (1 + l2) * V0);
  float term5Numerator = static_cast<float>(std::pow(t, 5) * (term5Part1 - term5Part2));
  float term5Denominator = static_cast<float>(36 * (1 + l2) * std::pow(m, 4));
  float term5 = term5Numerator / term5Denominator;

  return term1 - term2 + term3 + term4 + term5;
}

int find_bomb_index(const char* ammo_name)
{
  for (int i = 0; i < BOMB_COUNT; ++i) {
    if (std::strcmp(ammo_name, bombNames[i]) == 0) {
      return i;
    }
  }

  return -1;
}

int read_input(const char* path, BallisticsInput& input_data)
{
  std::ifstream input(path);
  if (!input.is_open()) {
    std::cerr << "Error: failed to open input file\n";
    return -1;
  }

  input >> input_data.drone_x >> input_data.drone_y >> input_data.drone_z;
  input >> input_data.target_x >> input_data.target_y;
  input >> input_data.attack_speed;
  input >> input_data.acceleration_path;
  input >> input_data.ammo_name;

  if (!input) {
    std::cerr << "Error: invalid input file format\n";
    return -1;
  }

  return 0;
}

int compute_drop_solution(const BallisticsInput& input, DropSolution& solution)
{
  int bomb_index = find_bomb_index(input.ammo_name);
  if (bomb_index < 0) {
    std::cerr << "Error: unknown ammo type '" << input.ammo_name << "'\n";
    return -1;
  }

  float bombMass = bombM[bomb_index];
  float bombDragCoefficient = bombD[bomb_index];
  float bombLiftCoefficient = bombL[bomb_index];

  solution.flight_time = calcTimeOfFall(input.drone_z, input.attack_speed, bombMass, bombDragCoefficient, bombLiftCoefficient);
  solution.horizontal_distance =
    calcHDistance(solution.flight_time, input.attack_speed, bombMass, bombDragCoefficient, bombLiftCoefficient);
  solution.target_distance = static_cast<float>(
    std::sqrt(std::pow(input.target_x - input.drone_x, 2) + std::pow(input.target_y - input.drone_y, 2)));

  float startX = input.drone_x;
  float startY = input.drone_y;
  float distForRatio = solution.target_distance;

  solution.has_intermediate_point = (solution.horizontal_distance + input.acceleration_path) > solution.target_distance;
  solution.intermediate_x = 0.0F;
  solution.intermediate_y = 0.0F;

  if (solution.has_intermediate_point) {
    if (std::fabs(solution.target_distance) < 1e-6) {
      solution.intermediate_x = input.target_x - (solution.horizontal_distance + input.acceleration_path);
      solution.intermediate_y = input.target_y;
      distForRatio = solution.horizontal_distance + input.acceleration_path;
    }
    else {
      solution.intermediate_x = input.target_x - (input.target_x - input.drone_x) *
                                                   (solution.horizontal_distance + input.acceleration_path) / solution.target_distance;
      solution.intermediate_y = input.target_y - (input.target_y - input.drone_y) *
                                                   (solution.horizontal_distance + input.acceleration_path) / solution.target_distance;
      distForRatio = static_cast<float>(
        std::sqrt(std::pow(input.target_x - solution.intermediate_x, 2) + std::pow(input.target_y - solution.intermediate_y, 2)));
    }

    startX = solution.intermediate_x;
    startY = solution.intermediate_y;
  }

  if (std::fabs(distForRatio) < 1e-6F) {
    solution.fire_x = input.target_x;
    solution.fire_y = input.target_y;
    return 0;
  }

  float ratio = (distForRatio - solution.horizontal_distance) / distForRatio;
  solution.fire_x = startX + (input.target_x - startX) * ratio;
  solution.fire_y = startY + (input.target_y - startY) * ratio;

  return 0;
}
