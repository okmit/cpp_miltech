#pragma once

const int MAX_AMMO_NAME = 32;

struct BallisticsInput {
  float drone_x;
  float drone_y;
  float drone_z;
  float target_x;
  float target_y;
  float attack_speed;
  float acceleration_path;
  char ammo_name[MAX_AMMO_NAME];
};

struct DropSolution {
  bool has_intermediate_point;
  float intermediate_x;
  float intermediate_y;
  float fire_x;
  float fire_y;
  float flight_time;
  float horizontal_distance;
  float target_distance;
};

int read_input(const char* path, BallisticsInput& input);
int compute_drop_solution(const BallisticsInput& input, DropSolution& solution);
