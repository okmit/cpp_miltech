#include "ballistics.hpp"

#include <fstream>
#include <iostream>

int main(int argc, char** argv)
{
  if (argc < 2 || argc > 3) {
    std::cerr << "usage: " << argv[0] << " <input_path> [output_path]\n";
    return 1;
  }

  BallisticsInput input{};
  if (read_input(argv[1], input) != 0) {
    return 1;
  }

  DropSolution solution{};
  if (compute_drop_solution(input, solution) != 0) {
    return 1;
  }

  if (argc == 3) {
    std::ofstream output(argv[2]);
    if (!output.is_open()) {
      std::cerr << "Error: failed to open output file\n";
      return 1;
    }

    output.precision(6);
    output << std::fixed;

    if (solution.has_intermediate_point) {
      output << solution.intermediate_x << ' ' << solution.intermediate_y << ' ';
    }

    output << solution.fire_x << ' ' << solution.fire_y << '\n';
    return 0;
  }

  std::cout.precision(6);
  std::cout << std::fixed;

  if (solution.has_intermediate_point) {
    std::cout << solution.intermediate_x << ' ' << solution.intermediate_y << ' ';
  }

  std::cout << solution.fire_x << ' ' << solution.fire_y << '\n';
  return 0;
}
