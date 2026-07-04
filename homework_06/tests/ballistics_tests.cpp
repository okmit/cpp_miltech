#include "ballistics.hpp"

#include <gtest/gtest.h>

TEST(Ballistics, ComputesKnownDropPoint)
{
  BallisticsInput input{};
  DropSolution solution{};

  ASSERT_EQ(read_input(BALLISTICS_TEST_DATA_DIR "/sample_vog17.txt", input), 0);
  ASSERT_EQ(compute_drop_solution(input, solution), 0);

  EXPECT_NEAR(solution.fire_x, 173.759, 0.01);
  EXPECT_NEAR(solution.fire_y, 173.759, 0.01);
  EXPECT_FALSE(solution.has_intermediate_point);
}

TEST(Ballistics, RejectsUnknownAmmoType)
{
  BallisticsInput input{};
  DropSolution solution{};

  ASSERT_EQ(read_input(BALLISTICS_TEST_DATA_DIR "/unknown_ammo.txt", input), 0);
  EXPECT_NE(compute_drop_solution(input, solution), 0);
}
