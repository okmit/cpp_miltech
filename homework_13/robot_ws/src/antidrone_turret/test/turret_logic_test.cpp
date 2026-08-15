#include <gtest/gtest.h>

#include "antidrone_turret/turret_logic.hpp"

namespace {

TEST(TurretLogicTest, LowConfidenceKeepsIdleAndSkip)
{
  const auto status = antidrone_turret::make_turret_status(
    antidrone_turret::TargetInput{true, 320.0F, 240.0F, 20.0F, 0.70F},
    0.80F,
    30.0F,
    true);

  EXPECT_EQ(status.target_state, antidrone_turret::TargetState::kLowConfidence);
  EXPECT_EQ(status.action, antidrone_turret::Action::kIdle);
  EXPECT_EQ(status.trigger_state, antidrone_turret::TriggerState::kSkip);
}

TEST(TurretLogicTest, ServoTurnsRightWhenXIsGreaterThanCenter)
{
  const auto command = antidrone_turret::make_servo_command(420.0F);

  EXPECT_EQ(command.direction, antidrone_turret::ServoDirection::kRight);
  EXPECT_FLOAT_EQ(command.target_x, 420.0F);
  EXPECT_GT(command.error_x, 0.0F);
}

TEST(TurretLogicTest, GimbalGoesUpWhenYIsAboveCenter)
{
  const auto command = antidrone_turret::make_gimbal_command(180.0F);

  EXPECT_EQ(command.direction, antidrone_turret::GimbalDirection::kUp);
  EXPECT_FLOAT_EQ(command.target_y, 180.0F);
  EXPECT_GT(command.error_y, 0.0F);
}

TEST(TurretLogicTest, CloseTargetAndReadyRequestsTrigger)
{
  const auto trigger_state = antidrone_turret::decide_trigger(
    antidrone_turret::TargetState::kLocked,
    19.0F,
    30.0F,
    true);

  EXPECT_EQ(trigger_state, antidrone_turret::TriggerState::kRequested);
}

TEST(TurretLogicTest, CloseTargetWhileReloadingDoesNotTrigger)
{
  const auto trigger_state = antidrone_turret::decide_trigger(
    antidrone_turret::TargetState::kLocked,
    7.0F,
    30.0F,
    false);

  EXPECT_EQ(trigger_state, antidrone_turret::TriggerState::kReloading);
}

TEST(TurretLogicTest, FarLockedTargetTracksWithoutTrigger)
{
  const auto status = antidrone_turret::make_turret_status(
    antidrone_turret::TargetInput{true, 340.0F, 230.0F, 55.0F, 0.82F},
    0.80F,
    30.0F,
    true);

  EXPECT_EQ(status.target_state, antidrone_turret::TargetState::kLocked);
  EXPECT_EQ(status.action, antidrone_turret::Action::kTrack);
  EXPECT_EQ(status.trigger_state, antidrone_turret::TriggerState::kSkip);
}

}  // namespace
