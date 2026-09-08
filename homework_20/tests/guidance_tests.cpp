#include "guidance.h"

#include <cmath>

#include <gtest/gtest.h>

TEST(Guidance, CenterHitDoesFullDamage)
{
    EXPECT_FLOAT_EQ(dropDamage(0.0f, 3.0f), 100.0f);
}

TEST(Guidance, EdgeOfRadiusDoesZeroDamage)
{
    EXPECT_FLOAT_EQ(dropDamage(3.0f, 3.0f), 0.0f);
}

TEST(Guidance, HalfwayDoesHalfDamage)
{
    EXPECT_FLOAT_EQ(dropDamage(1.5f, 3.0f), 50.0f);
}

TEST(Guidance, DownBelowThirtyPercent)
{
    EXPECT_TRUE(targetDown(29.0f, 100.0f));
    EXPECT_FALSE(targetDown(31.0f, 100.0f));
}

TEST(Guidance, FarTargetLosesPriority)
{
    EXPECT_GT(targetScore(100.0f, 2.0f), targetScore(400.0f, 40.0f));
}

TEST(Guidance, StraightTrackStaysLinear)
{
    const TrackSample samples[] = {
        {0.0f, 0.0f, 0.0f},
        {1.0f, 10.0f, 0.0f},
        {2.0f, 20.0f, 0.0f},
    };
    const Coord pred = predictFromTrack(samples, 3, 4.0f);
    EXPECT_NEAR(pred.x, 40.0f, 0.2f);
    EXPECT_NEAR(pred.y, 0.0f, 0.2f);
}

TEST(Guidance, TurningTrackBendsOffTheLine)
{
    const TrackSample samples[] = {
        {0.0f, 0.0f, 0.0f},
        {1.0f, 10.0f, 0.0f},
        {2.0f, 19.0f, 4.0f},
        {3.0f, 26.0f, 10.0f},
    };
    const Coord linear = {26.0f + 7.0f, 10.0f + 6.0f};
    const Coord pred = predictFromTrack(samples, 4, 4.0f);
    EXPECT_GT(std::hypot(pred.x - linear.x, pred.y - linear.y), 0.5f);
}

TEST(Guidance, DropsOnTargetCounts)
{
    const std::vector<DropRecord> drops = {
        {.target_idx = 1, .damage = 10.0f},
        {.target_idx = 0, .damage = 0.0f},
        {.target_idx = 1, .damage = 0.0f},
    };
    EXPECT_EQ(dropsOnTarget(drops, 1), 2);
    EXPECT_EQ(dropsOnTarget(drops, 0), 1);
}

TEST(Guidance, EightEmptyDropsAreWasted)
{
    std::vector<DropRecord> drops;
    for (int i = 0; i < 8; ++i) {
        drops.push_back({.target_idx = 1, .damage = 0.0f});
    }
    EXPECT_TRUE(wastedLastDrops(drops, 1));
    EXPECT_FALSE(wastedLastDrops(drops, 0));
    std::vector<DropRecord> two = {
        {.target_idx = 1, .damage = 0.0f},
        {.target_idx = 1, .damage = 0.0f},
    };
    EXPECT_FALSE(wastedLastDrops(two, 1));
}

TEST(Guidance, OnStationHeadsAtTargetNotFirePoint)
{
    const Coord pos = {0.0f, 0.0f};
    const Coord fire = {0.2f, 0.1f};
    const Coord target = {100.0f, 0.0f};
    const float heading = fireHeading(pos, fire, target, 5.0f);
    EXPECT_NEAR(heading, 0.0f, 0.05f);
}

TEST(Guidance, PastDropLineTurnsAwayFromTarget)
{
    const Coord pos = {90.0f, 0.0f};
    const Coord fire = {0.0f, 0.0f};
    const Coord target = {100.0f, 0.0f};
    const float heading = fireHeading(pos, fire, target, 5.0f, 120.0f);
    EXPECT_LT(std::cos(heading), -0.5f);
}
