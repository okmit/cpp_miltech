#include <gtest/gtest.h>

#include "mission_explorer/explorer_logic.hpp"

namespace {

using mission_explorer::Action;
using mission_explorer::Explorer;
using mission_explorer::MOVE_RIGHT;
using mission_explorer::Scan;
using mission_explorer::ScanCell;

TEST(ExplorerLogicTest, ContactInScanCallsTrigger)
{
  Explorer explorer;
  Scan scan;
  scan.robot_x = 3;
  scan.robot_y = 1;
  scan.cells.push_back(ScanCell{3, 1, ".", 0});
  scan.cells.push_back(ScanCell{4, 1, "C", 1});

  explorer.update(scan);
  Action action = explorer.next_action();

  EXPECT_EQ(action.state, mission_explorer::STATE_ENGAGING);
  EXPECT_TRUE(action.send_trigger);
  EXPECT_FALSE(action.send_move);
  EXPECT_EQ(action.contact_id, 1);
  EXPECT_EQ(action.contact_x, 4);
  EXPECT_EQ(action.contact_y, 1);
}

TEST(ExplorerLogicTest, DoesNotGoIntoWall)
{
  Explorer explorer;
  Scan scan;
  scan.robot_x = 1;
  scan.robot_y = 1;
  scan.cells.push_back(ScanCell{1, 0, "#", 0});
  scan.cells.push_back(ScanCell{0, 1, "#", 0});
  scan.cells.push_back(ScanCell{1, 1, "S", 0});
  scan.cells.push_back(ScanCell{2, 1, ".", 0});
  scan.cells.push_back(ScanCell{1, 2, "#", 0});

  explorer.update(scan);
  Action action = explorer.next_action();

  EXPECT_EQ(action.state, mission_explorer::STATE_EXPLORING);
  EXPECT_TRUE(action.send_move);
  EXPECT_EQ(action.direction, MOVE_RIGHT);
}

TEST(ExplorerLogicTest, AfterTriggerWaitsWithoutSecondShot)
{
  Explorer explorer;
  Scan scan;
  scan.robot_x = 3;
  scan.robot_y = 1;
  scan.cells.push_back(ScanCell{3, 1, ".", 0});
  scan.cells.push_back(ScanCell{4, 1, "C", 1});

  explorer.update(scan);
  Action first = explorer.next_action();
  ASSERT_TRUE(first.send_trigger);
  explorer.mark_triggered(first.contact_id);

  explorer.update(scan);
  Action second = explorer.next_action();

  EXPECT_EQ(second.state, mission_explorer::STATE_ENGAGING);
  EXPECT_FALSE(second.send_trigger);
  EXPECT_FALSE(second.send_move);
}

}  // namespace
