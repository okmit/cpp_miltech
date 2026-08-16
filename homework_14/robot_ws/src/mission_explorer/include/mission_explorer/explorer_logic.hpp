#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace mission_explorer {

constexpr std::uint8_t MOVE_UP = 0;
constexpr std::uint8_t MOVE_DOWN = 1;
constexpr std::uint8_t MOVE_LEFT = 2;
constexpr std::uint8_t MOVE_RIGHT = 3;

constexpr std::uint8_t STATE_EXPLORING = 0;
constexpr std::uint8_t STATE_ENGAGING = 1;
constexpr std::uint8_t STATE_DONE = 3;
constexpr std::uint8_t STATE_FAILED = 4;

struct Cell {
  int x = 0;
  int y = 0;
};

inline bool operator==(const Cell a, const Cell b)
{
  return a.x == b.x && a.y == b.y;
}

inline bool operator<(const Cell a, const Cell b)
{
  if (a.y != b.y) {
    return a.y < b.y;
  }
  return a.x < b.x;
}

struct ScanCell {
  int x = 0;
  int y = 0;
  std::string cell_type;
  int contact_id = 0;
};

struct Scan {
  int robot_x = 0;
  int robot_y = 0;
  std::vector<ScanCell> cells;
};

struct Action {
  std::uint8_t state = 0;
  bool send_move = false;
  std::uint8_t direction = 0;
  bool send_trigger = false;
  int contact_id = 0;
  int contact_x = 0;
  int contact_y = 0;
};

class Explorer {
public:
  // remember cells from local scan
  void update(const Scan& scan)
  {
    robot_x_ = scan.robot_x;
    robot_y_ = scan.robot_y;
    last_scan_ = scan;

    for (std::size_t i = 0; i < scan.cells.size(); ++i) {
      Cell cell;
      cell.x = scan.cells[i].x;
      cell.y = scan.cells[i].y;
      seen_[cell] = scan.cells[i].cell_type;
    }

    Cell here;
    here.x = robot_x_;
    here.y = robot_y_;
    visited_.insert(here);
    update_path(here);
  }

  void mark_triggered(int contact_id)
  {
    triggered_.insert(contact_id);
  }

  Action next_action()
  {
    Action action;

    // contact in scan -> trigger first
    for (std::size_t i = 0; i < last_scan_.cells.size(); ++i) {
      if (last_scan_.cells[i].cell_type != "C") {
        continue;
      }

      action.state = STATE_ENGAGING;
      int id = last_scan_.cells[i].contact_id;
      if (triggered_.find(id) == triggered_.end()) {
        action.send_trigger = true;
        action.contact_id = id;
        action.contact_x = last_scan_.cells[i].x;
        action.contact_y = last_scan_.cells[i].y;
      }
      return action;
    }

    if (done_) {
      action.state = STATE_DONE;
      return action;
    }

    int nx = 0;
    int ny = 0;
    if (find_new_cell(nx, ny)) {
      action.state = STATE_EXPLORING;
      action.send_move = true;
      action.direction = dir_to(nx, ny);
      return action;
    }

    // no new neighbor -> step back
    if (path_.size() >= 2) {
      Cell prev = path_[path_.size() - 2];
      action.state = STATE_EXPLORING;
      action.send_move = true;
      action.direction = dir_to(prev.x, prev.y);
      return action;
    }

    done_ = true;
    action.state = STATE_DONE;
    return action;
  }

private:
  bool can_walk(int x, int y) const
  {
    Cell cell;
    cell.x = x;
    cell.y = y;
    auto it = seen_.find(cell);
    if (it == seen_.end()) {
      return false;
    }
    return it->second == "." || it->second == "S" || it->second == "x";
  }

  bool was_here(int x, int y) const
  {
    Cell cell;
    cell.x = x;
    cell.y = y;
    return visited_.find(cell) != visited_.end();
  }

  // check 4 neighbors: right, down, left, up
  bool find_new_cell(int& out_x, int& out_y) const
  {
    const int dx[4] = {1, 0, -1, 0};
    const int dy[4] = {0, 1, 0, -1};
    for (int i = 0; i < 4; ++i) {
      int nx = robot_x_ + dx[i];
      int ny = robot_y_ + dy[i];
      if (can_walk(nx, ny) && !was_here(nx, ny)) {
        out_x = nx;
        out_y = ny;
        return true;
      }
    }
    return false;
  }

  std::uint8_t dir_to(int x, int y) const
  {
    if (y < robot_y_) {
      return MOVE_UP;
    }
    if (y > robot_y_) {
      return MOVE_DOWN;
    }
    if (x < robot_x_) {
      return MOVE_LEFT;
    }
    return MOVE_RIGHT;
  }

  // keep dfs path, pop when we go back
  void update_path(const Cell& here)
  {
    if (path_.empty()) {
      path_.push_back(here);
      return;
    }

    if (path_.back() == here) {
      return;
    }

    if (path_.size() >= 2 && path_[path_.size() - 2] == here) {
      path_.pop_back();
      return;
    }

    path_.push_back(here);
  }

  int robot_x_ = 0;
  int robot_y_ = 0;
  Scan last_scan_;
  std::map<Cell, std::string> seen_;
  std::set<Cell> visited_;
  std::vector<Cell> path_;  // dfs stack
  std::set<int> triggered_;
  bool done_ = false;
};

}  // namespace mission_explorer
