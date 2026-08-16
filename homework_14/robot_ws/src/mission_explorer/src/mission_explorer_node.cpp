#include <chrono>
#include <cstddef>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "mission_explorer/explorer_logic.hpp"
#include "underground_world/msg/local_scan.hpp"
#include "underground_world/msg/move_command.hpp"
#include "underground_world/msg/robot_result.hpp"
#include "underground_world/msg/student_status.hpp"
#include "underground_world/srv/payload_trigger.hpp"
#include "underground_world/state_qos.hpp"

namespace {

constexpr auto kScanTopic = "/robot/local_scan";
constexpr auto kMoveTopic = "/robot/cmd_move";
constexpr auto kStatusTopic = "/student/status";
constexpr auto kResultTopic = "/robot/result";
constexpr auto kTriggerService = "/payload/trigger";

}  // namespace

class MissionExplorerNode final : public rclcpp::Node {
public:
  using LocalScan = underground_world::msg::LocalScan;
  using MoveCommand = underground_world::msg::MoveCommand;
  using StudentStatus = underground_world::msg::StudentStatus;
  using RobotResult = underground_world::msg::RobotResult;
  using PayloadTrigger = underground_world::srv::PayloadTrigger;

  MissionExplorerNode()
    : Node("mission_explorer_node")
  {
    auto state_qos = underground_world::make_state_qos();

    move_publisher_ = create_publisher<MoveCommand>(kMoveTopic, 10);
    status_publisher_ = create_publisher<StudentStatus>(kStatusTopic, 10);
    trigger_client_ = create_client<PayloadTrigger>(kTriggerService);

    // same qos as world node for /robot/local_scan
    scan_subscription_ = create_subscription<LocalScan>(
      kScanTopic,
      state_qos,
      [this](const LocalScan& scan) { on_scan(scan); });

    result_subscription_ = create_subscription<RobotResult>(
      kResultTopic,
      state_qos,
      [this](const RobotResult& result) { on_result(result); });

    RCLCPP_INFO(get_logger(), "explorer started");
  }

private:
  void on_scan(const LocalScan& scan)
  {
    if (finished_) {
      return;
    }

    // copy scan into explorer
    mission_explorer::Scan local;
    local.robot_x = scan.robot_x;
    local.robot_y = scan.robot_y;
    for (std::size_t i = 0; i < scan.cells.size(); ++i) {
      mission_explorer::ScanCell cell;
      cell.x = scan.cells[i].x;
      cell.y = scan.cells[i].y;
      cell.cell_type = scan.cells[i].cell_type;
      cell.contact_id = scan.cells[i].contact_id;
      local.cells.push_back(cell);
    }

    explorer_.update(local);
    has_scan_ = true;
    do_action();
  }

  void on_result(const RobotResult& result)
  {
    if (result.mission_result == "RUNNING") {
      return;
    }

    finished_ = true;

    StudentStatus status;
    if (result.mission_result == "SUCCESS") {
      status.state = StudentStatus::DONE;
    } else {
      status.state = StudentStatus::FAILED;
    }
    status_publisher_->publish(status);

    RCLCPP_INFO(
      get_logger(),
      "mission_result=%s reason=%s",
      result.mission_result.c_str(),
      result.reason.c_str());
  }

  void do_action()
  {
    if (!has_scan_ || finished_) {
      return;
    }

    mission_explorer::Action action = explorer_.next_action();

    StudentStatus status;
    status.state = action.state;
    status_publisher_->publish(status);

    if (action.state == StudentStatus::DONE || action.state == StudentStatus::FAILED) {
      finished_ = true;
      return;
    }

    if (action.send_trigger) {
      send_trigger(action);
      return;
    }

    if (action.send_move) {
      MoveCommand cmd;
      cmd.direction = action.direction;
      move_publisher_->publish(cmd);
      RCLCPP_INFO(get_logger(), "move direction=%u", static_cast<unsigned>(cmd.direction));
    }
  }

  void send_trigger(const mission_explorer::Action& action)
  {
    if (!trigger_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "service not ready, retry");
      // payload node may start a bit later
      if (retry_timer_) {
        retry_timer_->cancel();
      }
      retry_timer_ = create_wall_timer(std::chrono::milliseconds{50}, [this]() {
        retry_timer_->cancel();
        do_action();
      });
      return;
    }

    auto request = std::make_shared<PayloadTrigger::Request>();
    request->contact_id = action.contact_id;
    request->x = action.contact_x;
    request->y = action.contact_y;

    explorer_.mark_triggered(action.contact_id);
    trigger_client_->async_send_request(request);

    RCLCPP_INFO(get_logger(), "trigger contact_id=%d", action.contact_id);
  }

  mission_explorer::Explorer explorer_;
  bool has_scan_{false};
  bool finished_{false};

  rclcpp::Publisher<MoveCommand>::SharedPtr move_publisher_;
  rclcpp::Publisher<StudentStatus>::SharedPtr status_publisher_;
  rclcpp::Client<PayloadTrigger>::SharedPtr trigger_client_;
  rclcpp::Subscription<LocalScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<RobotResult>::SharedPtr result_subscription_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionExplorerNode>());
  rclcpp::shutdown();
  return 0;
}
