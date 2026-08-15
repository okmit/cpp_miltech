#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "antidrone_turret/msg/servo_command.hpp"

namespace {

constexpr auto kServoCmdTopic = "/servo/cmd";

std::string direction_name(const std::int8_t direction)
{
  if (direction > 0) {
    return "RIGHT";
  }
  if (direction < 0) {
    return "LEFT";
  }
  return "CENTER";
}

}  // namespace

class YawServoDriverNode final : public rclcpp::Node {
public:
  using ServoCommand = antidrone_turret::msg::ServoCommand;

  YawServoDriverNode()
    : Node("yaw_servo_driver_node")
  {
    subscription_ = create_subscription<ServoCommand>(
      kServoCmdTopic,
      10,
      [this](const ServoCommand& command) { on_command(command); });

    RCLCPP_INFO(get_logger(), "listening on %s", kServoCmdTopic);
  }

private:
  void on_command(const ServoCommand& command)
  {
    RCLCPP_INFO(
      get_logger(),
      "yaw_servo_driver_node отримав: direction=%s target_x=%.1f error_x=%.1f",
      direction_name(command.direction).c_str(),
      command.target_x,
      command.error_x);
  }

  rclcpp::Subscription<ServoCommand>::SharedPtr subscription_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YawServoDriverNode>());
  rclcpp::shutdown();
  return 0;
}
