#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "antidrone_turret/msg/gimbal_command.hpp"

namespace {

constexpr auto kGimbalCmdTopic = "/gimbal/cmd";

std::string direction_name(const std::int8_t direction)
{
  if (direction > 0) {
    return "UP";
  }
  if (direction < 0) {
    return "DOWN";
  }
  return "CENTER";
}

}  // namespace

class GimbalDriverNode final : public rclcpp::Node {
public:
  using GimbalCommand = antidrone_turret::msg::GimbalCommand;

  GimbalDriverNode()
    : Node("gimbal_driver_node")
  {
    subscription_ = create_subscription<GimbalCommand>(
      kGimbalCmdTopic,
      10,
      [this](const GimbalCommand& command) { on_command(command); });

    RCLCPP_INFO(get_logger(), "listening on %s", kGimbalCmdTopic);
  }

private:
  void on_command(const GimbalCommand& command)
  {
    RCLCPP_INFO(
      get_logger(),
      "gimbal_driver_node отримав: direction=%s target_y=%.1f error_y=%.1f",
      direction_name(command.direction).c_str(),
      command.target_y,
      command.error_y);
  }

  rclcpp::Subscription<GimbalCommand>::SharedPtr subscription_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GimbalDriverNode>());
  rclcpp::shutdown();
  return 0;
}
