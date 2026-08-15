#include <cstdint>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "antidrone_turret/turret_logic.hpp"
#include "antidrone_turret/msg/actuator_status.hpp"
#include "antidrone_turret/msg/gimbal_command.hpp"
#include "antidrone_turret/msg/servo_command.hpp"
#include "antidrone_turret/msg/target.hpp"
#include "antidrone_turret/msg/turret_status.hpp"
#include "antidrone_turret/srv/trigger_actuator.hpp"

namespace {

constexpr auto kTargetTopic = "/perception/target";
constexpr auto kTurretStatusTopic = "/turret/status";
constexpr auto kGimbalCmdTopic = "/gimbal/cmd";
constexpr auto kServoCmdTopic = "/servo/cmd";
constexpr auto kActuatorStatusTopic = "/actuator/status";
constexpr auto kTriggerService = "/actuator/trigger";

}  // namespace

class TurretControllerNode final : public rclcpp::Node {
public:
  using Target = antidrone_turret::msg::Target;
  using TurretStatus = antidrone_turret::msg::TurretStatus;
  using GimbalCommand = antidrone_turret::msg::GimbalCommand;
  using ServoCommand = antidrone_turret::msg::ServoCommand;
  using ActuatorStatus = antidrone_turret::msg::ActuatorStatus;
  using TriggerActuator = antidrone_turret::srv::TriggerActuator;

  TurretControllerNode()
    : Node("turret_controller_node")
  {
    confidence_threshold_ = static_cast<float>(
      declare_parameter<double>("confidence_threshold", 0.80));
    max_distance_m_ = static_cast<float>(
      declare_parameter<double>("max_distance_m", 30.0));

    status_publisher_ = create_publisher<TurretStatus>(kTurretStatusTopic, 10);
    gimbal_publisher_ = create_publisher<GimbalCommand>(kGimbalCmdTopic, 10);
    servo_publisher_ = create_publisher<ServoCommand>(kServoCmdTopic, 10);
    trigger_client_ = create_client<TriggerActuator>(kTriggerService);

    target_subscription_ = create_subscription<Target>(
      kTargetTopic,
      10,
      [this](const Target& target) { on_target(target); });

    actuator_status_subscription_ = create_subscription<ActuatorStatus>(
      kActuatorStatusTopic,
      10,
      [this](const ActuatorStatus& status) { on_actuator_status(status); });

    RCLCPP_INFO(
      get_logger(),
      "controller ready threshold=%.2f max_distance_m=%.1f",
      confidence_threshold_,
      max_distance_m_);
  }

private:
  void on_actuator_status(const ActuatorStatus& status)
  {
    const bool ready = status.state == ActuatorStatus::READY;

    // після RELOADING -> READY можна знову стріляти
    if (ready && !actuator_ready_) {
      trigger_sent_ = false;
    }

    actuator_ready_ = ready;
  }

  void on_target(const Target& target)
  {
    antidrone_turret::TargetInput input;
    input.visible = target.visible;
    input.x = target.x;
    input.y = target.y;
    input.distance_m = target.distance_m;
    input.confidence = target.confidence;

    const auto status = antidrone_turret::make_turret_status(
      input,
      confidence_threshold_,
      max_distance_m_,
      actuator_ready_);

    publish_status(status);

    if (status.action == antidrone_turret::Action::kTrack) {
      publish_aim_commands(input);
    }

    if (status.trigger_state == antidrone_turret::TriggerState::kRequested &&
        !trigger_sent_) {
      send_trigger(input);
    }
  }

  void publish_status(const antidrone_turret::TurretStatusData& status)
  {
    TurretStatus message;
    message.target_state = static_cast<std::uint8_t>(status.target_state);
    message.action = static_cast<std::uint8_t>(status.action);
    message.trigger_state = static_cast<std::uint8_t>(status.trigger_state);
    message.confidence = status.confidence;
    message.distance_m = status.distance_m;
    status_publisher_->publish(message);
  }

  void publish_aim_commands(const antidrone_turret::TargetInput& target)
  {
    const auto servo = antidrone_turret::make_servo_command(target.x);
    const auto gimbal = antidrone_turret::make_gimbal_command(target.y);

    ServoCommand servo_msg;
    servo_msg.direction = static_cast<std::int8_t>(servo.direction);
    servo_msg.target_x = servo.target_x;
    servo_msg.error_x = servo.error_x;
    servo_publisher_->publish(servo_msg);

    GimbalCommand gimbal_msg;
    gimbal_msg.direction = static_cast<std::int8_t>(gimbal.direction);
    gimbal_msg.target_y = gimbal.target_y;
    gimbal_msg.error_y = gimbal.error_y;
    gimbal_publisher_->publish(gimbal_msg);
  }

  void send_trigger(const antidrone_turret::TargetInput& target)
  {
    if (!trigger_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "service %s is not ready", kTriggerService);
      trigger_sent_ = false;
      return;
    }

    auto request = std::make_shared<TriggerActuator::Request>();
    request->confidence = target.confidence;
    request->distance_m = target.distance_m;

    trigger_client_->async_send_request(request);
    trigger_sent_ = true;

    RCLCPP_INFO(
      get_logger(),
      "trigger requested confidence=%.2f distance_m=%.1f",
      target.confidence,
      target.distance_m);
  }

  float confidence_threshold_{0.80F};
  float max_distance_m_{30.0F};
  bool actuator_ready_{true};
  bool trigger_sent_{false};

  rclcpp::Publisher<TurretStatus>::SharedPtr status_publisher_;
  rclcpp::Publisher<GimbalCommand>::SharedPtr gimbal_publisher_;
  rclcpp::Publisher<ServoCommand>::SharedPtr servo_publisher_;
  rclcpp::Client<TriggerActuator>::SharedPtr trigger_client_;
  rclcpp::Subscription<Target>::SharedPtr target_subscription_;
  rclcpp::Subscription<ActuatorStatus>::SharedPtr actuator_status_subscription_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurretControllerNode>());
  rclcpp::shutdown();
  return 0;
}
