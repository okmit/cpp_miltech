#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "underground_world/msg/enemy_down.hpp"
#include "underground_world/srv/payload_trigger.hpp"

namespace {

constexpr auto kTriggerService = "/payload/trigger";
constexpr auto kEnemyDownTopic = "/payload/enemy_down";

}  // namespace

class PayloadActionNode final : public rclcpp::Node {
public:
  using EnemyDown = underground_world::msg::EnemyDown;
  using PayloadTrigger = underground_world::srv::PayloadTrigger;

  PayloadActionNode()
    : Node("payload_action_node")
  {
    enemy_down_publisher_ = create_publisher<EnemyDown>(kEnemyDownTopic, 10);
    trigger_service_ = create_service<PayloadTrigger>(
      kTriggerService,
      [this](
        const std::shared_ptr<PayloadTrigger::Request> request,
        std::shared_ptr<PayloadTrigger::Response> response) {
        on_trigger(request, response);
      });

    RCLCPP_INFO(get_logger(), "payload_action ready");
  }

private:
  void on_trigger(
    const std::shared_ptr<PayloadTrigger::Request>& request,
    const std::shared_ptr<PayloadTrigger::Response>& response)
  {
    response->accepted = true;
    response->reason = "ok";

    // publish enemy_down
    EnemyDown msg;
    msg.contact_id = request->contact_id;
    msg.x = request->x;
    msg.y = request->y;
    enemy_down_publisher_->publish(msg);

    RCLCPP_INFO(
      get_logger(),
      "trigger accepted contact_id=%d",
      request->contact_id);
  }

  rclcpp::Publisher<EnemyDown>::SharedPtr enemy_down_publisher_;
  rclcpp::Service<PayloadTrigger>::SharedPtr trigger_service_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PayloadActionNode>());
  rclcpp::shutdown();
  return 0;
}
