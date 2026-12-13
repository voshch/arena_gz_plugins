#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/duration.hpp>
#include <rclcpp/rclcpp.hpp>

#include "arena_gz_plugins/RenderRestamp.hh"

/// Relays a runtime's frames from a shared Gazebo, each moved back by that runtime's offset on /gazebo/render/offset.
int main(int _argc, char ** _argv)
{
  rclcpp::init(_argc, _argv);
  auto node = std::make_shared<rclcpp::Node>("render_restamp");
  const auto rows = node->declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{});
  auto offset = std::make_shared<std::atomic<std::int64_t>>(0);
  auto offsetSub = node->create_subscription<builtin_interfaces::msg::Duration>(
    "/gazebo/render/offset", rclcpp::QoS(1).reliable().transient_local(),
    [offset](const builtin_interfaces::msg::Duration & _msg) {
      offset->store(std::int64_t{_msg.sec} * 1000000000 + _msg.nanosec);
    });
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions;
  std::vector<rclcpp::GenericPublisher::SharedPtr> publishers;
  for (const auto & row : rows) {
    const auto first = row.find('|');
    const auto second = row.find('|', first + 1);
    if (first == std::string::npos || second == std::string::npos) {
      RCLCPP_ERROR(node->get_logger(), "topics row '%s' is not in|out|type", row.c_str());
      return 1;
    }
    const auto type = row.substr(second + 1);
    auto publisher = node->create_generic_publisher(row.substr(first + 1, second - first - 1), type, rclcpp::QoS(10));
    publishers.push_back(publisher);
    subscriptions.push_back(node->create_generic_subscription(
      row.substr(0, first), type, rclcpp::QoS(10),
      [publisher, offset](std::shared_ptr<const rclcpp::SerializedMessage> _msg) {
        const auto shift = offset->load();
        if (shift == 0) {
          publisher->publish(*_msg);
          return;
        }
        rclcpp::SerializedMessage moved(*_msg);
        auto & raw = moved.get_rcl_serialized_message();
        arena_gz_plugins::ShiftStamp(raw.buffer, raw.buffer_length, std::chrono::nanoseconds(shift));
        publisher->publish(moved);
      }));
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
