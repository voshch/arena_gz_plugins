#include <chrono>
#include <cmath>
#include <cstddef>
#include <unordered_map>
#include <utility>

#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "arena_gz_plugins/ObjectPoses.hh"

namespace arena_gz_plugins
{

namespace
{
using namespace std::chrono_literals;

constexpr auto kPeriod = 30ms;
constexpr auto kRefresh = 1s;
constexpr double kMoved = 1e-4;
constexpr double kTurned = 1e-7;

bool Moved(const gz::math::Pose3d & _a, const gz::math::Pose3d & _b)
{
  return _a.Pos().Distance(_b.Pos()) > kMoved || 1.0 - std::abs(_a.Rot().Dot(_b.Rot())) > kTurned;
}
}  // namespace

class ObjectPosesPrivate
{
public:
  gz::sim::Entity world{gz::sim::kNullEntity};
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr publisher;
  std::unordered_map<gz::sim::Entity, gz::math::Pose3d> sent;
  std::size_t listeners{0};
  std::chrono::steady_clock::duration last{0};
  std::chrono::steady_clock::duration refreshed{0};
};

ObjectPoses::ObjectPoses()
: dataPtr(std::make_unique<ObjectPosesPrivate>())
{
}

ObjectPoses::~ObjectPoses() = default;

void ObjectPoses::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> &,
  gz::sim::EntityComponentManager &,
  gz::sim::EventManager &)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  this->dataPtr->world = _entity;
  this->dataPtr->node = std::make_shared<rclcpp::Node>("gz_object_poses");
  this->dataPtr->publisher = this->dataPtr->node->create_publisher<tf2_msgs::msg::TFMessage>(
    "/gazebo/object_poses", rclcpp::QoS(10));
}

void ObjectPoses::PostUpdate(
  const gz::sim::UpdateInfo & _info,
  const gz::sim::EntityComponentManager & _ecm)
{
  auto & data = *this->dataPtr;
  const std::size_t listeners = data.publisher->get_subscription_count();
  const bool joined = listeners > data.listeners;
  data.listeners = listeners;
  if (listeners == 0 || (_info.paused && !joined)) {
    return;
  }
  const bool all = joined || _info.simTime < data.last || _info.simTime - data.refreshed >= kRefresh;
  if (!all && _info.simTime - data.last < kPeriod) {
    return;
  }

  tf2_msgs::msg::TFMessage msg;
  const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime).count();
  const rclcpp::Time stamp(nanoseconds);
  std::unordered_map<gz::sim::Entity, gz::math::Pose3d> poses;
  _ecm.Each<
    gz::sim::components::Model, gz::sim::components::Name, gz::sim::components::Pose,
    gz::sim::components::Static, gz::sim::components::ParentEntity>(
    [&](const gz::sim::Entity & _entity, const gz::sim::components::Model *,
        const gz::sim::components::Name * _name, const gz::sim::components::Pose * _pose,
        const gz::sim::components::Static * _static,
        const gz::sim::components::ParentEntity * _parent) -> bool
    {
      if (_static->Data() || _parent->Data() != data.world || gz::sim::Model(_entity).JointCount(_ecm) > 0) {
        return true;
      }
      const auto & pose = _pose->Data();
      const auto sent = data.sent.find(_entity);
      if (!all && sent != data.sent.end() && !Moved(sent->second, pose)) {
        poses.emplace(_entity, sent->second);
        return true;
      }
      poses.emplace(_entity, pose);
      auto & transform = msg.transforms.emplace_back();
      transform.header.stamp = stamp;
      transform.header.frame_id = "world";
      transform.child_frame_id = _name->Data();
      transform.transform.translation.x = pose.Pos().X();
      transform.transform.translation.y = pose.Pos().Y();
      transform.transform.translation.z = pose.Pos().Z();
      transform.transform.rotation.w = pose.Rot().W();
      transform.transform.rotation.x = pose.Rot().X();
      transform.transform.rotation.y = pose.Rot().Y();
      transform.transform.rotation.z = pose.Rot().Z();
      return true;
    });
  data.sent = std::move(poses);
  data.last = _info.simTime;
  if (all) {
    data.refreshed = _info.simTime;
  }
  if (!msg.transforms.empty()) {
    data.publisher->publish(msg);
  }
}

}  // namespace arena_gz_plugins

GZ_ADD_PLUGIN(
  arena_gz_plugins::ObjectPoses,
  gz::sim::System,
  arena_gz_plugins::ObjectPoses::ISystemConfigure,
  arena_gz_plugins::ObjectPoses::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
  arena_gz_plugins::ObjectPoses,
  "arena_gz_plugins::ObjectPoses")
