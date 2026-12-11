#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>

#include <gz/math/Pose3.hh>
#include <gz/msgs/physics.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/PhysicsCmd.hh>
#include <gz/sim/components/Pose.hh>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "arena_gz_plugins/RenderPoses.hh"

namespace arena_gz_plugins
{

namespace
{
using namespace std::chrono_literals;

constexpr char kWorld[] = "world";
constexpr auto kPausedWait = 5ms;
constexpr auto kTolerance = 5us;
/// One world iteration renders the sensors of a single due time.
constexpr auto kSensorStep = 20us;
constexpr auto kSensorWindow = 8 * kSensorStep;

std::chrono::steady_clock::duration Stamp(const tf2_msgs::msg::TFMessage & _packet)
{
  const auto & stamp = _packet.transforms.front().header.stamp;
  return std::chrono::seconds(stamp.sec) + std::chrono::nanoseconds(stamp.nanosec);
}
}  // namespace

class RenderPosesPrivate
{
public:
  ~RenderPosesPrivate()
  {
    stop = true;
    if (spin.joinable())
      spin.join();
  }

  gz::sim::Entity Model(gz::sim::EntityComponentManager & _ecm, const std::string & _name)
  {
    const auto it = models.find(_name);
    if (it != models.end() && _ecm.HasEntity(it->second))
      return it->second;
    const auto entity = _ecm.EntityByComponents(
      gz::sim::components::Name(_name), gz::sim::components::Model(),
      gz::sim::components::ParentEntity(world));
    if (entity != gz::sim::kNullEntity)
      models[_name] = entity;
    return entity;
  }

  void Place(gz::sim::EntityComponentManager & _ecm, const geometry_msgs::msg::TransformStamped & _transform)
  {
    const bool top = _transform.header.frame_id == kWorld;
    auto entity = Model(_ecm, top ? _transform.child_frame_id : _transform.header.frame_id);
    if (entity != gz::sim::kNullEntity && !top)
      entity = gz::sim::Model(entity).LinkByName(_ecm, _transform.child_frame_id);
    if (entity == gz::sim::kNullEntity)
      return;
    const auto & t = _transform.transform.translation;
    const auto & q = _transform.transform.rotation;
    _ecm.SetComponentData<gz::sim::components::Pose>(
      entity, gz::math::Pose3d(t.x, t.y, t.z, q.w, q.x, q.y, q.z));
    _ecm.SetChanged(
      entity, gz::sim::components::Pose::typeId,
      gz::sim::ComponentState::OneTimeChange);
  }

  /// Make the next unpaused iteration end at _target.
  void StepTo(gz::sim::EntityComponentManager & _ecm, std::chrono::steady_clock::duration _now, std::chrono::steady_clock::duration _target)
  {
    gz::msgs::Physics physics;
    physics.set_max_step_size(std::chrono::duration<double>(_target - _now).count());
    physics.set_real_time_factor(0.0);
    _ecm.SetComponentData<gz::sim::components::PhysicsCmd>(world, physics);
  }

  gz::sim::Entity world{gz::sim::kNullEntity};
  gz::sim::EventManager * events{nullptr};
  std::unordered_map<std::string, gz::sim::Entity> models;

  std::mutex mutex;
  std::condition_variable arrived;
  std::deque<tf2_msgs::msg::TFMessage::ConstSharedPtr> packets;
  bool placed{false};

  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription;
  std::atomic<bool> stop{false};
  std::thread spin;
};

RenderPoses::RenderPoses()
: dataPtr(std::make_unique<RenderPosesPrivate>())
{
}

RenderPoses::~RenderPoses() = default;

void RenderPoses::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> &,
  gz::sim::EntityComponentManager &,
  gz::sim::EventManager & _eventMgr)
{
  dataPtr->world = _entity;
  dataPtr->events = &_eventMgr;
  if (!rclcpp::ok())
    rclcpp::init(0, nullptr);
  dataPtr->node = std::make_shared<rclcpp::Node>("gazebo_render_poses");
  dataPtr->subscription = dataPtr->node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/gazebo/render/poses", rclcpp::QoS(100).reliable(),
    [this](tf2_msgs::msg::TFMessage::ConstSharedPtr _packet) {
      if (_packet->transforms.empty())
        return;
      {
        std::lock_guard<std::mutex> lock(dataPtr->mutex);
        dataPtr->packets.push_back(std::move(_packet));
      }
      dataPtr->arrived.notify_one();
    });
  dataPtr->spin = std::thread([this]() {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(dataPtr->node);
    while (rclcpp::ok() && !dataPtr->stop)
      executor.spin_once(50ms);
  });
}

void RenderPoses::PreUpdate(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  std::unique_lock<std::mutex> lock(dataPtr->mutex);
  auto & packets = dataPtr->packets;
  if (packets.empty() && _info.paused)
    dataPtr->arrived.wait_for(lock, kPausedWait, [&packets]() {return !packets.empty();});

  while (!packets.empty() && dataPtr->placed && Stamp(*packets.front()) <= _info.simTime + kTolerance) {
    packets.pop_front();
    dataPtr->placed = false;
  }

  if (!packets.empty()) {
    const auto target = Stamp(*packets.front());
    if (!dataPtr->placed && target - kSensorWindow <= _info.simTime + kTolerance) {
      for (const auto & transform : packets.front()->transforms)
        dataPtr->Place(_ecm, transform);
      dataPtr->placed = true;
    }
    const auto next = dataPtr->placed ? std::min(_info.simTime + kSensorStep, target) : target - kSensorWindow;
    if (next > _info.simTime)
      dataPtr->StepTo(_ecm, _info.simTime, next);
  }
  if (packets.empty() != _info.paused)
    dataPtr->events->Emit<gz::sim::events::Pause>(packets.empty());
}

}  // namespace arena_gz_plugins

GZ_ADD_PLUGIN(
  arena_gz_plugins::RenderPoses,
  gz::sim::System,
  arena_gz_plugins::RenderPoses::ISystemConfigure,
  arena_gz_plugins::RenderPoses::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  arena_gz_plugins::RenderPoses,
  "arena_gz_plugins::RenderPoses")
