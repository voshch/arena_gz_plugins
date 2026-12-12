#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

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

#include "arena_gz_plugins/RenderBarrier.hh"
#include "arena_gz_plugins/RenderDomains.hh"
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
constexpr auto kSilence = 30s;

std::chrono::steady_clock::duration Stamp(const tf2_msgs::msg::TFMessage & _packet)
{
  const auto & stamp = _packet.transforms.front().header.stamp;
  return std::chrono::seconds(stamp.sec) + std::chrono::nanoseconds(stamp.nanosec);
}
}  // namespace

/// The packets of one ROS domain, in arrival order.
struct PacketSource
{
  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription;
  std::deque<tf2_msgs::msg::TFMessage::ConstSharedPtr> packets;
  std::optional<std::chrono::steady_clock::time_point> arrived;
  std::thread spin;
};

class RenderPosesPrivate
{
public:
  ~RenderPosesPrivate()
  {
    stop = true;
    for (auto & source : sources)
      if (source->spin.joinable())
        source->spin.join();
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

  /// The earliest head stamp once every live source holds a packet. Caller holds mutex.
  std::optional<std::chrono::steady_clock::duration> Ready() const
  {
    std::vector<DomainHead> heads;
    heads.reserve(sources.size());
    for (const auto & source : sources) {
      DomainHead head{std::nullopt, source->arrived};
      if (!source->packets.empty())
        head.stamp = Stamp(*source->packets.front());
      heads.push_back(head);
    }
    return EarliestHead(heads, std::chrono::steady_clock::now(), kSilence);
  }

  /// Place and drop every queued packet stamped at or before _target. Caller holds mutex.
  void PlaceUpTo(gz::sim::EntityComponentManager & _ecm, std::chrono::steady_clock::duration _target)
  {
    for (auto & source : sources) {
      while (!source->packets.empty() && Stamp(*source->packets.front()) <= _target + kTolerance) {
        for (const auto & transform : source->packets.front()->transforms)
          Place(_ecm, transform);
        source->packets.pop_front();
      }
    }
  }

  gz::sim::Entity world{gz::sim::kNullEntity};
  gz::sim::EventManager * events{nullptr};
  std::unordered_map<std::string, gz::sim::Entity> models;

  std::mutex mutex;
  std::condition_variable arrived;
  std::vector<std::unique_ptr<PacketSource>> sources;
  std::optional<std::chrono::steady_clock::duration> target;
  bool placed{false};

  std::atomic<bool> stop{false};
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
  for (auto & node : RenderDomainNodes("gazebo_render_poses")) {
    auto source = std::make_unique<PacketSource>();
    source->node = node;
    PacketSource * queue = source.get();
    source->subscription = node->create_subscription<tf2_msgs::msg::TFMessage>(
      "/gazebo/render/poses", rclcpp::QoS(100).reliable(),
      [this, queue](tf2_msgs::msg::TFMessage::ConstSharedPtr _packet) {
        if (_packet->transforms.empty())
          return;
        {
          std::lock_guard<std::mutex> lock(dataPtr->mutex);
          queue->packets.push_back(std::move(_packet));
          queue->arrived = std::chrono::steady_clock::now();
        }
        dataPtr->arrived.notify_one();
      });
    source->spin = std::thread([this, node]() {
      auto executor = RenderDomainExecutor(node);
      const auto context = node->get_node_base_interface()->get_context();
      while (context->is_valid() && !dataPtr->stop)
        executor->spin_once(50ms);
    });
    dataPtr->sources.push_back(std::move(source));
  }
}

void RenderPoses::PreUpdate(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  std::unique_lock<std::mutex> lock(dataPtr->mutex);
  auto & target = dataPtr->target;
  if (dataPtr->placed && *target <= _info.simTime + kTolerance) {
    target.reset();
    dataPtr->placed = false;
  }
  if (!target && _info.paused)
    dataPtr->arrived.wait_for(lock, kPausedWait, [this]() {return dataPtr->Ready().has_value();});
  if (!target)
    target = dataPtr->Ready();

  if (target) {
    if (!dataPtr->placed && *target - kSensorWindow <= _info.simTime + kTolerance) {
      dataPtr->PlaceUpTo(_ecm, *target);
      dataPtr->placed = true;
    }
    const auto next = dataPtr->placed ? std::min(_info.simTime + kSensorStep, *target) : *target - kSensorWindow;
    if (next > _info.simTime)
      dataPtr->StepTo(_ecm, _info.simTime, next);
  }
  const bool idle = !target || (dataPtr->placed && *target <= _info.simTime + kTolerance);
  if (idle != _info.paused)
    dataPtr->events->Emit<gz::sim::events::Pause>(idle);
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
