#include <algorithm>
#include <charconv>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/Utility.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

#include "arena_gz_plugins/RobotTeleport.hh"

namespace arena_gz_plugins
{

namespace
{
constexpr std::chrono::seconds kReplyTimeout{4};
constexpr std::chrono::seconds kMaxAge{4};

struct Request
{
  std::string name;
  gz::sim::Entity id{gz::sim::kNullEntity};
  gz::math::Pose3d pose;
  gz::math::Vector3d linear;
  gz::math::Vector3d angular;
  std::optional<std::chrono::system_clock::time_point> sent;
  std::promise<bool> reply;
};

void RestJoints(gz::sim::EntityComponentManager & _ecm, const gz::sim::Model & _model)
{
  for (const auto entity : _model.Joints(_ecm)) {
    const auto * type = _ecm.Component<gz::sim::components::JointType>(entity);
    const auto dofs = type ? JointDofs(type->Data()) : 0;
    if (dofs > 0) {
      gz::sim::Joint(entity).ResetVelocity(_ecm, std::vector<double>(dofs, 0.0));
    }
  }
  for (const auto nested : _model.Models(_ecm)) {
    RestJoints(_ecm, gz::sim::Model(nested));
  }
}

/// Velocity commands a teleport added, physics keeps applying one until it is removed.
template<typename Command>
class OneShot
{
public:
  void Set(gz::sim::EntityComponentManager & _ecm, gz::sim::Entity _link, const gz::math::Vector3d & _velocity)
  {
    if (!_ecm.Component<Command>(_link)) {
      this->added.push_back(_link);
    }
    _ecm.SetComponentData<Command>(_link, _velocity);
  }

  void Clear(gz::sim::EntityComponentManager & _ecm)
  {
    for (const auto link : this->added) {
      if (_ecm.HasEntity(link)) {
        _ecm.RemoveComponent<Command>(link);
      }
    }
    this->added.clear();
  }

private:
  std::vector<gz::sim::Entity> added;
};
}  // namespace

class RobotTeleportPrivate
{
public:
  bool OnRequest(const gz::msgs::Odometry & _req, gz::msgs::Boolean & _rep);
  gz::sim::Entity Resolve(const gz::sim::EntityComponentManager & _ecm, const Request & _request) const;
  bool Handle(gz::sim::EntityComponentManager & _ecm, const Request & _request);

  gz::transport::Node node;
  gz::sim::Entity world{gz::sim::kNullEntity};
  std::mutex mutex;
  std::vector<std::shared_ptr<Request>> pending;
  OneShot<gz::sim::components::LinearVelocityCmd> linear;
  OneShot<gz::sim::components::AngularVelocityCmd> angular;
};

bool RobotTeleportPrivate::OnRequest(const gz::msgs::Odometry & _req, gz::msgs::Boolean & _rep)
{
  auto request = std::make_shared<Request>();
  for (const auto & entry : _req.header().data()) {
    if (entry.value_size() != 1) {
      return false;
    }
    const std::string & value = entry.value(0);
    if (entry.key() == "name") {
      request->name = value;
    } else if (entry.key() == "id") {
      const char * end = value.data() + value.size();
      const auto [last, error] = std::from_chars(value.data(), end, request->id);
      if (error != std::errc() || last != end) {
        return false;
      }
    }
  }
  const auto & stamp = _req.header().stamp();
  if (stamp.sec() != 0 || stamp.nsec() != 0) {
    request->sent = std::chrono::system_clock::time_point(
      std::chrono::duration_cast<std::chrono::system_clock::duration>(
        std::chrono::seconds(stamp.sec()) + std::chrono::nanoseconds(stamp.nsec())));
  }
  request->pose = gz::msgs::Convert(_req.pose());
  if (_req.has_twist()) {
    request->linear = gz::msgs::Convert(_req.twist().linear());
    request->angular = gz::msgs::Convert(_req.twist().angular());
  }
  if (!request->pose.IsFinite() || request->pose.Rot() == gz::math::Quaterniond::Zero ||
    !request->linear.IsFinite() || !request->angular.IsFinite())
  {
    _rep.set_data(false);
    return true;
  }
  auto future = request->reply.get_future();
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->pending.push_back(request);
  }
  if (future.wait_for(kReplyTimeout) != std::future_status::ready) {
    std::lock_guard<std::mutex> lock(this->mutex);
    const auto queued = std::find(this->pending.begin(), this->pending.end(), request);
    if (queued != this->pending.end()) {
      this->pending.erase(queued);
      _rep.set_data(false);
      return true;
    }
  }
  _rep.set_data(future.get());
  return true;
}

gz::sim::Entity RobotTeleportPrivate::Resolve(
  const gz::sim::EntityComponentManager & _ecm, const Request & _request) const
{
  if (_request.id != gz::sim::kNullEntity) {
    return _ecm.Component<gz::sim::components::Model>(_request.id) ? _request.id : gz::sim::kNullEntity;
  }
  return _ecm.EntityByComponents(
    gz::sim::components::Name(_request.name),
    gz::sim::components::ParentEntity(this->world),
    gz::sim::components::Model());
}

bool RobotTeleportPrivate::Handle(gz::sim::EntityComponentManager & _ecm, const Request & _request)
{
  const auto entity = this->Resolve(_ecm, _request);
  if (entity == gz::sim::kNullEntity) {
    gzerr << "RobotTeleport: no model [" << _request.name << "] with id [" << _request.id << "]\n";
    return false;
  }
  gz::sim::Model model(entity);
  model.SetWorldPoseCmd(_ecm, _request.pose);
  RestJoints(_ecm, model);
  const auto base = model.CanonicalLink(_ecm);
  if (base != gz::sim::kNullEntity) {
    const auto toBase = gz::sim::worldPose(base, _ecm).Rot().Inverse();
    this->linear.Set(_ecm, base, toBase * _request.linear);
    this->angular.Set(_ecm, base, toBase * _request.angular);
  }
  return true;
}

RobotTeleport::RobotTeleport()
: dataPtr(std::make_unique<RobotTeleportPrivate>())
{
}

RobotTeleport::~RobotTeleport() = default;

void RobotTeleport::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> &,
  gz::sim::EntityComponentManager & _ecm,
  gz::sim::EventManager &)
{
  const auto * name = _ecm.Component<gz::sim::components::Name>(_entity);
  if (!name) {
    gzerr << "RobotTeleport must be a world plugin\n";
    return;
  }
  this->dataPtr->world = _entity;
  const std::string service = "/world/" + name->Data() + "/robot_teleport";
  if (!this->dataPtr->node.Advertise(service, &RobotTeleportPrivate::OnRequest, this->dataPtr.get())) {
    gzerr << "RobotTeleport: could not advertise [" << service << "]\n";
  }
}

void RobotTeleport::PreUpdate(
  const gz::sim::UpdateInfo &,
  gz::sim::EntityComponentManager & _ecm)
{
  auto & data = *this->dataPtr;
  data.linear.Clear(_ecm);
  data.angular.Clear(_ecm);
  std::vector<std::shared_ptr<Request>> requests;
  {
    std::lock_guard<std::mutex> lock(data.mutex);
    requests.swap(data.pending);
  }
  const auto now = std::chrono::system_clock::now();
  for (const auto & request : requests) {
    if (request->sent && now - *request->sent > kMaxAge) {
      gzwarn << "RobotTeleport: dropped the request for [" << request->name << "] sent "
             << std::chrono::duration<double>(now - *request->sent).count() << " s ago\n";
      request->reply.set_value(false);
      continue;
    }
    request->reply.set_value(data.Handle(_ecm, *request));
  }
}

}  // namespace arena_gz_plugins

GZ_ADD_PLUGIN(
  arena_gz_plugins::RobotTeleport,
  gz::sim::System,
  arena_gz_plugins::RobotTeleport::ISystemConfigure,
  arena_gz_plugins::RobotTeleport::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  arena_gz_plugins::RobotTeleport,
  "arena_gz_plugins::RobotTeleport")
