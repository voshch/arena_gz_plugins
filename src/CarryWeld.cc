#include <chrono>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gz/msgs/pose.pb.h>
#include <gz/msgs/stringmsg_v.pb.h>
#include <gz/msgs/Utility.hh>

#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/CollisionBitmask.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include <sdf/Collision.hh>
#include <sdf/Frame.hh>
#include <sdf/Surface.hh>
#include <sdf/Model.hh>

#include "arena_gz_plugins/CarryWeld.hh"

namespace arena_gz_plugins
{

namespace
{
constexpr std::chrono::seconds kReplyTimeout{5};

struct Request
{
  std::string op;
  std::string child;
  std::string parent;
  std::string frame;
  std::promise<std::optional<gz::math::Pose3d>> reply;
};

struct Weld
{
  gz::sim::Entity child{gz::sim::kNullEntity};
  gz::sim::Entity link{gz::sim::kNullEntity};
  gz::math::Pose3d offset;
  std::vector<std::pair<gz::sim::Entity, uint16_t>> masks;
};

std::vector<std::pair<gz::sim::Entity, uint16_t>> Silence(gz::sim::EntityComponentManager & _ecm, gz::sim::Entity _model)
{
  std::vector<std::pair<gz::sim::Entity, uint16_t>> masks;
  for (const auto link : gz::sim::Model(_model).Links(_ecm)) {
    for (const auto collision : gz::sim::Link(link).Collisions(_ecm)) {
      const auto * element = _ecm.Component<gz::sim::components::CollisionElement>(collision);
      const auto * surface = element ? element->Data().Surface() : nullptr;
      const uint16_t mask = surface && surface->Contact() ? surface->Contact()->CollideBitmask() : 0xFF;
      masks.emplace_back(collision, mask);
      _ecm.SetComponentData<gz::sim::components::CollideBitmaskCmd>(collision, 0);
    }
  }
  return masks;
}

void Restore(gz::sim::EntityComponentManager & _ecm, const std::vector<std::pair<gz::sim::Entity, uint16_t>> & _masks)
{
  for (const auto & [collision, mask] : _masks) {
    if (_ecm.HasEntity(collision)) {
      _ecm.SetComponentData<gz::sim::components::CollideBitmaskCmd>(collision, mask);
    }
  }
}
}  // namespace

class CarryWeldPrivate
{
public:
  bool OnRequest(const gz::msgs::StringMsg_V & _req, gz::msgs::Pose & _rep);
  gz::sim::Entity ModelByName(const gz::sim::EntityComponentManager & _ecm, const std::string & _name) const;
  gz::sim::Entity ResolveLink(
    const gz::sim::EntityComponentManager & _ecm, gz::sim::Entity _parent, const std::string & _frame) const;
  std::optional<gz::math::Pose3d> Handle(gz::sim::EntityComponentManager & _ecm, const Request & _request);

  gz::transport::Node node;
  std::mutex mutex;
  std::vector<std::shared_ptr<Request>> pending;
  std::map<std::string, Weld> welds;
};

bool CarryWeldPrivate::OnRequest(const gz::msgs::StringMsg_V & _req, gz::msgs::Pose & _rep)
{
  if (_req.data_size() != 4) {
    return false;
  }
  auto request = std::make_shared<Request>();
  request->op = _req.data(0);
  request->child = _req.data(1);
  request->parent = _req.data(2);
  request->frame = _req.data(3);
  auto future = request->reply.get_future();
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->pending.push_back(request);
  }
  if (future.wait_for(kReplyTimeout) != std::future_status::ready) {
    return false;
  }
  const auto pose = future.get();
  if (!pose) {
    return false;
  }
  gz::msgs::Set(&_rep, *pose);
  return true;
}

gz::sim::Entity CarryWeldPrivate::ModelByName(
  const gz::sim::EntityComponentManager & _ecm, const std::string & _name) const
{
  return _ecm.EntityByComponents(gz::sim::components::Name(_name), gz::sim::components::Model());
}

gz::sim::Entity CarryWeldPrivate::ResolveLink(
  const gz::sim::EntityComponentManager & _ecm, gz::sim::Entity _parent, const std::string & _frame) const
{
  const gz::sim::Model model(_parent);
  if (const auto link = model.LinkByName(_ecm, _frame); link != gz::sim::kNullEntity) {
    return link;
  }
  const auto * sdfModel = _ecm.Component<gz::sim::components::ModelSdf>(_parent);
  if (!sdfModel) {
    return gz::sim::kNullEntity;
  }
  const auto * frame = sdfModel->Data().FrameByName(_frame);
  std::string body;
  if (!frame || !frame->ResolveAttachedToBody(body).empty()) {
    return gz::sim::kNullEntity;
  }
  return model.LinkByName(_ecm, body);
}

std::optional<gz::math::Pose3d> CarryWeldPrivate::Handle(
  gz::sim::EntityComponentManager & _ecm, const Request & _request)
{
  const auto child = this->ModelByName(_ecm, _request.child);
  if (child == gz::sim::kNullEntity) {
    gzerr << "CarryWeld: no model [" << _request.child << "]\n";
    return std::nullopt;
  }
  if (_request.op == "unweld") {
    const auto weld = this->welds.find(_request.child);
    if (weld == this->welds.end()) {
      return std::nullopt;
    }
    Restore(_ecm, weld->second.masks);
    this->welds.erase(weld);
    return gz::sim::worldPose(child, _ecm);
  }
  const auto parent = this->ModelByName(_ecm, _request.parent);
  if (parent == gz::sim::kNullEntity) {
    gzerr << "CarryWeld: no model [" << _request.parent << "]\n";
    return std::nullopt;
  }
  const auto link = this->ResolveLink(_ecm, parent, _request.frame);
  if (link == gz::sim::kNullEntity) {
    gzerr << "CarryWeld: [" << _request.parent << "] has no link or frame [" << _request.frame << "]\n";
    return std::nullopt;
  }
  const auto childPose = gz::sim::worldPose(child, _ecm);
  if (const auto held = this->welds.find(_request.child); held != this->welds.end()) {
    Restore(_ecm, held->second.masks);
  }
  this->welds[_request.child] = Weld{child, link, CarryOffset(gz::sim::worldPose(link, _ecm), childPose), Silence(_ecm, child)};
  return childPose;
}

CarryWeld::CarryWeld()
: dataPtr(std::make_unique<CarryWeldPrivate>())
{
}

CarryWeld::~CarryWeld() = default;

void CarryWeld::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> &,
  gz::sim::EntityComponentManager & _ecm,
  gz::sim::EventManager &)
{
  const auto * name = _ecm.Component<gz::sim::components::Name>(_entity);
  if (!name) {
    gzerr << "CarryWeld must be a world plugin\n";
    return;
  }
  const std::string service = "/world/" + name->Data() + "/carry_weld";
  if (!this->dataPtr->node.Advertise(service, &CarryWeldPrivate::OnRequest, this->dataPtr.get())) {
    gzerr << "CarryWeld: could not advertise [" << service << "]\n";
  }
}

void CarryWeld::PreUpdate(
  const gz::sim::UpdateInfo &,
  gz::sim::EntityComponentManager & _ecm)
{
  auto & data = *this->dataPtr;
  std::vector<std::shared_ptr<Request>> requests;
  {
    std::lock_guard<std::mutex> lock(data.mutex);
    requests.swap(data.pending);
  }
  for (const auto & request : requests) {
    request->reply.set_value(data.Handle(_ecm, *request));
  }
  for (auto it = data.welds.begin(); it != data.welds.end();) {
    const auto & weld = it->second;
    if (!_ecm.HasEntity(weld.child) || !_ecm.HasEntity(weld.link)) {
      Restore(_ecm, weld.masks);
      it = data.welds.erase(it);
      continue;
    }
    gz::sim::Model model(weld.child);
    model.SetWorldPoseCmd(_ecm, CarryTarget(gz::sim::worldPose(weld.link, _ecm), weld.offset));
    if (const gz::sim::Link canonical(model.CanonicalLink(_ecm)); canonical.Valid(_ecm)) {
      canonical.SetLinearVelocity(_ecm, gz::math::Vector3d::Zero);
      canonical.SetAngularVelocity(_ecm, gz::math::Vector3d::Zero);
    }
    ++it;
  }
}

}  // namespace arena_gz_plugins

GZ_ADD_PLUGIN(
  arena_gz_plugins::CarryWeld,
  gz::sim::System,
  arena_gz_plugins::CarryWeld::ISystemConfigure,
  arena_gz_plugins::CarryWeld::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  arena_gz_plugins::CarryWeld,
  "arena_gz_plugins::CarryWeld")
