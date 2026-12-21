#pragma once

#include <cstddef>
#include <memory>

#include <gz/sim/System.hh>
#include <sdf/Joint.hh>

namespace arena_gz_plugins
{

/// Degrees of freedom physics gives a joint of this type.
inline std::size_t JointDofs(sdf::JointType _type)
{
  switch (_type) {
    case sdf::JointType::CONTINUOUS:
    case sdf::JointType::PRISMATIC:
    case sdf::JointType::REVOLUTE:
    case sdf::JointType::SCREW:
      return 1;
    case sdf::JointType::REVOLUTE2:
    case sdf::JointType::UNIVERSAL:
      return 2;
    case sdf::JointType::BALL:
      return 3;
    default:
      return 0;
  }
}

class RobotTeleportPrivate;

/// World plugin that places a model at a pose with its base at a given velocity
/// and every joint at rest, also while the world is paused.
///
///   <plugin filename="RobotTeleport" name="arena_gz_plugins::RobotTeleport"/>
///
/// The gz service /world/<world>/robot_teleport takes a gz.msgs.Odometry and
/// answers a gz.msgs.Boolean. The header data "name" names the model and "id",
/// when given, is its entity id and wins over the name. The pose is the model's
/// world pose, the twist the world velocity of its canonical link, zero when the
/// message has none. Joint positions stay as they are. The reply is false when
/// the model is missing or the pose or twist is not finite. A request whose
/// header stamp, wall time, is over 4 s old when the world takes it is dropped,
/// and one the world has not taken within 4 s is withdrawn, both with a false reply.
class RobotTeleport
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  RobotTeleport();
  ~RobotTeleport() override;

  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override;

private:
  std::unique_ptr<RobotTeleportPrivate> dataPtr;
};

}  // namespace arena_gz_plugins
