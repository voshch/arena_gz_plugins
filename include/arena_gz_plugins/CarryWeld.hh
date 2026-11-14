#pragma once

#include <memory>

#include <gz/math/Pose3.hh>
#include <gz/sim/System.hh>

namespace arena_gz_plugins
{

/// Pose of a child expressed in the frame of the body holding it.
inline gz::math::Pose3d CarryOffset(const gz::math::Pose3d & _body, const gz::math::Pose3d & _child)
{
  return _body.Inverse() * _child;
}

/// World pose of a child held at an offset from its body.
inline gz::math::Pose3d CarryTarget(const gz::math::Pose3d & _body, const gz::math::Pose3d & _offset)
{
  return _body * _offset;
}

class CarryWeldPrivate;

/// World plugin that holds a model rigidly to a link of another model on every
/// physics step, its collisions off and its velocity zero while held.
///
///   <plugin filename="CarryWeld" name="arena_gz_plugins::CarryWeld"/>
///
/// The gz service /world/<world>/carry_weld takes a gz.msgs.StringMsg_V of
/// four strings (op, child model, parent model, parent frame) and answers a
/// gz.msgs.Pose. op "weld" resolves the parent frame to the link it is attached
/// to (a link, or an SDF frame kept from a fixed joint lumped by the URDF to SDF
/// conversion), records the child's pose in that link and replies the child's
/// pose. op "unweld" drops the hold and replies the child's current world pose.
/// The reply result is false when a model or frame is missing or nothing was
/// welded. A hold ends when the child or the link disappears, and its end gives
/// the child's collision bitmasks back.
class CarryWeld
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  CarryWeld();
  ~CarryWeld() override;

  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override;

private:
  std::unique_ptr<CarryWeldPrivate> dataPtr;
};

}  // namespace arena_gz_plugins
