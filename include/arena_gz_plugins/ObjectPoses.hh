#pragma once

#include <memory>

#include <gz/sim/System.hh>

namespace arena_gz_plugins
{

class ObjectPosesPrivate;

/// World plugin that publishes the world pose of every non-static top-level model without joints on /gazebo/object_poses.
class ObjectPoses
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:
  ObjectPoses();
  ~ObjectPoses() override;

  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

  void PostUpdate(
    const gz::sim::UpdateInfo & _info,
    const gz::sim::EntityComponentManager & _ecm) override;

private:
  std::unique_ptr<ObjectPosesPrivate> dataPtr;
};

}  // namespace arena_gz_plugins
