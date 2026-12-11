#pragma once

#include <memory>

#include <gz/sim/System.hh>

namespace arena_gz_plugins
{

class RenderPosesPrivate;

/// World plugin of a gazebo without physics that shows what another simulator
/// moves. Every tf2_msgs/TFMessage on /gazebo/render/poses is one world step to
/// the sim time it is stamped with, and the world stays paused in between.
///
///   <plugin filename="RenderPoses" name="arena_gz_plugins::RenderPoses"/>
///
/// A transform whose frame_id is "world" places the model named by its
/// child_frame_id, any other places that link in the frame of the model named
/// by its frame_id.
class RenderPoses
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  RenderPoses();
  ~RenderPoses() override;

  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override;

private:
  std::unique_ptr<RenderPosesPrivate> dataPtr;
};

}  // namespace arena_gz_plugins
