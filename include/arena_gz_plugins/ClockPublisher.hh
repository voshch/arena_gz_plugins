#pragma once

#include <memory>

#include <gz/sim/System.hh>

namespace arena_gz_plugins
{

class ClockPublisherPrivate;

/// World plugin that publishes sim time on /clock, every <period> seconds (default 0.02, 0 = every step, set while running through /world/<world>/clock_period) and at every pause, step end and reset.
class ClockPublisher
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemReset,
    public gz::sim::ISystemPostUpdate
{
public:
  ClockPublisher();
  ~ClockPublisher() override;

  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

  /// Keeps this system and a period set at run time through a world reset.
  void Reset(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override;

  void PostUpdate(
    const gz::sim::UpdateInfo & _info,
    const gz::sim::EntityComponentManager & _ecm) override;

private:
  std::unique_ptr<ClockPublisherPrivate> dataPtr;
};

}  // namespace arena_gz_plugins
