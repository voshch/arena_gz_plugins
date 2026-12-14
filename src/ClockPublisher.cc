#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/World.hh>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "arena_gz_plugins/ClockGate.hh"
#include "arena_gz_plugins/ClockPublisher.hh"

namespace arena_gz_plugins
{

class ClockPublisherPrivate
{
public:
  bool SetPeriod(double _seconds)
  {
    if (!std::isfinite(_seconds) || _seconds < 0.0) {
      return false;
    }
    this->period = std::llround(_seconds * 1e9);
    return true;
  }

  bool OnPeriod(const gz::msgs::Double & _request, gz::msgs::Boolean & _reply)
  {
    _reply.set_data(this->SetPeriod(_request.data()));
    return true;
  }

  std::atomic<std::int64_t> period{20000000};
  ClockGate gate{std::chrono::nanoseconds{0}};
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr publisher;
  gz::transport::Node transport;
};

ClockPublisher::ClockPublisher()
: dataPtr(std::make_unique<ClockPublisherPrivate>())
{
}

ClockPublisher::~ClockPublisher() = default;

void ClockPublisher::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> & _sdf,
  gz::sim::EntityComponentManager & _ecm,
  gz::sim::EventManager &)
{
  const double period = _sdf->Get<double>("period", 0.02).first;
  if (!this->dataPtr->SetPeriod(period)) {
    gzerr << "ClockPublisher: <period> " << period << " is not a number of seconds" << std::endl;
  }
  const std::string service =
    "/world/" + gz::sim::World(_entity).Name(_ecm).value_or("default") + "/clock_period";
  this->dataPtr->transport.Advertise(
    service, &ClockPublisherPrivate::OnPeriod, this->dataPtr.get());
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  this->dataPtr->node = std::make_shared<rclcpp::Node>("gz_clock");
  this->dataPtr->publisher = this->dataPtr->node->create_publisher<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::QoS(1).best_effort());
}

void ClockPublisher::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
}

void ClockPublisher::PostUpdate(
  const gz::sim::UpdateInfo & _info,
  const gz::sim::EntityComponentManager &)
{
  this->dataPtr->gate.SetPeriod(std::chrono::nanoseconds{this->dataPtr->period.load()});
  const auto time = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime);
  if (!this->dataPtr->gate.Due(time, _info.paused)) {
    return;
  }
  rosgraph_msgs::msg::Clock msg;
  msg.clock = rclcpp::Time(time.count());
  this->dataPtr->publisher->publish(msg);
}

}  // namespace arena_gz_plugins

GZ_ADD_PLUGIN(
  arena_gz_plugins::ClockPublisher,
  gz::sim::System,
  arena_gz_plugins::ClockPublisher::ISystemConfigure,
  arena_gz_plugins::ClockPublisher::ISystemReset,
  arena_gz_plugins::ClockPublisher::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
  arena_gz_plugins::ClockPublisher,
  "arena_gz_plugins::ClockPublisher")
