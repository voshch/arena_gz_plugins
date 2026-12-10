#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/world_control.pb.h>

#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

using namespace std::chrono_literals;

class ClockPublisherTest : public ::testing::Test
{
protected:
  void Start(const std::string & _period)
  {
    gz::sim::ServerConfig config;
    config.SetSdfString(
      R"(<?xml version="1.0"?><sdf version="1.9"><world name="clock_test">
        <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size></physics>
        <plugin filename="ClockPublisher" name="arena_gz_plugins::ClockPublisher"><period>)" +
      _period + "</period></plugin></world></sdf>");
    this->server = std::make_unique<gz::sim::Server>(config);
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    this->node = std::make_shared<rclcpp::Node>("clock_probe");
    this->subscription = this->node->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(1000).best_effort(),
      [this](const rosgraph_msgs::msg::Clock & _msg) {
        this->seen.push_back(rclcpp::Time(_msg.clock).nanoseconds() / 1000000);
      });
    ASSERT_TRUE(this->SpinUntil([this] { return this->subscription->get_publisher_count() == 1; }));
    ASSERT_TRUE(this->server->Run(false, 0, true));
    ASSERT_TRUE(this->Reaches(0));
    this->seen.clear();
  }

  void TearDown() override
  {
    this->subscription.reset();
    this->node.reset();
    this->server.reset();
  }

  void SpinFor(std::chrono::milliseconds _time)
  {
    const auto end = std::chrono::steady_clock::now() + _time;
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(this->node);
      std::this_thread::sleep_for(1ms);
    }
  }

  bool SpinUntil(const std::function<bool()> & _done)
  {
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!_done() && std::chrono::steady_clock::now() < end) {
      this->SpinFor(5ms);
    }
    return _done();
  }

  void Control(const gz::msgs::WorldControl & _request)
  {
    gz::msgs::Boolean reply;
    bool result = false;
    ASSERT_TRUE(this->gz.Request("/world/clock_test/control", _request, 5000u, reply, result));
    ASSERT_TRUE(result && reply.data());
  }

  void Step(unsigned int _steps)
  {
    gz::msgs::WorldControl request;
    request.set_pause(true);
    request.set_multi_step(_steps);
    this->Control(request);
  }

  void Pause(bool _pause)
  {
    gz::msgs::WorldControl request;
    request.set_pause(_pause);
    this->Control(request);
  }

  void Reset()
  {
    gz::msgs::WorldControl request;
    request.set_pause(true);
    request.mutable_reset()->set_all(true);
    this->Control(request);
  }

  bool SetPeriod(double _seconds)
  {
    gz::msgs::Double request;
    request.set_data(_seconds);
    gz::msgs::Boolean reply;
    bool result = false;
    return this->gz.Request("/world/clock_test/clock_period", request, 5000u, reply, result) &&
           result && reply.data();
  }

  bool Reaches(std::int64_t _time)
  {
    return this->SpinUntil([&] { return !this->seen.empty() && this->seen.back() == _time; });
  }

  std::int64_t SimTime()
  {
    return static_cast<std::int64_t>(this->server->IterationCount().value());
  }

  using Times = std::vector<std::int64_t>;

  std::unique_ptr<gz::sim::Server> server;
  gz::transport::Node gz;
  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr subscription;
  Times seen;
};

TEST_F(ClockPublisherTest, StepRequestsEndOnTheClockAndPassThroughTheGrid)
{
  this->Start("0.02");
  this->Step(7);
  ASSERT_TRUE(this->Reaches(7));
  this->Step(50);
  ASSERT_TRUE(this->Reaches(57));
  this->SpinFor(100ms);
  EXPECT_EQ(this->seen, (Times{7, 20, 40, 57}));
}

TEST_F(ClockPublisherTest, APauseGoesOutOnce)
{
  this->Start("0.02");
  this->Pause(false);
  this->SpinFor(150ms);
  this->Pause(true);
  this->SpinFor(200ms);
  ASSERT_FALSE(this->seen.empty());
  EXPECT_EQ(this->seen.back(), this->SimTime());
  EXPECT_EQ(std::count(this->seen.begin(), this->seen.end(), this->seen.back()), 1);
}

TEST_F(ClockPublisherTest, AResetTakesTheClockBackAndItRunsOn)
{
  this->Start("0.02");
  this->Step(57);
  ASSERT_TRUE(this->Reaches(57));
  this->Reset();
  ASSERT_TRUE(this->Reaches(0));
  this->Step(3);
  ASSERT_TRUE(this->Reaches(3));
  EXPECT_EQ(this->seen, (Times{20, 40, 57, 0, 3}));
}

TEST_F(ClockPublisherTest, APeriodSetWhileRunningOutlivesAReset)
{
  this->Start("0.02");
  ASSERT_TRUE(this->SetPeriod(0.0));
  this->Step(2);
  ASSERT_TRUE(this->Reaches(2));
  this->Reset();
  ASSERT_TRUE(this->Reaches(0));
  this->Step(2);
  ASSERT_TRUE(this->Reaches(2));
  EXPECT_EQ(this->seen, (Times{1, 2, 0, 1, 2}));
}

TEST_F(ClockPublisherTest, AZeroPeriodPublishesEveryStep)
{
  this->Start("0");
  this->Step(5);
  ASSERT_TRUE(this->Reaches(5));
  EXPECT_EQ(this->seen, (Times{1, 2, 3, 4, 5}));
}

TEST_F(ClockPublisherTest, ThePeriodChangesWhileRunning)
{
  this->Start("0.02");
  ASSERT_TRUE(this->SetPeriod(0.0));
  this->Step(3);
  ASSERT_TRUE(this->Reaches(3));
  ASSERT_TRUE(this->SetPeriod(0.01));
  this->Step(22);
  ASSERT_TRUE(this->Reaches(25));
  EXPECT_FALSE(this->SetPeriod(-1.0));
  EXPECT_EQ(this->seen, (Times{1, 2, 3, 10, 20, 25}));
}
