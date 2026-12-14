#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

using namespace std::chrono_literals;

namespace
{
constexpr char kLink[] =
  "<link name='link'><inertial><mass>1</mass></inertial><collision name='c'><geometry><box><size>0.2 0.2 0.2</size></box></geometry></collision></link>";

const std::string kWorld = std::string(R"(<?xml version="1.0"?><sdf version="1.9"><world name="object_poses_test">
  <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="ObjectPoses" name="arena_gz_plugins::ObjectPoses"/>
  <model name="floor"><static>true</static><link name="link"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision></link></model>
  <model name="shelf"><static>true</static><pose>3 0 0.5 0 0 0</pose>)") + kLink + R"(</model>
  <model name="falling"><pose>0 0 1 0 0 0</pose>)" + kLink + R"(</model>
  <model name="resting"><pose>0 2 0.1 0 0 0</pose>)" + kLink + R"(</model>
  <model name="door"><pose>0 -2 0.5 0 0 0</pose>)" + kLink + R"(<link name="leaf"><pose>1 0 0 0 0 0</pose><inertial><mass>1</mass></inertial></link>
    <joint name="hinge" type="revolute"><parent>link</parent><child>leaf</child><axis><xyz>0 0 1</xyz></axis></joint></model>
</world></sdf>)";
}  // namespace

class ObjectPosesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    gz::sim::ServerConfig config;
    config.SetSdfString(kWorld);
    this->server = std::make_unique<gz::sim::Server>(config);
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    this->node = std::make_shared<rclcpp::Node>("object_poses_probe");
    this->subscription = this->node->create_subscription<tf2_msgs::msg::TFMessage>(
      "/gazebo/object_poses", rclcpp::QoS(1000),
      [this](const tf2_msgs::msg::TFMessage & _msg) {
        for (const auto & transform : _msg.transforms) {
          this->height[transform.child_frame_id] = transform.transform.translation.z;
          ++this->count[transform.child_frame_id];
        }
      });
    ASSERT_TRUE(this->SpinUntil([this] { return this->subscription->get_publisher_count() == 1; }));
  }

  void TearDown() override
  {
    this->subscription.reset();
    this->node.reset();
    this->server.reset();
  }

  bool SpinUntil(const std::function<bool()> & _done)
  {
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!_done() && std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(this->node);
      std::this_thread::sleep_for(1ms);
    }
    return _done();
  }

  void Step(std::uint64_t _steps)
  {
    ASSERT_TRUE(this->server->Run(true, _steps, false));
    const auto end = std::chrono::steady_clock::now() + 300ms;
    this->SpinUntil([end] { return std::chrono::steady_clock::now() >= end; });
  }

  std::unique_ptr<gz::sim::Server> server;
  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription;
  std::map<std::string, double> height;
  std::map<std::string, int> count;
};

TEST_F(ObjectPosesTest, SendsLooseModelsOnlyAndRestingOnesOncePerSecond)
{
  this->Step(300);
  EXPECT_EQ(this->count.count("floor"), 0u);
  EXPECT_EQ(this->count.count("shelf"), 0u);
  EXPECT_EQ(this->count.count("door"), 0u);
  ASSERT_EQ(this->count.count("falling"), 1u);
  ASSERT_EQ(this->count.count("resting"), 1u);
  EXPECT_LT(this->height["falling"], 0.75);
  EXPECT_GT(this->count["falling"], 5);
  EXPECT_LT(this->count["falling"], 12);

  this->Step(3000);
  EXPECT_NEAR(this->height["falling"], 0.1, 0.01);
  this->count.clear();
  this->Step(3000);
  EXPECT_GE(this->count["resting"], 2);
  EXPECT_LE(this->count["resting"], 4);
}
