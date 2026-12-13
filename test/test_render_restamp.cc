#include <chrono>

#include <gtest/gtest.h>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "arena_gz_plugins/RenderRestamp.hh"

using arena_gz_plugins::ShiftStamp;
using std::chrono::milliseconds;
using std::chrono::seconds;

namespace
{
template<typename T>
T Shifted(const T & _msg, std::chrono::nanoseconds _offset)
{
  rclcpp::Serialization<T> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&_msg, &serialized);
  auto & raw = serialized.get_rcl_serialized_message();
  EXPECT_TRUE(ShiftStamp(raw.buffer, raw.buffer_length, _offset));
  T out;
  serialization.deserialize_message(&serialized, &out);
  return out;
}
}  // namespace

TEST(RenderRestamp, AFrameAtWorldTimeGoesBackToTheRuntimeClock)
{
  sensor_msgs::msg::Image image;
  image.header.stamp.sec = 500;
  image.header.stamp.nanosec = 20000000;
  image.header.frame_id = "camera";
  image.height = 2;
  image.width = 3;
  image.encoding = "rgb8";
  image.step = 9;
  image.data.assign(18, 7);
  const auto out = Shifted(image, seconds(500) - milliseconds(40));
  EXPECT_EQ(out.header.stamp.sec, 0);
  EXPECT_EQ(out.header.stamp.nanosec, 60000000u);
  EXPECT_EQ(out.header.frame_id, "camera");
  EXPECT_EQ(out.data, image.data);
}

TEST(RenderRestamp, AScanKeepsItsRangesAndMovesItsStamp)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.stamp.sec = 12;
  scan.header.stamp.nanosec = 500000000;
  scan.ranges = {1.0f, 2.0f, 3.0f};
  const auto out = Shifted(scan, milliseconds(2600));
  EXPECT_EQ(out.header.stamp.sec, 9);
  EXPECT_EQ(out.header.stamp.nanosec, 900000000u);
  EXPECT_EQ(out.ranges, scan.ranges);
}

TEST(RenderRestamp, AStampNeverGoesBelowZero)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.stamp.sec = 1;
  const auto out = Shifted(scan, seconds(5));
  EXPECT_EQ(out.header.stamp.sec, 0);
  EXPECT_EQ(out.header.stamp.nanosec, 0u);
}

TEST(RenderRestamp, ABufferShorterThanAStampIsLeftAlone)
{
  std::uint8_t data[8] = {0, 1, 0, 0, 1, 0, 0, 0};
  EXPECT_FALSE(ShiftStamp(data, sizeof(data), seconds(1)));
  EXPECT_EQ(data[4], 1);
}
