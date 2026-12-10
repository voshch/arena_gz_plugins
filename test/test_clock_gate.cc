#include <chrono>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "arena_gz_plugins/ClockGate.hh"

using arena_gz_plugins::ClockGate;
using std::chrono::milliseconds;

namespace
{
using Times = std::vector<int>;

Times Feed(ClockGate _gate, const std::vector<std::pair<int, bool>> & _updates)
{
  Times out;
  for (const auto & [time, paused] : _updates) {
    if (_gate.Due(milliseconds(time), paused)) {
      out.push_back(time);
    }
  }
  return out;
}

std::vector<std::pair<int, bool>> Running(const Times & _times)
{
  std::vector<std::pair<int, bool>> out;
  for (const int time : _times) {
    out.emplace_back(time, false);
  }
  return out;
}
}  // namespace

TEST(ClockGate, PassesPausedTimesPeriodsAndRewindsOnly)
{
  const std::vector<std::pair<int, bool>> updates{
    {0, false}, {1, false}, {2, false}, {3, false}, {3, true}, {3, true},
    {49, false}, {50, false}, {51, false}, {53, false}, {53, true}, {53, true},
    {104, false}, {104, true}, {120, false}, {120, true}, {20, false}};
  EXPECT_EQ(Feed(ClockGate(milliseconds(20)), updates), (Times{0, 3, 49, 53, 104, 120, 20}));
}

TEST(ClockGate, PassesTheFirstTimePastEachPeriodMultiple)
{
  EXPECT_EQ(
    Feed(ClockGate(milliseconds(20)), Running({0, 15, 30, 45, 60, 75, 90})),
    (Times{0, 30, 45, 60, 90}));
}

TEST(ClockGate, FollowsANewPeriod)
{
  ClockGate gate(milliseconds(20));
  EXPECT_TRUE(gate.Due(milliseconds(20), false));
  EXPECT_FALSE(gate.Due(milliseconds(30), false));
  gate.SetPeriod(milliseconds(10));
  EXPECT_TRUE(gate.Due(milliseconds(30), false));
  gate.SetPeriod(milliseconds(100));
  EXPECT_FALSE(gate.Due(milliseconds(90), false));
  EXPECT_TRUE(gate.Due(milliseconds(100), false));
}

TEST(ClockGate, PassesEveryTimeOnceWithoutAPeriod)
{
  EXPECT_EQ(Feed(ClockGate(milliseconds(0)), Running({0, 1, 1, 2, 3, 3})), (Times{0, 1, 2, 3}));
}
