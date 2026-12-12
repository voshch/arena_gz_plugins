#include <chrono>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "arena_gz_plugins/RenderBarrier.hh"

using arena_gz_plugins::DomainHead;
using arena_gz_plugins::EarliestHead;
using std::chrono::milliseconds;
using std::chrono::seconds;
using std::chrono::steady_clock;

namespace
{
const steady_clock::time_point kNow{seconds(1000)};
const auto kSilence = seconds(30);

DomainHead Queued(int _stamp_ms, seconds _ago = seconds(0))
{
  return DomainHead{milliseconds(_stamp_ms), kNow - _ago};
}

DomainHead Drained(seconds _ago)
{
  return DomainHead{std::nullopt, kNow - _ago};
}
}  // namespace

TEST(RenderBarrier, StepsToTheEarliestHeadOnceEveryDomainHoldsAPacket)
{
  EXPECT_EQ(EarliestHead({Queued(40), Queued(20), Queued(60)}, kNow, kSilence), milliseconds(20));
}

TEST(RenderBarrier, ADrainedLiveDomainHoldsTheOthers)
{
  EXPECT_EQ(EarliestHead({Queued(40), Drained(seconds(29))}, kNow, kSilence), std::nullopt);
}

TEST(RenderBarrier, ADomainThatHasNotPublishedHoldsTheOthers)
{
  EXPECT_EQ(EarliestHead({Queued(40), DomainHead{}}, kNow, kSilence), std::nullopt);
}

TEST(RenderBarrier, ADomainSilentPastTheLimitNoLongerHoldsTheOthers)
{
  EXPECT_EQ(EarliestHead({Queued(40), Drained(seconds(31)), Queued(50)}, kNow, kSilence), milliseconds(40));
}

TEST(RenderBarrier, ASilentDomainRejoinsWithItsNextPacket)
{
  EXPECT_EQ(EarliestHead({Queued(40), Queued(10, seconds(0))}, kNow, kSilence), milliseconds(10));
}

TEST(RenderBarrier, NothingIsReadyWhenEveryDomainIsSilent)
{
  EXPECT_EQ(EarliestHead({Drained(seconds(40)), Drained(seconds(50))}, kNow, kSilence), std::nullopt);
}
