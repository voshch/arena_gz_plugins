#include <chrono>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "arena_gz_plugins/RenderBarrier.hh"

using arena_gz_plugins::Barrier;
using arena_gz_plugins::Newest;
using arena_gz_plugins::DomainHead;
using arena_gz_plugins::EarliestHead;
using arena_gz_plugins::Skip;
using std::chrono::milliseconds;
using std::chrono::seconds;
using std::chrono::steady_clock;

namespace
{
const steady_clock::time_point kNow{seconds(1000)};
const auto kSilence = seconds(30);
const auto kWorld = milliseconds(10);

DomainHead Queued(int _stamp_ms, seconds _ago = seconds(0))
{
  return DomainHead{milliseconds(_stamp_ms), milliseconds(_stamp_ms), kNow - _ago};
}

DomainHead Drained(seconds _ago, int _last_ms = 10)
{
  return DomainHead{std::nullopt, milliseconds(_last_ms), kNow - _ago};
}

Barrier Decide(const std::vector<DomainHead> & _heads, std::optional<steady_clock::time_point> _started = kNow - seconds(60))
{
  return EarliestHead(_heads, kWorld, kNow, kSilence, _started);
}
}  // namespace

TEST(RenderBarrier, StepsToTheEarliestHeadOnceEveryDomainHoldsAPacket)
{
  EXPECT_EQ(Decide({Queued(40), Queued(20), Queued(60)}).target, milliseconds(20));
}

TEST(RenderBarrier, ADrainedLiveDomainAtTheWorldClockHoldsTheOthers)
{
  EXPECT_EQ(Decide({Queued(40), Drained(seconds(29))}).target, std::nullopt);
}

TEST(RenderBarrier, ADomainThatHasNotPublishedHoldsTheOthersUntilTheSilenceAfterTheFirstPacket)
{
  EXPECT_EQ(Decide({Queued(40), DomainHead{}}, kNow - seconds(29)).target, std::nullopt);
  const auto barrier = Decide({Queued(40), DomainHead{}}, kNow - seconds(31));
  EXPECT_EQ(barrier.target, milliseconds(40));
  EXPECT_EQ(barrier.skipped, (std::vector<Skip>{Skip::kNone, Skip::kSilent}));
}

TEST(RenderBarrier, NoDomainIsSilentBeforeAnyHasPublished)
{
  EXPECT_EQ(Decide({DomainHead{}, DomainHead{}}, std::nullopt).skipped, (std::vector<Skip>{Skip::kNone, Skip::kNone}));
}

TEST(RenderBarrier, ADomainSilentPastTheLimitNoLongerHoldsTheOthers)
{
  EXPECT_EQ(Decide({Queued(40), Drained(seconds(31)), Queued(50)}).target, milliseconds(40));
}

TEST(RenderBarrier, ASilentDomainRejoinsWithItsNextPacket)
{
  EXPECT_EQ(Decide({Queued(40), Queued(15, seconds(0))}).target, milliseconds(15));
}

TEST(RenderBarrier, NothingIsReadyWhenEveryDomainIsSilent)
{
  EXPECT_EQ(Decide({Drained(seconds(40)), Drained(seconds(50))}).target, std::nullopt);
}

TEST(RenderBarrier, ADomainBehindALeadingOneIsMovedOntoTheWorldClockAndJoinsWithItsNextPacket)
{
  const auto barrier = Decide({Queued(40), Drained(seconds(0), 4)});
  EXPECT_EQ(barrier.target, std::nullopt);
  EXPECT_EQ(barrier.offsets, (std::vector<steady_clock::duration>{milliseconds(0), milliseconds(6)}));
  DomainHead next{milliseconds(24), milliseconds(24), kNow, barrier.offsets[1]};
  EXPECT_EQ(Decide({Queued(40), next}).target, milliseconds(30));
}

TEST(RenderBarrier, ALoneDomainBehindTheWorldClockStepsTheWorldWithItsNextPacket)
{
  const auto barrier = EarliestHead({Drained(seconds(0), 40)}, seconds(500), kNow, kSilence, kNow - seconds(60));
  EXPECT_EQ(barrier.target, std::nullopt);
  EXPECT_EQ(barrier.offsets, (std::vector<steady_clock::duration>{seconds(500) - milliseconds(40)}));
  DomainHead next{milliseconds(50), milliseconds(50), kNow, barrier.offsets[0]};
  EXPECT_EQ(EarliestHead({next}, seconds(500), kNow, kSilence, kNow - seconds(60)).target, seconds(500) + milliseconds(10));
}

TEST(RenderBarrier, TheLastDomainBehindAfterTheOthersWentSilentStepsTheWorld)
{
  const auto barrier = Decide({Drained(seconds(40)), Drained(seconds(0), 4)});
  EXPECT_EQ(barrier.skipped, (std::vector<Skip>{Skip::kSilent, Skip::kNone}));
  EXPECT_EQ(barrier.target, std::nullopt);
  EXPECT_EQ(barrier.offsets, (std::vector<steady_clock::duration>{milliseconds(0), milliseconds(6)}));
}

TEST(RenderBarrier, ARebasedDomainThatRestartsAgainIsRebasedAgain)
{
  const auto barrier = Decide({DomainHead{std::nullopt, milliseconds(1), kNow, milliseconds(6)}});
  EXPECT_EQ(barrier.offsets, (std::vector<steady_clock::duration>{milliseconds(9)}));
}

TEST(RenderBarrier, ADomainThatCaughtUpHoldsTheOthersAgain)
{
  EXPECT_EQ(Decide({Queued(40), Drained(seconds(0), 10)}).skipped, (std::vector<Skip>{Skip::kNone, Skip::kNone}));
}

TEST(RenderBarrier, AnotherEnvsLatePacketDoesNotMoveItsDomain)
{
  const DomainHead head{std::nullopt, Newest(milliseconds(10), milliseconds(4)), kNow};
  EXPECT_EQ(Decide({head}).offsets, (std::vector<steady_clock::duration>{milliseconds(0)}));
}

TEST(RenderBarrier, ARestartedRuntimeMovesItsDomain)
{
  EXPECT_EQ(Newest(seconds(40), milliseconds(4)), milliseconds(4));
  EXPECT_EQ(Newest(std::nullopt, milliseconds(4)), milliseconds(4));
}
