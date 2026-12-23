#pragma once

#include <chrono>
#include <optional>
#include <vector>

namespace arena_gz_plugins
{

/// One ROS domain's queue: its first packet ahead of the world clock, its newest stamp and the wall time its last packet arrived, each empty until it exists, and the offset from its stamps to the world clock.
struct DomainHead
{
  std::optional<std::chrono::steady_clock::duration> stamp;
  std::optional<std::chrono::steady_clock::duration> last;
  std::optional<std::chrono::steady_clock::time_point> arrived;
  std::chrono::steady_clock::duration offset{0};
};

/// How far the packets of one runtime's envs may arrive out of order, an older stamp is a restarted runtime.
constexpr std::chrono::steady_clock::duration kReorder = std::chrono::seconds(1);

/// The newest stamp of a domain once a packet stamped _stamp has arrived after _last.
inline std::chrono::steady_clock::duration Newest(
  const std::optional<std::chrono::steady_clock::duration> & _last,
  std::chrono::steady_clock::duration _stamp)
{
  return _last && _stamp < *_last && *_last - _stamp < kReorder ? *_last : _stamp;
}

/// Why a domain does not hold the others back.
enum class Skip { kNone, kSilent };

/// The world time to step to, empty while a domain holds the others back, each domain's reason not to hold them and its offset from now on.
struct Barrier
{
  std::optional<std::chrono::steady_clock::duration> target;
  std::vector<Skip> skipped;
  std::vector<std::chrono::steady_clock::duration> offsets;
};

/// The earliest head once every domain holds one, all in world time. A domain whose newest stamp is before _passed is moved onto _passed and holds the others until its next packet. A domain silent for longer than _silence does not hold the others, and a domain that has not published is silent from _started, the first packet of any domain.
inline Barrier EarliestHead(
  const std::vector<DomainHead> & _heads,
  std::chrono::steady_clock::duration _passed,
  std::chrono::steady_clock::time_point _now,
  std::chrono::steady_clock::duration _silence,
  std::optional<std::chrono::steady_clock::time_point> _started)
{
  Barrier barrier{std::nullopt, std::vector<Skip>(_heads.size(), Skip::kNone), {}};
  barrier.offsets.reserve(_heads.size());
  bool held = false;
  for (std::size_t i = 0; i < _heads.size(); ++i) {
    const auto & head = _heads[i];
    barrier.offsets.push_back(head.offset);
    if (head.stamp) {
      if (!barrier.target || *head.stamp + head.offset < *barrier.target)
        barrier.target = *head.stamp + head.offset;
      continue;
    }
    if (head.last && *head.last + head.offset < _passed) {
      barrier.offsets[i] = _passed - *head.last;
      held = true;
      continue;
    }
    const auto since = head.arrived ? head.arrived : _started;
    if (since && _now - *since > _silence)
      barrier.skipped[i] = Skip::kSilent;
    else
      held = true;
  }
  if (held)
    barrier.target.reset();
  return barrier;
}

}  // namespace arena_gz_plugins
