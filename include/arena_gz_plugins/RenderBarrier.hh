#pragma once

#include <chrono>
#include <optional>
#include <vector>

namespace arena_gz_plugins
{

/// The head packet stamp of one ROS domain and the wall time its last packet arrived, both empty until it has published.
struct DomainHead
{
  std::optional<std::chrono::steady_clock::duration> stamp;
  std::optional<std::chrono::steady_clock::time_point> arrived;
};

/// The earliest head stamp once every domain holds a packet, a domain silent for longer than _silence after publishing does not hold the others back.
inline std::optional<std::chrono::steady_clock::duration> EarliestHead(
  const std::vector<DomainHead> & _heads,
  std::chrono::steady_clock::time_point _now,
  std::chrono::steady_clock::duration _silence)
{
  std::optional<std::chrono::steady_clock::duration> earliest;
  for (const auto & head : _heads) {
    if (!head.stamp) {
      if (head.arrived && _now - *head.arrived > _silence)
        continue;
      return std::nullopt;
    }
    if (!earliest || *head.stamp < *earliest)
      earliest = head.stamp;
  }
  return earliest;
}

}  // namespace arena_gz_plugins
