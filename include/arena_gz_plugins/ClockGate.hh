#pragma once

#include <chrono>
#include <optional>

namespace arena_gz_plugins
{

/// Picks the sim times that go out on /clock: the first one past each multiple of the period, the one sim is paused at and any earlier than the last one out.
class ClockGate
{
public:
  explicit ClockGate(std::chrono::nanoseconds _period)
  : period(_period)
  {
  }

  void SetPeriod(std::chrono::nanoseconds _period)
  {
    this->period = _period;
  }

  bool Due(std::chrono::nanoseconds _time, bool _paused)
  {
    if (this->sent == _time) {
      return false;
    }
    const bool due = !this->sent || _paused || _time < *this->sent ||
      this->period.count() <= 0 || _time / this->period > *this->sent / this->period;
    if (due) {
      this->sent = _time;
    }
    return due;
  }

private:
  std::chrono::nanoseconds period;
  std::optional<std::chrono::nanoseconds> sent;
};

}  // namespace arena_gz_plugins
