#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace arena_gz_plugins
{

/// Move the header stamp of a CDR serialized message that starts with a std_msgs/Header back by _offset, not below zero. False if the buffer is too short.
inline bool ShiftStamp(std::uint8_t * _data, std::size_t _size, std::chrono::nanoseconds _offset)
{
  constexpr std::size_t kSec = 4;
  constexpr std::size_t kNanosec = 8;
  if (_size < kNanosec + 4)
    return false;
  const bool little = (_data[1] & 1) != 0;
  const auto read = [&](std::size_t _at) {
    std::uint32_t value = 0;
    for (std::size_t i = 0; i < 4; ++i)
      value |= std::uint32_t{_data[_at + (little ? i : 3 - i)]} << (8 * i);
    return value;
  };
  const auto write = [&](std::size_t _at, std::uint32_t _value) {
    for (std::size_t i = 0; i < 4; ++i)
      _data[_at + (little ? i : 3 - i)] = static_cast<std::uint8_t>(_value >> (8 * i));
  };
  const std::int64_t stamp = std::int64_t{static_cast<std::int32_t>(read(kSec))} * 1000000000 + read(kNanosec);
  const std::int64_t shifted = stamp > _offset.count() ? stamp - _offset.count() : 0;
  write(kSec, static_cast<std::uint32_t>(shifted / 1000000000));
  write(kNanosec, static_cast<std::uint32_t>(shifted % 1000000000));
  return true;
}

}  // namespace arena_gz_plugins
