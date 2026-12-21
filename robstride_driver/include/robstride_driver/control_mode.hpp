#pragma once

#include <cstdint>

namespace robstride_driver
{

// Register 0x7005 selects control behavior. Feedback::mode reports lifecycle state.
enum class RunMode : uint8_t
{
  Mit = 0,
  Pp = 1,
  Velocity = 2,
  Current = 3,
  Csp = 5
};

struct ClaimedInterfaces
{
  bool position{false};
  bool velocity{false};
  bool effort{false};
  bool current{false};
};

constexpr bool is_position_mode(RunMode mode) noexcept
{
  return mode == RunMode::Csp || mode == RunMode::Pp;
}

constexpr ClaimedInterfaces available_commands(RunMode mode) noexcept
{
  const bool mit = mode == RunMode::Mit;
  return {mit || is_position_mode(mode), mit || mode == RunMode::Velocity, mit,
    mode == RunMode::Current};
}

}  // namespace robstride_driver
