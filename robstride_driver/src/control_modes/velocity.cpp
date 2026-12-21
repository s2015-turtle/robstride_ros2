#include "modes.hpp"

namespace robstride_driver
{
namespace modes
{

ParameterSetup velocity_setup(const JointData & joint) noexcept
{
  ParameterSetup setup{kIndexSpdRef};
  setup.before_enable[0] = Setting{kIndexLimitCur, joint.current_limit};
  setup.after_enable[0] = Setting{kIndexAccRad, joint.acceleration};
  return setup;
}

std::optional<double> velocity_target(const JointData & joint) noexcept
{
  if (!joint.claimed.velocity) {return 0.0;}
  const double speed = joint.direction * joint.command.velocity * joint.gear_ratio;
  if (!joint.command_limits.contains_velocity(joint.command.velocity) ||
    speed < joint.limits.velocity_min || speed > joint.limits.velocity_max)
  {
    return std::nullopt;
  }
  return speed;
}

}  // namespace modes

}  // namespace robstride_driver
