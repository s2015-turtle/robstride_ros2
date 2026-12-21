#include "modes.hpp"

namespace robstride_driver
{

std::optional<double> JointData::checked_joint_to_motor_position(
  double position) const noexcept
{
  if (position_mode()) {
    const double motor = direction * (position - position_offset) * gear_ratio;
    if (!std::isfinite(motor) || std::abs(motor) > std::numeric_limits<float>::max()) {
      return std::nullopt;
    }
    return motor;
  }
  const auto range = joint_position_range();
  if (!range || !std::isfinite(position) ||
    position < range->first || position > range->second)
  {
    return std::nullopt;
  }
  const double motor_position = direction * (position - position_offset) * gear_ratio;
  if (!motor_position_within_roundoff(motor_position)) {return std::nullopt;}
  return std::clamp(motor_position, limits.position_min, limits.position_max);
}

namespace modes
{

bool valid_position(const JointData & joint) noexcept
{
  return positive_float(joint.speed_limit) && joint.speed_limit <= joint.limits.velocity_max &&
         (joint.run_mode != RunMode::Pp || positive_float(joint.acceleration)) &&
         joint.checked_joint_to_motor_position(joint.command_limits.position_min) &&
         joint.checked_joint_to_motor_position(joint.command_limits.position_max);
}

ParameterSetup position_setup(const JointData & joint) noexcept
{
  ParameterSetup setup{kIndexLocRef};
  setup.before_enable[0] = Setting{kIndexLimitCur, joint.current_limit};
  if (joint.run_mode == RunMode::Csp) {
    setup.before_enable[1] = Setting{kIndexLimitSpd, joint.speed_limit};
  } else {
    setup.after_enable[0] = Setting{kIndexVelMax, joint.speed_limit};
    setup.after_enable[1] = Setting{kIndexAccSet, joint.acceleration};
  }
  return setup;
}

std::optional<double> position_target(const JointData & joint) noexcept
{
  const double position = joint.claimed.position ? joint.command.position : joint.hold_position;
  if (!joint.command_limits.contains_position(position)) {return std::nullopt;}
  return joint.checked_joint_to_motor_position(position);
}

void record_position(
  JointData & joint, const ParameterResponse & response,
  std::chrono::steady_clock::time_point received_at) noexcept
{
  if (!joint.position_mode() || response.index != kIndexMechPos) {return;}
  joint.feedback.position = joint.direction * parameter_response_float(response) /
    joint.gear_ratio + joint.position_offset;
  joint.position_received_at = received_at;
}

}  // namespace modes

}  // namespace robstride_driver
