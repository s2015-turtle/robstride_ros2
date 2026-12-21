#include "modes.hpp"

namespace robstride_driver
{
namespace modes
{

Frame neutral_mit(const JointData & joint)
{
  return make_motion_command(joint.can_id, joint.limits, 0.0, 0.0, 0.0, 0.0, 0.0);
}

std::optional<Frame> mit_target(const JointData & joint, std::string & rejection)
{
  const auto reject = [&](const char * name, double value, double minimum, double maximum) {
      rejection = "Joint '" + joint.name + "': " + name + " command " +
        std::to_string(value) + " is outside [" + std::to_string(minimum) + ", " +
        std::to_string(maximum) + "]";
    };
  if (joint.claimed.position &&
    !joint.command_limits.contains_position(joint.command.position))
  {
    reject("position", joint.command.position, joint.command_limits.position_min,
      joint.command_limits.position_max);
    return std::nullopt;
  }
  if (joint.claimed.velocity &&
    !joint.command_limits.contains_velocity(joint.command.velocity))
  {
    reject("velocity", joint.command.velocity, joint.command_limits.velocity_min,
      joint.command_limits.velocity_max);
    return std::nullopt;
  }
  if (joint.claimed.effort && !joint.command_limits.contains_effort(joint.command.effort)) {
    reject("effort", joint.command.effort, joint.command_limits.effort_min,
      joint.command_limits.effort_max);
    return std::nullopt;
  }
  // An unclaimed position interface has no position target; kp=0 makes this neutral.
  const auto checked_position = joint.claimed.position ?
    joint.checked_joint_to_motor_position(joint.command.position) : std::optional<double>{0.0};
  const double motor_position = checked_position.value_or(
    std::numeric_limits<double>::quiet_NaN());
  const double motor_velocity =
    joint.claimed.velocity ? joint.direction * joint.command.velocity * joint.gear_ratio : 0.0;
  const double motor_effort =
    joint.claimed.effort ? joint.joint_to_motor_effort(joint.command.effort) : 0.0;
  if (!checked_position)
  {
    reject("motor position", motor_position, joint.limits.position_min,
      joint.limits.position_max);
    return std::nullopt;
  }
  if (!std::isfinite(motor_velocity) || motor_velocity < joint.limits.velocity_min ||
    motor_velocity > joint.limits.velocity_max)
  {
    reject("motor velocity", motor_velocity, joint.limits.velocity_min,
      joint.limits.velocity_max);
    return std::nullopt;
  }
  if (!std::isfinite(motor_effort) || motor_effort < joint.limits.effort_min ||
    motor_effort > joint.limits.effort_max || motor_effort < joint.limits.effort_wire_min ||
    motor_effort > joint.limits.effort_wire_max)
  {
    reject("motor effort", motor_effort,
      std::max(joint.limits.effort_min, joint.limits.effort_wire_min),
      std::min(joint.limits.effort_max, joint.limits.effort_wire_max));
    return std::nullopt;
  }
  const double kp = joint.claimed.position ? joint.kp : 0.0;
  const double kd = (joint.claimed.position || joint.claimed.velocity) ? joint.kd : 0.0;
  return make_motion_command(
    joint.can_id, joint.limits, motor_position, motor_velocity, motor_effort, kp, kd);
}

}  // namespace modes

}  // namespace robstride_driver
