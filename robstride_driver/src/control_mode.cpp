#include "control_modes/modes.hpp"

namespace robstride_driver
{
namespace modes
{

bool positive_float(double value) noexcept
{
  return value >= std::numeric_limits<float>::min() &&
         value <= std::numeric_limits<float>::max();
}

std::optional<ParameterSetup> parameter_setup(const JointData & joint) noexcept
{
  switch (joint.run_mode) {
    case RunMode::Pp:
    case RunMode::Csp:
      return position_setup(joint);
    case RunMode::Velocity:
      return velocity_setup(joint);
    case RunMode::Current:
      return current_setup();
    case RunMode::Mit:
      return std::nullopt;
  }
  return std::nullopt;
}

}  // namespace modes

bool JointData::valid_run_mode() const noexcept
{
  if (!supports(claimed)) {return false;}
  if (run_mode == RunMode::Mit) {return true;}
  if (!joint_position_range() || !modes::positive_float(current_limit)) {return false;}
  switch (run_mode) {
    case RunMode::Pp:
    case RunMode::Csp:
      return modes::valid_position(*this);
    case RunMode::Velocity:
      return modes::positive_float(acceleration);
    case RunMode::Current:
      return true;
    default:
      return false;
  }
}

std::optional<Frame> JointData::parameter_target(uint8_t host_id) const noexcept
{
  if (!supports(claimed)) {return std::nullopt;}
  std::optional<double> value;
  switch (run_mode) {
    case RunMode::Pp:
    case RunMode::Csp:
      value = modes::position_target(*this);
      break;
    case RunMode::Velocity:
      value = modes::velocity_target(*this);
      break;
    case RunMode::Current:
      value = modes::current_target(*this);
      break;
    case RunMode::Mit:
      return std::nullopt;
  }
  if (!value || !std::isfinite(*value) || std::abs(*value) > std::numeric_limits<float>::max()) {
    return std::nullopt;
  }
  return make_parameter_target(can_id, host_id, run_mode, static_cast<float>(*value));
}

}  // namespace robstride_driver
