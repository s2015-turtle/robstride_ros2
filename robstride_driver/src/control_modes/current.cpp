#include "modes.hpp"

namespace robstride_driver
{
namespace modes
{

ParameterSetup current_setup() noexcept
{
  return ParameterSetup{kIndexIqRef};
}

std::optional<double> current_target(const JointData & joint) noexcept
{
  if (!joint.claimed.current) {return 0.0;}
  // Iq is in amperes, independent of the external gear ratio.
  const double current = joint.direction * joint.command.current;
  if (std::abs(current) > joint.current_limit) {return std::nullopt;}
  return current;
}

}  // namespace modes

}  // namespace robstride_driver
