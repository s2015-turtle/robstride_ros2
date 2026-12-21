#pragma once

#include <array>
#include <optional>
#include <string>

#include "robstride_driver/joint_data.hpp"

namespace robstride_driver::modes
{

// Fixed storage keeps mode selection and the periodic command path allocation-free.
struct Setting
{
  uint16_t index;
  double value;
};

struct ParameterSetup
{
  uint16_t target;
  std::array<std::optional<Setting>, 2> before_enable{};
  std::array<std::optional<Setting>, 2> after_enable{};
};

bool positive_float(double value) noexcept;
bool valid_position(const JointData & joint) noexcept;
ParameterSetup position_setup(const JointData & joint) noexcept;
ParameterSetup velocity_setup(const JointData & joint) noexcept;
ParameterSetup current_setup() noexcept;
std::optional<ParameterSetup> parameter_setup(const JointData & joint) noexcept;

std::optional<double> position_target(const JointData & joint) noexcept;
std::optional<double> velocity_target(const JointData & joint) noexcept;
std::optional<double> current_target(const JointData & joint) noexcept;
std::optional<Frame> mit_target(const JointData & joint, std::string & rejection);
Frame neutral_mit(const JointData & joint);
void record_position(
  JointData & joint, const ParameterResponse & response,
  std::chrono::steady_clock::time_point received_at) noexcept;

}  // namespace robstride_driver::modes
