#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "robstride_driver/control_mode.hpp"

namespace robstride_driver
{

struct Limits
{
  double position_min;
  double position_max;
  double velocity_min;
  double velocity_max;
  double effort_min;
  double effort_max;
  double effort_wire_min;
  double effort_wire_max;
  double kp_max;
  double kd_max;
};

struct Frame
{
  uint32_t id{0};
  std::array<uint8_t, 8> data{};
};

struct Feedback
{
  uint8_t motor_id{0};
  uint8_t mode{0};
  uint8_t fault_flags{0};
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
  double temperature{0.0};
};

struct ParameterResponse
{
  uint8_t motor_id{0};
  uint16_t index{0};
  uint32_t value{0};
};

constexpr uint8_t kTypeMotionControl = 1;
constexpr uint8_t kTypeFeedback = 2;
constexpr uint8_t kTypeEnable = 3;
constexpr uint8_t kTypeStop = 4;
constexpr uint8_t kTypeSetZero = 6;
constexpr uint8_t kTypeReadParameter = 17;
constexpr uint8_t kTypeWriteParameter = 18;
constexpr uint8_t kTypeSaveParameters = 22;
constexpr uint8_t kMotorModeReset = 0;
constexpr uint8_t kMotorModeRun = 2;

// Compatibility with the original CSP frame helper API.
constexpr uint8_t kMotorModeCsp = static_cast<uint8_t>(RunMode::Csp);
constexpr uint16_t kIndexRunMode = 0x7005;
constexpr uint16_t kIndexIqRef = 0x7006;
constexpr uint16_t kIndexSpdRef = 0x700A;
constexpr uint16_t kIndexLocRef = 0x7016;
constexpr uint16_t kIndexLimitSpd = 0x7017;
constexpr uint16_t kIndexLimitCur = 0x7018;
constexpr uint16_t kIndexMechPos = 0x7019;
constexpr uint16_t kIndexMechVel = 0x701B;
constexpr uint16_t kIndexVbus = 0x701C;
constexpr uint16_t kIndexLocKp = 0x701E;
constexpr uint16_t kIndexAccRad = 0x7022;
constexpr uint16_t kIndexVelMax = 0x7024;
constexpr uint16_t kIndexAccSet = 0x7025;
constexpr uint16_t kIndexCanTimeout = 0x7028;
constexpr uint16_t kIndexZeroSta = 0x7029;
constexpr uint16_t kIndexAddOffset = 0x702B;

uint16_t encode_u16(double value, double minimum, double maximum);
double decode_u16(uint16_t value, double minimum, double maximum);
Frame make_motion_command(
  uint8_t motor_id, const Limits & limits, double position, double velocity, double effort,
  double kp, double kd);
Frame make_enable(uint8_t motor_id, uint8_t host_id);
Frame make_stop(uint8_t motor_id, uint8_t host_id, bool clear_fault = false);
Frame make_set_zero(uint8_t motor_id, uint8_t host_id);
Frame make_write_run_mode(uint8_t motor_id, uint8_t host_id, RunMode mode);
// Type 18 motor-side targets in rad (PP/CSP), rad/s (velocity), or A (current).
// Callers enforce operating limits. MIT uses make_motion_command instead.
std::optional<Frame> make_parameter_target(
  uint8_t motor_id, uint8_t host_id, RunMode mode, float value);
Frame make_save_parameters(uint8_t motor_id, uint8_t host_id);
Frame make_read_parameter(uint8_t motor_id, uint8_t host_id, uint16_t index);
Frame make_write_u8(uint8_t motor_id, uint8_t host_id, uint16_t index, uint8_t value);
Frame make_write_u32(uint8_t motor_id, uint8_t host_id, uint16_t index, uint32_t value);
Frame make_write_float(uint8_t motor_id, uint8_t host_id, uint16_t index, float value);
uint32_t float_to_parameter_bits(float value);
float parameter_bits_to_float(uint32_t bits);
float parameter_response_float(const ParameterResponse & response);
std::optional<Feedback> decode_feedback(
  uint32_t id, const std::array<uint8_t, 8> & data, uint8_t dlc, bool is_extended,
  uint8_t expected_host_id, const Limits & limits);
std::optional<ParameterResponse> decode_parameter_response(
  uint32_t id, const std::array<uint8_t, 8> & data, uint8_t dlc, bool is_extended,
  uint8_t expected_host_id);

}  // namespace robstride_driver
