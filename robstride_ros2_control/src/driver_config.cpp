#include "robstride_ros2_control/driver_config.hpp"
#include "robstride_driver/motor_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>

namespace robstride_ros2_control
{
using robstride_driver::DriverConfiguration;
using robstride_driver::JointData;
using robstride_driver::Limits;
using robstride_driver::RunMode;
namespace
{
std::string trimmed(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t\r\n\f\v");
  if (first == std::string::npos) {return {};}
  return text.substr(first, text.find_last_not_of(" \t\r\n\f\v") - first + 1);
}

double parse_number(const std::string & text, const char * key)
{
  try {
    const auto value_text = trimmed(text);
    size_t consumed = 0;
    const double value = std::stod(value_text, &consumed);
    if (consumed != value_text.size() || !std::isfinite(value)) {
      throw std::invalid_argument("not a finite number");
    }
    return value;
  } catch (const std::exception &) {
    throw std::runtime_error(std::string(key) + " must be a complete finite number");
  }
}

uint64_t parse_integer(
  const std::string & text, const char * key, uint64_t minimum, uint64_t maximum,
  int base = 10)
{
  try {
    const auto value_text = trimmed(text);
    if (value_text.empty() || value_text.front() == '-') {
      throw std::invalid_argument("negative or empty integer");
    }
    size_t consumed = 0;
    const auto value = std::stoull(value_text, &consumed, base);
    if (consumed != value_text.size() || value < minimum || value > maximum) {
      throw std::out_of_range("integer outside supported range");
    }
    return value;
  } catch (const std::exception &) {
    throw std::runtime_error(
            std::string(key) + " must be a complete integer in " +
            std::to_string(minimum) + ".." + std::to_string(maximum));
  }
}

const std::string & required_value(
  const std::unordered_map<std::string, std::string> & parameters, const char * key)
{
  const auto it = parameters.find(key);
  if (it == parameters.end()) {
    throw std::runtime_error(std::string("missing parameter '") + key + "'");
  }
  return it->second;
}

double required_number(
  const std::unordered_map<std::string, std::string> & parameters, const char * key)
{
  return parse_number(required_value(parameters, key), key);
}

double number_or_parameter(
  const std::unordered_map<std::string, std::string> & parameters,
  const char * preferred_key, const char * default_key)
{
  return parameters.count(preferred_key) ?
         required_number(parameters, preferred_key) : required_number(parameters, default_key);
}

double number_or_value(
  const std::unordered_map<std::string, std::string> & parameters,
  const char * key, double default_value)
{
  const auto it = parameters.find(key);
  return it == parameters.end() ? default_value : parse_number(it->second, key);
}

std::pair<double, double> ordered_range(double first, double second)
{
  return {std::min(first, second), std::max(first, second)};
}

bool contains_range(double outer_min, double outer_max, double inner_min, double inner_max)
{
  const double tolerance = 1e-12 * std::max(
    {1.0, std::abs(outer_min), std::abs(outer_max), std::abs(inner_min), std::abs(inner_max)});
  return inner_min >= outer_min - tolerance && inner_max <= outer_max + tolerance;
}

std::string hardware_parameter_or(
  const hardware_interface::HardwareInfo & info, const std::string & key,
  const std::string & default_value)
{
  const auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? default_value : it->second;
}

bool parse_bool(const std::string & value)
{
  if (value == "true" || value == "1") {return true;}
  if (value == "false" || value == "0") {return false;}
  throw std::runtime_error("boolean parameter must be true, false, 1, or 0; got '" + value + "'");
}

bool is_blank(const std::string & value)
{
  return value.find_first_not_of(" \t\r\n") == std::string::npos;
}

JointData parse_joint(const hardware_interface::ComponentInfo & info)
{
  try {
    JointData joint;
    joint.name = info.name;
    joint.feedback = joint.state;
    joint.can_id = static_cast<uint8_t>(parse_integer(
        required_value(info.parameters, "can_id"), "can_id", 1, 255, 0));
    const auto model = info.parameters.find("model");
    if (model != info.parameters.end() && model->second != "custom") {
      joint.limits = robstride_driver::motor_profile(model->second);
      const std::pair<const char *, double> expected[] = {
        {"position_min", joint.limits.position_min},
        {"position_max", joint.limits.position_max},
        {"velocity_min", joint.limits.velocity_min},
        {"velocity_max", joint.limits.velocity_max},
        {"effort_min", joint.limits.effort_min},
        {"effort_max", joint.limits.effort_max},
        {"effort_wire_min", joint.limits.effort_wire_min},
        {"effort_wire_max", joint.limits.effort_wire_max},
        {"kp_max", joint.limits.kp_max}, {"kd_max", joint.limits.kd_max}};
      for (const auto & entry : expected) {
        if (info.parameters.count(entry.first)) {
          const double value = required_number(info.parameters, entry.first);
          if (value != entry.second) {
            throw std::runtime_error(
                    std::string(entry.first) + " conflicts with model '" + model->second + "'");
          }
        }
      }
    } else {
      joint.limits = Limits{
        required_number(info.parameters, "position_min"),
        required_number(info.parameters, "position_max"),
        required_number(info.parameters, "velocity_min"),
        required_number(info.parameters, "velocity_max"),
        required_number(info.parameters, "effort_min"),
        required_number(info.parameters, "effort_max"),
        number_or_parameter(info.parameters, "effort_wire_min", "effort_min"),
        number_or_parameter(info.parameters, "effort_wire_max", "effort_max"),
        required_number(info.parameters, "kp_max"), required_number(info.parameters, "kd_max")};
    }
    const auto mode = info.parameters.find("control_mode");
    if (mode != info.parameters.end()) {
      const auto & value = mode->second;
      if (value == "pp") {joint.run_mode = RunMode::Pp;}
      else if (value == "csp") {joint.run_mode = RunMode::Csp;}
      else if (value == "velocity") {joint.run_mode = RunMode::Velocity;}
      else if (value == "current") {joint.run_mode = RunMode::Current;}
      else if (value != "mit") {throw std::runtime_error("unknown control_mode: " + value);}
    }
    if (joint.run_mode == RunMode::Mit) {
      joint.kp = required_number(info.parameters, "kp");
      joint.kd = required_number(info.parameters, "kd");
    } else {
      joint.current_limit = required_number(info.parameters, "limit_cur");
      if (model != info.parameters.end() &&
        (model->second == "EL05" || model->second == "EduLite05") && joint.current_limit > 11.0)
      {
        throw std::runtime_error("EL05 limit_cur exceeds 11 A");
      }
      if (joint.position_mode()) {
        joint.speed_limit = required_number(
          info.parameters, joint.run_mode == RunMode::Pp ? "vel_max" : "limit_spd");
      }
      if (joint.run_mode == RunMode::Velocity || joint.run_mode == RunMode::Pp) {
        joint.acceleration = required_number(
          info.parameters, joint.run_mode == RunMode::Pp ? "acc_set" : "acc_rad");
      }
    }
    joint.can_timeout_ticks = static_cast<uint32_t>(parse_integer(
        required_value(info.parameters, "can_timeout_ticks"), "can_timeout_ticks",
        1, std::numeric_limits<uint32_t>::max(), 0));
    joint.direction = number_or_value(info.parameters, "direction", 1.0);
    joint.gear_ratio = number_or_value(info.parameters, "gear_ratio", 1.0);
    joint.position_offset = number_or_value(info.parameters, "position_offset", 0.0);
    if (joint.direction != 1.0 && joint.direction != -1.0) {
      throw std::runtime_error("direction must be 1 or -1");
    }
    if (!(joint.gear_ratio > 0.0) || !std::isfinite(joint.gear_ratio)) {
      throw std::runtime_error("gear_ratio must be finite and positive");
    }
    if (!std::isfinite(joint.position_offset)) {
      throw std::runtime_error("position_offset must be finite");
    }
    if (!std::isfinite(joint.limits.position_min) ||
      !std::isfinite(joint.limits.position_max) ||
      !std::isfinite(joint.limits.velocity_min) ||
      !std::isfinite(joint.limits.velocity_max) ||
      !std::isfinite(joint.limits.effort_min) ||
      !std::isfinite(joint.limits.effort_max) ||
      !std::isfinite(joint.limits.effort_wire_min) ||
      !std::isfinite(joint.limits.effort_wire_max) ||
      !std::isfinite(joint.limits.kp_max) || !std::isfinite(joint.limits.kd_max) ||
      !std::isfinite(joint.kp) || !std::isfinite(joint.kd) ||
      !(joint.limits.position_min < joint.limits.position_max) ||
      !(joint.limits.velocity_min < joint.limits.velocity_max) ||
      !(joint.limits.effort_min < joint.limits.effort_max) ||
      !(joint.limits.effort_wire_min < joint.limits.effort_wire_max) ||
      joint.limits.kp_max <= 0.0 || joint.limits.kd_max <= 0.0 ||
      joint.kp < 0.0 || joint.kp > joint.limits.kp_max ||
      joint.kd < 0.0 || joint.kd > joint.limits.kd_max)
    {
      throw std::runtime_error("invalid limits or gains");
    }

    const auto position_range = joint.joint_position_range();
    if (!position_range) {
      throw std::runtime_error("position transform must produce a finite, ordered joint range");
    }
    const auto default_position = *position_range;
    const auto default_velocity = ordered_range(
      joint.direction * (joint.limits.velocity_min / joint.gear_ratio),
      joint.direction * (joint.limits.velocity_max / joint.gear_ratio));
    const auto default_effort = ordered_range(
      joint.motor_to_joint_effort(joint.limits.effort_min),
      joint.motor_to_joint_effort(joint.limits.effort_max));
    joint.command_limits = robstride_driver::CommandLimits{
      number_or_value(info.parameters, "command_position_min", default_position.first),
      number_or_value(info.parameters, "command_position_max", default_position.second),
      number_or_value(info.parameters, "command_velocity_min", default_velocity.first),
      number_or_value(info.parameters, "command_velocity_max", default_velocity.second),
      number_or_value(info.parameters, "command_effort_min", default_effort.first),
      number_or_value(info.parameters, "command_effort_max", default_effort.second)};

    if (const auto * range = joint.invalid_neutral_range()) {
      throw std::runtime_error(std::string(range) + " must be finite, ordered, and include zero");
    }
    const auto & command = joint.command_limits;
    if (!std::isfinite(command.position_min) || !std::isfinite(command.position_max) ||
      !std::isfinite(command.velocity_min) || !std::isfinite(command.velocity_max) ||
      !std::isfinite(command.effort_min) || !std::isfinite(command.effort_max) ||
      !(command.position_min < command.position_max) ||
      !(command.velocity_min < command.velocity_max) ||
      !(command.effort_min < command.effort_max))
    {
      throw std::runtime_error("command limits must be finite and ordered");
    }

    const auto motor_velocity = ordered_range(
      joint.direction * command.velocity_min * joint.gear_ratio,
      joint.direction * command.velocity_max * joint.gear_ratio);
    const auto motor_effort = ordered_range(
      joint.joint_to_motor_effort(command.effort_min),
      joint.joint_to_motor_effort(command.effort_max));
    if (!joint.checked_joint_to_motor_position(command.position_min) ||
      !joint.checked_joint_to_motor_position(command.position_max) ||
      !contains_range(
        joint.limits.velocity_min, joint.limits.velocity_max,
        motor_velocity.first, motor_velocity.second) ||
      !contains_range(
        joint.limits.effort_min, joint.limits.effort_max,
        motor_effort.first, motor_effort.second) ||
      !contains_range(
        joint.limits.effort_wire_min, joint.limits.effort_wire_max,
        motor_effort.first, motor_effort.second))
    {
      throw std::runtime_error("command limits must remain within their CAN wire ranges");
    }

    if (!joint.valid_run_mode()) {
      throw std::runtime_error("invalid current, speed or acceleration limit for control_mode");
    }
    std::set<std::string> expected_commands{
      hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
      hardware_interface::HW_IF_EFFORT};
    if (joint.position_mode()) {expected_commands = {"position"};}
    if (joint.run_mode == RunMode::Velocity) {expected_commands = {"velocity"};}
    if (joint.run_mode == RunMode::Current) {expected_commands = {"current"};}
    std::set<std::string> actual_commands;
    for (const auto & interface : info.command_interfaces) {
      if (!interface.data_type.empty() && interface.data_type != "double") {
        throw std::runtime_error("command interface '" + interface.name + "' must use double data");
      }
      actual_commands.insert(interface.name);
    }
    if (actual_commands != expected_commands || info.command_interfaces.size() != expected_commands.size()) {
      if (joint.run_mode != RunMode::Mit) {
        throw std::runtime_error("control_mode requires only " + *expected_commands.begin());
      }
      throw std::runtime_error("command interfaces must be position, velocity and effort");
    }

    const std::set<std::string> required_states{
      hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
      hardware_interface::HW_IF_EFFORT};
    const std::set<std::string> allowed_states{
      hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
      hardware_interface::HW_IF_EFFORT, "temperature", "fault"};
    std::set<std::string> actual_states;
    for (const auto & interface : info.state_interfaces) {
      if (!interface.data_type.empty() && interface.data_type != "double") {
        throw std::runtime_error("state interface '" + interface.name + "' must use double data");
      }
      actual_states.insert(interface.name);
    }
    if (!std::includes(
        actual_states.begin(), actual_states.end(), required_states.begin(), required_states.end()) ||
      !std::includes(
        allowed_states.begin(), allowed_states.end(), actual_states.begin(), actual_states.end()) ||
      actual_states.size() != info.state_interfaces.size())
    {
      throw std::runtime_error("state interfaces must include position, velocity and effort");
    }
    joint.exports_temperature = actual_states.count("temperature") != 0;
    joint.exports_fault = actual_states.count("fault") != 0;
    return joint;
  } catch (const std::exception & error) {
    throw std::runtime_error("Joint '" + info.name + "': " + error.what());
  }
}
}  // namespace

DriverConfiguration parse_driver_configuration(const hardware_interface::HardwareInfo & info)
try
{
  DriverConfiguration configuration;
  auto & settings = configuration.settings;
  const auto host_can_id = parse_integer(
    hardware_parameter_or(info, "host_can_id", "253"), "host_can_id", 0, 255, 0);
  settings.host_id = static_cast<uint8_t>(host_can_id);
  settings.transport.node_name = info.name + "_can_transport";
  settings.transport.transmit_topic = hardware_parameter_or(info, "can_tx_topic", "to_can_bus");
  settings.transport.receive_topic = hardware_parameter_or(info, "can_rx_topic", "from_can_bus");
  if (is_blank(settings.transport.transmit_topic) || is_blank(settings.transport.receive_topic)) {
    throw std::runtime_error("CAN transmit and receive topic names must not be empty");
  }

  settings.transport.receive_qos_depth = static_cast<size_t>(parse_integer(
      hardware_parameter_or(info, "can_rx_qos_depth", "32"), "can_rx_qos_depth", 1, 4096));

  const auto integer = [&info](const char * key, const char * fallback, uint64_t minimum = 1) {
      return static_cast<int>(parse_integer(
          hardware_parameter_or(info, key, fallback), key, minimum,
          std::numeric_limits<int>::max()));
    };

  settings.feedback_timeout = std::chrono::milliseconds(
    integer("feedback_timeout_ms", "3000"));
  settings.fail_on_feedback_timeout = parse_bool(
    hardware_parameter_or(info, "fail_on_feedback_timeout", "true"));
  settings.transmit_failure_timeout = std::chrono::milliseconds(
    integer("transmit_failure_timeout_ms", "1000"));
  settings.recovery_timeout = std::chrono::milliseconds(
    integer("run_mode_recovery_timeout_ms", "500"));
  settings.recovery_retry_interval = std::chrono::milliseconds(
    integer("run_mode_recovery_retry_interval_ms", "100"));
  settings.clear_faults_on_start = parse_bool(
    hardware_parameter_or(info, "clear_faults_on_activate", "true"));
  settings.set_zero_on_start = parse_bool(
    hardware_parameter_or(info, "set_zero_on_activate", "false"));
  settings.stop_repetitions =
    integer("shutdown_stop_repetitions", "3");
  settings.stop_interval = std::chrono::milliseconds(
    integer("shutdown_stop_interval_ms", "20", 0));
  settings.stop_confirmation_timeout = std::chrono::milliseconds(
    integer("shutdown_confirmation_timeout_ms", "300", 0));
  settings.connection_timeout = std::chrono::milliseconds(
    integer("startup_connection_timeout_ms", "3000"));
  settings.startup_confirmation_timeout = std::chrono::milliseconds(
    integer("startup_confirmation_timeout_ms", "500"));
  settings.startup_retries = integer("startup_retries", "3");

  if (settings.recovery_retry_interval > settings.recovery_timeout) {
    throw std::runtime_error(
            "run_mode_recovery_retry_interval_ms must not exceed run_mode_recovery_timeout_ms");
  }

  if (info.joints.empty()) {throw std::runtime_error("at least one joint is required");}
  std::set<uint8_t> configured_can_ids;
  configuration.joints.reserve(info.joints.size());
  for (const auto & joint_info : info.joints) {
    auto joint = parse_joint(joint_info);
    if (settings.set_zero_on_start && joint.run_mode != RunMode::Mit) {
      throw std::runtime_error("set_zero_on_activate requires MIT mode on every joint");
    }
    if (!configured_can_ids.insert(joint.can_id).second) {
      throw std::runtime_error("duplicate can_id " + std::to_string(joint.can_id));
    }
    configuration.joints.push_back(std::move(joint));
  }
  settings.transport.motor_count = configuration.joints.size();
  return configuration;
} catch (const std::exception & error) {
  throw std::runtime_error("Hardware '" + info.name + "': " + error.what());
}

}  // namespace robstride_ros2_control
