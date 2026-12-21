#pragma once

#include <chrono>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/logging.hpp>

#include "robstride_driver/driver.hpp"

namespace rs = robstride_driver;
using namespace std::chrono_literals;

namespace mode_test
{
inline rs::DriverConfiguration configuration()
{
  rs::DriverConfiguration config;
  config.settings.transport.node_name = "command_safety_test";
  config.settings.feedback_timeout = 100ms;
  rs::JointData joint;
  joint.name = "joint";
  joint.can_id = 1;
  joint.can_timeout_ticks = 4000;
  joint.limits = {-12.0, 12.0, -50.0, 50.0, -6.0, 6.0, -6.0, 6.0, 500.0, 5.0};
  joint.command_limits = {-1.0, 1.0, -10.0, 10.0, -3.0, 3.0};
  joint.direction = -1.0;
  joint.gear_ratio = 2.0;
  joint.position_offset = 0.25;
  config.joints.push_back(joint);
  return config;
}

inline void set_feedback(rs::RobStrideDriver & driver, double position)
{
  auto & joint = driver.joints().front();
  joint.feedback.position = position;
  joint.feedback_status.received = true;
  joint.feedback_status.timestamp = std::chrono::steady_clock::now();
}
}  // namespace mode_test
