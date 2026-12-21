#include "support/mode_test.hpp"

using mode_test::configuration;
using mode_test::set_feedback;

TEST(CommandSafety, RejectsMissingStaleNonfiniteAndOutsideFeedback)
{
  rs::RobStrideDriver driver(rclcpp::get_logger("command_safety"));
  ASSERT_TRUE(driver.initialize(configuration()));
  const std::vector<rs::ClaimedInterfaces> position{{true, false, false}};
  std::string error;
  EXPECT_FALSE(driver.validate_command_modes(position, &error));
  EXPECT_NE(error.find("fresh feedback"), std::string::npos);
  set_feedback(driver, 2.0);
  EXPECT_FALSE(driver.validate_command_modes(position, &error));
  EXPECT_NE(error.find("command_position_min/max"), std::string::npos);
  EXPECT_FALSE(driver.apply_command_modes(position, &error));
  EXPECT_FALSE(driver.command_modes()[0].position);
  set_feedback(driver, std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(driver.apply_command_modes(position, &error));
  set_feedback(driver, 0.0);
  driver.joints()[0].feedback_status.timestamp -= 200ms;
  EXPECT_FALSE(driver.apply_command_modes(position, &error));
  EXPECT_FALSE(driver.command_modes()[0].position);
}

TEST(CommandSafety, UsesLatestFeedbackAndPreservesModeOnRevalidationFailure)
{
  rs::RobStrideDriver driver(rclcpp::get_logger("command_safety"));
  ASSERT_TRUE(driver.initialize(configuration()));
  const std::vector<rs::ClaimedInterfaces> position{{true, false, false}};
  set_feedback(driver, 0.0);
  EXPECT_TRUE(driver.validate_command_modes(position));
  set_feedback(driver, 1.1);
  EXPECT_FALSE(driver.apply_command_modes(position));
  EXPECT_FALSE(driver.command_modes()[0].position);
  set_feedback(driver, -1.0);
  EXPECT_TRUE(driver.apply_command_modes(position));
  EXPECT_DOUBLE_EQ(driver.joints()[0].command.position, -1.0);
  EXPECT_TRUE(driver.command_modes()[0].position);
  EXPECT_TRUE(driver.apply_command_modes({rs::ClaimedInterfaces{false, false, false}}));
  set_feedback(driver, 1.0);
  EXPECT_TRUE(driver.apply_command_modes(position));
  EXPECT_DOUBLE_EQ(driver.joints()[0].command.position, 1.0);
}

TEST(CommandSafety, PositionActivationAcceptsTransformedMotorBoundary)
{
  for (const double direction : {1.0, -1.0}) {
    for (const double offset : {1.0, -1.0}) {
      auto config = configuration();
      auto & joint = config.joints[0];
      joint.direction = direction;
      joint.gear_ratio = 10.0;
      joint.position_offset = offset;
      joint.limits.position_min = -12.566370614;
      joint.limits.position_max = 12.566370614;
      const auto range = joint.joint_position_range();
      ASSERT_TRUE(range);
      joint.command_limits.position_min = range->first;
      joint.command_limits.position_max = range->second;
      rs::RobStrideDriver driver(rclcpp::get_logger("command_safety"));
      ASSERT_TRUE(driver.initialize(config));
      for (const double endpoint : {range->first, range->second}) {
        ASSERT_TRUE(driver.apply_command_modes({rs::ClaimedInterfaces{}}));
        set_feedback(driver, endpoint);
        EXPECT_TRUE(driver.validate_command_modes({{true, false, false}}));
        EXPECT_TRUE(driver.apply_command_modes({{true, false, false}}));
        EXPECT_DOUBLE_EQ(driver.joints()[0].command.position, endpoint);
      }
    }
  }
}
