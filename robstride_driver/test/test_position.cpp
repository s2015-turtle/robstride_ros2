#include "control_modes/modes.hpp"
#include "support/mode_test.hpp"

using mode_test::configuration;
using mode_test::set_feedback;

TEST(Position, PositionModesRequireFreshMultiTurnFeedbackAndHoldOnRelease)
{
  for (auto mode : {rs::RunMode::Pp, rs::RunMode::Csp}) {
    auto config = configuration();
    auto & params = config.joints[0];
    params.run_mode = mode;
    params.command_limits.position_min = -30;
    params.command_limits.position_max = 30;
    params.current_limit = 1;
    params.speed_limit = 2;
    params.acceleration = 3;
    rs::RobStrideDriver driver(rclcpp::get_logger("multi_turn"));
    ASSERT_TRUE(driver.initialize(config));
    auto & joint = driver.joints()[0];
    set_feedback(driver, 20.25);
    EXPECT_FALSE(driver.apply_command_modes({{true}}));
    joint.position_received_at = joint.feedback_status.timestamp;
    ASSERT_TRUE(driver.apply_command_modes({{true}}));
    EXPECT_FALSE(driver.apply_command_modes({{false, true}}));
    EXPECT_EQ(joint.command.position, 20.25);
    const auto target = joint.parameter_target(0xfd);
    ASSERT_TRUE(target);
    EXPECT_EQ(target->data, rs::make_write_float(1, 0xfd, rs::kIndexLocRef, -40).data);
    joint.command.position = 31;
    EXPECT_FALSE(joint.parameter_target(0xfd));
    set_feedback(driver, 18.25);
    ASSERT_TRUE(driver.apply_command_modes({{}}));
    set_feedback(driver, 17.25);
    const auto hold = joint.parameter_target(0xfd);
    ASSERT_TRUE(hold);
    EXPECT_EQ(hold->data, rs::make_write_float(1, 0xfd, rs::kIndexLocRef, -36).data);
  }
}

TEST(Position, PositionWatchdogIsIndependentOfTypeTwo)
{
  auto joint = configuration().joints[0];
  joint.run_mode = rs::RunMode::Csp;
  const auto now = std::chrono::steady_clock::now();
  joint.feedback_status = {true, rs::kMotorModeRun, now};
  joint.feedback.position = 0;
  joint.position_received_at = now - 200ms;
  EXPECT_FALSE(joint.parameter_feedback_ok(now, 100ms));
  joint.position_received_at = now;
  EXPECT_TRUE(joint.parameter_feedback_ok(now, 100ms));
  joint.feedback_status.mode = rs::kMotorModeReset;
  EXPECT_FALSE(joint.parameter_feedback_ok(now, 100ms));
  joint.feedback_status.mode = rs::kMotorModeRun;
  joint.feedback.fault = 1;
  EXPECT_FALSE(joint.parameter_feedback_ok(now, 100ms));
}

TEST(Position, PpAndCspUseDifferentStartupSettings)
{
  auto joint = configuration().joints.front();
  joint.current_limit = 2;
  joint.speed_limit = 3;
  joint.acceleration = 4;
  for (auto mode : {rs::RunMode::Pp, rs::RunMode::Csp}) {
    joint.run_mode = mode;
    const auto setup = rs::modes::parameter_setup(joint);
    ASSERT_TRUE(setup);
    EXPECT_EQ(setup->target, rs::kIndexLocRef);
    ASSERT_TRUE(setup->before_enable[0]);
    EXPECT_EQ(setup->before_enable[0]->index, rs::kIndexLimitCur);
    EXPECT_EQ(setup->before_enable[0]->value, 2);
    if (mode == rs::RunMode::Pp) {
      EXPECT_FALSE(setup->before_enable[1]);
      ASSERT_TRUE(setup->after_enable[0]);
      ASSERT_TRUE(setup->after_enable[1]);
      EXPECT_EQ(setup->after_enable[0]->index, rs::kIndexVelMax);
      EXPECT_EQ(setup->after_enable[0]->value, 3);
      EXPECT_EQ(setup->after_enable[1]->index, rs::kIndexAccSet);
      EXPECT_EQ(setup->after_enable[1]->value, 4);
    } else {
      ASSERT_TRUE(setup->before_enable[1]);
      EXPECT_EQ(setup->before_enable[1]->index, rs::kIndexLimitSpd);
      EXPECT_EQ(setup->before_enable[1]->value, 3);
      EXPECT_FALSE(setup->after_enable[0]);
      EXPECT_FALSE(setup->after_enable[1]);
    }
  }
}
