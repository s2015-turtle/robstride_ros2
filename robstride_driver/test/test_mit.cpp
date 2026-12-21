#include "control_modes/modes.hpp"
#include "support/mode_test.hpp"

TEST(Mit, UnclaimedCommandsAreNeutralAndClaimedGainsAreApplied)
{
  auto joint = mode_test::configuration().joints.front();
  joint.kp = 30;
  joint.kd = 1;
  joint.command = {0.75, 2.0, 1.0};
  std::string rejection;
  const auto neutral = rs::modes::mit_target(joint, rejection);
  ASSERT_TRUE(neutral);
  EXPECT_EQ(neutral->data, rs::modes::neutral_mit(joint).data);
  EXPECT_FALSE(rs::modes::parameter_setup(joint));
  joint.claimed.position = true;
  const auto position = rs::modes::mit_target(joint, rejection);
  ASSERT_TRUE(position);
  EXPECT_EQ(position->data, rs::make_motion_command(1, joint.limits, -1, 0, 0, 30, 1).data);
  joint.claimed = {false, true};
  const auto velocity = rs::modes::mit_target(joint, rejection);
  ASSERT_TRUE(velocity);
  EXPECT_EQ(velocity->data, rs::make_motion_command(1, joint.limits, 0, -4, 0, 0, 1).data);
  joint.claimed = {false, false, true};
  const auto effort = rs::modes::mit_target(joint, rejection);
  ASSERT_TRUE(effort);
  EXPECT_EQ(effort->data, rs::make_motion_command(1, joint.limits, 0, 0, -0.5, 0, 0).data);
  EXPECT_TRUE(rejection.empty());
}

TEST(Mit, RejectsInvalidJointAndMotorCommands)
{
  auto joint = mode_test::configuration().joints.front();
  joint.claimed.velocity = true;
  std::string rejection;
  for (double speed : {11.0, std::numeric_limits<double>::quiet_NaN()}) {
    joint.command.velocity = speed;
    EXPECT_FALSE(rs::modes::mit_target(joint, rejection));
    EXPECT_FALSE(rejection.empty());
  }
  joint.command.velocity = 10;
  joint.gear_ratio = 6;
  EXPECT_FALSE(rs::modes::mit_target(joint, rejection));
  EXPECT_NE(rejection.find("motor velocity"), std::string::npos);
}
