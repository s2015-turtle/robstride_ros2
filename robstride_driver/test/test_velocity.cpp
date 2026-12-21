#include "control_modes/modes.hpp"
#include "support/mode_test.hpp"

using mode_test::configuration;

TEST(Velocity, AppliesDirectionGearRatioAndLimits)
{
  auto joint = configuration().joints.front();
  joint.current_limit = 3.0;
  joint.run_mode = rs::RunMode::Velocity;
  joint.acceleration = 5.0;
  joint.claimed.velocity = true;
  joint.command.velocity = 2.0;
  ASSERT_TRUE(joint.valid_run_mode());
  const auto speed = joint.parameter_target(0xfd);
  ASSERT_TRUE(speed);
  EXPECT_EQ(speed->data, rs::make_write_float(1, 0xfd, rs::kIndexSpdRef, -4.0f).data);
  joint.command.velocity = 11.0;
  EXPECT_FALSE(joint.parameter_target(0xfd));
}

TEST(Velocity, ChecksCurrentLimitBeforeEnableAndWritesAccelerationAfter)
{
  auto joint = configuration().joints.front();
  joint.run_mode = rs::RunMode::Velocity;
  joint.acceleration = 5;
  joint.current_limit = 2;
  const auto setup = rs::modes::parameter_setup(joint);
  ASSERT_TRUE(setup);
  EXPECT_EQ(setup->target, rs::kIndexSpdRef);
  ASSERT_TRUE(setup->before_enable[0]);
  EXPECT_EQ(setup->before_enable[0]->index, rs::kIndexLimitCur);
  EXPECT_EQ(setup->before_enable[0]->value, 2);
  ASSERT_TRUE(setup->after_enable[0]);
  EXPECT_EQ(setup->after_enable[0]->index, rs::kIndexAccRad);
  EXPECT_EQ(setup->after_enable[0]->value, 5);
  joint.claimed.velocity = true;
  joint.command.velocity = 6;
  joint.gear_ratio = 10;
  EXPECT_FALSE(joint.parameter_target(0xfd));
}
