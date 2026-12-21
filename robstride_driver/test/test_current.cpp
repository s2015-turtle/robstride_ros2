#include "control_modes/modes.hpp"
#include "support/mode_test.hpp"

using mode_test::configuration;

TEST(Current, AppliesDirectionAndCurrentLimitWithoutGearReduction)
{
  auto joint = configuration().joints.front();
  joint.run_mode = rs::RunMode::Current;
  joint.current_limit = 3.0;
  joint.claimed.current = true;
  joint.command.current = 2.0;
  ASSERT_TRUE(joint.valid_run_mode());
  const auto iq = joint.parameter_target(0xfd);
  ASSERT_TRUE(iq);
  EXPECT_EQ(iq->data, rs::make_write_float(1, 0xfd, rs::kIndexIqRef, -2.0f).data);
  joint.command.current = 3.1;
  EXPECT_FALSE(joint.parameter_target(0xfd));
  joint.claimed = {};
  ASSERT_TRUE(joint.parameter_target(0xfd));
  EXPECT_EQ(joint.parameter_target(0xfd)->data, rs::make_write_float(1, 0xfd, rs::kIndexIqRef, 0).data);
}

TEST(Current, UsesSoftwareLimitAndRejectsEffortClaims)
{
  auto joint = configuration().joints.front();
  joint.run_mode = rs::RunMode::Current;
  const auto setup = rs::modes::parameter_setup(joint);
  ASSERT_TRUE(setup);
  EXPECT_EQ(setup->target, rs::kIndexIqRef);
  for (const auto & setting : setup->before_enable) {EXPECT_FALSE(setting);}
  for (const auto & setting : setup->after_enable) {EXPECT_FALSE(setting);}
  joint.current_limit = 2;
  joint.claimed.effort = true;
  EXPECT_FALSE(joint.valid_run_mode());
  EXPECT_FALSE(joint.parameter_target(0xfd));
}
