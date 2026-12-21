#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "robstride_driver/protocol.hpp"

namespace rs = robstride_driver;

constexpr double kPi = 3.14159265358979323846;
constexpr rs::Limits kRs02{-4.0 * kPi, 4.0 * kPi, -44.0, 44.0, -17.0, 17.0, -17.0, 17.0, 500.0, 5.0};

TEST(Protocol, EncodeEndpointsAndCenter)
{
  EXPECT_EQ(rs::encode_u16(-17.0, -17.0, 17.0), 0);
  EXPECT_EQ(rs::encode_u16(17.0, -17.0, 17.0), 65535);
  EXPECT_EQ(rs::encode_u16(0.0, -17.0, 17.0), 32768);
}

TEST(Protocol, MotionCommandUsesExtendedIdFieldsAndBigEndianPayload)
{
  const auto frame = rs::make_motion_command(2, kRs02, 0.0, 44.0, -17.0, 500.0, 5.0);
  EXPECT_EQ((frame.id >> 24) & 0x1f, 1u);
  EXPECT_EQ(frame.id & 0xff, 2u);
  EXPECT_EQ((frame.id >> 8) & 0xffff, 0u);
  EXPECT_EQ(frame.data[0], 0x80);
  EXPECT_EQ(frame.data[1], 0x00);
  EXPECT_EQ(frame.data[2], 0xff);
  EXPECT_EQ(frame.data[3], 0xff);
  EXPECT_EQ(frame.data[4], 0xff);
  EXPECT_EQ(frame.data[5], 0xff);
  EXPECT_EQ(frame.data[6], 0xff);
  EXPECT_EQ(frame.data[7], 0xff);
}

TEST(Protocol, MotionCommandClampsValuesToConfiguredRanges)
{
  const auto above = rs::make_motion_command(
    2, kRs02, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0);
  const auto maximum = rs::make_motion_command(
    2, kRs02, kRs02.position_max, kRs02.velocity_max, kRs02.effort_max,
    kRs02.kp_max, kRs02.kd_max);
  EXPECT_EQ(above.id, maximum.id);
  EXPECT_EQ(above.data, maximum.data);

  const auto below = rs::make_motion_command(
    2, kRs02, -1000.0, -1000.0, -1000.0, -1.0, -1.0);
  const auto minimum = rs::make_motion_command(
    2, kRs02, kRs02.position_min, kRs02.velocity_min, kRs02.effort_min, 0.0, 0.0);
  EXPECT_EQ(below.id, minimum.id);
  EXPECT_EQ(below.data, minimum.data);
}

TEST(Protocol, LifecycleAndParameterFrames)
{
  EXPECT_EQ(rs::make_enable(3, 0xfd).id, 0x0300fd03u);
  EXPECT_EQ(rs::make_stop(3, 0xfd, true).data[0], 1u);
  EXPECT_EQ(rs::make_set_zero(3, 0xfd).data[0], 1u);
  const auto mode = rs::make_write_u8(3, 0xfd, rs::kIndexRunMode, 0);
  EXPECT_EQ(mode.id, 0x1200fd03u);
  EXPECT_EQ(mode.data[0], 0x05);
  EXPECT_EQ(mode.data[1], 0x70);
  const auto watchdog = rs::make_write_u32(1, 0xfd, rs::kIndexCanTimeout, 20000);
  EXPECT_EQ(watchdog.id, 0x1200fd01u);
  EXPECT_EQ(watchdog.data[0], 0x28);
  EXPECT_EQ(watchdog.data[1], 0x70);
  EXPECT_EQ(watchdog.data[4], 0x20);
  EXPECT_EQ(watchdog.data[5], 0x4e);
  EXPECT_EQ(watchdog.data[6], 0x00);
  EXPECT_EQ(watchdog.data[7], 0x00);
  const auto read = rs::make_read_parameter(1, 0xfd, rs::kIndexCanTimeout);
  EXPECT_EQ(read.id, 0x1100fd01u);
  EXPECT_EQ(read.data[0], 0x28);
  EXPECT_EQ(read.data[1], 0x70);
}

TEST(Protocol, DecodesParameterReadback)
{
  std::array<uint8_t, 8> data{0x28, 0x70, 0x00, 0x00, 0x20, 0x4e, 0x00, 0x00};
  const auto response = rs::decode_parameter_response(0x110001fdu, data, 8, true, 0xfd);
  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(response->motor_id, 1u);
  EXPECT_EQ(response->index, rs::kIndexCanTimeout);
  EXPECT_EQ(response->value, 20000u);
  EXPECT_FALSE(rs::decode_parameter_response(0x110101fdu, data, 8, true, 0xfd));
  EXPECT_FALSE(rs::decode_parameter_response(0x110001fdu, data, 8, false, 0xfd));
}

TEST(Protocol, DecodesFeedbackAndRejectsWrongHost)
{
  std::array<uint8_t, 8> data{0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x01, 0x2c};
  const uint32_t id = (2u << 24) | ((0x8000u | 2u) << 8) | 0xfdu;
  const auto feedback = rs::decode_feedback(id, data, 8, true, 0xfd, kRs02);
  ASSERT_TRUE(feedback.has_value());
  EXPECT_EQ(feedback->motor_id, 2u);
  EXPECT_EQ(feedback->mode, 2u);
  EXPECT_NEAR(feedback->position, 0.0, 0.001);
  EXPECT_NEAR(feedback->velocity, 0.0, 0.01);
  EXPECT_NEAR(feedback->effort, 0.0, 0.01);
  EXPECT_DOUBLE_EQ(feedback->temperature, 30.0);
  EXPECT_FALSE(rs::decode_feedback(id, data, 8, true, 0xfe, kRs02).has_value());
  EXPECT_FALSE(rs::decode_feedback(id, data, 7, true, 0xfd, kRs02).has_value());
  EXPECT_FALSE(rs::decode_feedback(id, data, 8, false, 0xfd, kRs02).has_value());
}

TEST(Protocol, CspParameterConstantsAndFrames)
{
  EXPECT_EQ(rs::kIndexLocRef, 0x7016);
  EXPECT_EQ(rs::kIndexLimitSpd, 0x7017);
  EXPECT_EQ(rs::kIndexLimitCur, 0x7018);
  EXPECT_EQ(rs::kIndexMechPos, 0x7019);
  EXPECT_EQ(rs::kIndexMechVel, 0x701B);
  EXPECT_EQ(rs::kIndexVbus, 0x701C);
  EXPECT_EQ(rs::kIndexLocKp, 0x701E);
  EXPECT_EQ(rs::kIndexZeroSta, 0x7029);
  EXPECT_EQ(rs::kIndexAddOffset, 0x702B);

  const auto csp_mode = rs::make_write_run_mode(7, 0xfd, rs::RunMode::Csp);
  EXPECT_EQ(csp_mode.id, 0x1200fd07u);
  EXPECT_EQ(csp_mode.data[0], 0x05);
  EXPECT_EQ(csp_mode.data[1], 0x70);
  EXPECT_EQ(csp_mode.data[4], 0x05);
  EXPECT_EQ(csp_mode.data[2], 0u);
  EXPECT_EQ(csp_mode.data[3], 0u);

  const auto loc_ref = rs::make_write_float(7, 0xfd, rs::kIndexLocRef, 1.5f);
  EXPECT_EQ(loc_ref.id, 0x1200fd07u);
  EXPECT_EQ(loc_ref.data[0], 0x16);
  EXPECT_EQ(loc_ref.data[1], 0x70);
  EXPECT_EQ(loc_ref.data[2], 0u);
  EXPECT_EQ(loc_ref.data[3], 0u);
  EXPECT_EQ(loc_ref.data[4], 0x00);
  EXPECT_EQ(loc_ref.data[5], 0x00);
  EXPECT_EQ(loc_ref.data[6], 0xc0);
  EXPECT_EQ(loc_ref.data[7], 0x3f);

  const auto limit_spd = rs::make_write_float(7, 0xfd, rs::kIndexLimitSpd, 50.0f);
  EXPECT_EQ(limit_spd.data[0], 0x17);
  EXPECT_EQ(limit_spd.data[1], 0x70);
  EXPECT_EQ(limit_spd.data[4], 0x00);
  EXPECT_EQ(limit_spd.data[5], 0x00);
  EXPECT_EQ(limit_spd.data[6], 0x48);
  EXPECT_EQ(limit_spd.data[7], 0x42);

  const auto zero_sta = rs::make_write_u8(7, 0xfd, rs::kIndexZeroSta, 1);
  EXPECT_EQ(zero_sta.data[0], 0x29);
  EXPECT_EQ(zero_sta.data[1], 0x70);
  EXPECT_EQ(zero_sta.data[4], 0x01);
}

TEST(Protocol, SaveParametersFrameUsesType22AndSequencePayload)
{
  const auto save = rs::make_save_parameters(7, 0xfd);
  EXPECT_EQ(save.id, 0x1600fd07u);
  EXPECT_EQ(
    save.data,
    (std::array<uint8_t, 8>{0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08}));
}

TEST(Protocol, FloatingPointReadbackUsesIeee754LittleEndianPayload)
{
  // loc_kp readback, bytes 4..7 00 00 F0 41 = 30.0f.
  std::array<uint8_t, 8> data{0x1e, 0x70, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x41};
  const auto response = rs::decode_parameter_response(0x110001fdu, data, 8, true, 0xfd);
  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(response->index, rs::kIndexLocKp);
  EXPECT_FLOAT_EQ(rs::parameter_response_float(*response), 30.0f);

  const float negative = -12.345f;
  EXPECT_FLOAT_EQ(
    rs::parameter_bits_to_float(rs::float_to_parameter_bits(negative)), negative);
  const auto frame = rs::make_write_float(3, 0xfd, rs::kIndexLocRef, negative);
  const uint32_t bits = static_cast<uint32_t>(frame.data[4]) |
    (static_cast<uint32_t>(frame.data[5]) << 8) |
    (static_cast<uint32_t>(frame.data[6]) << 16) |
    (static_cast<uint32_t>(frame.data[7]) << 24);
  EXPECT_FLOAT_EQ(rs::parameter_bits_to_float(bits), negative);
}

TEST(Protocol, ParameterResponseRejectsWrongTypeHostAndShortPayload)
{
  std::array<uint8_t, 8> data{0x29, 0x70, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00};
  const auto response = rs::decode_parameter_response(0x110001fdu, data, 8, true, 0xfd);
  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(response->index, rs::kIndexZeroSta);
  EXPECT_EQ(response->value & 0xffu, 1u);
  // Type 18 write responses are Type 2 feedback, not Type 17 readback frames.
  EXPECT_FALSE(rs::decode_parameter_response(0x120001fdu, data, 8, true, 0xfd));
  EXPECT_FALSE(rs::decode_parameter_response(0x110001feu, data, 8, true, 0xfd));
  EXPECT_FALSE(rs::decode_parameter_response(0x110001fdu, data, 7, true, 0xfd));
}

TEST(Protocol, RunModesAndParameterTargetsUseDistinctRegisters)
{
  struct Example
  {
    rs::RunMode mode;
    uint8_t code;
    uint8_t target_low;
  };
  const Example cases[] = {
    {rs::RunMode::Mit, 0, 0}, {rs::RunMode::Pp, 1, 0x16},
    {rs::RunMode::Velocity, 2, 0x0a}, {rs::RunMode::Current, 3, 0x06},
    {rs::RunMode::Csp, 5, 0x16}};
  for (const auto & example : cases) {
    SCOPED_TRACE(static_cast<int>(example.code));
    const auto mode = rs::make_write_run_mode(3, 0xaa, example.mode);
    EXPECT_EQ(mode.id, 0x1200aa03u);
    EXPECT_EQ(mode.data, (std::array<uint8_t, 8>{5, 0x70, 0, 0, example.code, 0, 0, 0}));
    const auto target = rs::make_parameter_target(3, 0xaa, example.mode, -1.5f);
    if (example.mode == rs::RunMode::Mit) {
      EXPECT_FALSE(target);
      continue;
    }
    ASSERT_TRUE(target);
    EXPECT_EQ(target->id, 0x1200aa03u);
    EXPECT_EQ(
      target->data,
      (std::array<uint8_t, 8>{example.target_low, 0x70, 0, 0, 0, 0, 0xc0, 0xbf}));
  }
}

TEST(Protocol, ParameterTargetsRejectUnknownModeAndNonFiniteValues)
{
  EXPECT_FALSE(rs::make_parameter_target(1, 0xfd, static_cast<rs::RunMode>(4), 0.0f));
  EXPECT_FALSE(rs::make_parameter_target(
      1, 0xfd, rs::RunMode::Current, std::numeric_limits<float>::quiet_NaN()));
  EXPECT_FALSE(rs::make_parameter_target(
      1, 0xfd, rs::RunMode::Velocity, std::numeric_limits<float>::infinity()));
}

TEST(Protocol, PositionTargetsCanExceedMitRange)
{
  for (auto mode : {rs::RunMode::Pp, rs::RunMode::Csp}) {
    const auto target = rs::make_parameter_target(1, 0xfd, mode, 20.0f);
    ASSERT_TRUE(target);
    EXPECT_EQ(target->data, (std::array<uint8_t, 8>{0x16, 0x70, 0, 0, 0, 0, 0xa0, 0x41}));
  }
  EXPECT_EQ(rs::kIndexAccRad, 0x7022);
  EXPECT_EQ(rs::kIndexVelMax, 0x7024);
  EXPECT_EQ(rs::kIndexAccSet, 0x7025);
}
