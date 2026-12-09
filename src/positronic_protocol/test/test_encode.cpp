// Copyright 2026 Positronic
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// AI-generated (Claude, Anthropic).
// Prompt:
//   Write a GoogleTest suite for encode.hpp. Check that each no-payload command encodes
//   byte-for-byte to its TX line in the 2026-10-16 capture, that LEN counts CMD + data +
//   footer, and for send_angles: the two capture frames, the frame shape, int16 big-endian
//   signed joints, the joint order, and that an out-of-range speed returns nullopt.
// Follow-up prompt (servo over-temperature):
//   get_servo_temps (0xE5) encodes to FE FE 02 E5 FA. Not in the 2026-10-16 capture: the
//   bytes are the ones pymycobot 4.0.4 sends.
// Follow-up prompt (#160, servo gains):
//   get_servo_data and set_servo_data encode to the TX bytes of the 2026-12-05 capture. Joints
//   1 and 6 pass and 0 and 7 are refused; a read takes any address; a write only the gain
//   registers 21-24, 26 and 27; values 0-254, dead zones 0-16, each limit and one past it.

#include <gtest/gtest.h>

#include <cstdint>
#include <optional>

#include "positronic_protocol/encode.hpp"
#include "positronic_protocol/types.hpp"
#include "test_helpers.hpp"

namespace
{

namespace pp = positronic_protocol;
using test_helpers::Bytes;
using test_helpers::bytes_of;
using test_helpers::parse_hex;
using test_helpers::to_hex;

/// Encodes a single joint value (J1) and returns its two bytes on the wire.
Bytes j1_bytes(pp::CentiDegrees value)
{
  const std::optional<pp::Frame> frame{pp::encode_send_angles({value, 0, 0, 0, 0, 0}, 20)};
  if (!frame.has_value()) {
    return {};
  }
  const Bytes bytes{bytes_of(frame.value_or(pp::Frame{}))};
  return Bytes{bytes.at(4), bytes.at(5)};
}

}  // namespace

// T3: the commands without data. Expected bytes are the TX lines of the
// 2026-10-16 capture (test/data/frames_20261016_124447.txt).

TEST(Encode, PowerOn)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_power_on())), "fe fe 02 10 fa");
}

TEST(Encode, PowerOff)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_power_off())), "fe fe 02 11 fa");
}

TEST(Encode, Stop)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_stop())), "fe fe 02 29 fa");
}

TEST(Encode, SetFreshModeOne)
{
  const auto frame{pp::encode_set_fresh_mode(1)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(to_hex(bytes_of(frame.value_or(pp::Frame{}))), "fe fe 03 16 01 fa");
}

TEST(Encode, SetFreshModeZero)
{
  const auto frame{pp::encode_set_fresh_mode(0)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(to_hex(bytes_of(frame.value_or(pp::Frame{}))), "fe fe 03 16 00 fa");
}

TEST(Encode, SetFreshModeRefusesOtherModes)
{
  EXPECT_FALSE(pp::encode_set_fresh_mode(2).has_value());
  EXPECT_FALSE(pp::encode_set_fresh_mode(255).has_value());
}

TEST(Encode, GetServoTemps)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_get_servo_temps())), "fe fe 02 e5 fa");
}

TEST(Encode, ReleaseAllServos)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_release_all_servos())), "fe fe 02 13 fa");
}

TEST(Encode, GetAngles)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_get_angles())), "fe fe 02 20 fa");
}

TEST(Encode, LenCountsCmdDataAndFooter)
{
  // LEN = frame size - 3 (FE FE LEN are not counted).
  for (const auto & frame :
    {pp::encode_power_on(), pp::encode_power_off(), pp::encode_release_all_servos(),
      pp::encode_stop(), pp::encode_get_angles()})
  {
    ASSERT_EQ(frame.size, 5U);
    EXPECT_EQ(frame.bytes.at(2), frame.size - 3);
  }
}

// T4: send_angles.

TEST(EncodeSendAngles, MatchesCaptureJ1Out)
{
  // send_angles_j1_out: J1 at 29.92 deg, the rest at the start pose, speed 20.
  const auto frame{pp::encode_send_angles({2992, -17, -61, -123, 43, 61}, 20)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    to_hex(bytes_of(frame.value_or(pp::Frame{}))),
    "fe fe 0f 22 0b b0 ff ef ff c3 ff 85 00 2b 00 3d 14 fa");
}

TEST(EncodeSendAngles, MatchesCaptureStopTest)
{
  // stop_during_motion: back to the start pose at speed 10.
  const auto frame{pp::encode_send_angles({-8, -17, -61, -123, 43, 61}, 10)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    to_hex(bytes_of(frame.value_or(pp::Frame{}))),
    "fe fe 0f 22 ff f8 ff ef ff c3 ff 85 00 2b 00 3d 0a fa");
}

TEST(EncodeSendAngles, FrameShape)
{
  const auto frame{pp::encode_send_angles({}, 50)};
  ASSERT_TRUE(frame.has_value());
  const pp::Frame built{frame.value_or(pp::Frame{})};
  ASSERT_EQ(built.size, 18U);
  EXPECT_EQ(built.bytes.at(0), pp::HEADER);
  EXPECT_EQ(built.bytes.at(1), pp::HEADER);
  EXPECT_EQ(built.bytes.at(2), 0x0F);
  EXPECT_EQ(built.bytes.at(3), 0x22);
  EXPECT_EQ(built.bytes.at(16), 50);  // speed
  EXPECT_EQ(built.bytes.at(17), pp::FOOTER);
}

TEST(EncodeSendAngles, BigEndianSigned)
{
  EXPECT_EQ(j1_bytes(3000), parse_hex("0b b8"));
  EXPECT_EQ(j1_bytes(-3000), parse_hex("f4 48"));
  EXPECT_EQ(j1_bytes(9000), parse_hex("23 28"));
  EXPECT_EQ(j1_bytes(-61), parse_hex("ff c3"));
  EXPECT_EQ(j1_bytes(-1), parse_hex("ff ff"));
  EXPECT_EQ(j1_bytes(32767), parse_hex("7f ff"));
  EXPECT_EQ(j1_bytes(-32768), parse_hex("80 00"));
}

TEST(EncodeSendAngles, JointOrder)
{
  const auto frame{pp::encode_send_angles({1, 2, 3, 4, 5, 6}, 20)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    to_hex(bytes_of(frame.value_or(pp::Frame{}))),
    "fe fe 0f 22 00 01 00 02 00 03 00 04 00 05 00 06 14 fa");
}

TEST(EncodeSendAngles, SpeedLimits)
{
  EXPECT_FALSE(pp::encode_send_angles({}, 0).has_value());
  EXPECT_FALSE(pp::encode_send_angles({}, 101).has_value());
  EXPECT_FALSE(pp::encode_send_angles({}, 255).has_value());
  EXPECT_TRUE(pp::encode_send_angles({}, pp::MIN_SPEED).has_value());
  EXPECT_TRUE(pp::encode_send_angles({}, pp::MAX_SPEED).has_value());
}

TEST(EncodeGripper, GetGripperValue)
{
  EXPECT_EQ(to_hex(bytes_of(pp::encode_get_gripper_value())), "fe fe 02 65 fa");
}

TEST(EncodeGripper, SetGripperValueFrame)
{
  EXPECT_EQ(
    to_hex(bytes_of(pp::encode_set_gripper_value(50, 20).value_or(pp::Frame{}))),
    "fe fe 04 67 32 14 fa");
}

TEST(EncodeGripper, SetGripperValueLimits)
{
  EXPECT_EQ(
    to_hex(bytes_of(pp::encode_set_gripper_value(0, 20).value_or(pp::Frame{}))),
    "fe fe 04 67 00 14 fa");
  EXPECT_EQ(
    to_hex(bytes_of(pp::encode_set_gripper_value(pp::GRIPPER_VALUE_MAX, 20).value_or(pp::Frame{}))),
    "fe fe 04 67 64 14 fa");
  EXPECT_FALSE(pp::encode_set_gripper_value(pp::GRIPPER_VALUE_MAX + 1, 20).has_value());
  EXPECT_FALSE(pp::encode_set_gripper_value(255, 20).has_value());
}

TEST(EncodeGripper, SetGripperValueSpeedLimits)
{
  EXPECT_TRUE(pp::encode_set_gripper_value(50, pp::MIN_SPEED).has_value());
  EXPECT_TRUE(pp::encode_set_gripper_value(50, pp::MAX_SPEED).has_value());
  EXPECT_FALSE(pp::encode_set_gripper_value(50, 0).has_value());
  EXPECT_FALSE(pp::encode_set_gripper_value(50, pp::MAX_SPEED + 1).has_value());
}

// get/set_servo_data (#160): the frames must be the TX bytes of
// test/data/frames_servo_data_20261205_115157.txt.

TEST(EncodeServoData, GetServoDataFrame)
{
  // get_servo_data_j5_r21 in the capture.
  const auto frame{pp::encode_get_servo_data(5, 21)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(to_hex(bytes_of(frame.value_or(pp::Frame{}))), "fe fe 04 53 05 15 fa");
}

TEST(EncodeServoData, GetServoDataJointLimits)
{
  EXPECT_TRUE(pp::encode_get_servo_data(1, 21).has_value());
  EXPECT_TRUE(pp::encode_get_servo_data(6, 21).has_value());
  EXPECT_FALSE(pp::encode_get_servo_data(0, 21).has_value());
  EXPECT_FALSE(pp::encode_get_servo_data(7, 21).has_value());
  EXPECT_FALSE(pp::encode_get_servo_data(255, 21).has_value());
}

TEST(EncodeServoData, GetServoDataAnyAddress)
{
  // A read changes nothing, so any address may be read: 3 is the firmware version, 25 is read
  // only, and 99 is not in the servo's table (the capture reads all three).
  for (const std::uint8_t address : {0, 3, 25, 99, 255}) {
    const auto frame{pp::encode_get_servo_data(1, address)};
    ASSERT_TRUE(frame.has_value()) << "address " << int{address};
    const Bytes bytes{bytes_of(frame.value_or(pp::Frame{}))};
    EXPECT_EQ(bytes.at(5), address) << "address " << int{address};
  }
}

TEST(EncodeServoData, SetServoDataFrame)
{
  // set_servo_data_j5_r21_same_25 in the capture: J5 P written with 25 (0x19).
  const auto frame{pp::encode_set_servo_data(5, 21, 25)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(to_hex(bytes_of(frame.value_or(pp::Frame{}))), "fe fe 05 52 05 15 19 fa");
}

TEST(EncodeServoData, SetServoDataJointLimits)
{
  EXPECT_TRUE(pp::encode_set_servo_data(1, 21, 10).has_value());
  EXPECT_TRUE(pp::encode_set_servo_data(6, 21, 10).has_value());
  EXPECT_FALSE(pp::encode_set_servo_data(0, 21, 10).has_value());
  EXPECT_FALSE(pp::encode_set_servo_data(7, 21, 10).has_value());
  EXPECT_FALSE(pp::encode_set_servo_data(255, 21, 10).has_value());
}

TEST(EncodeServoData, SetServoDataAddresses)
{
  // Only the gain registers may be written: P, D, I, start force and the two dead zones.
  for (const std::uint8_t address : {21, 22, 23, 24, 26, 27}) {
    EXPECT_TRUE(pp::encode_set_servo_data(1, address, 10).has_value()) << int{address};
  }
  // 25 (integral limit), 3 (firmware) and 55 (EPROM lock) are read only here; 20 and 28 are
  // just outside the gain registers.
  for (const std::uint8_t address : {0, 3, 20, 25, 28, 55, 255}) {
    EXPECT_FALSE(pp::encode_set_servo_data(1, address, 10).has_value()) << int{address};
  }
}

TEST(EncodeServoData, SetServoDataValueLimits)
{
  // P, D, I and start force: 0 to 254.
  for (const std::uint8_t address : {21, 22, 23, 24}) {
    EXPECT_TRUE(pp::encode_set_servo_data(1, address, 0).has_value()) << int{address};
    EXPECT_TRUE(pp::encode_set_servo_data(1, address, 254).has_value()) << int{address};
    EXPECT_FALSE(pp::encode_set_servo_data(1, address, 255).has_value()) << int{address};
  }
  // Dead zones: 0 to 16 steps.
  for (const std::uint8_t address : {26, 27}) {
    EXPECT_TRUE(pp::encode_set_servo_data(1, address, 0).has_value()) << int{address};
    EXPECT_TRUE(pp::encode_set_servo_data(1, address, 16).has_value()) << int{address};
    EXPECT_FALSE(pp::encode_set_servo_data(1, address, 17).has_value()) << int{address};
    EXPECT_FALSE(pp::encode_set_servo_data(1, address, 255).has_value()) << int{address};
  }
}

TEST(EncodeServoData, SetServoDataCarriesTheValue)
{
  const auto frame{pp::encode_set_servo_data(3, 26, 16)};
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(to_hex(bytes_of(frame.value_or(pp::Frame{}))), "fe fe 05 52 03 1a 10 fa");
}
