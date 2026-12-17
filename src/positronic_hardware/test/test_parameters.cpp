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
//   Unit tests for parameters.hpp (#163), without a ResourceManager: the defaults, every
//   parameter reaching its field, every unknown name in one message with the known names, both
//   ends of every range accepted and one step past them refused with the range, a fraction where
//   a whole number is expected, NaN and infinity, the settle below the period, the rules of
//   backend, port, baud and velocity_filter_alpha, and the INFO line.
// Follow-up prompt (#150):
//   The moving turn waits for the sync-write, so the settle is only the wait of the overheat cut
//   and may be longer than the period; the default period is 33 ms.
// Follow-up prompt (#150):
//   send_settle_ms is gone: the settle is a constant of the cut. echo_timeout_ms, the longest
//   wait for the sync-write, is the parameter instead, 20 to 80 ms, and it may be longer than
//   the period. The INFO line prints it in place of the settle.
// Follow-up prompt (#170):
//   pose_from_poll, 'true' or 'false', default true, reaches SerialTiming::pose_from_poll; any
//   other text is refused with the two values; the INFO line says "pose from poll on" or "off".
// Follow-up prompt (#136):
//   supervisor_timeout_ms, the dead-man check: a whole number of ms in [0, 5000], 0 turns the
//   check off, 500 by default. Add it to every test that goes through each parameter.
// Follow-up prompt (#183):
//   load_relief, 'true' or 'false', default true, reaches LoadReliefLimits::enabled; any other
//   text is refused with the two values; the INFO line ends with "load relief on".
// Follow-up prompt (#133):
//   send_speed, the speed byte of every send_angles, 1 to 100, default 30: its field, both ends,
//   0 and 101 refused, a fraction, NaN and infinity refused, and the INFO line prints it.
// Follow-up prompt (#186):
//   serial_priority, the SCHED_FIFO priority asked for the serial thread, 0 to 49, default 45:
//   its field, both ends, -1 and 50 refused with the range, a fraction, NaN and infinity refused,
//   and the INFO line ends with it.
// Follow-up prompt (#160):
//   servo_gains_file, the YAML of the servo gains written at activate: it reaches its field, it
//   is empty by default and an empty value is accepted (the feature is off), it is in the list
//   of known names, and the INFO line ends with it.
// Follow-up prompt (#261):
//   The default cut is 70 degC: servo_temp_limit_c accepts 70, refuses 71, and the INFO line
//   says 70 degC.

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <unordered_map>

#include "positronic_hardware/parameters.hpp"

namespace
{

using positronic_hardware::Backend;
using positronic_hardware::describe;
using positronic_hardware::HardwareConfig;
using positronic_hardware::parse_hardware_parameters;
using positronic_hardware::ParsedParameters;
using Parameters = std::unordered_map<std::string, std::string>;
using std::chrono::milliseconds;

/// True when `parameters` give a config.
bool accepted(const Parameters & parameters)
{
  return parse_hardware_parameters(parameters).config.has_value();
}

/// The reason one parameter set to `value` is refused, every other at its default.
std::string refusal(const std::string & name, const std::string & value)
{
  return parse_hardware_parameters(Parameters{{name, value}}).error;
}

}  // namespace

TEST(Parameters, NothingSetGivesTheDefaults)
{
  const ParsedParameters parsed{parse_hardware_parameters(Parameters{})};
  ASSERT_TRUE(parsed.config.has_value());
  EXPECT_TRUE(parsed.error.empty());
  const HardwareConfig config{parsed.config.value_or(HardwareConfig{})};
  const HardwareConfig defaults{};
  EXPECT_EQ(config.backend, defaults.backend);
  EXPECT_EQ(config.fake_mode, positronic_hardware::FakeMode::INSTANT);
  EXPECT_EQ(config.port, defaults.port);
  EXPECT_EQ(config.baud, defaults.baud);
  EXPECT_DOUBLE_EQ(config.velocity_filter_alpha, defaults.velocity_filter_alpha);
  EXPECT_EQ(config.timing.moving_period, defaults.timing.moving_period);
  EXPECT_EQ(config.timing.echo_timeout, defaults.timing.echo_timeout);
  EXPECT_EQ(config.timing.send_settle, defaults.timing.send_settle);
  EXPECT_EQ(config.timing.pose_from_poll, defaults.timing.pose_from_poll);
  EXPECT_TRUE(defaults.timing.pose_from_poll);
  EXPECT_EQ(config.servo_temp_limit_c, defaults.servo_temp_limit_c);
  EXPECT_DOUBLE_EQ(config.tracking_error_deg, defaults.tracking_error_deg);
  EXPECT_EQ(config.tracking_error_ms, defaults.tracking_error_ms);
  EXPECT_EQ(config.supervisor_timeout_ms, defaults.supervisor_timeout_ms);
  EXPECT_EQ(defaults.supervisor_timeout_ms, 500);
  EXPECT_TRUE(config.relief.enabled);
  EXPECT_EQ(config.send_speed, 30);
  EXPECT_EQ(config.serial_priority, 45);
}

TEST(Parameters, EveryParameterReachesItsField)
{
  const ParsedParameters parsed{parse_hardware_parameters(Parameters{
      {"backend", "fake"},
      {"fake_mode", "measured"},
      {"port", "/dev/null"},
      {"baud", "115200"},
      {"velocity_filter_alpha", "0.5"},
      {"moving_period_ms", "40"},
      {"echo_timeout_ms", "45"},
      {"pose_from_poll", "false"},
      {"servo_temp_limit_c", "45"},
      {"tracking_error_deg", "6.5"},
      {"tracking_error_ms", "200"},
      {"supervisor_timeout_ms", "300"},
      {"load_relief", "false"},
      {"send_speed", "50"},
      {"serial_priority", "0"}})};
  ASSERT_TRUE(parsed.config.has_value()) << parsed.error;
  const HardwareConfig config{parsed.config.value_or(HardwareConfig{})};
  EXPECT_EQ(config.backend, Backend::FAKE);
  EXPECT_EQ(config.fake_mode, positronic_hardware::FakeMode::MEASURED);
  EXPECT_EQ(config.port, "/dev/null");
  EXPECT_EQ(config.baud, 115200);
  EXPECT_DOUBLE_EQ(config.velocity_filter_alpha, 0.5);
  EXPECT_EQ(config.timing.moving_period, milliseconds{40});
  EXPECT_EQ(config.timing.echo_timeout, milliseconds{45});
  EXPECT_FALSE(config.timing.pose_from_poll);
  EXPECT_EQ(config.servo_temp_limit_c, 45);
  EXPECT_DOUBLE_EQ(config.tracking_error_deg, 6.5);
  EXPECT_EQ(config.tracking_error_ms, 200);
  EXPECT_EQ(config.supervisor_timeout_ms, 300);
  EXPECT_FALSE(config.relief.enabled);
  EXPECT_EQ(config.send_speed, 50);
  EXPECT_EQ(config.serial_priority, 0);
}

// #160: servo_gains_file, the YAML of the gains written at activate. Empty (the default) turns
// the feature off; any path is taken here, the file itself is checked by parse_servo_gains.
TEST(Parameters, TheServoGainsFileReachesItsField)
{
  const ParsedParameters parsed{
    parse_hardware_parameters(Parameters{{"servo_gains_file", "/tmp/servo_gains.yaml"}})};
  ASSERT_TRUE(parsed.config.has_value()) << parsed.error;
  EXPECT_EQ(parsed.config.value_or(HardwareConfig{}).servo_gains_file, "/tmp/servo_gains.yaml");
}

TEST(Parameters, TheServoGainsFileIsOffByDefault)
{
  EXPECT_TRUE(HardwareConfig{}.servo_gains_file.empty());
  const ParsedParameters unset{parse_hardware_parameters(Parameters{})};
  ASSERT_TRUE(unset.config.has_value());
  EXPECT_TRUE(unset.config.value_or(HardwareConfig{}).servo_gains_file.empty());
  // The xacro writes the param only when its arg is set, but an empty value is still off.
  const ParsedParameters empty{parse_hardware_parameters(Parameters{{"servo_gains_file", ""}})};
  ASSERT_TRUE(empty.config.has_value()) << empty.error;
  EXPECT_TRUE(empty.config.value_or(HardwareConfig{}).servo_gains_file.empty());
}

// The list in the message comes from the tables: a parameter added there shows up here.
TEST(Parameters, AnUnknownNameIsRefusedWithEveryKnownName)
{
  EXPECT_EQ(
    refusal("moving_period", "40"),
    "Unknown hardware parameter 'moving_period'. Known: backend, fake_mode, port, baud, "
    "velocity_filter_alpha, pose_from_poll, load_relief, servo_gains_file, moving_period_ms, "
    "echo_timeout_ms, servo_temp_limit_c, tracking_error_deg, tracking_error_ms, "
    "supervisor_timeout_ms, send_speed, serial_priority.");
}

// Every unknown name in one message, in alphabetical order: one run shows every typo.
TEST(Parameters, EveryUnknownNameIsReportedInOrder)
{
  const ParsedParameters parsed{parse_hardware_parameters(
    Parameters{{"tracking_eror_ms", "300"}, {"backend", "fake"}, {"baudrate", "115200"}})};
  EXPECT_FALSE(parsed.config.has_value());
  EXPECT_EQ(
    parsed.error.substr(0, parsed.error.find(". Known:")),
    "Unknown hardware parameters 'baudrate', 'tracking_eror_ms'");
}

// Each end of each range is a valid value.
TEST(Parameters, TheEndsOfEveryRangeAreAccepted)
{
  EXPECT_TRUE(accepted(Parameters{{"moving_period_ms", "20"}}));
  EXPECT_TRUE(accepted(Parameters{{"moving_period_ms", "100"}}));
  EXPECT_TRUE(accepted(Parameters{{"echo_timeout_ms", "20"}}));
  EXPECT_TRUE(accepted(Parameters{{"echo_timeout_ms", "80"}}));
  EXPECT_TRUE(accepted(Parameters{{"servo_temp_limit_c", "30"}}));
  EXPECT_TRUE(accepted(Parameters{{"servo_temp_limit_c", "70"}}));
  EXPECT_TRUE(accepted(Parameters{{"tracking_error_deg", "1"}}));
  EXPECT_TRUE(accepted(Parameters{{"tracking_error_deg", "45"}}));
  EXPECT_TRUE(accepted(Parameters{{"tracking_error_ms", "50"}}));
  EXPECT_TRUE(accepted(Parameters{{"tracking_error_ms", "5000"}}));
  // 0 is the dead-man check off (#136), a valid value, not an empty timeout.
  EXPECT_TRUE(accepted(Parameters{{"supervisor_timeout_ms", "0"}}));
  EXPECT_TRUE(accepted(Parameters{{"supervisor_timeout_ms", "5000"}}));
}

// One step past each end is refused, and the message gives the range.
TEST(Parameters, OneStepOutsideARangeIsRefusedWithTheRange)
{
  EXPECT_EQ(
    refusal("moving_period_ms", "19"),
    "Parameter 'moving_period_ms' is '19'; use a whole number in [20, 100].");
  EXPECT_EQ(
    refusal("moving_period_ms", "101"),
    "Parameter 'moving_period_ms' is '101'; use a whole number in [20, 100].");
  EXPECT_EQ(
    refusal("echo_timeout_ms", "19"),
    "Parameter 'echo_timeout_ms' is '19'; use a whole number in [20, 80].");
  EXPECT_EQ(
    refusal("echo_timeout_ms", "81"),
    "Parameter 'echo_timeout_ms' is '81'; use a whole number in [20, 80].");
  EXPECT_EQ(
    refusal("servo_temp_limit_c", "29"),
    "Parameter 'servo_temp_limit_c' is '29'; use a whole number in [30, 70].");
  EXPECT_EQ(
    refusal("servo_temp_limit_c", "71"),
    "Parameter 'servo_temp_limit_c' is '71'; use a whole number in [30, 70].");
  EXPECT_EQ(
    refusal("tracking_error_deg", "0.9"),
    "Parameter 'tracking_error_deg' is '0.9'; use a number in [1, 45].");
  EXPECT_EQ(
    refusal("tracking_error_deg", "45.1"),
    "Parameter 'tracking_error_deg' is '45.1'; use a number in [1, 45].");
  EXPECT_EQ(
    refusal("tracking_error_ms", "49"),
    "Parameter 'tracking_error_ms' is '49'; use a whole number in [50, 5000].");
  EXPECT_EQ(
    refusal("tracking_error_ms", "5001"),
    "Parameter 'tracking_error_ms' is '5001'; use a whole number in [50, 5000].");
  EXPECT_EQ(
    refusal("supervisor_timeout_ms", "-1"),
    "Parameter 'supervisor_timeout_ms' is '-1'; use a whole number in [0, 5000].");
  EXPECT_EQ(
    refusal("supervisor_timeout_ms", "5001"),
    "Parameter 'supervisor_timeout_ms' is '5001'; use a whole number in [0, 5000].");
}

// #133: the speed byte takes the protocol's whole range, and nothing outside it.
TEST(Parameters, TheSendSpeedIsTheProtocolRange)
{
  EXPECT_TRUE(accepted(Parameters{{"send_speed", "1"}}));
  EXPECT_TRUE(accepted(Parameters{{"send_speed", "70"}}));
  EXPECT_TRUE(accepted(Parameters{{"send_speed", "100"}}));
  EXPECT_EQ(
    refusal("send_speed", "0"), "Parameter 'send_speed' is '0'; use a whole number in [1, 100].");
  EXPECT_EQ(
    refusal("send_speed", "101"),
    "Parameter 'send_speed' is '101'; use a whole number in [1, 100].");
  EXPECT_FALSE(accepted(Parameters{{"send_speed", "-30"}}));
  EXPECT_FALSE(accepted(Parameters{{"send_speed", "30.5"}}));
  EXPECT_FALSE(accepted(Parameters{{"send_speed", "nan"}}));
  EXPECT_FALSE(accepted(Parameters{{"send_speed", "inf"}}));
  EXPECT_FALSE(accepted(Parameters{{"send_speed", ""}}));
  EXPECT_FALSE(accepted(Parameters{{"send_speed", "256"}}));
}

// #186: 0 asks nothing, and the range stops under the control loop's 50.
TEST(Parameters, TheSerialPriorityStaysUnderTheControlLoop)
{
  EXPECT_TRUE(accepted(Parameters{{"serial_priority", "0"}}));
  EXPECT_TRUE(accepted(Parameters{{"serial_priority", "49"}}));
  EXPECT_EQ(
    refusal("serial_priority", "-1"),
    "Parameter 'serial_priority' is '-1'; use a whole number in [0, 49].");
  EXPECT_EQ(
    refusal("serial_priority", "50"),
    "Parameter 'serial_priority' is '50'; use a whole number in [0, 49].");
  EXPECT_FALSE(accepted(Parameters{{"serial_priority", "45.5"}}));
  EXPECT_FALSE(accepted(Parameters{{"serial_priority", "nan"}}));
  EXPECT_FALSE(accepted(Parameters{{"serial_priority", "inf"}}));
  EXPECT_FALSE(accepted(Parameters{{"serial_priority", ""}}));
}

TEST(Parameters, AFractionWhereAWholeNumberIsExpectedIsRefused)
{
  EXPECT_FALSE(accepted(Parameters{{"tracking_error_ms", "300.5"}}));
  EXPECT_FALSE(accepted(Parameters{{"servo_temp_limit_c", "45.0"}}));
  EXPECT_FALSE(accepted(Parameters{{"moving_period_ms", "40ms"}}));
  EXPECT_FALSE(accepted(Parameters{{"supervisor_timeout_ms", "0.5"}}));
}

// from_chars reads "nan", "inf" and "-inf" as numbers: the range check is what refuses them.
TEST(Parameters, NotANumberIsRefused)
{
  EXPECT_FALSE(accepted(Parameters{{"tracking_error_deg", "nan"}}));
  EXPECT_FALSE(accepted(Parameters{{"velocity_filter_alpha", "nan"}}));
  EXPECT_FALSE(accepted(Parameters{{"tracking_error_deg", "inf"}}));
  EXPECT_FALSE(accepted(Parameters{{"tracking_error_deg", "-inf"}}));
  EXPECT_FALSE(accepted(Parameters{{"velocity_filter_alpha", "inf"}}));
  EXPECT_FALSE(accepted(Parameters{{"velocity_filter_alpha", "-inf"}}));
  EXPECT_FALSE(accepted(Parameters{{"tracking_error_ms", "abc"}}));
  EXPECT_FALSE(accepted(Parameters{{"tracking_error_deg", ""}}));
  EXPECT_FALSE(accepted(Parameters{{"supervisor_timeout_ms", "off"}}));
  EXPECT_FALSE(accepted(Parameters{{"supervisor_timeout_ms", ""}}));
}

// #150: the wait for the sync-write only counts when the Atom is late, so it may be longer than
// the period. The old settle is no parameter any more: its name is unknown, like a typo.
TEST(Parameters, TheEchoTimeoutMayBeLongerThanThePeriod)
{
  EXPECT_TRUE(accepted(Parameters{{"moving_period_ms", "25"}, {"echo_timeout_ms", "60"}}));
  EXPECT_TRUE(accepted(Parameters{{"moving_period_ms", "20"}, {"echo_timeout_ms", "80"}}));
  EXPECT_FALSE(accepted(Parameters{{"send_settle_ms", "30"}}));
}

TEST(Parameters, TheSpecialParametersKeepTheirRules)
{
  EXPECT_EQ(refusal("backend", "real"), "Parameter 'backend' is 'real'; use 'serial' or 'fake'.");
  EXPECT_EQ(
    refusal("fake_mode", "slow"), "Parameter 'fake_mode' is 'slow'; use 'instant' or 'measured'.");
  EXPECT_EQ(refusal("fake_mode", ""), "Parameter 'fake_mode' is ''; use 'instant' or 'measured'.");
  EXPECT_TRUE(accepted(Parameters{{"fake_mode", "instant"}}));
  EXPECT_EQ(refusal("port", ""), "Parameter 'port' is empty.");
  EXPECT_EQ(refusal("baud", "9600"), "Parameter 'baud' is '9600'; use 115200 or 1000000.");
  EXPECT_EQ(
    refusal("velocity_filter_alpha", "0"),
    "Parameter 'velocity_filter_alpha' is '0'; use a number in (0, 1].");
  EXPECT_FALSE(accepted(Parameters{{"velocity_filter_alpha", "1.5"}}));
  EXPECT_TRUE(accepted(Parameters{{"velocity_filter_alpha", "1"}}));
  EXPECT_EQ(
    refusal("pose_from_poll", "yes"),
    "Parameter 'pose_from_poll' is 'yes'; use 'true' or 'false'.");
  EXPECT_TRUE(accepted(Parameters{{"pose_from_poll", "true"}}));
  EXPECT_TRUE(accepted(Parameters{{"pose_from_poll", "false"}}));
  EXPECT_EQ(
    refusal("load_relief", "on"), "Parameter 'load_relief' is 'on'; use 'true' or 'false'.");
  EXPECT_TRUE(accepted(Parameters{{"load_relief", "true"}}));
}

// The INFO line of on_init, the same text as before #163.
TEST(Parameters, TheInfoLineHasEveryValue)
{
  EXPECT_EQ(
    describe(HardwareConfig{}),
    "Backend 'serial', port /dev/ttyTHS1 at 1000000 baud, velocity filter alpha 0.300, moving "
    "period 33 ms, echo timeout 60 ms, pose from poll on, servo temperature limit 70 degC, "
    "tracking error 8.0 deg for 300 ms, supervisor timeout 500 ms, load relief on, send speed 30, "
    "serial thread priority 45, servo_gains_file none.");
}

// #160: the INFO line names the gains file the driver will write at activate.
TEST(Parameters, TheInfoLineHasTheServoGainsFile)
{
  HardwareConfig config{};
  config.servo_gains_file = "/ws/install/share/positronic_bringup/config/servo_gains.yaml";
  const std::string line{describe(config)};
  EXPECT_NE(line.find("servo_gains_file " + config.servo_gains_file), std::string::npos) << line;
}

// #122: the fake backend says which mode it moves in; the instant one keeps the old line.
TEST(Parameters, TheInfoLineHasTheFakeMode)
{
  HardwareConfig config{};
  config.backend = Backend::FAKE;
  EXPECT_EQ(describe(config).substr(0, 16), "Backend 'fake', ");
  config.fake_mode = positronic_hardware::FakeMode::MEASURED;
  EXPECT_EQ(describe(config).substr(0, 39), "Backend 'fake' in mode 'measured', port");
}
