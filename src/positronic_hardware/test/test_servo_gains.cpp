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
//   Unit tests for parse_servo_gains (#160), the YAML of the servo gains the driver writes at
//   activate. The shipped file is accepted and holds the set chosen on 2 Dec 2026; a valid file
//   fills every field of every joint; a joint left out stays nullopt; 0, 254 and 16 are
//   accepted, 255, 17 and -1 refused with the joint and key in the error; an unknown key, an
//   unknown joint, a missing key, a value that is not a whole number, a missing file, broken
//   YAML, an empty file and a top level that is not a map are refused; a refused file leaves
//   the table as it was. Each test writes its own file in the temp directory: no arm, no ROS.

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

#include "positronic_hardware/servo_gains.hpp"

namespace
{

using positronic_hardware::parse_servo_gains;
using positronic_hardware::ServoGains;
using positronic_hardware::ServoGainsTable;

/// One joint line with every key, in the shipped file's layout.
std::string joint_line(
  int joint, int p, int d, int i, int start_force, int dead_zone_cw, int dead_zone_ccw)
{
  return "joint_" + std::to_string(joint) + ": {p: " + std::to_string(p) +
         ", d: " + std::to_string(d) + ", i: " + std::to_string(i) +
         ", start_force: " + std::to_string(start_force) +
         ", dead_zone_cw: " + std::to_string(dead_zone_cw) +
         ", dead_zone_ccw: " + std::to_string(dead_zone_ccw) + "}\n";
}

/// A file in the temp directory, removed when the test ends.
class GainsFile
{
public:
  explicit GainsFile(const std::string & content)
  : path_{
      std::filesystem::temp_directory_path() /
      ("positronic_servo_gains_" +
      std::string{::testing::UnitTest::GetInstance()->current_test_info()->name()} + ".yaml")}
  {
    std::ofstream file{path_};
    file << content;
  }
  ~GainsFile()
  {
    std::error_code ignored{};
    std::filesystem::remove(path_, ignored);
  }
  GainsFile(const GainsFile &) = delete;
  GainsFile & operator=(const GainsFile &) = delete;
  GainsFile(GainsFile &&) = delete;
  GainsFile & operator=(GainsFile &&) = delete;

  [[nodiscard]] std::string path() const
  {
    return path_.string();
  }

private:
  std::filesystem::path path_;
};

struct Outcome
{
  bool ok{false};
  ServoGainsTable table{};
  std::string error;
};

Outcome parse_text(const std::string & content)
{
  const GainsFile file{content};
  Outcome outcome{};
  outcome.ok = parse_servo_gains(file.path(), outcome.table, outcome.error);
  return outcome;
}

/// True when `gains` holds exactly these six values.
bool holds(
  const std::optional<ServoGains> & gains, int p, int d, int i, int start_force, int dead_zone_cw,
  int dead_zone_ccw)
{
  if (!gains.has_value()) {
    return false;
  }
  const ServoGains g{gains.value_or(ServoGains{})};
  return g.p == p && g.d == d && g.i == i && g.start_force == start_force &&
         g.dead_zone_cw == dead_zone_cw && g.dead_zone_ccw == dead_zone_ccw;
}

/// Six valid joints, each with distinct values, so a field in the wrong place shows.
std::string six_joints()
{
  std::string text{};
  for (int joint{1}; joint <= 6; ++joint) {
    text += joint_line(joint, 10 + joint, 20 + joint, 30 + joint, 40 + joint, joint, 16 - joint);
  }
  return text;
}

}  // namespace

// The file driver.launch.py passes by default: it must load, and hold the set chosen on
// 7 Dec 2026 (docs/03_verification/servo_gains/data/servo_params_chosen_20261207.json).
TEST(ServoGains, TheShippedFileHoldsTheChosenSet)
{
  if (!std::filesystem::exists(SHIPPED_GAINS_FILE)) {
    GTEST_SKIP() << SHIPPED_GAINS_FILE << " not found";
  }
  ServoGainsTable table{};
  std::string error{};
  ASSERT_TRUE(parse_servo_gains(SHIPPED_GAINS_FILE, table, error)) << error;
  EXPECT_TRUE(holds(table.at(0), 24, 20, 0, 20, 1, 1));
  EXPECT_TRUE(holds(table.at(1), 32, 8, 0, 20, 1, 1));
  EXPECT_TRUE(holds(table.at(2), 32, 8, 0, 20, 1, 1));
  EXPECT_TRUE(holds(table.at(3), 28, 25, 0, 20, 1, 1));
  EXPECT_TRUE(holds(table.at(4), 28, 25, 0, 10, 1, 1));
  EXPECT_TRUE(holds(table.at(5), 28, 25, 0, 20, 1, 1));
}

TEST(ServoGains, EveryFieldOfEveryJointLandsInItsPlace)
{
  const Outcome outcome{parse_text(six_joints())};
  ASSERT_TRUE(outcome.ok) << outcome.error;
  EXPECT_TRUE(outcome.error.empty());
  for (int joint{1}; joint <= 6; ++joint) {
    EXPECT_TRUE(holds(
      outcome.table.at(static_cast<std::size_t>(joint - 1)), 10 + joint, 20 + joint, 30 + joint,
      40 + joint, joint, 16 - joint))
      << "joint_" << joint;
  }
}

TEST(ServoGains, TheKeysMayComeInAnyOrderAndOnTheirOwnLines)
{
  const Outcome outcome{
    parse_text("joint_2:\n"
               "  dead_zone_ccw: 6\n"
               "  i: 3\n"
               "  start_force: 4\n"
               "  p: 1\n"
               "  dead_zone_cw: 5\n"
               "  d: 2\n")};
  ASSERT_TRUE(outcome.ok) << outcome.error;
  EXPECT_TRUE(holds(outcome.table.at(1), 1, 2, 3, 4, 5, 6));
}

// A joint left out of the file is left as it is on the arm: nullopt in the table.
TEST(ServoGains, AJointLeftOutStaysEmpty)
{
  const Outcome outcome{parse_text(joint_line(5, 32, 8, 2, 25, 3, 3))};
  ASSERT_TRUE(outcome.ok) << outcome.error;
  for (std::size_t index{0}; index < outcome.table.size(); ++index) {
    EXPECT_EQ(outcome.table.at(index).has_value(), index == 4) << "index " << index;
  }
  EXPECT_TRUE(holds(outcome.table.at(4), 32, 8, 2, 25, 3, 3));
}

TEST(ServoGains, TheEndsOfEveryRangeAreAccepted)
{
  const Outcome low{parse_text(joint_line(1, 0, 0, 0, 0, 0, 0))};
  ASSERT_TRUE(low.ok) << low.error;
  EXPECT_TRUE(holds(low.table.at(0), 0, 0, 0, 0, 0, 0));

  const Outcome high{parse_text(joint_line(6, 254, 254, 254, 254, 16, 16))};
  ASSERT_TRUE(high.ok) << high.error;
  EXPECT_TRUE(holds(high.table.at(5), 254, 254, 254, 254, 16, 16));
}

// One step past a range is refused, and the error says which joint and which key.
TEST(ServoGains, OneStepOutsideARangeIsRefusedWithTheJointAndKey)
{
  struct Case
  {
    std::string line;
    std::string key;
  };
  const std::array<Case, 12> cases{{
    {joint_line(3, 255, 8, 0, 0, 3, 3), "p"},
    {joint_line(3, 32, 255, 0, 0, 3, 3), "d"},
    {joint_line(3, 32, 8, 255, 0, 3, 3), "i"},
    {joint_line(3, 32, 8, 0, 255, 3, 3), "start_force"},
    {joint_line(3, 32, 8, 0, 0, 17, 3), "dead_zone_cw"},
    {joint_line(3, 32, 8, 0, 0, 3, 17), "dead_zone_ccw"},
    {joint_line(3, -1, 8, 0, 0, 3, 3), "p"},
    {joint_line(3, 32, -1, 0, 0, 3, 3), "d"},
    {joint_line(3, 32, 8, -1, 0, 3, 3), "i"},
    {joint_line(3, 32, 8, 0, -1, 3, 3), "start_force"},
    {joint_line(3, 32, 8, 0, 0, -1, 3), "dead_zone_cw"},
    {joint_line(3, 32, 8, 0, 0, 3, -1), "dead_zone_ccw"},
  }};
  for (const auto & c : cases) {
    const Outcome outcome{parse_text(c.line)};
    EXPECT_FALSE(outcome.ok) << c.line;
    EXPECT_NE(outcome.error.find("joint_3"), std::string::npos) << outcome.error;
    EXPECT_NE(outcome.error.find(c.key), std::string::npos) << outcome.error;
  }
}

// A value that does not fit a byte must not wrap into range: 256 is not 0, 300 is not 44.
TEST(ServoGains, ALargeValueDoesNotWrapIntoRange)
{
  for (const int value : {256, 300, 70000}) {
    const Outcome outcome{parse_text(joint_line(1, value, 8, 0, 0, 3, 3))};
    EXPECT_FALSE(outcome.ok) << value;
  }
}

TEST(ServoGains, AnUnknownKeyIsRefusedWithItsName)
{
  // dead_zone_cc: a typo of dead_zone_ccw, which would otherwise be ignored.
  const Outcome outcome{parse_text(
    "joint_2: {p: 32, d: 4, i: 16, start_force: 20, dead_zone_cw: 1, dead_zone_cc: 1}\n")};
  EXPECT_FALSE(outcome.ok);
  EXPECT_NE(outcome.error.find("joint_2"), std::string::npos) << outcome.error;
  EXPECT_NE(outcome.error.find("dead_zone_cc"), std::string::npos) << outcome.error;
}

TEST(ServoGains, AnUnknownJointIsRefusedWithItsName)
{
  for (const char * joint : {"joint_0", "joint_7", "jiont_1", "joint1", "J1"}) {
    const Outcome outcome{parse_text(
      std::string{joint} +
      ": {p: 32, d: 4, i: 16, start_force: 0, dead_zone_cw: 3, dead_zone_ccw: 3}\n")};
    EXPECT_FALSE(outcome.ok) << joint;
    EXPECT_NE(outcome.error.find(joint), std::string::npos) << outcome.error;
  }
}

TEST(ServoGains, AMissingKeyIsRefusedWithItsName)
{
  // No p: it must not be written as 0.
  const Outcome outcome{
    parse_text("joint_4: {d: 8, i: 2, start_force: 20, dead_zone_cw: 1, dead_zone_ccw: 1}\n")};
  EXPECT_FALSE(outcome.ok);
  EXPECT_NE(outcome.error.find("joint_4"), std::string::npos) << outcome.error;
  EXPECT_NE(outcome.error.find("'p'"), std::string::npos) << outcome.error;
}

TEST(ServoGains, AJointWithNoKeysIsRefused)
{
  EXPECT_FALSE(parse_text("joint_1: {}\n").ok);
  EXPECT_FALSE(parse_text("joint_1: 32\n").ok);
  EXPECT_FALSE(parse_text("joint_1:\n").ok);
}

TEST(ServoGains, AValueThatIsNotAWholeNumberIsRefused)
{
  for (const char * value : {"abc", "3.5", "", "[1, 2]", "true"}) {
    const Outcome outcome{parse_text(
      std::string{"joint_1: {p: "} + value +
      ", d: 4, i: 16, start_force: 0, dead_zone_cw: 3, dead_zone_ccw: 3}\n")};
    EXPECT_FALSE(outcome.ok) << "p: " << value;
    EXPECT_FALSE(outcome.error.empty()) << "p: " << value;
  }
}

TEST(ServoGains, AMissingFileIsRefused)
{
  ServoGainsTable table{};
  std::string error{};
  EXPECT_FALSE(parse_servo_gains("/nonexistent/positronic/servo_gains.yaml", table, error));
  EXPECT_FALSE(error.empty());
}

TEST(ServoGains, ATopLevelThatIsNotAMapIsRefused)
{
  // Empty file, a comment only, a list, a bare number, and broken YAML.
  for (const char * text :
    {"", "# nothing\n", "- joint_1\n- joint_2\n", "42\n", "joint_1: {p: 32, d: 4\n"})
  {
    const Outcome outcome{parse_text(text)};
    EXPECT_FALSE(outcome.ok) << "'" << text << "'";
    EXPECT_FALSE(outcome.error.empty()) << "'" << text << "'";
  }
}

// A file refused anywhere, even after good joints, changes nothing in the table it was given.
TEST(ServoGains, ARefusedFileLeavesTheTableAsItWas)
{
  ServoGainsTable table{};
  table.at(0) = ServoGains{1, 2, 3, 4, 5, 6};
  const GainsFile file{six_joints() + "joint_7: {p: 1}\n"};
  std::string error{};
  EXPECT_FALSE(parse_servo_gains(file.path(), table, error));
  EXPECT_TRUE(holds(table.at(0), 1, 2, 3, 4, 5, 6));
  for (std::size_t index{1}; index < table.size(); ++index) {
    EXPECT_FALSE(table.at(index).has_value()) << "index " << index;
  }
}

// A good file replaces the whole table: a joint it leaves out is cleared, not kept from before.
TEST(ServoGains, AGoodFileReplacesTheWholeTable)
{
  ServoGainsTable table{};
  table.at(0) = ServoGains{1, 2, 3, 4, 5, 6};
  const GainsFile file{joint_line(2, 32, 4, 16, 20, 1, 1)};
  std::string error{};
  ASSERT_TRUE(parse_servo_gains(file.path(), table, error)) << error;
  EXPECT_FALSE(table.at(0).has_value());
  EXPECT_TRUE(holds(table.at(1), 32, 4, 16, 20, 1, 1));
}
