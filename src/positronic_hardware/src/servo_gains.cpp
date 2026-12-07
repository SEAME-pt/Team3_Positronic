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

#include <yaml-cpp/node/parse.h>
#include <yaml-cpp/yaml.h>

#include "positronic_hardware/servo_gains.hpp"

namespace positronic_hardware
{

namespace
{
/// Puts `value` in the field of `gains` that NAMES[index] names.
void set_field(ServoGains & gains, std::size_t index, std::uint8_t value)
{
  switch (index) {
    case 0:
      gains.p = value;
      break;
    case 1:
      gains.d = value;
      break;
    case 2:
      gains.i = value;
      break;
    case 3:
      gains.start_force = value;
      break;
    case 4:
      gains.dead_zone_cw = value;
      break;
    default:
      gains.dead_zone_ccw = value;
      break;
  }
}
}  // namespace

bool parse_servo_gains(const std::string & file_path, ServoGainsTable & table, std::string & error)
{
  constexpr std::array<const char *, 6> NAMES{
    "p", "d", "i", "start_force", "dead_zone_cw", "dead_zone_ccw"};
  constexpr std::array<const char *, 6> JOINTS{"joint_1", "joint_2", "joint_3",
    "joint_4", "joint_5", "joint_6"};

  ServoGainsTable parsed{};  // filled here, copied to `table` only if the whole file is good
  try {
    const YAML::Node file{YAML::LoadFile(file_path)};
    if (!file.IsMap()) {
      error = "not a map of joint_1 ... joint_6";
      return false;
    }

    for (const auto & joint_item : file) {
      const std::string joint_name{joint_item.first.as<std::string>()};
      const auto * const joint_it{std::find(JOINTS.begin(), JOINTS.end(), joint_name)};
      if (joint_it == JOINTS.end()) {
        error = "unknown joint '" + joint_name + "'";
        return false;
      }
      // Position in JOINTS: joint_1 -> 0, joint_6 -> 5.
      const auto joint_index{static_cast<std::size_t>(std::distance(JOINTS.begin(), joint_it))};

      ServoGains gains{};
      std::array<bool, 6> seen{};  // which of the six keys this joint had
      for (const auto & item : joint_item.second) {
        const std::string key{item.first.as<std::string>()};
        const auto * const name_it{std::find(NAMES.begin(), NAMES.end(), key)};
        if (name_it == NAMES.end()) {
          error.assign(joint_name).append(": unknown key '").append(key).append("'");
          return false;
        }
        const auto name_index{static_cast<std::size_t>(std::distance(NAMES.begin(), name_it))};

        const int value{item.second.as<int>()};
        const int max{name_index < 4 ? 254 : 16};  // p, d, i, start_force: 254; dead zones: 16
        if (value < 0 || value > max) {
          error.assign(joint_name)
          .append(": ")
          .append(key)
          .append(" is ")
          .append(std::to_string(value))
          .append(", must be 0-")
          .append(std::to_string(max));
          return false;
        }
        set_field(gains, name_index, static_cast<std::uint8_t>(value));  // safe: checked above
        seen.at(name_index) = true;
      }

      // The joint is complete, check nothing was missing, then store it.
      for (std::size_t n{0}; n < NAMES.size(); ++n) {
        if (!seen.at(n)) {
          error = joint_name + ": missing '" + NAMES.at(n) + "'";
          return false;
        }
      }
      parsed.at(joint_index) = gains;
    }
  } catch (const YAML::Exception & e) {
    error = e.what();  // says what went wrong: missing file, bad syntax, "abc" instead of a number
    return false;
  }
  table = parsed;
  return true;
}

}  // namespace positronic_hardware
