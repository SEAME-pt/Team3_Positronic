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

#ifndef POSITRONIC_HARDWARE__SERVO_GAINS_HPP_
#define POSITRONIC_HARDWARE__SERVO_GAINS_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace positronic_hardware
{
/// One joint's gains, as written to registers 21, 22, 23, 24, 26 and 27.
struct ServoGains
{
  std::uint8_t p{0};
  std::uint8_t d{0};
  std::uint8_t i{0};
  std::uint8_t start_force{0};
  std::uint8_t dead_zone_cw{0};
  std::uint8_t dead_zone_ccw{0};
};

/// Index 0 is joint_1. nullopt: the joint isn't in the file, so its servo is left as it is.
using ServoGainsTable = std::array<std::optional<ServoGains>, 6>;

/// Reads and checks `path` into `table`. False with `error` set if the file is refused.
bool parse_servo_gains(const std::string & file_path, ServoGainsTable & table, std::string & error);

}  // namespace positronic_hardware

#endif  // POSITRONIC_HARDWARE__SERVO_GAINS_HPP_
