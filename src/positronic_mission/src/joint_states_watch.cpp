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

#include "positronic_mission/joint_states_watch.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>

namespace positronic_mission
{
JointStatesWatch::Clock::duration JointStatesWatch::silence(
  Clock::time_point now, std::optional<Clock::time_point> last) const noexcept
{
  // A message from before the start (an earlier activate) does not count.
  return now - (last ? std::max(*last, start_) : start_);
}

JointStatesWatch::Event JointStatesWatch::check(
  Clock::time_point now, std::optional<Clock::time_point> last) noexcept
{
  if (silence(now, last) > limit_) {
    lost_ = true;
    return Event::LOST;
  }
  if (lost_) {
    lost_ = false;
    return Event::BACK;
  }
  return Event::OK;
}

std::optional<JointStatesWatch::Clock::duration> JointStatesWatch::limit_from_seconds(
  double seconds) noexcept
{
  // Past 10 s the person at the laptop has seen it without the warning. The bound also refuses
  // a value written in milliseconds (200, 300, 500, like the other timeouts) and keeps the
  // conversion from overflowing.
  constexpr double MAX_SECONDS = 10.0;
  if (!std::isfinite(seconds) || seconds <= 0.0 || seconds > MAX_SECONDS) {
    return std::nullopt;
  }
  return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

}  // namespace positronic_mission
