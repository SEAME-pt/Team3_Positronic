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

#ifndef POSITRONIC_MISSION__JOINT_STATES_WATCH_HPP_
#define POSITRONIC_MISSION__JOINT_STATES_WATCH_HPP_

#include <chrono>
#include <optional>

namespace positronic_mission
{
// Tells the laptop that /joint_states stopped arriving from the Jetson (#311). Only for the
// log: the Jetson's watchdogs halt the arm (ADR 0006), this never stops or moves anything.
class JointStatesWatch
{
public:
  using Clock = std::chrono::steady_clock;

  enum class Event : unsigned char
  {
    OK,    // Messages arriving.
    LOST,  // Silent for longer than the limit; reported on every check while it lasts.
    BACK,  // The first check with messages again after a LOST.
  };

  // `start` is when the watch starts, the node's activate: until a message arrives after it,
  // the silence counts from there.
  JointStatesWatch(Clock::duration limit, Clock::time_point start) noexcept
  : limit_(limit),
    start_(start)
  {
  }

  // How long since the last message, or since the start if none has arrived after it.
  // `last` is std::nullopt when no message ever arrived.
  [[nodiscard]] Clock::duration silence(
    Clock::time_point now, std::optional<Clock::time_point> last) const noexcept;

  // Silent for exactly the limit is still OK.
  Event check(Clock::time_point now, std::optional<Clock::time_point> last) noexcept;

  // The limit from the joint_states_warn_s parameter: std::nullopt for NaN, infinity, zero, a
  // negative value or more than 10 s.
  static std::optional<Clock::duration> limit_from_seconds(double seconds) noexcept;

private:
  Clock::duration limit_;
  Clock::time_point start_;
  bool lost_{false};
};

}  // namespace positronic_mission

#endif  // POSITRONIC_MISSION__JOINT_STATES_WATCH_HPP_
