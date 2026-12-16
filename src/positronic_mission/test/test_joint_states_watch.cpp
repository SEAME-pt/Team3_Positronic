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
//
// AI-generated (Claude, Anthropic).
// Prompt:
//   #311: test JointStatesWatch without ROS (messages arriving; just under, exactly at and just
//   past the limit; LOST on every check while silent; one BACK then OK, and LOST again; no
//   message since the start; a message from before the start not counted), the limit from
//   joint_states_warn_s (1 s, 10 s, 1 ms accepted; zero, -0, negative, NaN, infinities, past
//   10 s, 300 (milliseconds by mistake) and 1e300 refused), and that the node's configure
//   refuses 0 and NaN.

#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>

#include "mission_fixture.hpp"
#include "positronic_mission/joint_states_watch.hpp"

using positronic_mission::JointStatesWatch;
using positronic_mission::MissionNode;
using positronic_mission::MockBackend;
using positronic_mission::test::LifeState;
using positronic_mission::test::MissionNodeTest;
using Event = JointStatesWatch::Event;
using Clock = JointStatesWatch::Clock;
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""ns;
using std::chrono_literals::operator""s;

namespace
{
const Clock::time_point T0{};  // Any time point: the watch only uses differences.
}  // namespace

TEST(JointStatesWatch, MessagesArrivingAreOk)
{
  JointStatesWatch watch{1s, T0};
  EXPECT_EQ(watch.check(T0 + 10s, T0 + 10s - 33ms), Event::OK);
  EXPECT_EQ(watch.check(T0 + 11s, T0 + 11s - 33ms), Event::OK);
}

TEST(JointStatesWatch, AtTheLimitIsOkJustPastIsLost)
{
  JointStatesWatch watch{1s, T0};
  EXPECT_EQ(watch.check(T0 + 10s + 999ms, T0 + 10s), Event::OK);
  EXPECT_EQ(watch.check(T0 + 11s, T0 + 10s), Event::OK);
  EXPECT_EQ(watch.check(T0 + 11s + 1ns, T0 + 10s), Event::LOST);
}

TEST(JointStatesWatch, LostOnEveryCheckWhileSilent)
{
  JointStatesWatch watch{1s, T0};
  EXPECT_EQ(watch.check(T0 + 12s, T0 + 10s), Event::LOST);
  EXPECT_EQ(watch.check(T0 + 13s, T0 + 10s), Event::LOST);
  EXPECT_EQ(watch.check(T0 + 70s, T0 + 10s), Event::LOST);
  EXPECT_EQ(watch.silence(T0 + 70s, T0 + 10s), 60s);
}

TEST(JointStatesWatch, BackOnceThenOk)
{
  JointStatesWatch watch{1s, T0};
  EXPECT_EQ(watch.check(T0 + 12s, T0 + 10s), Event::LOST);
  EXPECT_EQ(watch.check(T0 + 13s, T0 + 13s - 33ms), Event::BACK);
  EXPECT_EQ(watch.check(T0 + 14s, T0 + 14s - 33ms), Event::OK);
  // Lost again after coming back: reported again.
  EXPECT_EQ(watch.check(T0 + 16s, T0 + 14s), Event::LOST);
}

TEST(JointStatesWatch, NoMessageSinceTheStartCountsFromTheStart)
{
  JointStatesWatch watch{1s, T0 + 10s};
  EXPECT_EQ(watch.check(T0 + 11s, std::nullopt), Event::OK);
  EXPECT_EQ(watch.check(T0 + 11s + 1ns, std::nullopt), Event::LOST);
  EXPECT_EQ(watch.silence(T0 + 13s, std::nullopt), 3s);
}

TEST(JointStatesWatch, MessageFromBeforeTheStartDoesNotCount)
{
  // A message from before an earlier deactivate: the silence counts from the new start.
  JointStatesWatch watch{1s, T0 + 10s};
  EXPECT_EQ(watch.check(T0 + 11s, T0 + 2s), Event::OK);
  EXPECT_EQ(watch.check(T0 + 12s, T0 + 2s), Event::LOST);
  EXPECT_EQ(watch.silence(T0 + 12s, T0 + 2s), 2s);
}

TEST(JointStatesWatch, LimitFromSeconds)
{
  EXPECT_EQ(JointStatesWatch::limit_from_seconds(1.0), std::optional<Clock::duration>{1s});
  EXPECT_EQ(JointStatesWatch::limit_from_seconds(10.0), std::optional<Clock::duration>{10s});
  EXPECT_TRUE(JointStatesWatch::limit_from_seconds(1e-3).has_value());
}

TEST(JointStatesWatch, LimitFromSecondsRefusesBadValues)
{
  constexpr double INF = std::numeric_limits<double>::infinity();
  for (const double bad :
    {0.0, -0.0, -1.0, 10.001, 300.0, 1e300, INF, -INF, std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_FALSE(JointStatesWatch::limit_from_seconds(bad).has_value()) << bad;
  }
}

TEST_F(MissionNodeTest, ConfigureFailsWithABadJointStatesWarnS)
{
  for (const double bad : {0.0, std::nan("")}) {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__node:=mission_node_bad_warn"});
    options.parameter_overrides({{"joint_states_warn_s", bad}});
    auto other = std::make_shared<MissionNode>(options);
    other->set_backend(std::make_shared<MockBackend>());
    EXPECT_EQ(other->configure().id(), LifeState::PRIMARY_STATE_UNCONFIGURED) << bad;
  }
}
