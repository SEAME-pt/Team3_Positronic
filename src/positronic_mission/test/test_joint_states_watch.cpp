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
//   refuses 0 and NaN. Then the two lines of on_deactivate: the node subscribes to
//   /joint_states while active, not after a deactivate, and again after an activate (counted
//   in the ROS graph); and an inactive node writes no warning (the node's log lines are
//   captured: one warning while active with a 1 ms limit, none in 1.5 s after the deactivate).
//   And the subscription feeds the watch: with a 0.5 s limit, after the warning, messages
//   published on /joint_states give the "arriving again" line.

#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "mission_fixture.hpp"
#include "positronic_mission/joint_states_watch.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/joint_state.hpp"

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

// A second mission node with its own name, so the graph and the log tell it from the fixture's.
std::shared_ptr<MissionNode> make_node(const std::string & name, double warn_s = 1.0)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__node:=" + name});
  options.parameter_overrides({{"joint_states_warn_s", warn_s}});
  auto node = std::make_shared<MissionNode>(options);
  node->set_backend(std::make_shared<MockBackend>());
  return node;
}

// How many subscriptions to /joint_states the ROS graph shows for this node.
std::size_t joint_states_subscriptions(MissionNode & node)
{
  const auto all =
    node.get_node_graph_interface()->get_subscriptions_info_by_topic("/joint_states");
  return static_cast<std::size_t>(
    std::count_if(all.begin(), all.end(), [&node](const rclcpp::TopicEndpointInfo & info) {
      return info.node_name() == node.get_name();
    }));
}

// Keeps the lines one logger writes while it lives, and passes every line on to the handler
// that was installed (rclcpp's). rcutils takes a plain function, so the state is file-wide.
struct LogState
{
  std::mutex mutex;
  std::vector<std::string> lines;
  std::string name;
  rcutils_logging_output_handler_t previous = nullptr;
};
LogState log_state;

void capture_log(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
  if (name != nullptr && log_state.name == name) {
    va_list copy;
    va_copy(copy, *args);
    char text[512];
    vsnprintf(text, sizeof(text), format, copy);
    va_end(copy);
    const std::lock_guard<std::mutex> lock(log_state.mutex);
    log_state.lines.emplace_back(text);
  }
  if (log_state.previous != nullptr) {
    log_state.previous(location, severity, name, timestamp, format, args);
  }
}

class LogCapture
{
public:
  explicit LogCapture(const std::string & logger)
  {
    log_state.lines.clear();
    log_state.name = logger;
    log_state.previous = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture_log);
  }
  ~LogCapture()
  {
    rcutils_logging_set_output_handler(log_state.previous);
  }
  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;

  // Lines captured so far that contain `text`.
  static std::size_t count(const std::string & text)
  {
    const std::lock_guard<std::mutex> lock(log_state.mutex);
    return static_cast<std::size_t>(std::count_if(
      log_state.lines.begin(), log_state.lines.end(), [&text](const std::string & line) {
               return line.find(text) != std::string::npos;
      }));
  }
};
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

// on_deactivate drops the subscription, so the Jetson stops sending its copy over Wi-Fi.
// The graph learns of a subscription on a discovery thread: each count is polled, for
// wait_until's 2 s at most (a few ms when it works).
TEST_F(MissionNodeTest, SubscribesToJointStatesOnlyWhileActive)
{
  auto other = make_node("mission_node_subscribes");
  ASSERT_EQ(other->configure().id(), LifeState::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(other->activate().id(), LifeState::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(wait_until([&other] {
      return joint_states_subscriptions(*other) == 1;
  }));

  ASSERT_EQ(other->deactivate().id(), LifeState::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(wait_until([&other] {
      return joint_states_subscriptions(*other) == 0;
  }));

  ASSERT_EQ(other->activate().id(), LifeState::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(wait_until([&other] {
      return joint_states_subscriptions(*other) == 1;
  }));
  other->shutdown();
}

// on_deactivate cancels the 1 s timer: an inactive node, which no longer listens, must not
// warn that /joint_states stopped.
// The node has an executor of its own, spun by this thread. The fixture's executor, in another
// thread, would free the node's timer while this thread creates or destroys DDS entities: a crash.
TEST_F(MissionNodeTest, NoJointStatesWarningWhileInactive)
{
  const std::string warning = "No /joint_states";
  auto other = make_node("mission_node_quiet", 0.001);
  const LogCapture capture(other->get_logger().get_name());
  rclcpp::executors::SingleThreadedExecutor own;
  own.add_node(other->get_node_base_interface());
  ASSERT_EQ(other->configure().id(), LifeState::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(other->activate().id(), LifeState::PRIMARY_STATE_ACTIVE);

  // With a 1 ms limit and no publisher, the first check warns, 1 s after the activate.
  const auto warned = [&own, &warning] {
      own.spin_some();
      return LogCapture::count(warning) > 0;
    };
  EXPECT_TRUE(wait_until(warned, 3s));

  // A timer left running would warn again within 1 s: 1.5 s leaves half a period of margin.
  EXPECT_EQ(other->deactivate().id(), LifeState::PRIMARY_STATE_INACTIVE);
  const std::size_t before = LogCapture::count(warning);
  const auto warned_again = [&own, &warning, before] {
      own.spin_some();
      return LogCapture::count(warning) > before;
    };
  EXPECT_FALSE(wait_until(warned_again, 1500ms));
  other->shutdown();
}

// The subscription feeds the watch: after a silence, messages arriving are reported.
// An executor of its own, as in the test above.
TEST_F(MissionNodeTest, JointStatesArrivingAgainIsLogged)
{
  auto other = make_node("mission_node_back", 0.5);
  const LogCapture capture(other->get_logger().get_name());
  rclcpp::executors::SingleThreadedExecutor own;
  own.add_node(other->get_node_base_interface());
  auto pub_node = std::make_shared<rclcpp::Node>("joint_states_pub_back");
  auto pub = pub_node->create_publisher<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS());
  ASSERT_EQ(other->configure().id(), LifeState::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(other->activate().id(), LifeState::PRIMARY_STATE_ACTIVE);

  // Nothing is published yet: the first check, 1 s after the activate, is past the 0.5 s limit.
  const auto warned = [&own] {
      own.spin_some();
      return LogCapture::count("No /joint_states") > 0;
    };
  EXPECT_TRUE(wait_until(warned, 3s));

  // One message every 10 ms (wait_until's poll) until the next 1 s check sees them.
  const auto back = [&own, &pub] {
      pub->publish(sensor_msgs::msg::JointState{});
      own.spin_some();
      return LogCapture::count("/joint_states arriving again") > 0;
    };
  EXPECT_TRUE(wait_until(back, 3s));
  other->shutdown();
}
