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

#ifndef POSITRONIC_MISSION__MISSION_NODE_HPP_
#define POSITRONIC_MISSION__MISSION_NODE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_action/server.hpp"
#include "rclcpp_action/server_goal_handle.hpp"
#include "rclcpp_action/types.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

#include "positronic_interfaces/action/go_to_pose.hpp"
#include "positronic_interfaces/msg/heartbeat.hpp"
#include "positronic_interfaces/srv/state_trigger.hpp"
#include "positronic_mission/joint_states_watch.hpp"
#include "positronic_mission/motion_backend.hpp"
#include "positronic_mission/pose_validation.hpp"

namespace positronic_mission
{
using positronic_interfaces::action::GoToPose;
using positronic_interfaces::msg::Heartbeat;
using positronic_interfaces::srv::StateTrigger;
using GoalHandle = rclcpp_action::ServerGoalHandle<GoToPose>;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

enum class State : unsigned char
{
  IDLE,
  INACTIVE,
  MOVING,
  STOPPED,
  ERROR
};

// Make sure that the enum State is the same value as the Heartbeat.msg
static_assert(static_cast<uint8_t>(State::IDLE) == Heartbeat::STATE_IDLE);
static_assert(static_cast<uint8_t>(State::INACTIVE) == Heartbeat::STATE_INACTIVE);
static_assert(static_cast<uint8_t>(State::MOVING) == Heartbeat::STATE_MOVING);
static_assert(static_cast<uint8_t>(State::STOPPED) == Heartbeat::STATE_STOPPED);
static_assert(static_cast<uint8_t>(State::ERROR) == Heartbeat::STATE_ERROR);

class MissionNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit MissionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MissionNode() override;

  MissionNode(const MissionNode & rhs) = delete;
  MissionNode & operator=(const MissionNode & rhs) = delete;
  MissionNode(MissionNode && rhs) = delete;
  MissionNode & operator=(MissionNode && rhs) = delete;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & /* state */) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & /* state */) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & /* state */) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & /* state */) override;

  // Backend interface (mock or moveit)
  void set_backend(std::shared_ptr<MotionBackend> backend)
  {
    backend_ = std::move(backend);
  }

  // True while thermal_park's /thermal_park/parking flag is up (#208).
  [[nodiscard]] bool is_parking() const noexcept
  {
    return parking_;
  }

private:
  void reset_ptrs();
  void heart_beat();
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid, const std::shared_ptr<const GoToPose::Goal> & goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> & goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandle> & goal_handle);
  void execute(const std::shared_ptr<GoalHandle> & goal_handle);
  void handle_reset(
    const std::shared_ptr<StateTrigger::Request> & request,
    const std::shared_ptr<StateTrigger::Response> & response);
  void handle_emergency_stop(
    const std::shared_ptr<StateTrigger::Request> & request,
    const std::shared_ptr<StateTrigger::Response> & response);

  // Run the backend inside a try/catch block
  MotionOutcome run_backend(
    const std::shared_ptr<const positronic_interfaces::action::GoToPose::Goal> & goal);

  // Mission Node action server
  rclcpp_action::Server<GoToPose>::SharedPtr mission_server_{nullptr};

  // Heartbeat of the Node
  rclcpp_lifecycle::LifecyclePublisher<Heartbeat>::SharedPtr publisher_{nullptr};

  // Server that resets the State to IDLE
  rclcpp::Service<StateTrigger>::SharedPtr reset_state_{nullptr};

  // Server that forces a STOPPED State. Doesn't override ERROR State
  rclcpp::Service<StateTrigger>::SharedPtr emergency_stop_{nullptr};

  std::thread exec_thread_;
  // True from the start of a goal's thread to its end, which may come after a stop: a reset
  // before then would let the next goal clear the stop the old goal still needs (#291).
  std::atomic<bool> executing_{false};
  rclcpp::TimerBase::SharedPtr timer_{nullptr};
  std::atomic<State> state_{State::INACTIVE};

  // Backend interface (mock or moveit)
  std::shared_ptr<MotionBackend> backend_{nullptr};

  // Ids that must be in move_group's planning scene before a goal is accepted (#205).
  // Read from the parameter of the same name in on_configure.
  std::vector<std::string> required_scene_objects_;

  // True while thermal_park parks the arm (hot servo or idle, #208): goals are refused until
  // it ends. Latched on thermal_park's side, so a node configured mid-park learns it at once.
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr parking_sub_{nullptr};
  std::atomic<bool> parking_{false};

  // Warns in the log when /joint_states stops arriving from the Jetson (#311). The
  // subscription writes the time, the 1 s timer reads it: an atomic, as they may run on two
  // threads; 0 until the first message. The subscription lives from on_activate to
  // on_deactivate; the timer is created in on_configure and runs while active.
  void check_joint_states();
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_{nullptr};
  std::atomic<JointStatesWatch::Clock::rep> joint_states_last_{0};
  std::optional<JointStatesWatch> joint_states_watch_;
  JointStatesWatch::Clock::duration joint_states_limit_{};
  rclcpp::TimerBase::SharedPtr joint_states_timer_{nullptr};
};
}  // namespace positronic_mission

#endif  // POSITRONIC_MISSION__MISSION_NODE_HPP_
