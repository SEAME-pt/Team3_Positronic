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

#ifndef POSITRONIC_MISSION__MOVEIT_BACKEND_HPP_
#define POSITRONIC_MISSION__MOVEIT_BACKEND_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"
#include "moveit_msgs/action/move_group.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/client.hpp"
#include "std_msgs/msg/string.hpp"

#include "positronic_mission/motion_backend.hpp"

// Forwarding the class to the .cpp file
namespace moveit::planning_interface
{
class MoveGroupInterface;
}

namespace positronic_mission
{
// Real backend: connected to moveit interface
class MoveitBackend : public MotionBackend
{
public:
  explicit MoveitBackend(std::string group_name);
  ~MoveitBackend() override;
  MoveitBackend(const MoveitBackend &) = delete;
  MoveitBackend & operator=(const MoveitBackend &) = delete;
  MoveitBackend(MoveitBackend &&) = delete;
  MoveitBackend & operator=(MoveitBackend &&) = delete;

  // Blocking. Called from the execute thread. Execute a Pose.
  MotionOutcome plan_and_execute(const geometry_msgs::msg::PoseStamped & pose) override;

  // Blocking. Called from the execute thread. Execute a Cartesian Path.
  MotionOutcome plan_and_execute_cartesian(
    const std::vector<geometry_msgs::msg::Pose> & waypoints) override;

  // Must be safe to call from any thread. Makes a running
  // plan_and_execute return PREEMPTED.
  void stop() override;

  // Clears a pending stop. Called by the node only when a new goal is accepted.
  void reset_stop() override;

  // Creates the move_group_. If it's unavailable returns false
  // To be used in on_activate()
  bool ready() override;

  // Asks /get_planning_scene for the world object names only.
  std::optional<std::vector<std::string>> world_object_ids() override;

  // Blocking. Sends the trajectory to move_group's execute_trajectory action and waits for the
  // end. Public for the tests, which play the action server.
  MotionOutcome execute_trajectory(const moveit_msgs::msg::RobotTrajectory & trajectory);

  // How long move_group has to show its execute_trajectory action before a goal is sent.
  static constexpr std::chrono::seconds EXECUTE_SERVER_TIMEOUT{2};
  // How long move_group has, from the stop, to end the execution. Past it the backend gives up
  // (#291): MoveIt 2.12.4 can take a stop that lands as its execution thread starts without
  // waking waitForExecution(): if that is already waiting, the goal never ends (if not, it ends
  // as CONTROL_FAILED). Longer than validate()'s wait for the current state (1 s) plus a
  // controller switch.
  static constexpr std::chrono::seconds STOP_GIVE_UP{5};

private:
  std::string group_name_;
  std::thread spin_thread_;
  std::shared_ptr<rclcpp::Node> node_{nullptr};
  std::atomic<bool> stop_requested_{false};
  // Set when the backend gave up on a stopped execution. That goal holds the only thread of
  // move_group's execute_trajectory action server, so a later goal is never answered and would
  // wait forever: they fail at once instead, until move_group and this node are restarted.
  std::atomic<bool> move_group_stuck_{false};
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_{nullptr};
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_{nullptr};
  rclcpp_action::Client<moveit_msgs::action::MoveGroup>::SharedPtr check_client_{nullptr};
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_{nullptr};
  rclcpp_action::Client<moveit_msgs::action::ExecuteTrajectory>::SharedPtr execute_client_{nullptr};
  // move_group stops an execution only on a "stop" event on this topic. It accepts a cancel of
  // execute_trajectory and ignores it (MoveIt 2.12.4).
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stop_event_pub_{nullptr};

  void publish_stop();
};
}  // namespace positronic_mission

#endif  // POSITRONIC_MISSION__MOVEIT_BACKEND_HPP_
