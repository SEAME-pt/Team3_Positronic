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

#include "positronic_mission/moveit_backend.hpp"

#include <chrono>
#include <memory>
#include <optional>
#include <thread>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/utils/moveit_error_code.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"

#include "positronic_mission/motion_backend.hpp"
#include "positronic_mission/pose_validation.hpp"
#include "positronic_mission/scene_check.hpp"

namespace positronic_mission
{
using moveit::core::MoveItErrorCode;

// Max distance in meters between interpolated points. For the endpoint
static constexpr double EEF_STEP = 0.01;
// How much of the Cartesian Path moveit could achieve. 1.0 is the whole path
static constexpr double MIN_PLAN_FRACTION = 0.999;
// How often a pending stop is sent again while move_group has not ended the execution (#291).
static constexpr std::chrono::milliseconds STOP_REPEAT_PERIOD{20};

// MoveIt ends a stopped execution as ABORTED with PREEMPTED, or with CONTROL_FAILED when the
// stop lands as its execution thread starts: this node's stop decides, not the error code.
// PREEMPTED without it is a stop from another client.
static MotionOutcome outcome_of(
  const rclcpp_action::ClientGoalHandle<moveit_msgs::action::ExecuteTrajectory>::WrappedResult &
  wrapped,
  bool stopped)
{
  using moveit_msgs::msg::MoveItErrorCodes;
  if (stopped || wrapped.result->error_code.val == MoveItErrorCodes::PREEMPTED) {
    return MotionOutcome::PREEMPTED;
  }
  if (
    wrapped.code != rclcpp_action::ResultCode::SUCCEEDED ||
    wrapped.result->error_code.val != MoveItErrorCodes::SUCCESS)
  {
    return MotionOutcome::EXECUTION_FAILED;
  }
  return MotionOutcome::OK;
}

MoveitBackend::MoveitBackend(std::string group_name)
: group_name_(std::move(group_name))
{
  node_ = std::make_shared<rclcpp::Node>(
    "positronic_mission_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  // Made here, not in ready(): the tests play move_group without MoveIt, and a stop() before
  // ready() still reaches move_group.
  execute_client_ = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(
    node_, "execute_trajectory");
  // The topic and QoS move_group subscribes with
  // (TrajectoryExecutionManager::EXECUTION_EVENT_TOPIC).
  stop_event_pub_ = node_->create_publisher<std_msgs::msg::String>(
    "trajectory_execution_event", rclcpp::ServicesQoS());

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {
        executor_->spin();
  });
  // Wait until spinning, so the destructor's executor_->cancel() can't come before spin().
  while (!executor_->is_spinning() && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

MoveitBackend::~MoveitBackend()
{
  try {
    MoveitBackend::stop();
  } catch (const std::exception & e) {
    // A destructor must not throw. stop() can only fail on the publish.
    RCLCPP_ERROR(node_->get_logger(), "stop() failed while destroying the backend: %s", e.what());
  }
  executor_->cancel();
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
}

MotionOutcome MoveitBackend::plan_and_execute(const geometry_msgs::msg::PoseStamped & pose)
{
  // Blocking. Called from the execute thread.
  if (stop_requested_) {
    return MotionOutcome::PREEMPTED;
  }

  if (!move_group_) {
    return MotionOutcome::PLANNING_FAILED;
  }

  // Set the pose
  if (!move_group_->setPoseTarget(pose)) {
    return MotionOutcome::PLANNING_FAILED;
  }

  // Create an empty plan, plan into it
  moveit::planning_interface::MoveGroupInterface::Plan plan;

  if (move_group_->plan(plan) != MoveItErrorCode::SUCCESS) {
    return MotionOutcome::PLANNING_FAILED;
  }

  return execute_trajectory(plan.trajectory);
}

MotionOutcome MoveitBackend::plan_and_execute_cartesian(
  const std::vector<geometry_msgs::msg::Pose> & waypoints)
{
  if (stop_requested_) {
    return MotionOutcome::PREEMPTED;
  }

  if (!move_group_) {
    return MotionOutcome::PLANNING_FAILED;
  }

  moveit_msgs::msg::MoveItErrorCodes error_code;
  moveit_msgs::msg::RobotTrajectory trajectory;
  const bool avoid_collisions = true;

  if (
    move_group_->computeCartesianPath(
      waypoints, EEF_STEP, trajectory, avoid_collisions, &error_code) < MIN_PLAN_FRACTION)
  {
    return MotionOutcome::PLANNING_FAILED;
  }
  if (error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    return MotionOutcome::PLANNING_FAILED;
  }

  return execute_trajectory(trajectory);
}

MotionOutcome MoveitBackend::execute_trajectory(
  const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  using moveit_msgs::action::ExecuteTrajectory;

  if (move_group_stuck_) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "execute_trajectory: move_group did not end an earlier stopped execution. Restart "
      "move_group and this node.");
    return MotionOutcome::EXECUTION_FAILED;
  }
  if (!execute_client_->wait_for_action_server(EXECUTE_SERVER_TIMEOUT)) {
    RCLCPP_WARN(node_->get_logger(), "move_group not answering on execute_trajectory");
    return MotionOutcome::EXECUTION_FAILED;
  }
  // The last check before the goal goes out: a stop during planning or during the wait above.
  if (stop_requested_) {
    return MotionOutcome::PREEMPTED;
  }

  // #291: move_group drops a "stop" that comes before its execution has started, that is
  // until TrajectoryExecutionManager::execute() starts it, after push() and validate(). So
  // while a stop is pending it is sent again every STOP_REPEAT_PERIOD until move_group
  // replies: the first one after the start stops the arm. Without a stop there is no time
  // limit, as in MoveGroupInterface::execute(): MoveIt's execution monitoring bounds a
  // trajectory that never ends. With one, STOP_GIVE_UP. False when the wait ends without a
  // reply.
  std::optional<std::chrono::steady_clock::time_point> give_up_at;
  const auto wait_for_move_group = [this, &give_up_at](const auto & future) {
      while (future.wait_for(STOP_REPEAT_PERIOD) != std::future_status::ready) {
        if (stop_requested_) {
          publish_stop();
          const auto now = std::chrono::steady_clock::now();
          if (!give_up_at) {
            give_up_at = now + STOP_GIVE_UP;
          } else if (now >= *give_up_at) {
            RCLCPP_ERROR(
            node_->get_logger(),
            "execute_trajectory: move_group did not end the execution within %d s of the "
            "stop. Restart move_group before anything else moves the arm (a goal it holds can "
            "still run once it frees up), then this node.",
            static_cast<int>(STOP_GIVE_UP.count()));
            move_group_stuck_ = true;
            return false;
          }
        }
      // False when move_group leaves the graph (at once on a clean exit, after the DDS lease
      // if it crashed) and after rclcpp::shutdown() (Ctrl+C).
        if (!execute_client_->action_server_is_ready()) {
          RCLCPP_WARN(node_->get_logger(), "execute_trajectory: move_group went away");
          return false;
        }
      }
      return true;
    };

  ExecuteTrajectory::Goal goal;
  goal.trajectory = trajectory;
  // node_ spins on spin_thread_, so the replies arrive while this thread waits.
  const auto goal_future = execute_client_->async_send_goal(goal);
  if (!wait_for_move_group(goal_future)) {
    return MotionOutcome::EXECUTION_FAILED;
  }
  const auto & handle = goal_future.get();
  if (!handle) {
    RCLCPP_WARN(node_->get_logger(), "execute_trajectory: move_group rejected the goal");
    return MotionOutcome::EXECUTION_FAILED;
  }
  const auto result_future = execute_client_->async_get_result(handle);
  if (!wait_for_move_group(result_future)) {
    return MotionOutcome::EXECUTION_FAILED;
  }
  return outcome_of(result_future.get(), stop_requested_);
}

void MoveitBackend::publish_stop()
{
  // What MoveGroupInterface::stop() sends.
  std_msgs::msg::String event;
  event.data = "stop";
  stop_event_pub_->publish(event);
}

void MoveitBackend::stop()
{
  stop_requested_ = true;
  publish_stop();
}

// Clears a pending stop. Called by the node only when a new goal is accepted.
void MoveitBackend::reset_stop()
{
  stop_requested_ = false;
}

bool MoveitBackend::ready()
{
  if (move_group_) {
    return true;
  }
  // These parameters will only exist if the launch file has them
  // Which in our case is true. So it checks if the file was actually loaded
  if (
    !node_->has_parameter("robot_description") ||
    !node_->has_parameter("robot_description_semantic"))
  {
    RCLCPP_WARN(node_->get_logger(), "Moveit parameters missing");
    return false;
  }

  try {
    // Created here so discovery has time to finish before the first goal asks for the scene.
    if (!scene_client_) {
      scene_client_ =
        node_->create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
    }
    // Make sure the move_group responds before returning true.
    if (!check_client_) {
      check_client_ =
        rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node_, "move_action");
    }
    if (!check_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_WARN(node_->get_logger(), "move_group not answering on move_action");
      return false;
    }
    auto temp_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
      node_, group_name_, nullptr, rclcpp::Duration::from_seconds(2.0));

    // A Cartesian Path has no frame, so set here a default one.
    temp_group->setPoseReferenceFrame(BASE_FRAME);
    RCLCPP_INFO(
      node_->get_logger(), "Planning frame: %s, Reference frame: %s",
      temp_group->getPlanningFrame().c_str(), temp_group->getPoseReferenceFrame().c_str());
    // Only assign move_group once every setup is fine
    move_group_ = std::move(temp_group);
    return true;
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      node_->get_logger(), "Moveit not ready for group '%s': %s", group_name_.c_str(), e.what());
    return false;
  }
}

std::optional<std::vector<std::string>> MoveitBackend::world_object_ids()
{
  using moveit_msgs::msg::PlanningSceneComponents;
  using moveit_msgs::srv::GetPlanningScene;
  try {
    if (!scene_client_) {
      scene_client_ = node_->create_client<GetPlanningScene>("get_planning_scene");
    }
    const auto deadline = std::chrono::steady_clock::now() + SCENE_QUERY_TIMEOUT;
    if (!scene_client_->wait_for_service(SCENE_QUERY_TIMEOUT)) {
      RCLCPP_WARN(node_->get_logger(), "move_group not answering on get_planning_scene");
      return std::nullopt;
    }
    auto request = std::make_shared<GetPlanningScene::Request>();
    request->components.components = PlanningSceneComponents::WORLD_OBJECT_NAMES;
    // node_ spins on spin_thread_, so the reply arrives while this thread waits.
    auto future = scene_client_->async_send_request(request);
    if (future.wait_until(deadline) != std::future_status::ready) {
      scene_client_->remove_pending_request(future);
      RCLCPP_WARN(node_->get_logger(), "get_planning_scene: no reply in time");
      return std::nullopt;
    }
    const auto response = future.get();
    std::vector<std::string> ids;
    ids.reserve(response->scene.world.collision_objects.size());
    for (const auto & object : response->scene.world.collision_objects) {
      ids.push_back(object.id);
    }
    return ids;
  } catch (const std::exception & e) {
    RCLCPP_WARN(node_->get_logger(), "get_planning_scene failed: %s", e.what());
    return std::nullopt;
  }
}
}  // namespace positronic_mission
