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

MoveitBackend::MoveitBackend(std::string group_name)
: group_name_(std::move(group_name))
{
  node_ = std::make_shared<rclcpp::Node>(
    "positronic_mission_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {
        executor_->spin();
  });
  // Wait until spinning, so a cancel from the destructor can’t be lost
  while (!executor_->is_spinning() && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

MoveitBackend::~MoveitBackend()
{
  MoveitBackend::stop();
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

  // Stop happened while planning
  if (stop_requested_) {
    return MotionOutcome::PREEMPTED;
  }

  // Blocking call
  auto result = move_group_->execute(plan);
  if (stop_requested_ || result == MoveItErrorCode::PREEMPTED) {
    return MotionOutcome::PREEMPTED;
  }
  if (result != MoveItErrorCode::SUCCESS) {
    return MotionOutcome::EXECUTION_FAILED;
  }

  return MotionOutcome::OK;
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

  if (stop_requested_) {
    return MotionOutcome::PREEMPTED;
  }

  auto result = move_group_->execute(trajectory);
  if (stop_requested_ || result == MoveItErrorCode::PREEMPTED) {
    return MotionOutcome::PREEMPTED;
  }
  if (result != MoveItErrorCode::SUCCESS) {
    return MotionOutcome::EXECUTION_FAILED;
  }

  return MotionOutcome::OK;
}

void MoveitBackend::stop()
{
  stop_requested_ = true;
  if (move_group_) {
    move_group_->stop();
  }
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
    if (future.wait_for(SCENE_QUERY_TIMEOUT) != std::future_status::ready) {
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
