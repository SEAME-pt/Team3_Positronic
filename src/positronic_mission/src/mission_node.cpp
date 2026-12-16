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

#include <rclcpp/logging.hpp>
#include <rclcpp_action/server.hpp>

#include "positronic_interfaces/action/go_to_pose.hpp"
#include "positronic_mission/mission_node.hpp"
#include "positronic_mission/motion_backend.hpp"
#include "positronic_mission/moveit_backend.hpp"
#include "positronic_mission/scene_check.hpp"

using namespace std::chrono_literals;

positronic_mission::MissionNode::MissionNode(const rclcpp::NodeOptions & options)
: LifecycleNode("mission_node", options)
{
  RCLCPP_INFO(get_logger(), "IN constructor");
  // The obstacles MoveIt must know before the arm moves: without them it plans through the
  // bench and the walls (#205). mission.launch.py passes the ids of planning_scene.yaml.
  declare_parameter("required_scene_objects", default_scene_objects());
  // Seconds without /joint_states before a WARN (#311): 30 messages a second, Wi-Fi gaps of
  // 0.2-0.4 s seen with the Jetson's power saving on (docs/03_verification/heartbeat_link), and
  // MoveIt waits 1 s for a recent state too.
  declare_parameter("joint_states_warn_s", 1.0);
}

positronic_mission::MissionNode::~MissionNode()
{
  state_ = State::INACTIVE;
  if (backend_) {
    backend_->stop();
  }
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
}

void positronic_mission::MissionNode::handle_reset(
  const std::shared_ptr<StateTrigger::Request> & /* request */,
  const std::shared_ptr<StateTrigger::Response> & response)
{
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    response->accepted = false;
    response->message = "Refused: Arm is not activated";
    return;
  }
  if (executing_) {
    response->accepted = false;
    response->message = "Refused: the last goal has not ended yet. Try again";
    return;
  }
  State expected = State::STOPPED;
  if (state_.compare_exchange_strong(expected, State::IDLE)) {
    response->accepted = true;
    response->message = "Reset done";
    return;
  }
  expected = State::ERROR;
  if (state_.compare_exchange_strong(expected, State::IDLE)) {
    response->accepted = true;
    response->message = "Reset done";
    return;
  }
  response->accepted = false;
  response->message = "Refused: State is not ERROR or STOPPED";
}

void positronic_mission::MissionNode::handle_emergency_stop(
  const std::shared_ptr<StateTrigger::Request> & /* request */,
  const std::shared_ptr<StateTrigger::Response> & response)
{
  State state_now = state_.load();
  // Set the arm to STOPPED, unless it is already in ERROR
  while (state_now != State::ERROR && !state_.compare_exchange_weak(state_now, State::STOPPED)) {
  }
  // Abort backend if it was executing
  if (backend_) {
    backend_->stop();
  }

  response->accepted = true;
  response->message =
    (state_now == State::ERROR) ? "Stopped. State kept as ERROR" : "Emergency Stop activated";
}

void positronic_mission::MissionNode::check_joint_states()
{
  if (!joint_states_watch_) {
    return;
  }
  using Clock = JointStatesWatch::Clock;
  const Clock::time_point now = Clock::now();
  // 0: no message yet. The steady clock counts from boot, so no message arrives at 0.
  const Clock::rep rep = joint_states_last_.load();
  const std::optional<Clock::time_point> last =
    rep == 0 ? std::nullopt : std::optional{Clock::time_point{Clock::duration{rep}}};
  switch (joint_states_watch_->check(now, last)) {
    case JointStatesWatch::Event::LOST:
      RCLCPP_WARN(
        get_logger(),
        "No /joint_states for %.2f s: the Jetson, the Wi-Fi or the driver stopped (see the "
        "Jetson's log)",
        std::chrono::duration<double>(joint_states_watch_->silence(now, last)).count());
      break;
    case JointStatesWatch::Event::BACK:
      RCLCPP_INFO(get_logger(), "/joint_states arriving again");
      break;
    case JointStatesWatch::Event::OK:
      break;
  }
}

void positronic_mission::MissionNode::reset_ptrs()
{
  mission_server_ = nullptr;
  publisher_ = nullptr;
  reset_state_ = nullptr;
  emergency_stop_ = nullptr;
  timer_ = nullptr;
  parking_sub_ = nullptr;
  parking_ = false;
  joint_states_sub_ = nullptr;
  joint_states_timer_ = nullptr;
  joint_states_watch_.reset();
}

positronic_mission::CallbackReturn positronic_mission::MissionNode::on_configure(
  const rclcpp_lifecycle::State & /* state */)
{
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

  RCLCPP_INFO(get_logger(), "IN on_configure");

  // An empty list would turn the scene check off: refuse it instead.
  required_scene_objects_ = get_parameter("required_scene_objects").as_string_array();
  if (required_scene_objects_.empty()) {
    RCLCPP_ERROR(get_logger(), "required_scene_objects is empty: the scene check needs ids");
    return CallbackReturn::FAILURE;
  }
  const double warn_s = get_parameter("joint_states_warn_s").as_double();
  const auto limit = JointStatesWatch::limit_from_seconds(warn_s);
  if (!limit) {
    RCLCPP_ERROR(
      get_logger(), "joint_states_warn_s is %f: it must be finite, above 0 and at most 3600",
      warn_s);
    return CallbackReturn::FAILURE;
  }
  joint_states_limit_ = *limit;

  // Create everything here
  publisher_ = create_publisher<Heartbeat>("/mission/heartbeat", qos);
  // thermal_park's flag, latched (reliable, transient local): true while it parks the arm.
  parking_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/thermal_park/parking", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
    [this](const std_msgs::msg::Bool & msg) {
      parking_ = msg.data;
    });
  reset_state_ = create_service<StateTrigger>(
    "/mission/reset", [this](
      const std::shared_ptr<StateTrigger::Request> & request,
      const std::shared_ptr<StateTrigger::Response> & response) {
      handle_reset(request, response);
    });
  emergency_stop_ = create_service<StateTrigger>(
    "/mission/stop", [this](
      const std::shared_ptr<StateTrigger::Request> & request,
      const std::shared_ptr<StateTrigger::Response> & response) {
      handle_emergency_stop(request, response);
    });

  mission_server_ = rclcpp_action::create_server<GoToPose>(
    this, "/mission/go_to_pose",
    [this](
      const rclcpp_action::GoalUUID & uuid, const std::shared_ptr<const GoToPose::Goal> & goal) {
      return handle_goal(uuid, goal);
    },
    [this](const std::shared_ptr<GoalHandle> & goal_handle) {
      return handle_cancel(goal_handle);
    },
    [this](const std::shared_ptr<GoalHandle> & goal_handle) {
      handle_accepted(goal_handle);
    });

  if (!backend_) {
    backend_ = std::make_shared<MoveitBackend>("arm");
  }

  timer_ = create_wall_timer(40ms, [this] {
        heart_beat();
  });
  timer_->cancel();

  joint_states_timer_ = create_wall_timer(1s, [this] {
        check_joint_states();
  });
  joint_states_timer_->cancel();

  return CallbackReturn::SUCCESS;
}

positronic_mission::CallbackReturn positronic_mission::MissionNode::on_cleanup(
  const rclcpp_lifecycle::State & /* state */)
{
  RCLCPP_INFO(get_logger(), "IN on_cleanup");
  state_ = State::INACTIVE;
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
  reset_ptrs();

  return CallbackReturn::SUCCESS;
}

positronic_mission::CallbackReturn positronic_mission::MissionNode::on_activate(
  const rclcpp_lifecycle::State & state)
{
  RCLCPP_INFO(get_logger(), "IN on_activate");

  if (!backend_->ready()) {
    RCLCPP_ERROR(get_logger(), "MoveIt not available, staying inactive");
    return CallbackReturn::FAILURE;
  }

  State expected = State::INACTIVE;
  state_.compare_exchange_strong(expected, State::IDLE);
  LifecycleNode::on_activate(state);

  timer_->reset();

  // Created here, not in on_configure, so the Jetson sends its copy (30 packets/s over Wi-Fi,
  // measured) only while the node watches. Any QoS the publisher offers: best effort takes
  // reliable and best-effort publishers alike.
  joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState & /* msg */) {
      joint_states_last_ = JointStatesWatch::Clock::now().time_since_epoch().count();
    });
  // Counted from now: no message since activate is reported like one that stopped.
  joint_states_watch_.emplace(joint_states_limit_, JointStatesWatch::Clock::now());
  joint_states_timer_->reset();

  return CallbackReturn::SUCCESS;
}

positronic_mission::CallbackReturn positronic_mission::MissionNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  RCLCPP_INFO(get_logger(), "IN on_deactivate");

  // Get the current State
  // Check if it's not ERROR. Then check if it didn't change from the last check
  // If it changed, retry with new value. If it didn't, set state_ = INACTIVE and exits loop
  // Using _weak because it can be faster on loops.
  // Don't use it for single checks since it can spuriously fail!
  State state_now = state_.load();
  while ((state_now == State::IDLE || state_now == State::MOVING) &&
    !state_.compare_exchange_weak(state_now, State::INACTIVE))
  {
  }
  if (backend_) {
    backend_->stop();
  }
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
  timer_->cancel();
  joint_states_timer_->cancel();
  joint_states_sub_ = nullptr;
  LifecycleNode::on_deactivate(state);

  return CallbackReturn::SUCCESS;
}

positronic_mission::CallbackReturn positronic_mission::MissionNode::on_shutdown(
  const rclcpp_lifecycle::State & /* state */)
{
  RCLCPP_INFO(get_logger(), "IN on_shutdown");

  state_ = State::INACTIVE;
  if (backend_) {
    backend_->stop();
  }
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
  reset_ptrs();

  return CallbackReturn::SUCCESS;
}

positronic_mission::CallbackReturn positronic_mission::MissionNode::on_error(
  const rclcpp_lifecycle::State & /* state */)
{
  RCLCPP_INFO(get_logger(), "IN on_error");

  state_ = State::INACTIVE;
  if (backend_) {
    backend_->stop();
  }
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
  reset_ptrs();

  return CallbackReturn::SUCCESS;
}

void positronic_mission::MissionNode::heart_beat()
{
  auto msg = Heartbeat();
  msg.stamp = now();

  // Update msg state from the actual state
  msg.state = static_cast<uint8_t>(state_.load());
  msg.node_name = get_name();

  publisher_->publish(msg);
}

rclcpp_action::GoalResponse positronic_mission::MissionNode::handle_goal(
  const rclcpp_action::GoalUUID & /* uuid */, const std::shared_ptr<const GoToPose::Goal> & goal)
{
  if (goal == nullptr) {
    RCLCPP_WARN(get_logger(), "Rejected, No goal");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_WARN(get_logger(), "Rejected, node is not activated");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Decide if a pose or path is sent
  // Parse them and return an error string if there is any
  const std::string reason = validate_input(goal);
  if (!reason.empty()) {
    RCLCPP_WARN(get_logger(), "Rejected, %s", reason.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Only an idle arm asks move_group for its scene (below, up to SCENE_QUERY_TIMEOUT). This
  // callback shares its thread with the e-stop service, so a goal sent while the arm moves must
  // never block here.
  if (state_ != State::IDLE) {
    RCLCPP_WARN(get_logger(), "Rejected, arm is not idle");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Asked before every goal, not once: a move_group that restarts comes back without the
  // obstacles, and MoveIt would plan through them (#205).
  const std::string scene_reason =
    check_scene_objects(required_scene_objects_, backend_->world_object_ids());
  if (!scene_reason.empty()) {
    RCLCPP_WARN(get_logger(), "Rejected, %s", scene_reason.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  // thermal_park is sending the arm to its rest pose (#208): a goal now would fight the park.
  // Read last, after the scene query (up to SCENE_QUERY_TIMEOUT), so the latest flag counts.
  if (parking_) {
    RCLCPP_WARN(get_logger(), "Rejected, arm is parking");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // If state_ == expected, set state_ to State::MOVING
  // Else, set expected to state_
  State expected = State::IDLE;
  if (!state_.compare_exchange_strong(expected, State::MOVING)) {
    RCLCPP_WARN(get_logger(), "Rejected, arm is not idle");
    return rclcpp_action::GoalResponse::REJECT;
  }
  backend_->reset_stop();

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse positronic_mission::MissionNode::handle_cancel(
  const std::shared_ptr<GoalHandle> & /* goal_handle */)
{
  // Accepting all cancelations for now
  RCLCPP_INFO(get_logger(), "Cancel requested");
  if (backend_) {
    backend_->stop();
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void positronic_mission::MissionNode::handle_accepted(
  const std::shared_ptr<GoalHandle> & goal_handle)
{
  // Join thread if a goal was finished. Before starting a second goal
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
  // Set after the join, so an old thread can never clear it while this goal runs (#291)
  executing_ = true;
  // Needs to execute it in a thread to not block the node
  auto exec_function = [this, goal_handle]() {
      execute(goal_handle);
      executing_ = false;
    };
  exec_thread_ = std::thread(exec_function);
}

positronic_mission::MotionOutcome positronic_mission::MissionNode::run_backend(
  const std::shared_ptr<const positronic_interfaces::action::GoToPose::Goal> & goal)
{
  try {
    // Blocking call made to Moveit
    switch (goal->mode) {
      case (GoToPose::Goal::MODE_POSE):
        return backend_->plan_and_execute(goal->target_pose);
        break;
      case (GoToPose::Goal::MODE_CARTESIAN):
        return backend_->plan_and_execute_cartesian(goal->cartesian_path);
        break;
      default:
        RCLCPP_WARN(get_logger(), "Invalid Goal Mode. Arm is back to IDLE");
        return MotionOutcome::PLANNING_FAILED;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Backend threw: %s", e.what());
    backend_->stop();
    return MotionOutcome::EXECUTION_FAILED;
  } catch (...) {
    // Backup catch for unknown throws
    RCLCPP_ERROR(get_logger(), "Unknown Throw. Treated as execution failed");
    backend_->stop();
    return MotionOutcome::EXECUTION_FAILED;
  }
}

void positronic_mission::MissionNode::execute(const std::shared_ptr<GoalHandle> & goal_handle)
{
  RCLCPP_INFO(get_logger(), "Executing");

  // Read the received goal from the client
  auto goal = goal_handle->get_goal();

  // Create empty feedback and result, to be populated by me
  auto feedback = std::make_shared<GoToPose::Feedback>();
  auto result = std::make_shared<GoToPose::Result>();
  feedback->stage = "executing";
  goal_handle->publish_feedback(feedback);

  // Throws are rare but can happen. Treating them as execution error
  const MotionOutcome outcome = run_backend(goal);

  if (!rclcpp::ok()) {
    // Protection for the lower checks. If mission_node is shutdown
    backend_->stop();
    return;
  }

  State expected = State::MOVING;
  // Client cancel
  if (outcome == MotionOutcome::PREEMPTED && goal_handle->is_canceling()) {
    // If state is different than MOVING, don't touch it.
    state_.compare_exchange_strong(expected, State::STOPPED);
    // Cancel anyways because arm was or STOPPED or ERROR
    result->code = GoToPose::Result::CANCELED;
    goal_handle->canceled(result);
    RCLCPP_INFO(get_logger(), "Goal canceled");
    return;
  }
  // Someone else changed the State (emergency stop, deactivate mission_node)
  if (state_ != State::MOVING || outcome == MotionOutcome::PREEMPTED) {
    state_.compare_exchange_strong(expected, State::STOPPED);
    result->code = (expected == State::ERROR) ? GoToPose::Result::ERROR : GoToPose::Result::STOPPED;
    goal_handle->abort(result);
    RCLCPP_INFO(get_logger(), "Force stop activated");
    return;
  }
  // Planning failed
  if (outcome == MotionOutcome::PLANNING_FAILED) {
    state_.compare_exchange_strong(expected, State::IDLE);
    result->code = GoToPose::Result::REJECTED;
    goal_handle->abort(result);
    RCLCPP_INFO(get_logger(), "Moveit planning failed");
    return;
  }
  // Execution failed
  if (outcome == MotionOutcome::EXECUTION_FAILED) {
    state_.compare_exchange_strong(expected, State::ERROR);
    result->code = GoToPose::Result::ERROR;
    goal_handle->abort(result);
    RCLCPP_INFO(get_logger(), "Execution failed");
    return;
  }
  // Success
  if (state_.compare_exchange_strong(expected, State::IDLE)) {
    result->success = true;
    result->code = GoToPose::Result::OK;
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "Goal achieved");
    // Just a backup check. Shouldn't be reachable
  } else {
    result->code = GoToPose::Result::STOPPED;
    goal_handle->abort(result);
    RCLCPP_INFO(get_logger(), "State changed after execution");
  }
}

/* This is the topic to report errors. Future idea?
 *
 * auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
                .reliable()
                .transient_local();   // late joiners receive the last 10 messages
 *
 */

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(positronic_mission::MissionNode)
