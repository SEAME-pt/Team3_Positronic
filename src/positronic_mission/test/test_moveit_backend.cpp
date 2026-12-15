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

// AI-generated (Claude, Anthropic).
// Prompt:
//   Test the real MoveitBackend without MoveIt running (#46, test review M1): a stop before
//   planning gives PREEMPTED, reset_stop clears it, a backend never connected to MoveIt gives
//   PLANNING_FAILED, and ready() is false, within a bounded time, when MoveIt is not there.
// Follow-up prompt (#205):
//   world_object_ids(): the ids a fake get_planning_scene service sends back, asked for the
//   world object names only; std::nullopt, within a bounded time, when nothing answers or the
//   service never replies.
// Follow-up prompt (#291):
//   execute_trajectory(): with a fake move_group that behaves like MoveIt 2.12.4 (a cancel is
//   accepted and ignored, "stop" events are taken on their own thread and dropped before the
//   execution starts, a stopped execution ends as abort with PREEMPTED or CONTROL_FAILED), a
//   stop before the goal is sent sends no goal, and a stop before the execution starts or
//   during it stops the execution; success, rejection, abort, a stop from another client, no
//   server, a server that goes away and a shutdown during the execution give the right
//   outcome. A move_group that never ends a stopped execution (MoveIt 2.12.4's missed wakeup)
//   makes the backend give up after STOP_GIVE_UP, and the next execution fails at once. The
//   fake waits for discovery like FakeSceneService.

// The node tests use MockBackend, which has its own copy of the stop check. These tests run
// the real backend's checks, the ones that protect the real arm. Planning and executing need a
// running move_group: that is sim or HIL evidence, not a unit test.

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "positronic_mission/motion_backend.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

#include "positronic_mission/moveit_backend.hpp"
#include "positronic_mission/pose_validation.hpp"
#include "positronic_mission/scene_check.hpp"

namespace
{
using positronic_mission::MotionOutcome;
using positronic_mission::MoveitBackend;

geometry_msgs::msg::PoseStamped any_pose()
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = positronic_mission::BASE_FRAME;
  pose.pose.position.x = 0.15;
  pose.pose.position.z = 0.20;
  pose.pose.orientation.w = 1.0;
  return pose;
}

std::vector<geometry_msgs::msg::Pose> any_path()
{
  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.reserve(2);

  geometry_msgs::msg::Pose pose_1;
  pose_1.position.x = 0.15;
  pose_1.position.z = 0.20;
  pose_1.orientation.w = 1.0;
  waypoints.push_back(pose_1);

  geometry_msgs::msg::Pose pose_2;
  pose_2.position.x = 0.30;
  pose_2.position.z = 0.205;
  pose_2.orientation.w = 1.0;
  waypoints.push_back(pose_2);

  return waypoints;
}

class MoveitBackendTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Arguments are only a safety net,
    // since moveit ready() now returns before Moveit is ever constructed
    const char * argv[] = {"test", "--ros-args",
      "-p", "robot_description_timeout:=0.1",
      "-p", "robot_description_semantic_timeout:=0.1"};
    rclcpp::init(6, argv);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    backend_ = std::make_unique<MoveitBackend>("arm");
  }

  std::unique_ptr<MoveitBackend> backend_;
};

using moveit_msgs::srv::GetPlanningScene;

// Plays move_group's get_planning_scene service on its own node and spin thread.
class FakeSceneService
{
public:
  // answer: false makes the service take requests and never reply
  FakeSceneService(std::vector<std::string> ids, bool answer)
  : ids_(std::move(ids)),
    node_(std::make_shared<rclcpp::Node>("fake_move_group"))
  {
    if (answer) {
      service_ = node_->create_service<GetPlanningScene>(
        "get_planning_scene", [this](
          const std::shared_ptr<GetPlanningScene::Request> & request,
          const std::shared_ptr<GetPlanningScene::Response> & response) {
          components_ = request->components.components;
          for (const auto & id : ids_) {
            moveit_msgs::msg::CollisionObject object;
            object.id = id;
            response->scene.world.collision_objects.push_back(object);
          }
        });
    } else {
      // Deferred-response signature: the request is taken and never answered.
      service_ = node_->create_service<GetPlanningScene>(
        "get_planning_scene", [](
          const std::shared_ptr<rmw_request_id_t> & /* header */,
          const std::shared_ptr<GetPlanningScene::Request> & /* request */) {
        });
    }
    executor_.add_node(node_);
    thread_ = std::thread([this] {
          executor_.spin();
    });
    // Wait until the service is discovered (one DDS participant per process, so the backend's
    // node sees it too). The backend's own wait (SCENE_QUERY_TIMEOUT) then tests the backend,
    // not discovery on a busy CI runner.
    auto probe = node_->create_client<GetPlanningScene>("get_planning_scene");
    EXPECT_TRUE(probe->wait_for_service(std::chrono::seconds(5)));
  }
  ~FakeSceneService()
  {
    executor_.cancel();
    thread_.join();
  }
  FakeSceneService(const FakeSceneService &) = delete;
  FakeSceneService & operator=(const FakeSceneService &) = delete;
  FakeSceneService(FakeSceneService &&) = delete;
  FakeSceneService & operator=(FakeSceneService &&) = delete;

  std::atomic<uint32_t> components_{0};

private:
  std::vector<std::string> ids_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<GetPlanningScene>::SharedPtr service_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

using moveit_msgs::action::ExecuteTrajectory;
using moveit_msgs::msg::MoveItErrorCodes;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<ExecuteTrajectory>;

// Plays move_group's execute_trajectory action and its "stop" event subscriber, on its own node
// and spin thread, the way MoveIt 2.12.4 does (execute_trajectory_action_capability.cpp,
// trajectory_execution_manager.cpp): a cancel is accepted and does nothing, a "stop" before the
// execution has started is dropped, and a stopped execution ends as abort with abort_code_.
class FakeMoveGroup
{
public:
  // RUN: runs RUN_TIME, or until a "stop" event. ABORT: ends at once with abort_code_.
  enum class Mode
  {
    SUCCEED,
    REJECT,
    ABORT,
    RUN
  };

  explicit FakeMoveGroup(Mode mode)
  : mode_(mode),
    node_(std::make_shared<rclcpp::Node>("fake_move_group"))
  {
    server_ = rclcpp_action::create_server<ExecuteTrajectory>(
      node_, "execute_trajectory",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteTrajectory::Goal>) {
        goals_++;
        return mode_ == Mode::REJECT ? rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<ServerGoalHandle> &) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<ServerGoalHandle> & handle) {
        // Executed on its own thread so the node keeps taking "stop" events meanwhile.
        workers_.emplace_back([this, handle] {
          execute(handle);
        });
      });
    // Own callback group on a multi-threaded executor, as in move_group: "stop" events are
    // taken while a goal is being handled.
    rclcpp::SubscriptionOptions options;
    options.callback_group =
      node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    events_ = node_->create_subscription<std_msgs::msg::String>(
      "trajectory_execution_event", rclcpp::ServicesQoS(),
      [this](const std_msgs::msg::String & event) {
        if (event.data != "stop") {
          return;
        }
        if (executing_) {
          stopped_ = true;
        } else {
          dropped_stops_++;
        }
      },
      options);
    executor_.add_node(node_);
    thread_ = std::thread([this] {
          executor_.spin();
    });
    // Wait until the action is discovered, as FakeSceneService does: the backend's own wait
    // then tests the backend, not discovery on a busy CI runner.
    auto probe = rclcpp_action::create_client<ExecuteTrajectory>(node_, "execute_trajectory");
    EXPECT_TRUE(probe->wait_for_action_server(std::chrono::seconds(5)));
  }
  ~FakeMoveGroup()
  {
    hold_start_ = false;
    shutting_down_ = true;
    for (auto & worker : workers_) {
      worker.join();
    }
    executor_.cancel();
    thread_.join();
  }
  FakeMoveGroup(const FakeMoveGroup &) = delete;
  FakeMoveGroup & operator=(const FakeMoveGroup &) = delete;
  FakeMoveGroup(FakeMoveGroup &&) = delete;
  FakeMoveGroup & operator=(FakeMoveGroup &&) = delete;

  // hold_start_: the goal is accepted but the execution has not started (move_group's push()
  // and validate()). A "stop" in this window is dropped. Never released, it plays a stop that
  // MoveIt took as its execution thread started: no result ever comes.
  std::atomic<bool> hold_start_{false};
  std::atomic<int> goals_{0};
  std::atomic<bool> accepted_{false};
  std::atomic<bool> executing_{false};
  std::atomic<bool> stopped_{false};
  std::atomic<int> dropped_stops_{0};
  // The error code ABORT, and a stopped RUN, end with.
  std::atomic<int32_t> abort_code_{MoveItErrorCodes::PREEMPTED};
  // How long RUN runs when nobody stops it: a trajectory that ran to the end.
  static constexpr std::chrono::seconds RUN_TIME{5};

private:
  void execute(const std::shared_ptr<ServerGoalHandle> & handle)
  {
    accepted_ = true;
    while (hold_start_ && !shutting_down_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    executing_ = true;
    auto result = std::make_shared<ExecuteTrajectory::Result>();
    switch (mode_) {
      case Mode::SUCCEED:
        result->error_code.val = MoveItErrorCodes::SUCCESS;
        handle->succeed(result);
        return;
      case Mode::ABORT:
        result->error_code.val = abort_code_;
        handle->abort(result);
        return;
      default:
        break;
    }
    const auto end = std::chrono::steady_clock::now() + RUN_TIME;
    while (std::chrono::steady_clock::now() < end) {
      if (shutting_down_ || !rclcpp::ok()) {
        // The test destroys move_group, or shuts ROS down, mid-execution. A goal handle
        // destroyed before it ends sends CANCELED itself, which a crashed move_group would
        // not: keep it until the server is gone, so no result is ever sent.
        orphans_.push_back(handle);
        return;
      }
      if (stopped_) {
        result->error_code.val = abort_code_;
        handle->abort(result);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    result->error_code.val = MoveItErrorCodes::SUCCESS;
    handle->succeed(result);
  }

  Mode mode_;
  std::atomic<bool> shutting_down_{false};
  // Declared before server_, so destroyed after it. One goal per test: no lock.
  std::vector<std::shared_ptr<ServerGoalHandle>> orphans_;
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<ExecuteTrajectory>::SharedPtr server_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr events_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread thread_;
  std::vector<std::thread> workers_;
};

bool wait_for(const std::atomic<bool> & flag, std::chrono::seconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (!flag && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return flag;
}
}  // namespace

// The stop that lands between "goal accepted" and "planning starts" must win.
TEST_F(MoveitBackendTest, StopBeforePlanningIsPreempted)
{
  backend_->stop();
  EXPECT_EQ(backend_->plan_and_execute(any_pose()), MotionOutcome::PREEMPTED);
}

// The stop stays until reset_stop(): a second call is preempted too.
TEST_F(MoveitBackendTest, StopStaysUntilReset)
{
  backend_->stop();
  EXPECT_EQ(backend_->plan_and_execute(any_pose()), MotionOutcome::PREEMPTED);
  EXPECT_EQ(backend_->plan_and_execute(any_pose()), MotionOutcome::PREEMPTED);
}

// After reset_stop() the stop no longer applies: the call goes on to the next check, which
// fails because the backend never connected to MoveIt.
TEST_F(MoveitBackendTest, ResetStopClearsTheStop)
{
  backend_->stop();
  backend_->reset_stop();
  EXPECT_EQ(backend_->plan_and_execute(any_pose()), MotionOutcome::PLANNING_FAILED);
}

// ready() was never called (or failed): there is no move_group, so nothing can be planned.
TEST_F(MoveitBackendTest, NotConnectedIsPlanningFailed)
{
  EXPECT_EQ(backend_->plan_and_execute(any_pose()), MotionOutcome::PLANNING_FAILED);
}

// stop() without a move_group must not crash (the node calls it on deactivate and shutdown).
TEST_F(MoveitBackendTest, StopWithoutMoveGroupIsSafe)
{
  EXPECT_NO_THROW(backend_->stop());
  EXPECT_NO_THROW(backend_->stop());
}

// No robot description: ready() returns false at its first check, so the mission node stays
// INACTIVE. It must return in bounded time, or activating the node would hang. The 500 ms bound
// catches a regression where ready() starts waiting on MoveIt without the description.
// (The "move_group does not answer" path is tested in MoveitBackendReadyTest.)
TEST_F(MoveitBackendTest, ReadyIsFalseWithoutMoveIt)
{
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(backend_->ready());
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(500));

  // Still not connected afterwards: a failed ready() leaves no half-built move_group.
  EXPECT_EQ(backend_->plan_and_execute(any_pose()), MotionOutcome::PLANNING_FAILED);
}

// Destroying the backend stops its spin thread (the destructor must not hang).
TEST_F(MoveitBackendTest, DestructorReturns)
{
  const auto start = std::chrono::steady_clock::now();
  backend_.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
}

TEST_F(MoveitBackendTest, CreateDestroyImmediatelyDoesNotHang)
{
  for (int i = 0; i < 20; i++) {
    MoveitBackend("arm");
  }
}

// The stop stays until reset_stop(): a second call is preempted too.
TEST_F(MoveitBackendTest, StopStaysUntilResetCartesian)
{
  backend_->stop();
  EXPECT_EQ(backend_->plan_and_execute_cartesian(any_path()), MotionOutcome::PREEMPTED);
  EXPECT_EQ(backend_->plan_and_execute_cartesian(any_path()), MotionOutcome::PREEMPTED);
}

// After reset_stop() the stop no longer applies: the call goes on to the next check, which
// fails because the backend never connected to MoveIt.
TEST_F(MoveitBackendTest, ResetStopClearsTheStopCartesian)
{
  backend_->stop();
  backend_->reset_stop();
  EXPECT_EQ(backend_->plan_and_execute_cartesian(any_path()), MotionOutcome::PLANNING_FAILED);
}

// No move_group: no scene. The wait is bounded (SCENE_QUERY_TIMEOUT for the service, 1 s
// more for a slow CI runner), so a goal is refused quickly.
TEST_F(MoveitBackendTest, WorldObjectIdsIsNulloptWithoutMoveGroup)
{
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(backend_->world_object_ids().has_value());
  EXPECT_LT(
    std::chrono::steady_clock::now() - start,
    positronic_mission::SCENE_QUERY_TIMEOUT + std::chrono::seconds(1));
}

// The ids move_group sends back, and the request asks for the object names only
TEST_F(MoveitBackendTest, WorldObjectIdsReturnsTheIdsOfTheScene)
{
  FakeSceneService fake({"bench", "roof"}, true);
  const auto ids = backend_->world_object_ids();
  ASSERT_TRUE(ids.has_value());
  EXPECT_EQ(*ids, (std::vector<std::string>{"bench", "roof"}));
  EXPECT_EQ(fake.components_.load(), moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES);
}

// A move_group that restarted answers with an empty world: an empty list, not std::nullopt
TEST_F(MoveitBackendTest, WorldObjectIdsIsEmptyForAnEmptyScene)
{
  FakeSceneService fake({}, true);
  const auto ids = backend_->world_object_ids();
  ASSERT_TRUE(ids.has_value());
  EXPECT_TRUE(ids->empty());
}

// The service is there but never replies: std::nullopt after the timeout, not a hang. The
// reply can never come, so the result doesn't depend on timing; only the upper bound does
// (SCENE_QUERY_TIMEOUT for the service and the reply together, 1 s more for a slow CI runner).
TEST_F(MoveitBackendTest, WorldObjectIdsIsNulloptWhenNoReplyComes)
{
  FakeSceneService fake({"bench"}, false);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(backend_->world_object_ids().has_value());
  EXPECT_LT(
    std::chrono::steady_clock::now() - start,
    positronic_mission::SCENE_QUERY_TIMEOUT + std::chrono::seconds(1));
}

// #291 tests. The time bounds: RUN runs RUN_TIME (5 s) when nothing stops it, so 3 s leaves
// 2 s of margin for a slow CI runner and still fails when the stop is lost. stopped_ is the
// real check: true only if the fake ended the execution on a "stop" event.

// A stop that came before execute_trajectory() (during planning): no goal goes out at all.
TEST_F(MoveitBackendTest, StopBeforeTheGoalIsSentSendsNoGoal)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::RUN);
  backend_->stop();
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::PREEMPTED);
  EXPECT_EQ(fake.goals_, 0);
}

// The window the reviewer of #291 found: move_group accepted the goal but its execution has
// not started, so it drops the stop. Before the repeats, the whole trajectory ran here.
TEST_F(MoveitBackendTest, StopBeforeTheExecutionStartsStopsIt)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::RUN);
  fake.hold_start_ = true;
  // What MoveIt ends a stop in this window with: still a stop, not a failure.
  fake.abort_code_ = MoveItErrorCodes::CONTROL_FAILED;
  const auto start = std::chrono::steady_clock::now();
  std::thread stopper([&] {
      ASSERT_TRUE(wait_for(fake.accepted_, std::chrono::seconds(5)));
      backend_->stop();
    // Released only after move_group dropped a stop, so the window is really hit.
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (fake.dropped_stops_ == 0 && std::chrono::steady_clock::now() < end) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      fake.hold_start_ = false;
    });
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::PREEMPTED);
  stopper.join();
  EXPECT_GT(fake.dropped_stops_, 0);
  EXPECT_TRUE(fake.stopped_);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(3));
}

// A stop that move_group ends does not mark it stuck: after a reset the next goal runs.
TEST_F(MoveitBackendTest, StopDuringTheExecutionStopsIt)
{
  {
    FakeMoveGroup fake(FakeMoveGroup::Mode::RUN);
    const auto start = std::chrono::steady_clock::now();
    std::thread stopper([&] {
        ASSERT_TRUE(wait_for(fake.executing_, std::chrono::seconds(5)));
        backend_->stop();
      });
    EXPECT_EQ(
      backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::PREEMPTED);
    stopper.join();
    EXPECT_TRUE(fake.stopped_);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(3));
  }
  backend_->reset_stop();
  FakeMoveGroup next(FakeMoveGroup::Mode::SUCCEED);
  EXPECT_EQ(backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::OK);
}

// move_group took the stop but never ends the goal: the backend gives up after STOP_GIVE_UP
// (5 s) from the stop, so the node can leave MOVING. Not before it, and 2 s of margin for a slow
// runner. move_group then runs no other goal, so the next execution fails at once and sends no
// goal (1 s for a slow runner).
TEST_F(MoveitBackendTest, StoppedExecutionThatNeverEndsGivesUpAndRefusesTheNext)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::RUN);
  fake.hold_start_ = true;
  std::atomic<std::chrono::steady_clock::rep> stopped_at{0};
  std::thread stopper([&] {
      ASSERT_TRUE(wait_for(fake.accepted_, std::chrono::seconds(5)));
      stopped_at = std::chrono::steady_clock::now().time_since_epoch().count();
      backend_->stop();
    });
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
    MotionOutcome::EXECUTION_FAILED);
  const auto ended = std::chrono::steady_clock::now();
  stopper.join();
  EXPECT_GT(fake.dropped_stops_, 0);
  const auto took = ended - std::chrono::steady_clock::time_point(
                              std::chrono::steady_clock::duration(stopped_at.load()));
  EXPECT_GE(took, MoveitBackend::STOP_GIVE_UP);
  EXPECT_LT(took, MoveitBackend::STOP_GIVE_UP + std::chrono::seconds(2));

  backend_->reset_stop();
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
    MotionOutcome::EXECUTION_FAILED);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
  EXPECT_EQ(fake.goals_, 1);
}

// No stop: no "stop" event reaches move_group.
TEST_F(MoveitBackendTest, ExecutionThatSucceedsIsOk)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::SUCCEED);
  EXPECT_EQ(backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::OK);
  EXPECT_FALSE(fake.stopped_);
  EXPECT_EQ(fake.dropped_stops_, 0);
}

// MoveGroupInterface::execute() read the result of a rejected goal through a null pointer.
TEST_F(MoveitBackendTest, RejectedExecutionIsExecutionFailed)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::REJECT);
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
    MotionOutcome::EXECUTION_FAILED);
}

TEST_F(MoveitBackendTest, AbortedExecutionIsExecutionFailed)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::ABORT);
  fake.abort_code_ = MoveItErrorCodes::CONTROL_FAILED;
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
    MotionOutcome::EXECUTION_FAILED);
}

// Stopped by someone else (RViz, another MoveGroupInterface): the arm did not reach the goal
// because of a stop, not a failure.
TEST_F(MoveitBackendTest, ExecutionStoppedByAnotherClientIsPreempted)
{
  FakeMoveGroup fake(FakeMoveGroup::Mode::ABORT);
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::PREEMPTED);
}

// No server: the wait for it ends after EXECUTE_SERVER_TIMEOUT (2 s), 1 s more for a slow
// runner.
TEST_F(MoveitBackendTest, NoExecuteServerIsExecutionFailedInBoundedTime)
{
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
    MotionOutcome::EXECUTION_FAILED);
  EXPECT_LT(
    std::chrono::steady_clock::now() - start,
    MoveitBackend::EXECUTE_SERVER_TIMEOUT + std::chrono::seconds(1));
}

// move_group exits mid-execution and sends no result: the wait ends when its action server
// leaves the graph, not after RUN_TIME and not never. In one process it leaves at once; a
// crashed move_group leaves after the DDS lease. 3 s as above.
TEST_F(MoveitBackendTest, MoveGroupThatGoesAwayIsExecutionFailed)
{
  auto fake = std::make_unique<FakeMoveGroup>(FakeMoveGroup::Mode::RUN);
  const auto start = std::chrono::steady_clock::now();
  std::thread killer([&] {
      ASSERT_TRUE(wait_for(fake->executing_, std::chrono::seconds(5)));
      fake.reset();
    });
  EXPECT_EQ(
    backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
    MotionOutcome::EXECUTION_FAILED);
  killer.join();
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(3));
  // Not stuck: a move_group started again runs the next goal.
  FakeMoveGroup next(FakeMoveGroup::Mode::SUCCEED);
  EXPECT_EQ(backend_->execute_trajectory(moveit_msgs::msg::RobotTrajectory()), MotionOutcome::OK);
}

// Ctrl+C during an execution: rclcpp::shutdown() must end the wait, or the process never exits.
// Own suite, because it shuts ROS down. 3 s as in the #291 tests above.
TEST(MoveitBackendShutdownTest, ShutdownDuringTheExecutionEndsTheWait)
{
  rclcpp::init(0, nullptr);
  {
    FakeMoveGroup fake(FakeMoveGroup::Mode::RUN);
    MoveitBackend backend("arm");
    const auto start = std::chrono::steady_clock::now();
    std::thread killer([&] {
        ASSERT_TRUE(wait_for(fake.executing_, std::chrono::seconds(5)));
        rclcpp::shutdown();
      });
    EXPECT_EQ(
      backend.execute_trajectory(moveit_msgs::msg::RobotTrajectory()),
      MotionOutcome::EXECUTION_FAILED);
    killer.join();
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(3));
  }
}

// Own suite: ready() needs the robot description parameters to get past its first check, and
// global parameters are fixed at init. So this test runs its own init/shutdown, outside
// MoveitBackendTest's.
TEST(MoveitBackendReadyTest, ReadyIsFalseWhenMoveGroupDoesNotAnswer)
{
  // Dummy values are enough: the move_group wait fails before MoveGroupInterface is built,
  // so nothing ever parses them.
  const char * argv[] = {"test", "--ros-args",
    "-p", "robot_description:=dummy",
    "-p", "robot_description_semantic:=dummy"};
  rclcpp::init(static_cast<int>(std::size(argv)), argv);

  {
    MoveitBackend backend("arm");
    const auto start = std::chrono::steady_clock::now();

    EXPECT_FALSE(backend.ready());
    // Second call reuses the existing client and must fail the same way.
    EXPECT_FALSE(backend.ready());
    // Two 2 s waits, plus margin for a slow CI runner.
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(8));

    // A failed ready() leaves no half-built move_group.
    EXPECT_EQ(backend.plan_and_execute(any_pose()), MotionOutcome::PLANNING_FAILED);
  }  // Destroy the backend before shutting ROS down

  rclcpp::shutdown();
}
