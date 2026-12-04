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
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "positronic_mission/motion_backend.hpp"
#include "rclcpp/rclcpp.hpp"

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
    2 * positronic_mission::SCENE_QUERY_TIMEOUT + std::chrono::seconds(1));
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
