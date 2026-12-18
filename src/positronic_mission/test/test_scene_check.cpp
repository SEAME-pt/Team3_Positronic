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
//   #205: the mission refuses a goal, with the reason, when move_group's planning scene does not
//   have every object of planning_scene.yaml, and lets it go on when it has them. Test the pure
//   comparison (all there, extra objects, one missing, all missing, no answer, empty lists) and
//   the node with the mock backend (refused goals never reach the backend and leave the arm
//   IDLE, the scene is asked before every goal, a goal sent while moving does not ask, an empty
//   required_scene_objects fails configure).

#include <gtest/gtest.h>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mission_fixture.hpp"
#include "positronic_mission/scene_check.hpp"

using positronic_mission::check_scene_objects;
using positronic_mission::default_scene_objects;
using positronic_mission::GoToPose;
using positronic_mission::MissionNode;
using positronic_mission::MockBackend;
using positronic_mission::State;
using positronic_mission::test::LifeState;
using positronic_mission::test::MissionNodeTest;
using positronic_mission::test::valid_pose;
using positronic_mission::test::valid_waypoint;
using Ids = std::vector<std::string>;

// ======================= check_scene_objects =======================

TEST(SceneCheck, AllObjectsPresentPasses)
{
  EXPECT_EQ(check_scene_objects(default_scene_objects(), default_scene_objects()), "");
}

TEST(SceneCheck, OrderDoesNotMatter)
{
  const Ids present{"roof", "wall_right", "wall_left", "wall_back", "wall_front", "bench"};
  EXPECT_EQ(check_scene_objects(default_scene_objects(), present), "");
}

// Objects someone added (a box to pick, a test object) don't hide or replace the required ones
TEST(SceneCheck, ExtraObjectsPass)
{
  Ids present = default_scene_objects();
  present.emplace_back("cube");
  EXPECT_EQ(check_scene_objects(default_scene_objects(), present), "");
}

TEST(SceneCheck, OneMissingIsNamed)
{
  const Ids present{"bench", "wall_front", "wall_back", "wall_left", "wall_right"};
  EXPECT_EQ(
    check_scene_objects(default_scene_objects(), present), "planning scene is missing: roof");
}

// The case of a move_group that restarted: it answers, with an empty world
TEST(SceneCheck, EmptySceneNamesEveryObject)
{
  EXPECT_EQ(
    check_scene_objects(default_scene_objects(), Ids{}),
    "planning scene is missing: bench, wall_front, wall_back, wall_left, wall_right, roof");
}

TEST(SceneCheck, NoAnswerIsRefused)
{
  EXPECT_EQ(
    check_scene_objects(default_scene_objects(), std::nullopt),
    "move_group did not answer for the planning scene objects");
}

// An id that differs only in case is another object for MoveIt
TEST(SceneCheck, IdsAreComparedExactly)
{
  Ids present = default_scene_objects();
  present.front() = "Bench";
  EXPECT_EQ(
    check_scene_objects(default_scene_objects(), present), "planning scene is missing: bench");
}

// Nothing required passes: the node never gets here, it refuses an empty list in on_configure
TEST(SceneCheck, NothingRequiredPasses)
{
  EXPECT_EQ(check_scene_objects(Ids{}, Ids{}), "");
}

TEST(SceneCheck, DefaultIsTheSixObjectsOfPlanningSceneYaml)
{
  EXPECT_EQ(
    default_scene_objects(),
    (Ids{"bench", "wall_front", "wall_back", "wall_left", "wall_right", "roof"}));
}

// ======================= The node, with the mock backend =======================

TEST_F(MissionNodeTest, GoalGoesOnWhenTheSceneIsThere)
{
  auto handle = send_goal(valid_pose());
  ASSERT_NE(handle, nullptr) << "Goal was rejected";
  auto result = wait_result(handle);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->result->code, GoToPose::Result::OK);
  EXPECT_EQ(mock_->scene_queries, 1);
  EXPECT_EQ(mock_->pose_calls, 1);
}

TEST_F(MissionNodeTest, GoalRefusedWhenAnObjectIsMissing)
{
  mock_->set_world_objects(Ids{"bench", "wall_front", "wall_back", "wall_left", "wall_right"});

  EXPECT_EQ(send_goal(valid_pose()), nullptr);
  EXPECT_EQ(mock_->scene_queries, 1);
  EXPECT_EQ(mock_->pose_calls, 0);
  EXPECT_TRUE(wait_for_state(State::IDLE));
}

TEST_F(MissionNodeTest, CartesianGoalRefusedWhenTheSceneIsEmpty)
{
  mock_->set_world_objects(Ids{});

  EXPECT_EQ(send_waypoint(valid_waypoint()), nullptr);
  EXPECT_EQ(mock_->cartesian_calls, 0);
  EXPECT_TRUE(wait_for_state(State::IDLE));
}

TEST_F(MissionNodeTest, GoalRefusedWhenMoveGroupDoesNotAnswer)
{
  mock_->set_world_objects(std::nullopt);

  EXPECT_EQ(send_goal(valid_pose()), nullptr);
  EXPECT_EQ(mock_->pose_calls, 0);
  EXPECT_TRUE(wait_for_state(State::IDLE));
}

// The scene is asked before every goal, not remembered: a move_group restart (scene gone) is
// seen by the next goal, and goals go on again once the scene is loaded back.
TEST_F(MissionNodeTest, SceneIsAskedBeforeEveryGoal)
{
  auto first = send_goal(valid_pose());
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(wait_result(first).has_value());

  mock_->set_world_objects(Ids{});  // move_group restarted
  EXPECT_EQ(send_goal(valid_pose()), nullptr);

  mock_->set_world_objects(default_scene_objects());  // the loader ran again
  auto third = send_goal(valid_pose());
  ASSERT_NE(third, nullptr);
  auto result = wait_result(third);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->result->code, GoToPose::Result::OK);

  EXPECT_EQ(mock_->scene_queries, 3);
  EXPECT_EQ(mock_->pose_calls, 2);
}

// A goal sent while the arm moves is refused before the scene is asked: that query can wait,
// and the thread it would block also serves the e-stop.
TEST_F(MissionNodeTest, GoalWhileMovingDoesNotAskForTheScene)
{
  mock_->duration_ms = 1000;
  auto first = send_goal(valid_pose());
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(wait_for_state(State::MOVING));

  EXPECT_EQ(send_goal(valid_pose()), nullptr);
  EXPECT_EQ(mock_->scene_queries, 1);

  ASSERT_TRUE(wait_result(first).has_value());
}

// An empty list would accept every goal without a scene: configure fails instead.
TEST_F(MissionNodeTest, ConfigureFailsWithNoRequiredObjects)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__node:=mission_node_no_scene"});
  options.parameter_overrides({{"required_scene_objects", Ids{}}});
  auto other = std::make_shared<MissionNode>(options);
  other->set_backend(std::make_shared<MockBackend>());

  EXPECT_EQ(other->configure().id(), LifeState::PRIMARY_STATE_UNCONFIGURED);
}
