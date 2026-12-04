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
//   #205: before a goal, the mission asks move_group for the ids of its world objects and
//   refuses the goal, with that as the reason, when the objects of planning_scene.yaml are not
//   all there. Put the comparison in a pure function the tests can call without ROS.

#ifndef POSITRONIC_MISSION__SCENE_CHECK_HPP_
#define POSITRONIC_MISSION__SCENE_CHECK_HPP_

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace positronic_mission
{
// How long a goal waits for move_group to list its world objects, service and reply together.
// move_group answers in a few milliseconds. The wait blocks the thread that publishes the
// mission heartbeat, so it stays well under the supervisor's heartbeat_timeout_ms (300): with
// 1 s, a goal sent while move_group is down made the supervisor halt on HEARTBEAT_LOST.
inline constexpr std::chrono::milliseconds SCENE_QUERY_TIMEOUT{100};

// The ids of positronic_moveit_config/config/planning_scene.yaml: the default of the mission
// node's required_scene_objects parameter. mission.launch.py passes the ids from the yaml.
std::vector<std::string> default_scene_objects();

// Empty string when every id of `required` is in `present`, otherwise the reason to refuse the
// goal. `present` is std::nullopt when move_group did not answer.
std::string check_scene_objects(
  const std::vector<std::string> & required,
  const std::optional<std::vector<std::string>> & present);

}  // namespace positronic_mission

#endif  // POSITRONIC_MISSION__SCENE_CHECK_HPP_
