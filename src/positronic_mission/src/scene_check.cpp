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
//   #205: compare the ids move_group has with the ids the mission requires, and say which are
//   missing, or that move_group did not answer.

#include "positronic_mission/scene_check.hpp"

#include <algorithm>

namespace positronic_mission
{

std::vector<std::string> default_scene_objects()
{
  return {"bench", "wall_front", "wall_back", "wall_left", "wall_right", "roof"};
}

std::string check_scene_objects(
  const std::vector<std::string> & required,
  const std::optional<std::vector<std::string>> & present)
{
  if (!present.has_value()) {
    return "move_group did not answer for the planning scene objects";
  }
  std::string missing;
  for (const auto & id : required) {
    if (std::find(present->begin(), present->end(), id) == present->end()) {
      missing += missing.empty() ? id : ", " + id;
    }
  }
  if (missing.empty()) {
    return "";
  }
  return "planning scene is missing: " + missing;
}

}  // namespace positronic_mission
