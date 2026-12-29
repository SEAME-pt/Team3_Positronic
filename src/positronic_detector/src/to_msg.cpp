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

#include "positronic_detector/to_msg.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace positronic_detector
{

vision_msgs::msg::Detection2DArray to_msg(
  const std_msgs::msg::Header & header, const std::vector<Box> & boxes,
  const std::vector<std::string> & class_names)
{
  vision_msgs::msg::Detection2DArray array;
  array.header = header;
  array.detections.reserve(boxes.size());
  for (const Box & box : boxes) {
    vision_msgs::msg::Detection2D detection;
    detection.header = header;
    detection.bbox.center.position.x = 0.5 * (static_cast<double>(box.x1) + box.x2);
    detection.bbox.center.position.y = 0.5 * (static_cast<double>(box.y1) + box.y2);
    detection.bbox.size_x = static_cast<double>(box.x2) - box.x1;
    detection.bbox.size_y = static_cast<double>(box.y2) - box.y1;
    vision_msgs::msg::ObjectHypothesisWithPose result;
    const bool named =
      box.class_id >= 0 && static_cast<std::size_t>(box.class_id) < class_names.size();
    result.hypothesis.class_id =
      named ? class_names[static_cast<std::size_t>(box.class_id)] : std::to_string(box.class_id);
    result.hypothesis.score = static_cast<double>(box.score);
    detection.results.push_back(result);
    array.detections.push_back(detection);
  }
  return array;
}

}  // namespace positronic_detector
