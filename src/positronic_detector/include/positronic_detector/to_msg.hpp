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

#ifndef POSITRONIC_DETECTOR__TO_MSG_HPP_
#define POSITRONIC_DETECTOR__TO_MSG_HPP_

#include <string>
#include <vector>

#include "std_msgs/msg/header.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// One Detection2D per box, each with the header of the image (stamp and frame). The class id is
/// the name at `class_names[box.class_id]`, or the number as text when there is no name for it.
/// The pose of a result is left empty: the detector knows a place in the image, not a pose.
vision_msgs::msg::Detection2DArray to_msg(
  const std_msgs::msg::Header & header, const std::vector<Box> & boxes,
  const std::vector<std::string> & class_names);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__TO_MSG_HPP_
