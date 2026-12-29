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
//   Write a GoogleTest suite for to_msg.hpp (issue #271), with no TensorRT and no CUDA. The
//   array and each detection carry the header of the image, stamp and frame; the centre and the
//   size come from the corners of the box; the class id is the name of the class, or the number
//   as text when there is no name for it (the first id past the names, a larger one and a
//   negative one); no boxes still give an array with the header.

#include <gtest/gtest.h>

#include <vector>

#include "std_msgs/msg/header.hpp"

#include "positronic_detector/to_msg.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

TEST(ToMsg, HeaderCentreSizeAndClassName)
{
  std_msgs::msg::Header header;
  header.stamp.sec = 12;
  header.stamp.nanosec = 345;
  header.frame_id = "camera_link";
  const std::vector<pd::Box> boxes{
    pd::Box{200.0F, 180.0F, 280.0F, 220.0F, 0.9F, 1}, pd::Box{0.0F, 0.0F, 10.0F, 20.0F, 0.5F, 2},
    pd::Box{0.0F, 0.0F, 10.0F, 20.0F, 0.5F, 7}, pd::Box{0.0F, 0.0F, 10.0F, 20.0F, 0.5F, -1}};
  const auto msg = pd::to_msg(header, boxes, {"first", "second"});
  EXPECT_EQ(msg.header, header);
  ASSERT_EQ(msg.detections.size(), 4U);
  EXPECT_EQ(msg.detections[0].header, header);
  EXPECT_DOUBLE_EQ(msg.detections[0].bbox.center.position.x, 240.0);
  EXPECT_DOUBLE_EQ(msg.detections[0].bbox.center.position.y, 200.0);
  EXPECT_DOUBLE_EQ(msg.detections[0].bbox.size_x, 80.0);
  EXPECT_DOUBLE_EQ(msg.detections[0].bbox.size_y, 40.0);
  ASSERT_EQ(msg.detections[0].results.size(), 1U);
  EXPECT_EQ(msg.detections[0].results[0].hypothesis.class_id, "second");
  EXPECT_NEAR(msg.detections[0].results[0].hypothesis.score, 0.9, 1e-6);
  EXPECT_EQ(msg.detections[1].results[0].hypothesis.class_id, "2");  // the first with no name
  EXPECT_EQ(msg.detections[2].results[0].hypothesis.class_id, "7");
  EXPECT_EQ(msg.detections[3].results[0].hypothesis.class_id, "-1");
}

TEST(ToMsg, NoBoxesStillCarryTheHeader)
{
  std_msgs::msg::Header header;
  header.frame_id = "camera_link";
  const auto msg = pd::to_msg(header, {}, {});
  EXPECT_EQ(msg.header.frame_id, "camera_link");
  EXPECT_TRUE(msg.detections.empty());
}
