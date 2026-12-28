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
//   Write a GoogleTest suite for nms.hpp (issue #271), with no TensorRT and no CUDA. No boxes in
//   gives no boxes out; boxes that all overlap leave the one with the best score; a box of
//   another class and a box far away are kept; an overlap exactly at the threshold is kept and
//   one just above it is not.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "positronic_detector/nms.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

TEST(Nms, EmptyInEmptyOut)
{
  EXPECT_TRUE(pd::nms({}, 0.45F).empty());
}

TEST(Nms, AllBoxesOverlappingLeaveTheBestOne)
{
  std::vector<pd::Box> boxes;
  for (int i = 0; i < 5; ++i) {
    boxes.push_back(pd::Box{
      100.0F + static_cast<float>(i), 100.0F, 200.0F, 200.0F, 0.5F + 0.1F * static_cast<float>(i),
      0});
  }
  const auto kept = pd::nms(boxes, 0.45F);
  ASSERT_EQ(kept.size(), 1U);
  EXPECT_FLOAT_EQ(kept[0].score, 0.9F);
}

TEST(Nms, OtherClassAndFarBoxesAreKept)
{
  const std::vector<pd::Box> boxes{
    pd::Box{100.0F, 100.0F, 200.0F, 200.0F, 0.9F, 0},
    pd::Box{100.0F, 100.0F, 200.0F, 200.0F, 0.8F, 1},
    pd::Box{300.0F, 300.0F, 400.0F, 400.0F, 0.7F, 0}};
  EXPECT_EQ(pd::nms(boxes, 0.45F).size(), 3U);
}

TEST(Nms, OverlapExactlyAtTheThresholdIsKept)
{
  // 100 wide boxes shifted by 50: overlap 50 * 100, union 150 * 100, IoU 1/3.
  const pd::Box a{0.0F, 0.0F, 100.0F, 100.0F, 0.9F, 0};
  const pd::Box b{50.0F, 0.0F, 150.0F, 100.0F, 0.8F, 0};
  const float at = pd::iou(a, b);
  EXPECT_NEAR(at, 1.0F / 3.0F, 1e-6F);
  EXPECT_EQ(pd::nms({a, b}, at).size(), 2U);
  EXPECT_EQ(pd::nms({a, b}, std::nextafter(at, 0.0F)).size(), 1U);
}
