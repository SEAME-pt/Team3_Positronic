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
//   Write a GoogleTest suite for nms.hpp (issue #271), with no TensorRT and no CUDA. iou(): the
//   same box gives 1; a box shifted by half its side along x, along y and along both gives 1/3,
//   1/3 and 1/7; boxes that only touch or are apart give 0. nms(): no boxes in gives no boxes
//   out; boxes that all overlap leave the one with the best score; a box of another class and a
//   box far away are kept; only a kept box takes another out, so of three boxes in a row where
//   each overlaps the next the first and the third stay; an overlap exactly at the threshold is
//   kept and one just above it is not; the result is sorted by score and equal scores keep
//   their order.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "positronic_detector/nms.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

namespace
{

// A 100 x 100 box with its top left corner at (x, y).
pd::Box square(float x, float y, float score = 0.9F, int class_id = 0)
{
  return pd::Box{x, y, x + 100.0F, y + 100.0F, score, class_id};
}

}  // namespace

TEST(Iou, OverlapOverUnionOnBothAxes)
{
  const pd::Box box = square(0.0F, 0.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, box), 1.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(50.0F, 0.0F)), 1.0F / 3.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(0.0F, 50.0F)), 1.0F / 3.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(50.0F, 50.0F)), 1.0F / 7.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(100.0F, 0.0F)), 0.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(0.0F, 100.0F)), 0.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(300.0F, 0.0F)), 0.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(0.0F, 300.0F)), 0.0F);
  EXPECT_FLOAT_EQ(pd::iou(box, square(300.0F, 300.0F)), 0.0F);
}

TEST(Nms, EmptyInEmptyOut)
{
  EXPECT_TRUE(pd::nms({}, 0.45F).empty());
}

TEST(Nms, AllBoxesOverlappingLeaveTheBestOne)
{
  std::vector<pd::Box> boxes;
  for (int i = 0; i < 5; ++i) {
    boxes.push_back(square(static_cast<float>(i), 0.0F, 0.5F + 0.1F * static_cast<float>(i)));
  }
  const auto kept = pd::nms(boxes, 0.45F);
  ASSERT_EQ(kept.size(), 1U);
  EXPECT_FLOAT_EQ(kept[0].score, 0.9F);
}

TEST(Nms, OtherClassAndFarBoxesAreKept)
{
  const std::vector<pd::Box> boxes{
    square(100.0F, 100.0F, 0.9F, 0), square(100.0F, 100.0F, 0.8F, 1),
    square(300.0F, 300.0F, 0.7F, 0)};
  EXPECT_EQ(pd::nms(boxes, 0.45F).size(), 3U);
}

TEST(Nms, OnlyAKeptBoxTakesAnotherOut)
{
  // Each box overlaps the next by 70 of 130; the first and the third by 40 of 160.
  const auto kept = pd::nms(
    {square(0.0F, 0.0F, 0.9F), square(30.0F, 0.0F, 0.8F), square(60.0F, 0.0F, 0.7F)}, 0.45F);
  ASSERT_EQ(kept.size(), 2U);
  EXPECT_FLOAT_EQ(kept[0].x1, 0.0F);
  EXPECT_FLOAT_EQ(kept[1].x1, 60.0F);
}

TEST(Nms, OverlapExactlyAtTheThresholdIsKept)
{
  // The lower box is the top half of the other: an overlap of exactly one half.
  const pd::Box whole = square(0.0F, 0.0F, 0.9F);
  const pd::Box half{0.0F, 0.0F, 100.0F, 50.0F, 0.8F, 0};
  EXPECT_EQ(pd::nms({whole, half}, 0.5F).size(), 2U);
  EXPECT_EQ(pd::nms({whole, half}, std::nextafter(0.5F, 0.0F)).size(), 1U);
}

TEST(Nms, ResultIsSortedByScoreAndEqualScoresKeepTheirOrder)
{
  const auto kept = pd::nms(
    {square(0.0F, 0.0F, 0.5F), square(200.0F, 0.0F, 0.9F), square(400.0F, 0.0F, 0.5F)}, 0.45F);
  ASSERT_EQ(kept.size(), 3U);
  EXPECT_FLOAT_EQ(kept[0].x1, 200.0F);
  EXPECT_FLOAT_EQ(kept[1].x1, 0.0F);
  EXPECT_FLOAT_EQ(kept[2].x1, 400.0F);
}
