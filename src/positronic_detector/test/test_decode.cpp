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
//   Write a GoogleTest suite for decode.hpp (issue #271), with no TensorRT and no CUDA, on a
//   480x640 image in a 320x320 network input. No candidate at the threshold gives no boxes; a
//   box goes back from network pixels to image pixels; a score exactly at the threshold is kept
//   and the float just under it is not; a box past the edge is cut at the image; a box wholly in
//   the padding is left out; NaN and +-inf in the box or in the scores are left out, and a NaN
//   score does not hide the other class; a tensor of the wrong size, a null pointer and a shape
//   that is not positive are refused, with no boxes.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "positronic_detector/decode.hpp"
#include "positronic_detector/letterbox.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

namespace
{

// A 2-class output with `candidates` columns, all zeros.
struct Output
{
  explicit Output(int candidates)
  : shape{2, candidates},
    data(static_cast<std::size_t>(6 * candidates), 0.0F)
  {
  }
  void set(int k, float cx, float cy, float w, float h, float score0, float score1)
  {
    const auto n = static_cast<std::size_t>(shape.candidates);
    const auto i = static_cast<std::size_t>(k);
    data[i] = cx;
    data[n + i] = cy;
    data[2 * n + i] = w;
    data[3 * n + i] = h;
    data[4 * n + i] = score0;
    data[5 * n + i] = score1;
  }
  pd::OutputShape shape;
  std::vector<float> data;
};

pd::Letterbox camera_letterbox()
{
  pd::Letterbox letterbox;
  EXPECT_TRUE(pd::make_letterbox(480, 640, 320, 320, letterbox));
  return letterbox;
}

}  // namespace

TEST(Decode, NoCandidateAboveTheThresholdGivesNoBoxes)
{
  Output out(3);
  out.set(1, 160.0F, 160.0F, 40.0F, 40.0F, 0.2F, 0.1F);
  std::vector<pd::Box> boxes{pd::Box{}};
  ASSERT_TRUE(
    pd::decode(out.data.data(), out.data.size(), out.shape, camera_letterbox(), 0.25F, boxes));
  EXPECT_TRUE(boxes.empty());
}

TEST(Decode, BoxGoesBackToImagePixels)
{
  Output out(3);
  out.set(2, 160.0F, 100.0F, 40.0F, 20.0F, 0.1F, 0.9F);
  std::vector<pd::Box> boxes;
  ASSERT_TRUE(
    pd::decode(out.data.data(), out.data.size(), out.shape, camera_letterbox(), 0.25F, boxes));
  ASSERT_EQ(boxes.size(), 1U);
  // (160 - 20 - 40) / 0.5 = 200, (100 - 10) / 0.5 = 180, (160 + 20 - 40) / 0.5 = 280, 220.
  EXPECT_FLOAT_EQ(boxes[0].x1, 200.0F);
  EXPECT_FLOAT_EQ(boxes[0].y1, 180.0F);
  EXPECT_FLOAT_EQ(boxes[0].x2, 280.0F);
  EXPECT_FLOAT_EQ(boxes[0].y2, 220.0F);
  EXPECT_FLOAT_EQ(boxes[0].score, 0.9F);
  EXPECT_EQ(boxes[0].class_id, 1);
}

TEST(Decode, ScoreExactlyAtTheThresholdIsKeptAndJustUnderIsNot)
{
  Output out(2);
  out.set(0, 160.0F, 100.0F, 40.0F, 20.0F, 0.25F, 0.0F);
  out.set(1, 160.0F, 200.0F, 40.0F, 20.0F, std::nextafter(0.25F, 0.0F), 0.0F);
  std::vector<pd::Box> boxes;
  ASSERT_TRUE(
    pd::decode(out.data.data(), out.data.size(), out.shape, camera_letterbox(), 0.25F, boxes));
  ASSERT_EQ(boxes.size(), 1U);
  EXPECT_FLOAT_EQ(boxes[0].y1, 180.0F);
}

TEST(Decode, BoxAtTheEdgeIsCutAtTheImage)
{
  Output out(2);
  out.set(0, 45.0F, 5.0F, 30.0F, 30.0F, 0.9F, 0.0F);     // past the left and the top
  out.set(1, 275.0F, 315.0F, 30.0F, 30.0F, 0.9F, 0.0F);  // past the right and the bottom
  std::vector<pd::Box> boxes;
  ASSERT_TRUE(
    pd::decode(out.data.data(), out.data.size(), out.shape, camera_letterbox(), 0.25F, boxes));
  ASSERT_EQ(boxes.size(), 2U);
  EXPECT_FLOAT_EQ(boxes[0].x1, 0.0F);
  EXPECT_FLOAT_EQ(boxes[0].y1, 0.0F);
  EXPECT_FLOAT_EQ(boxes[0].x2, 40.0F);
  EXPECT_FLOAT_EQ(boxes[0].y2, 40.0F);
  EXPECT_FLOAT_EQ(boxes[1].x2, 480.0F);
  EXPECT_FLOAT_EQ(boxes[1].y2, 640.0F);
}

TEST(Decode, BoxWhollyInThePaddingIsLeftOut)
{
  Output out(1);
  out.set(0, 10.0F, 100.0F, 10.0F, 10.0F, 0.9F, 0.0F);  // x from 5 to 15: left of the image
  std::vector<pd::Box> boxes;
  ASSERT_TRUE(
    pd::decode(out.data.data(), out.data.size(), out.shape, camera_letterbox(), 0.25F, boxes));
  EXPECT_TRUE(boxes.empty());
}

TEST(Decode, NanAndInfAreLeftOut)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  Output out(7);
  out.set(0, nan, 100.0F, 40.0F, 20.0F, 0.9F, 0.0F);
  out.set(1, 160.0F, inf, 40.0F, 20.0F, 0.9F, 0.0F);
  out.set(2, 160.0F, 100.0F, -inf, 20.0F, 0.9F, 0.0F);
  out.set(3, 160.0F, 100.0F, 40.0F, nan, 0.9F, 0.0F);
  out.set(4, 160.0F, 100.0F, 40.0F, 20.0F, nan, nan);
  out.set(5, 160.0F, 100.0F, 40.0F, 20.0F, inf, 0.0F);
  out.set(6, 160.0F, 100.0F, 40.0F, 20.0F, nan, 0.8F);  // the other class is still good
  std::vector<pd::Box> boxes;
  ASSERT_TRUE(
    pd::decode(out.data.data(), out.data.size(), out.shape, camera_letterbox(), 0.25F, boxes));
  ASSERT_EQ(boxes.size(), 1U);
  EXPECT_EQ(boxes[0].class_id, 1);
  EXPECT_FLOAT_EQ(boxes[0].score, 0.8F);
}

TEST(Decode, TensorOfTheWrongSizeIsRefused)
{
  Output out(3);
  std::vector<pd::Box> boxes{pd::Box{}};
  const pd::Letterbox lb = camera_letterbox();
  EXPECT_FALSE(pd::decode(out.data.data(), out.data.size() - 1, out.shape, lb, 0.25F, boxes));
  EXPECT_TRUE(boxes.empty());
  EXPECT_FALSE(pd::decode(out.data.data(), out.data.size() + 1, out.shape, lb, 0.25F, boxes));
  EXPECT_FALSE(pd::decode(out.data.data(), 0, out.shape, lb, 0.25F, boxes));
  EXPECT_FALSE(pd::decode(nullptr, out.data.size(), out.shape, lb, 0.25F, boxes));
  EXPECT_FALSE(
    pd::decode(out.data.data(), out.data.size(), pd::OutputShape{0, 3}, lb, 0.25F, boxes));
}
