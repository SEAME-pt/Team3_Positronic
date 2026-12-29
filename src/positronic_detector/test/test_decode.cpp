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
//   480x640 image in a 320x320 network input. Every call starts from a box of an earlier call,
//   which has to be cleared. A box goes back from network pixels to image pixels; the class is
//   the one with the highest score, whatever its place, and the first one when two are equal; a
//   score exactly at the threshold is kept and the float just under it is not; a box past the
//   edge is cut at the image; a box wholly in the padding is left out, at the side and, for a
//   wide image, at the top; a wide image takes its top offset out of y; a candidate with a NaN
//   or an inf in the box or in any score is left out, and so is a box with no size; a NaN
//   threshold gives no boxes; a tensor of the wrong size, a shape that is not positive and a
//   letterbox with a scale or an image size that is not positive are refused, with no boxes.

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

constexpr float THRESHOLD = 0.25F;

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

pd::Letterbox letterbox_of(int image_width, int image_height)
{
  pd::Letterbox letterbox;
  EXPECT_TRUE(pd::make_letterbox(image_width, image_height, 320, 320, letterbox));
  return letterbox;
}

// The boxes of `out` for an image of this size. It starts from a stale box: decode() clears it.
std::vector<pd::Box> decoded(const Output & out, int image_width = 480, int image_height = 640)
{
  std::vector<pd::Box> boxes{pd::Box{}};
  EXPECT_TRUE(
    pd::decode(out.data, out.shape, letterbox_of(image_width, image_height), THRESHOLD, boxes));
  return boxes;
}

}  // namespace

TEST(Decode, BoxGoesBackToImagePixels)
{
  Output out(3);
  out.set(2, 160.0F, 100.0F, 40.0F, 20.0F, 0.1F, 0.9F);
  const auto boxes = decoded(out);
  ASSERT_EQ(boxes.size(), 1U);
  // Left offset 40, scale 0.5: x from (140 - 40) / 0.5 to (180 - 40) / 0.5, y from 90 / 0.5.
  EXPECT_FLOAT_EQ(boxes[0].x1, 200.0F);
  EXPECT_FLOAT_EQ(boxes[0].y1, 180.0F);
  EXPECT_FLOAT_EQ(boxes[0].x2, 280.0F);
  EXPECT_FLOAT_EQ(boxes[0].y2, 220.0F);
  EXPECT_FLOAT_EQ(boxes[0].score, 0.9F);
  EXPECT_EQ(boxes[0].class_id, 1);
}

TEST(Decode, WideImageTakesItsTopOffsetOutOfY)
{
  Output out(2);
  out.set(0, 160.0F, 100.0F, 40.0F, 20.0F, 0.9F, 0.0F);
  out.set(1, 160.0F, 20.0F, 40.0F, 10.0F, 0.9F, 0.0F);  // y from 15 to 25: above the image
  const auto boxes = decoded(out, 640, 480);
  ASSERT_EQ(boxes.size(), 1U);
  // Top offset 40, scale 0.5: x from 140 / 0.5, y from (90 - 40) / 0.5 to (110 - 40) / 0.5.
  EXPECT_FLOAT_EQ(boxes[0].x1, 280.0F);
  EXPECT_FLOAT_EQ(boxes[0].y1, 100.0F);
  EXPECT_FLOAT_EQ(boxes[0].x2, 360.0F);
  EXPECT_FLOAT_EQ(boxes[0].y2, 140.0F);
}

TEST(Decode, ClassIsTheOneWithTheHighestScoreAndTheFirstOfTwoEqual)
{
  Output out(3);
  out.set(0, 160.0F, 100.0F, 40.0F, 20.0F, 0.6F, 0.9F);
  out.set(1, 160.0F, 200.0F, 40.0F, 20.0F, 0.8F, 0.6F);
  out.set(2, 160.0F, 300.0F, 40.0F, 20.0F, 0.7F, 0.7F);
  const auto boxes = decoded(out);
  ASSERT_EQ(boxes.size(), 3U);
  EXPECT_EQ(boxes[0].class_id, 1);
  EXPECT_FLOAT_EQ(boxes[0].score, 0.9F);
  EXPECT_EQ(boxes[1].class_id, 0);
  EXPECT_FLOAT_EQ(boxes[1].score, 0.8F);
  EXPECT_EQ(boxes[2].class_id, 0);
}

TEST(Decode, ScoreExactlyAtTheThresholdIsKeptAndJustUnderIsNot)
{
  Output out(2);
  out.set(0, 160.0F, 100.0F, 40.0F, 20.0F, THRESHOLD, 0.0F);
  out.set(1, 160.0F, 200.0F, 40.0F, 20.0F, std::nextafter(THRESHOLD, 0.0F), 0.0F);
  const auto boxes = decoded(out);
  ASSERT_EQ(boxes.size(), 1U);
  EXPECT_FLOAT_EQ(boxes[0].y1, 180.0F);
}

TEST(Decode, BoxAtTheEdgeIsCutAtTheImage)
{
  Output out(2);
  out.set(0, 45.0F, 5.0F, 30.0F, 30.0F, 0.9F, 0.0F);     // past the left and the top
  out.set(1, 275.0F, 315.0F, 30.0F, 30.0F, 0.9F, 0.0F);  // past the right and the bottom
  const auto boxes = decoded(out);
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
  EXPECT_TRUE(decoded(out).empty());
}

TEST(Decode, NanInfAndBoxesWithNoSizeAreLeftOut)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  Output out(13);
  out.set(0, nan, 100.0F, 40.0F, 20.0F, 0.9F, 0.0F);
  out.set(1, 160.0F, inf, 40.0F, 20.0F, 0.9F, 0.0F);
  out.set(2, 160.0F, nan, 40.0F, 20.0F, 0.9F, 0.0F);
  out.set(3, 160.0F, 100.0F, -inf, 20.0F, 0.9F, 0.0F);
  out.set(4, 160.0F, 100.0F, inf, 20.0F, 0.9F, 0.0F);
  out.set(5, 160.0F, 100.0F, nan, 20.0F, 0.9F, 0.0F);
  out.set(6, 160.0F, 100.0F, 40.0F, nan, 0.9F, 0.0F);
  out.set(7, 160.0F, 100.0F, 40.0F, 20.0F, nan, nan);
  out.set(8, 160.0F, 100.0F, 40.0F, 20.0F, inf, 0.0F);
  out.set(9, 160.0F, 100.0F, 40.0F, 20.0F, nan, 0.8F);  // one bad score is enough
  out.set(10, 160.0F, 100.0F, 40.0F, 20.0F, 0.8F, -inf);
  out.set(11, 160.0F, 100.0F, 0.0F, 20.0F, 0.9F, 0.0F);    // no width
  out.set(12, 160.0F, 100.0F, 40.0F, -20.0F, 0.9F, 0.0F);  // a height under zero
  EXPECT_TRUE(decoded(out).empty());
  out.set(4, 160.0F, 100.0F, 40.0F, 20.0F, 0.9F, 0.0F);  // a good one among them is still found
  EXPECT_EQ(decoded(out).size(), 1U);
}

TEST(Decode, NanThresholdGivesNoBoxes)
{
  Output out(1);
  out.set(0, 160.0F, 100.0F, 40.0F, 20.0F, 0.9F, 0.0F);
  std::vector<pd::Box> boxes{pd::Box{}};
  ASSERT_TRUE(pd::decode(
    out.data, out.shape, letterbox_of(480, 640), std::numeric_limits<float>::quiet_NaN(), boxes));
  EXPECT_TRUE(boxes.empty());
}

TEST(Decode, WrongSizeShapeScaleOrImageSizeIsRefusedWithNoBoxes)
{
  Output out(3);
  out.set(0, 160.0F, 100.0F, 40.0F, 20.0F, 0.9F, 0.0F);
  const pd::Letterbox good = letterbox_of(480, 640);
  const auto refused =
    [](const std::vector<float> & data, const pd::OutputShape & shape, const pd::Letterbox & lb) {
      std::vector<pd::Box> boxes{pd::Box{}};
      return !pd::decode(data, shape, lb, THRESHOLD, boxes) && boxes.empty();
    };
  EXPECT_FALSE(refused(out.data, out.shape, good));
  EXPECT_TRUE(refused(std::vector<float>(17, 0.0F), out.shape, good));  // one value short
  EXPECT_TRUE(refused(std::vector<float>(19, 0.0F), out.shape, good));  // one too many
  EXPECT_TRUE(refused({}, out.shape, good));
  EXPECT_TRUE(refused(std::vector<float>(12, 0.0F), pd::OutputShape{0, 3}, good));
  EXPECT_TRUE(refused({}, pd::OutputShape{2, 0}, good));
  EXPECT_TRUE(refused(std::vector<float>(9, 0.0F), pd::OutputShape{-1, 3}, good));
  pd::Letterbox bad = good;
  bad.scale = 0.0F;
  EXPECT_TRUE(refused(out.data, out.shape, bad));
  bad.scale = -0.5F;
  EXPECT_TRUE(refused(out.data, out.shape, bad));
  bad.scale = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(refused(out.data, out.shape, bad));
  for (const int size : {0, -1}) {
    bad = good;
    bad.image_width = size;
    EXPECT_TRUE(refused(out.data, out.shape, bad));
    bad = good;
    bad.image_height = size;
    EXPECT_TRUE(refused(out.data, out.shape, bad));
  }
}
